#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <float.h>
#include <ctype.h>
#include <math.h>
#include <limits.h>

#include "my_wdt.h"

#include "cnc_task.h"
#include "cnc_task_ext.h"
#include "alarm_sm.h"
#include "axis_interp.h"
#include "enc_recalc_pos.h"

#include "key_task.h"
#include "line2.h"
#include "arc2.h"
#include "fpga.h"
#include "fpga_gpo.h"
#include "controls.h"
#include "step_dir.h"
#include "imit_fifo.h"
#include "prog_array.h"
#include "my_lib.h"
#include "aux_func.h"
#include "cnc_func.h"
#include "uv.h"
#include "context.h"
#include "backup.h"
#include "feedback.h"
#include "encoder.h"
#include "pid.h"
#include "center.h"
#include "cnc_param.h"
#include "center.h"
#include "acc.h"

void reset();

typedef enum {ST_IDLE, ST_DIRECT, ST_CENTER, ST_READ, ST_SEGMENT, ST_WAIT, ST_PAUSE, ST_STOP, ST_WAIT_BUTTON, ST_END, ST_ERROR} cnc_state_t;

// supported  codes: "G0", "G1", "G4", "G92", "M2", "M30"
static cnc_state_t state = ST_IDLE, state_old = ST_IDLE, state_reg = ST_IDLE; // current, print, restore

static uint16_t status;
static bool hv_enabled, fb_flag;
static volatile bool run_req, stop_req, cancel_req, imit_ena;

static double T = T_DEFAULT_TICKS, T_reg = T_DEFAULT_TICKS; // ticks / mm
static float T_cur = FLT_MAX; // clock / mm
static uint32_t T_pause;

static bool update_pos_req;
static point_t mtr_pt, mtr_uv_pt;

static cnc_param_t cnc_par; // ???

static bool init;
static int init_cnt;

static int N_reg = -1;
static axis_plan_t plan;
static axis_cursor_t cursor;
static axis_block_t block;
static axis_result_t axis_status;
static double block_ticks;

//static line_t line, uv_line;
//static arc_t arc, uv_arc;
//static size_t step_id;

static volatile bool rev_req;
static bool rb_req, rb_ena, rev;
static path_t rb_path;
static double rb_len = ROLLBACK_DEFAULT;
static unsigned rb_attempts = ROLLBACK_ATTEMPTS, rb_attempt;

static bool fault;
bool cnc_fault() { return fault || soft_wdt(); }

void cnc_clearDirectParam(cnc_param_t* const par) {
	memset(par, 0, sizeof(cnc_param_t));
}

void cnc_resetSpeed() { T_cur = FLT_MAX; }
// CNC DIRECT
int32_t param_reg[2*MOTORS]; // motors + encoders
uint8_t direct_valid;

void cnc_setParam(size_t index, int32_t value) {
	if (index < sizeof(param_reg)/sizeof(param_reg[0])) {
		param_reg[index] = value;
		direct_valid |= 1 << index;
	}
	else
		direct_valid = 0;
}

int32_t cnc_getParam(size_t index) {
	if (index < sizeof(param_reg)/sizeof(param_reg[0]))
		return param_reg[index];

	return 0;
}

void cnc_recovery() {
	if (state == ST_IDLE && direct_valid == 0x3f) {
//		fpga_setRunEnable(false); // don't need after fpga reset
		enc_disable();

		mtr_pt.x = param_reg[0];
		mtr_pt.y = param_reg[1];
		mtr_uv_pt.x = param_reg[2];
		mtr_uv_pt.y = param_reg[3];

		fpga_setPos(0, param_reg[0]);
		fpga_setPos(1, param_reg[1]);
		fpga_setPos(2, param_reg[2]);
		fpga_setPos(3, param_reg[3]);

		enc_setXY(param_reg[4], param_reg[5]);

		enc_enable();
//		fpga_setRunEnable(true);

		update_pos_req = true;

		PRINT("G92_req (%d %d %d %d) ENC(%d %d)\n", (int)mtr_pt.x, (int)mtr_pt.y, (int)mtr_uv_pt.x, (int)mtr_uv_pt.y, (int)param_reg[4], (int)param_reg[5]);
	}

	direct_valid = 0;
}

void cnc_reqG92() {
	if (state == ST_IDLE && ((direct_valid & 0xf) == 0xf)) {
		pa_clear();

		mtr_pt.x = param_reg[0];
		mtr_pt.y = param_reg[1];
		mtr_uv_pt.x = param_reg[2];
		mtr_uv_pt.y = param_reg[3];

		fpga_setSoftPermit(false);

		fpga_setPos(0, param_reg[0]);
		fpga_setPos(1, param_reg[1]);
		fpga_setPos(2, param_reg[2]);
		fpga_setPos(3, param_reg[3]);

		if ((direct_valid & 0x30) == 0x30) {
			enc_setXY(param_reg[4], param_reg[5]);
			enc_clearEncModeRegs();
		}

		fpga_setSoftPermit(true);

		if (direct_valid == 0x3f) {
			PRINT("G92_req (%d %d %d %d) ENC(%d %d)\n", (int)mtr_pt.x, (int)mtr_pt.y, (int)mtr_uv_pt.x, (int)mtr_uv_pt.y, (int)param_reg[4], (int)param_reg[5]);
		}
		else {
			PRINT("G92_req (%d %d %d %d)\n", (int)mtr_pt.x, (int)mtr_pt.y, (int)mtr_uv_pt.x, (int)mtr_uv_pt.y);
		}
	}

	direct_valid = 0;
}

void cnc_reqG92_xyuv_enc(int32_t x, int32_t y, int32_t u, int32_t v, int32_t enc_x, int32_t enc_y) {
	if (state == ST_IDLE) {
		pa_clear();

		mtr_pt.x = x;
		mtr_pt.y = y;
		mtr_uv_pt.x = u;
		mtr_uv_pt.y = v;

		fpga_setSoftPermit(false);

		fpga_setPos(0, x);
		fpga_setPos(1, y);
		fpga_setPos(2, u);
		fpga_setPos(3, v);
		enc_setXY(enc_x, enc_y);
		enc_clearEncModeRegs();

		fpga_setSoftPermit(true);

		PRINT("G92_req (%d %d %d %d) ENC(%d %d)\n", (int)mtr_pt.x, (int)mtr_pt.y, (int)mtr_uv_pt.x, (int)mtr_uv_pt.y, (int)enc_x, (int)enc_y);
	}
}

bool cnc_isDirectState() { return state == ST_DIRECT || state == ST_CENTER; }

void cnc_reqG1() {
	if (state == ST_IDLE && direct_valid == 0xff) {
		pa_clear();

		int32_t nx = param_reg[0];
		int32_t Tx = param_reg[1];
		int32_t ny = param_reg[2];
		int32_t Ty = param_reg[3];
		int32_t nu = param_reg[4];
		int32_t Tu = param_reg[5];
		int32_t nv = param_reg[6];
		int32_t Tv = param_reg[7];

		uint16_t wrreq = 0;

		if (nx) {
			if (Tx < T_MIN) Tx = T_MIN;
			fpga_step(0, nx, Tx);
			wrreq |= 1;
		}

		if (ny) {
			if (Ty < T_MIN) Ty = T_MIN;
			fpga_step(1, ny, Ty);
			wrreq |= 2;
		}

		if (nu) {
			if (Tu < T_MIN) Tu = T_MIN;
			fpga_step(2, nu, Tu);
			wrreq |= 4;
		}

		if (nv) {
			if (Tv < T_MIN) Tv = T_MIN;
			fpga_step(3, nv, Tv);
			wrreq |= 8;
		}

		if (wrreq) {
			fpga_setTaskID(0);
			fpga_write_u16(MTR_WRREQ>>1, wrreq);
		}

		mtr_pt.x += nx;
		mtr_pt.y += ny;
		mtr_uv_pt.x += nu;
		mtr_uv_pt.y += nv;

		state = ST_DIRECT; // initialization reset it
		PRINT("G1_req (%d %d %d %d) T(%d %d %d %d)\n",
				(int)mtr_pt.x, (int)mtr_pt.y, (int)mtr_uv_pt.x, (int)mtr_uv_pt.y,
				(int)Tx, (int)Ty, (int)Tu, (int)Tv
			);
	}

	direct_valid = 0;
}

void cnc_centerReq(const center_t* const pcenter) {
	if (state == ST_IDLE) {
		pa_clear();

		if (center_init(pcenter) == 0) {
			fpga_setMotorOE(true);

			if (center_next(&T_cur) == 0) {
				state = ST_CENTER; // TODO: wait HV state
				PRINT("ST_CENTER\n");
			}
		}
	}
}

// for recovery
void cnc_enableUV(bool value) {
	value = value != 0 && state == ST_IDLE;

	pa_enableUV(value);
	uv_enableLHT(value);
}

bool cnc_uvEnabled() {
	return pa_plane() == PLANE_XYUV && uv_valid();
}

void cnc_state_reset() {
	state = state_old = state_reg = ST_IDLE;
	alarm_reset();
	status = 0;
	hv_enabled = fb_flag = false;
	run_req = stop_req = cancel_req = imit_ena = rev_req = update_pos_req = false;

	cnc_resetSpeed();
	T_pause = 0;

	cnc_clearDirectParam(&cnc_par);

    N_reg = -1;
    plan = (axis_plan_t){0};
    cursor = (axis_cursor_t){0};
    block = (axis_block_t){0};
    axis_status = AXIS_DONE;
    block_ticks = 0;

//	line_clear(&line);
//	line_clear(&uv_line);
//	arc_clear(&arc);
//	arc_clear(&uv_arc);
//	step_id = 0;

	rb_req = rb_ena = rev = false;
	path_clear(&rb_path);
	rb_attempt = 0;

	direct_valid = 0;

	pa_clear();
	uv_clear();
	soft_wdt_reset();

	fpga_motorAbort();
	fpga_clearSoftAlarm();
	fpga_clearTimeout();
	pid_clear();
	center_reset();
	enc_clearEncModeRegs();
}

void cnc_mtr_clear() {
	memset(&mtr_pt, 0, sizeof(mtr_pt));
	memset(&mtr_uv_pt, 0, sizeof(mtr_uv_pt));
	step_clear();
}

void cnc_reset() {
	cnc_resetParam();
	cnc_state_reset();

	fpga_init();

	cnc_mtr_clear();

	fb_reset();
	enc_resetEncMode();
	acc_reset();

	rb_len = ROLLBACK_DEFAULT;
	rb_attempts = ROLLBACK_ATTEMPTS;
	T = T_reg = T_DEFAULT_TICKS;

	init = false;
	init_cnt = 0;
	key_task_reset();
}

bool cnc_isRollback() { return rb_ena; }
bool cnc_isReverse() { return rev; }

// motor must be stopped
static void cnc_setRevForce(bool ena) {
	rb_path.x = 0;
	rb_path.y = 0;

	rev = ena != 0;

	context_t ctx = step_getContext();

	mtr_pt = ctx.pt;
	mtr_uv_pt = ctx.uv_pt;

	update_pos_req = true;

	pa_goto(ctx.str_num);
}

// Function change reverse bit
// result: true - request state = READ
static bool cnc_setRev(bool ena) {
	ena = ena != 0;

	if (rev ^ ena) { // Enable or disable
		cnc_setRevForce(ena);
		return true;
	}

	rb_path.x = 0;
	rb_path.y = 0;

	return false;
}

// Recovery
void cnc_goto(uint32_t str_num) {
	if (state == ST_IDLE) {
		const char* str = pa_goto(str_num);
		if (!str) {
			PRINT("Goto ERR1\n");
			return;
		}

//		fpga_init();
//		cnc_clear();
	//	key_task_reset(); // ?

		update_pos_req = true; // project position when the segment is read

		state = ST_STOP;
		state_reg = ST_READ; // init segment

		pid_clear();
		cnc_resetSpeed();
		
#ifdef SOFT_WDT
		soft_wdt_enable(true);
#endif

		N_reg = pa_getStrNum();
		step_writePause(N_reg, 1000); // 0.1 sec

		PRINT("Goto %d\n", N_reg);
	}
	else {
		PRINT("Goto ERR2\n");
	}
}

// return true if state was changed
static bool cnc_rb() {
	if (rb_ena) {
		if ( steps_to_mm(rb_path.x, cnc_scaleX()) + steps_to_mm(rb_path.y, cnc_scaleY()) >= rb_len ) {
			rb_path.x = rb_path.y = 0;

			uint16_t high = fpga_getHighThld();
			fpga_adcSnapshot();
			uint16_t adc = fpga_getADC(0);

			if (adc != ADC_ERROR && adc >= high) { // rollback cancel
				PRINT("RB Stop\n");
				PRINT("ATT %d/%d\n", rb_attempt, rb_attempts);

				rb_ena = false;
				rb_attempt = 0;

				cnc_setRevForce(false);
				fb_enableForce(true);
				fpga_clearTimeout();

				state = ST_READ;
				return true;
			}
			else {
				PRINT("ATT %d/%d\n", rb_attempt, rb_attempts);

				if (rb_attempt >= rb_attempts) { // Alert
					PRINT("RB Alert\n");

					fpga_setSoftAlarm();

					rb_ena = false;
					rb_attempt = 0;

					cnc_setRevForce(false);
					fb_enableForce(true);
					fpga_clearTimeout();

					state = ST_STOP;
					state_reg = ST_READ;
					rev_req = false; // ?

					pid_clear();
					cnc_resetSpeed();
					
					return true;
				}
				else { // rollback continue
//					cnc_setRevForce(true);
					PRINT("RB Continue\n");
				}

				++rb_attempt;
			}
		}
	}
	else if (rb_req) {
		rb_req = false;

		fb_enableForce(false);
		fpga_clearTimeout();

		rb_ena = true; // rb_attempt != 0
		rb_attempt = 1;

		cnc_setRevForce(true);

		pid_clear();
		cnc_resetSpeed();
		
		state = ST_READ;
		return true;
	}

	return false;
}

void cnc_onAlarm() {
	gpo_setVoltageEnable(false);
	gpo_setDrumEnable(false);
	gpo_setPumpEnable(false);
	gpo_store();

	gpo_readControls();
	gpo_setVoltageEnable(false);
//	gpo_setDrumEnableM(false); // fpga auto
	gpo_setPumpEnable(false);
	gpo_apply();

	stop_req = true;
}

void cnc_exit() {
	fpga_setSoftAlarm();
	fpga_motorAbort();

	cnc_state_reset();

	gpo_readControls();
	cnc_turnOff();

	fb_enableRestore();
}

bool cnc_isInit() { return init; };
bool cnc_isLocked() { return alarm_isAlarm() || !init; };
bool cnc_isNormal() { return alarm_isIdle() && init; };
bool cnc_drumPermit() { return alarm_drumPermit() && init; }

static void motor_sm();

// Main CNC task
void cnc_task() {
#ifdef DEBUG
	static uint16_t limsw_old;
#endif

	status = fpga_getStatus(); // status
	uint16_t limsw_flags = fpga_getLimSwFlags(); // limit switches flags, triggered
	fpga_clearLimSwFlags(limsw_flags);

	hv_enabled = (status & FLAG_HV_ENA_MSK) != 0;
	fb_flag = (status & (FLAG_NO_PERMIT_MSK | FLAG_TIMEOUT_MSK)) != 0;

	// shortcut
	if (hv_enabled && (status & (FLAG_NO_PERMIT_MSK | FLAG_TIMEOUT_MSK)) == (FLAG_NO_PERMIT_MSK | FLAG_TIMEOUT_MSK)) {
#ifdef DEBUG
		static uint16_t flags_reg;
		if (status != flags_reg) {
			PRINT("AVG F:%x\n", status);
			flags_reg = status;
		}
#endif
		pid_clear();
		cnc_resetSpeed();
	} else if (status & FLAG_NO_PERMIT_MSK) { // external STOP signal
		pid_clear();
		cnc_resetSpeed();
	}

	status &= FLAG_LIMSW_MSK | FLAG_NO_PERMIT_MSK | FLAG_TIMEOUT_MSK;
	fault = (limsw_flags & (LIM_POWER_MSK | LIM_WIRE_MSK | LIM_ALARM_MSK)) != 0;

//	uint16_t limsw = fpga_getLimSw();
//	uint32_t key = fpga_getKeys();

	if (init) {
		alarm_sm(limsw_flags);
		motor_sm();
		return;
	}

	// Enable CNC
	// Drum's limit switches
	bool fwd = (limsw_flags & LIM_FWD_MSK) != 0;
	bool rev = (limsw_flags & LIM_REV_MSK) != 0;

	// It has been USB link, drum limit switches are correct, no alarms
	if  (gpo_cncEnabled() && !(fwd && rev) && !fault) {
		init = true;
		PRINT("CNC init\n");
	}
#ifdef DEBUG
	else {
		if (init_cnt <= 1) {
			if (init_cnt++ == 1)
				PRINT("CNC init ERROR (limsw:%x)\n", limsw_flags);
		} else if (limsw_flags != limsw_old)
			PRINT("CNC init ERROR (limsw:%x)\n", limsw_flags);
	}
	
	limsw_old = limsw_flags;
#endif
}

static void cnc_saveContext() {
	if (init && cnc_run()) {
		cnc_context_t* ctx = cnc_ctx_getForce();
		bkp_saveContextReg(ctx);
	}
}

#include "wwdg.h"
void cnc_onFailure() {
	// disable IRQ USB
	__disable_irq(); // global interrupt
	HAL_WWDG_Refresh(&hwwdg1);
	
	cnc_saveContext();
	
	HAL_WWDG_Refresh(&hwwdg1);
	__enable_irq();

	cnc_onAlarm();
	
	soft_wdt_reset();
	center_reset();
	cnc_exit();
	
	init = false; // or reset all?

	alarm_onFailure();
//	HAL_NVIC_SystemReset();
}

void cnc_onLoseConnection() {
//	fpga_setSoftAlarm();
	cnc_onFailure();
	PRINT("Lose connection\n");
}

// Motor State Machine
static void motor_sm() {
	static gcmd_t cmd;

#ifdef RB_TEST
	rev_req = test_req && path.x >= 15;
#endif

	state_old = state;

	if (state != ST_IDLE)
		direct_valid = 0; // Flag for a pult

	// ADC timeout. Rollback request
	if (status & FLAG_TIMEOUT_MSK)
		rb_req = cnc_run();
	else
		rb_req = cnc_run() && rb_req; // internal request (for test)

	bool lock = cnc_isLocked(); // lock except drum's limit switches

	if (cancel_req) {
		cnc_exit();
		center_reset();
	}
	else if (stop_req) {
		run_req = stop_req = false;

		pid_stop();
		cnc_resetSpeed();
		
		if (state == ST_SEGMENT || state == ST_PAUSE || state == ST_WAIT || state == ST_READ) {
			state_reg = state;
			state = ST_STOP; // endless pause

			pid_clear();
			cnc_resetSpeed();
		}
		else if (state == ST_END)
			cnc_exit();
	}
	else if (lock)
		run_req = false; // clear, except a drum. CNC can start on drum's limit switches

	if (lock)
		return;

	switch (state) {
	case ST_IDLE: {
		soft_wdt_enable(false); // soft watch dog timer works only at running

		if (run_req) {
			run_req = false;

			gpo_apply();
			fpga_motorAbort();
			fpga_clearSoftAlarm();
			fpga_clearTimeout();
			pa_gotoBegin();
			
			pid_clear();
			cnc_resetSpeed();
			
			enc_clearEncModeRegs();

//					if (rev_req) {
//						rev_req = false;
//						pa_switchRev();
//					}

			if (pa_init() == 0) { // OK
				bool OK = pa_getGCmd(&cmd, NULL);
				const char* s = pa_next();

				if (OK && s && cmd.valid.flag.PCT && cmd.valid.flag.EoF) {
					cnc_mtr_clear(); // set (0,0,0,0) coordinates
//					fpga_setMotorOE(true); // it's controlled from PC for test purpose
#ifdef SOFT_WDT
					soft_wdt_enable(true);
#endif
					state = ST_READ;
				}
			}
		}
	}
		break;

	case ST_DIRECT:
		if (step_isStopped()) {
			state = ST_IDLE; // It's finished direct FPGA task
//			cnc_printState();
		}

#ifdef DEBUG
		uint16_t res = fpga_getRun();
		PRINT("RUN:%04x\n", res);

		int x = fpga_getPos(0);
		int y = fpga_getPos(1);
		int u = fpga_getPos(2);
		int v = fpga_getPos(3);

		int enc_x = enc_get(0);
		int enc_y = enc_get(1);
		PRINT("(%d %d %d %d) ENC(%d %d)\n", x, y, u, v, enc_x, enc_y);
#endif
		break;

	case ST_CENTER:
		if (center_next(&T_cur) != 0) // Centering is finish or error
			state = ST_IDLE;

		break;

	case ST_STOP: // endless pause
		if (run_req) {
			run_req = false;

			bool revChanged = cnc_setRev(rev_req);
			rev_req = false;

			if (revChanged)
				state = ST_READ;
			else
				state = state_reg;

			if (rev)
				fb_enableForce(false);
			else
				fb_enableRestore();
		}
		break;

	case ST_READ: // Read frame
	{
//		static gline_t gline, uv_gline;
//		static garc_t garc, uv_garc;
//
//		line_clear(&line); // clear last
//		line_clear(&uv_line);
//		arc_clear(&arc);
//		arc_clear(&uv_arc);
//
//		if (!pa_getSegment(&cmd, &gline, &uv_gline, &garc, &uv_garc)) {
//			state = ST_ERROR;
//			break;
//		}

        static axis_input_t lower, upper;

        if (!pa_getSegment(&cmd, &lower.line, &upper.line, &lower.arc, &upper.arc)) {
            state = ST_ERROR;
            break;
        }

		N_reg = pa_getStrNum(); // for context

		// Speed
		if (cmd.valid.flag.F && !rev)
			cnc_setSpeed(cmd.F);
		else
			T = T_reg;

		if (cmd.valid.flag.PCT) {
			step_write(0, 0, 0, true, 0, 0);
			state = ST_END;
			PRINT("END\n");
		}
		else if (cmd.valid.flag.M && !rev)
			cnc_setMCmd(&cmd);
		else if (cmd.valid.flag.G) {
			switch (cmd.G) {
				case 0: case 1: case 2: case 3: {
					const bool taper = pa_plane() == PLANE_XYUV;

					if (!taper && pa_plane() != PLANE_XY)
						break;

					if (taper && !cmd.valid.flag.G2)
						break;

					if (cmd.G == 0) T = T_DEFAULT_TICKS;

					const axis_config_t config = {
						.step_mm = cnc_step(), .xy = *cnc_scaleXY(),
						.uv = *cnc_scaleUV(), .reverse = rev
					};

					block = (axis_block_t){0};
					block_ticks = 0;

					axis_status = axis_init(&plan, &cursor, &config, &lower, taper ? &upper : NULL);

					if (axis_status == AXIS_READY && update_pos_req)
						axis_status = axis_seek(&plan, &cursor, mtr_pt, mtr_uv_pt);

					update_pos_req = false;
					if (axis_status == AXIS_READY)
						state = ST_SEGMENT;
					else if (axis_status != AXIS_DONE)
						state = ST_ERROR;

					break;
				}

//			case 0: case 1:
//				if (gline.valid) {
//					if (cmd.G == 0)
//						T = T_DEFAULT_TICKS;
//
//					line_init(&line, &gline.A, &gline.B, false, cnc_step());
//
//					if (line.valid) {
//						if (rev)
//							line_swap(&line);
//
//						if (update_pos_req) {
//							bool is_last, error; // is_last does not use
//							update_pos_req = false;
//
//							if (pa_plane() == PLANE_XYUV) {
//								fpoint_t mtr_mm = steps_to_fpoint_mm(&mtr_pt, cnc_scaleXY());
//								fpoint_t mtr_uv_mm = steps_to_fpoint_mm(&mtr_uv_pt, cnc_scaleUV());
//								fpoint_t xy_mm = uv_motors_to_XY(&mtr_mm, &mtr_uv_mm);
//								step_id = line_getPos(&line, &xy_mm, &is_last, &error);
//							}
//							else {
//								fpoint_t xy_mm = steps_to_fpoint_mm(&mtr_pt, cnc_scaleXY());
//								step_id = line_getPos(&line, &xy_mm, &is_last, &error);
//							}
//
//							if (error) {
//								PRINT("Line getPos error\n");
//								state = ST_ERROR;
//								break;
//							}
//						}
//						else
//							step_id = 0;
//
//						if (!line_isPoint(&line, cnc_scaleXY())) {
//							if (pa_plane() == PLANE_XY)
//								state = ST_SEGMENT;
//							else if (pa_plane() == PLANE_XYUV && cmd.valid.flag.G2) {
//								switch (cmd.G2) {
//								case 0: case 1:
//									line_init(&uv_line, &uv_gline.A, &uv_gline.B, false, cnc_step());
//									if (!line_setStepRatio(&uv_line, line.length)) {
//										PRINT("UV line setStepRatio error\n");
//										state = ST_ERROR;
//										break;
//									}
//
//									if (rev)
//										line_swap(&uv_line);
//
//									state = ST_SEGMENT;
//									break;
//								case 2: case 3:
//									arc_initCenter(&uv_arc, &uv_garc.A, &uv_garc.B, &uv_garc.C, uv_garc.flag.ccw, cnc_step(), cnc_scaleUV());
//									arc_setStepRatio(&uv_arc, line.length);
//
//									if (rev)
//										arc_swap(&uv_arc);
//
//									state = ST_SEGMENT;
//									break;
//								default:
//									break;
//								}
//							}
//						}
//					}
//				}
//				break;
//
//			case 2: case 3:
//				if (garc.flag.valid && !garc.flag.R) {
//					arc_initCenter(&arc, &garc.A, &garc.B, &garc.C, garc.flag.ccw, cnc_step(), cnc_scaleXY());
//
//					if (arc.flag.valid && !arc.flag.empty) {
//						if (rev)
//							arc_swap(&arc);
//
//						if (update_pos_req) {
//							bool is_last, error; // is_last does not use
//							update_pos_req = false;
//
//							if (pa_plane() == PLANE_XYUV) {
//								fpoint_t mtr_mm = steps_to_fpoint_mm(&mtr_pt, cnc_scaleXY());
//								fpoint_t mtr_uv_mm = steps_to_fpoint_mm(&mtr_uv_pt, cnc_scaleUV());
//								fpoint_t xy_mm = uv_motors_to_XY(&mtr_mm, &mtr_uv_mm);
//								step_id = arc_getPos(&arc, &xy_mm, cnc_scaleXY(), &is_last, &error);
//							}
//							else {
//								fpoint_t xy_mm = steps_to_fpoint_mm(&mtr_pt, cnc_scaleXY());
//								step_id = arc_getPos(&arc, &xy_mm, cnc_scaleXY(), &is_last, &error);
//							}
//
//							if (error) {
//								PRINT("Arc getPos error\n");
//								state = ST_ERROR;
//								break;
//							}
//						}
//						else
//							step_id = 0;
//
//						if (pa_plane() == PLANE_XY)
//							state = ST_SEGMENT;
//						else if (pa_plane() == PLANE_XYUV && cmd.valid.flag.G2) {
//							switch (cmd.G2) {
//							case 1:
//								line_init(&uv_line, &uv_gline.A, &uv_gline.B, false, cnc_step());
//								if (!line_setStepRatio(&uv_line, arc_length(&arc))) {
//									PRINT("UV line setStepRatio error\n");
//									state = ST_ERROR;
//									break;
//								}
//
//								if (rev)
//									line_swap(&uv_line);
//
//								state = ST_SEGMENT;
//								break;
//							case 2: case 3:
//								arc_initCenter(&uv_arc, &uv_garc.A, &uv_garc.B, &uv_garc.C, uv_garc.flag.ccw, cnc_step(), cnc_scaleUV());
//								arc_setStepRatio(&uv_arc, arc_length(&arc));
//
//								if (rev)
//									arc_swap(&uv_arc);
//
//								state = ST_SEGMENT;
//								break;
//							default:
//								break;
//							}
//						}
//					}
//				}
//				break;

			case 4:
				if (cmd.valid.flag.P) {
					T_pause = fpga_MsToPauseTicks( gcmd_P(&cmd) );
					state = ST_PAUSE;

					pid_stop();
					cnc_resetSpeed();
				}
				break;

			case 92:
				if (pa_plane() == PLANE_XY && cmd.valid.flag.X && cmd.valid.flag.Y) {
					mtr_pt.x = mm_to_steps(cmd.X, cnc_scaleX());
					mtr_pt.y = mm_to_steps(cmd.Y, cnc_scaleY());
					mtr_uv_pt.x = 0;
					mtr_uv_pt.y = 0;
					step_setPos(N_reg, &mtr_pt, &mtr_uv_pt); // only if no Run

					point_t enc_pt = { mm_to_steps(cmd.X, cnc_scaleEncX()), mm_to_steps(cmd.Y, cnc_scaleEncY()) };
					enc_setXY(enc_pt.x, enc_pt.y);
				}
				else if (pa_plane() == PLANE_XYUV && cmd.valid.flag.X && cmd.valid.flag.Y && cmd.valid.flag.U && cmd.valid.flag.V) {
					fpoint_t xy_mm = {cmd.X, cmd.Y};
					fpoint_t uv_mm = {cmd.U, cmd.V};

					if (uv_D_ena()) {
						fpoint_t err = roller_error(uv_mm.x - xy_mm.x, uv_mm.y - xy_mm.y);
						xy_mm.x -= err.x;
						xy_mm.y -= err.y;

						uv_mm.x -= err.x;
						uv_mm.y -= err.y;
					}

					fpoint_t mtr_mm		= uv_XY_to_motors(&xy_mm, &uv_mm);
					fpoint_t mtr_uv_mm	= uv_UV_to_motors(&xy_mm, &uv_mm);

					mtr_pt		= fpoint_mm_to_steps(&mtr_mm, cnc_scaleXY());
					mtr_uv_pt	= fpoint_mm_to_steps(&mtr_uv_mm, cnc_scaleUV());

					step_setPos(N_reg, &mtr_pt, &mtr_uv_pt); // only if no Run

					point_t enc_pt = fpoint_mm_to_steps(&mtr_mm, cnc_scaleEnc());
					enc_setXY(enc_pt.x, enc_pt.y);
				}

				break;

			default:
				break;
			}
		}

		if (cmd.valid.flag.EoF) {
			cnc_applyMCmd();
//			rev ? pa_prev() : pa_next();
			if (rev)
				pa_prev();
			else
				pa_next();
		}
	}
		break;
	// movement
	case ST_SEGMENT:
		if (cnc_rb())
			break; // fpga_mode is changed
		else if ( step_ready() ) {
			if ( !fb_isEnabled() || (fb_isEnabled() && hv_enabled && fb_flag) ) {
//				bool is_last[2] = {false, false};
//				bool valid[2] = {false, false};
//				fpoint_t xy_mm = {0, 0}, uv_mm = {0, 0};
//				point_t next = {0, 0}, uv_next = {0, 0};
//				double t = 0, ts_xy = 0, ts_uv = 0;
//
//				// calculate step number
//				size_t step_id_prev = step_id;
//
//				if (enc_isEncMode()) {
//					bool error = false;
//					step_id = enc_recalc_pos(&mtr_pt, &mtr_uv_pt, &line, &arc, step_id, &is_last[0], &error);
//
//					if (error) {
//						PRINT("Enc recalc pos error\n");
//						state = ST_ERROR;
//						break;
//					}
//					if (is_last[0]) {
//						state = ST_WAIT;
//						break;
//					}
//				}
//
//				step_id++;
//
//				if (step_id == step_id_prev) // because of encoders
//					break;
//
//				// calculate speed
//				if (fb_isEnabled()) {
//					if (hv_enabled) {
//						fpga_adcSnapshot();
//						uint16_t adc = fpga_getADC(0);
//						t = pid(adc, T, cnc_step());
//
//						if (t < 0) { // no gap voltage
//							T_cur = FLT_MAX;
//							break;
//						}
//					}
//					else { // impossible state, no steps
//	//					t = fb_lastT(T);
//						t = T; // for test
//					}
//				}
//				else if (rb_ena)
//					t = fb_Trb();
//				else if (acc_enabled()) { // Correct acceleration
//					static int state, i;
//					static float rem;
//
//					if (line.valid || arc.flag.valid) {
//						if (line.valid)
//							rem = line_remain(&line, step_id != 0 ? step_id - 1 : 0);
//						else if (arc.flag.valid)
//							rem = arc_remain(&arc, step_id != 0 ? step_id - 1 : 0);
//						else
//							rem = 0;
//
//						if ( acc_brake(T_cur, rem) ) {
//							t = acc_dec(T_cur, rem, cnc_step());
//							i = state == 2 ? i + 1 : 0;
//							state = 2;
//						}
//						else if (T_cur > T) {
//							t = acc_acc(T_cur, T, cnc_step());
//							i = state == 1 ? i + 1 : 0;
//							state = 1;
//						}
//						else {
//							t = T;
//							state = 0;
//						}
//#ifdef DEBUG
//						static float v = 0;
//
//						switch (state) {
//						case 1:
//							v = period_to_ums(t);
//							PRINT("A%d %d\n", i, (int)round(v)); // print acceleration speed
//						break;
//
//						case 2:
//							v = period_to_ums(t);
//							PRINT("D%d %d\n", i, (int)round(v)); // print deceleration speed
//						break;
//						default:
//							break;
//						}
//#endif
//					}
//					else
//						t = T;
//				}
//				else
//					t = T;
//
//				T_cur = t;
//
//				//
//				if (line.valid) {
//					xy_mm = line_getPoint(&line, step_id, &is_last[0], &valid[0]);
//					const size_t step_delta = step_id >= step_id_prev ? step_id - step_id_prev : step_id_prev - step_id;
//					ts_xy = step_delta * line.step * t; // clocks per elementary step
//				}
//				else if (arc.flag.valid) {
//					xy_mm = arc_getPoint(&arc, step_id, &is_last[0], &valid[0]);
//					const size_t step_delta = step_id >= step_id_prev ? step_id - step_id_prev : step_id_prev - step_id;
//					ts_xy = step_delta * arc.step_rad * arc.R * t;
//				}
//				else
//					ts_xy = 0;
//
//				if (uv_line.valid) {
//					uv_mm = line_getPoint(&uv_line, step_id, &is_last[1], &valid[1]);
//					const size_t step_delta = step_id >= step_id_prev ? step_id - step_id_prev : step_id_prev - step_id;
//					ts_uv = step_delta * uv_line.step * t;
//				}
//				else if (uv_arc.flag.valid) {
//					uv_mm = arc_getPoint(&uv_arc, step_id, &is_last[1], &valid[1]);
//					const size_t step_delta = step_id >= step_id_prev ? step_id - step_id_prev : step_id_prev - step_id;
//					ts_uv = step_delta * uv_arc.step_rad * uv_arc.R * t;
//				}
//				else
//					ts_uv = 0;
//
//				if (pa_plane() == PLANE_XY && valid[0])
//					next = fpoint_mm_to_steps(&xy_mm, cnc_scaleXY());
//				else if (pa_plane() == PLANE_XYUV && valid[0] && valid[1]) {
//					if (uv_D_ena()) {
//						fpoint_t err = roller_error(uv_mm.x - xy_mm.x, uv_mm.y - xy_mm.y);
//						xy_mm.x -= err.x; // error depend only on dU, dV position
//						xy_mm.y -= err.y;
//
//						uv_mm.x -= err.x;
//						uv_mm.y -= err.y;
//					}
//
//					fpoint_t mtr_mm = uv_XY_to_motors(&xy_mm, &uv_mm);
//					fpoint_t mtr_uv_mm = uv_UV_to_motors(&xy_mm, &uv_mm);
//
//					next = fpoint_mm_to_steps(&mtr_mm, cnc_scaleXY());
//					uv_next = fpoint_mm_to_steps(&mtr_uv_mm, cnc_scaleUV());
//
//	//				uv_next = uv_limit(uv_next);
//				}
//				else
//					valid[0] = valid[1] = false;
//
//				int32_t nx = 0, ny = 0, nu = 0, nv = 0;
//
//				if (valid[0]) {
//					bool err_x, err_y;
//					nx = diff_s32(next.x, mtr_pt.x, &err_x);
//					ny = diff_s32(next.y, mtr_pt.y, &err_y);
//
//					if (err_x || err_y) {
//						state = ST_ERROR;
//						break;
//					}
//				}
//
//				if (valid[1]) {
//					bool err_u, err_v;
//					nu = diff_s32(uv_next.x, mtr_uv_pt.x, &err_u);
//					nv = diff_s32(uv_next.y, mtr_uv_pt.y, &err_v);
//
//					if (err_u || err_v) {
//						state = ST_ERROR;
//						break;
//					}
//				}
//
//	//			double ts_xy = ilength(nx, ny) * t;
//	//			double ts_uv = ilength(nu, nv) * t;
//
//				if (!isfinite(ts_xy) || !isfinite(ts_uv) || ts_xy < 0.0 || ts_uv < 0.0) {
//				    state = ST_ERROR;
//				    break;
//				}
//
//				double ts = MAX(ts_xy, ts_uv); // clocks per elementary step in plane XY or UV
//
//				step_writeXYUV(N_reg, ts, nx, ny, nu, nv);
//
//				mtr_pt.x += nx;
//				mtr_pt.y += ny;
//				mtr_uv_pt.x += nu;
//				mtr_uv_pt.y += nv;
//
//				if (rb_ena) {
//					rb_path.x += abs(nx);
//					rb_path.y += abs(ny);
//				}
//
//				switch (pa_plane()) {
//				case PLANE_XY:
//					if (!valid[0] || is_last[0])
//						state = ST_WAIT;
//					break;
//
//				case PLANE_XYUV:
//					if (!valid[0] || !valid[1] || (is_last[0] && is_last[1]))
//						state = ST_WAIT;
//					break;
//
//				default:
//						state = ST_WAIT;
//				}

				if (enc_isEncMode()) {
					bool changed;
					if (!enc_update_xy(&mtr_pt, &changed)) {
						axis_status = AXIS_BAD_POSITION;
						state = ST_ERROR;
						break;
					}

					if (changed) {
						axis_status = axis_seek(&plan, &cursor, mtr_pt, mtr_uv_pt);

						if (axis_status != AXIS_READY) {
							state = ST_ERROR;
							break;
						}
					}
				}

				block_ticks = 0;
				axis_status = axis_next(&plan, &cursor, mtr_pt, mtr_uv_pt, &block);
				if (axis_status != AXIS_MOVE) {
					state = axis_status == AXIS_DONE ? ST_WAIT : ST_ERROR;
					break;
				}

				double t = T;
				const float dl = (float)block.distance;
				if (fb_isEnabled()) {
					fpga_adcSnapshot();
					t = pid(fpga_getADC(0), T, dl);

					if (t < 0) {
						// No gap voltage. Leave the candidate uncommitted.
						T_cur = FLT_MAX;
						break;
					}
				}
				else if (rb_ena)
					t = fb_Trb();
				else if (acc_enabled()) {
					const float rem = (float)block.remaining;

					if (acc_brake(T_cur, rem))
						t = acc_dec(T_cur, rem, dl);
					else if ((double)T_cur > T)
						t = acc_acc(T_cur, T, dl);

					// Limit nominal feed even with float rounding during braking.
					if (t < T) t = T;
				}

				block_ticks = axis_blockTicks(&block, t);
				const AXIS_T lead = block.line_step_mm > 0 ? block.lead : MOTORS;

				if (!step_writeBlock(N_reg, block_ticks, block.delta, block.delta_uv, lead)) {
					axis_status = AXIS_PERIOD_ERROR;
					PRINT("Interpolation period out of range\n");
					state = ST_ERROR;
					break;
				}

				T_cur = t;
				cursor = block.end;
				mtr_pt = block.target;
				mtr_uv_pt = block.tilt;

				if (rb_ena) {
					rb_path.x += abs(block.delta.x);
					rb_path.y += abs(block.delta.y);
				}

				if (cursor.k >= 1)
					state = ST_WAIT;
#ifdef DEBUG
				cnc_printState();
#endif
			}
			else {
				cnc_resetSpeed();

				if (fb_flag)
					pid_clear();
			}
		}

		break;

	case ST_WAIT:
//				else if (step_ready())
		if (step_isStopped()) {
			if (cnc_rb())
				break;
			else
				state = ST_READ;
		}
		break;

	case ST_PAUSE:
		if (step_isStopped()) {
			if (T_pause) {
				step_writePause(N_reg, T_pause);
#ifdef DEBUG
				bool run = !step_isStopped();
				double ms = fpga_pauseTicksToMs(T_pause);
				int ms_int = (int)round(ms);

				PRINT("PAUSE:%dms", ms_int);
				if (run)
					PRINT(" OK\n");
				else
					PRINT(" ERR\n");
#endif
			}
			else {
				PRINT("PAUSE:0\n");
			}

			state = ST_WAIT;
		}

		break;

	case ST_WAIT_BUTTON:
		if (step_ready()) {
			stop_req = true;
			state = ST_READ;
		}
		break;

	case ST_END:
		if (step_isStopped())
			cnc_exit();
		break;

	case ST_ERROR:
		cnc_exit();
		center_reset();
		break;

	default:
		state = ST_ERROR;
		break;
	}

	if (state != state_old) {
		switch (state) {
		case ST_IDLE: PRINT("ST_IDLE\n"); break;
		case ST_DIRECT: PRINT("ST_DIRECT\n"); break;
		case ST_CENTER: PRINT("ST_CENTER\n"); break;
		case ST_READ: PRINT("ST_READ\n"); break;
		case ST_SEGMENT: PRINT("ST_SEGMENT\n"); break;
		case ST_WAIT: PRINT("ST_WAIT\n"); break;
		case ST_PAUSE: PRINT("ST_PAUSE\n"); break;
		case ST_STOP: PRINT("ST_STOP\n"); break;
		case ST_WAIT_BUTTON: PRINT("ST_WAIT_BTN\n"); break;
		case ST_END: PRINT("ST_END\n"); break;
		case ST_ERROR: PRINT("ST_ERROR\n"); break;
		default: PRINT("state: %d\n", state); break;
		}

		// goto IDLE fpga_mode
		if (state == ST_IDLE) {
			gpo_setVoltageEnable(false);
			gpo_setDrumEnable(false);
			gpo_setPumpEnable(false);
			gpo_apply();
		}
	}

	if (state >= ST_ERROR) {
		PRINT("ST_ERROR: RST\n");
		reset();
	}
}

// Execute M-command
bool m_changed = false;
void cnc_applyMCmd() {
	if (m_changed) {
		m_changed = false;
		gpo_apply();
	}
}

bool cnc_setMCmd(const gcmd_t* const cmd) {
	if (cmd->valid.flag.M && !rev) {
		m_changed = true;

#ifdef DEBUG
		PRINT("M%d", gcmd_M(cmd));
		if (cmd->valid.flag.P) {
			decimal_t P = float2fix( gcmd_P(cmd) );
			PRINT(" P%s%d.%03d", P.sign ? "-" : "", P.value, P.rem);
		}
		if (cmd->valid.flag.Q) {
			decimal_t Q = float2fix( gcmd_Q(cmd) );
			PRINT(" Q%s%d.%03d", Q.sign ? "-" : "", Q.value, Q.rem);
		}
		PRINT("\n");
#endif

		switch ( gcmd_M(cmd) ) {
		case 2: case 30:
			state = ST_END;
			step_write(0, 0, 0, true, 0, 0);
			PRINT("END\n");
			break;

		case 0: // stop_req after frame finished
			stop_req = true;
			break;

		case 1: // wait button start if enable mode
			if (alt_bp_btn_clicked()) {
//					cnc_turnOff();
				state = ST_WAIT_BUTTON;
			}
			break;

		case 40:
			cnc_par.flags.pump_ena = 1;
			gpo_setPumpEnable(true);
			break;

		case 41:
			cnc_par.flags.pump_ena = 0;
			gpo_setPumpEnable(false);
			break;

		case 82:
			cnc_par.flags.drum_ena = 1;
			gpo_setDrumEnable(true);
			break;

		case 83:
			cnc_par.flags.drum_ena = 0;
			gpo_setDrumEnable(false);
			break;

		case 84:
			cnc_par.flags.hv_ena = 1;
			gpo_setVoltageEnable(true);
			break;

		case 85:
			cnc_par.flags.hv_ena = 0;
			gpo_setVoltageEnable(false);
			break;

		case 100:
			if (cmd->valid.flag.P && cmd->valid.flag.Q) {
				uv_setL( gcmd_P(cmd) );
				uv_setH( gcmd_Q(cmd) );
			}
			break;

		case 101:
			if (cmd->valid.flag.P) {
				uv_setT( gcmd_P(cmd) );
				uv_enableLHT(true);
			}
			break;
			
		case 102:
			if (cmd->valid.flag.P) {
				uv_setD( gcmd_P(cmd) );
				uv_enableD(true);
			}

			if (cmd->valid.flag.P && cmd->valid.flag.Q)
				uv_enableDTilted( (int)gcmd_Q(cmd) );

			break;

		case 103:
			if (cmd->valid.flag.P)
				uv_setDAxis( (int)gcmd_P(cmd) );

			if (cmd->valid.flag.P && cmd->valid.flag.Q)
				uv_setDDir( (int)gcmd_Q(cmd) );

			break;

		case 105:
			if (cmd->valid.flag.P) {
				uint8_t p = double_to_uint8( gcmd_P(cmd) );
				cnc_par.drum_vel = p;
				gpo_setDrumVel(p);
			}
			break;

		case 106:
			if (cmd->valid.flag.P) {
				uint8_t p = double_to_uint8( gcmd_P(cmd) );
				cnc_par.current_index = p;
				gpo_setCurrentIndex(p);
			}
			break;

		case 107:
			if (cmd->valid.flag.P && cmd->valid.flag.Q) {
				uint8_t p = double_to_uint8( gcmd_P(cmd) );
				cnc_par.pulse.width = p;
				gpo_setPulseWidth(p);

				uint8_t q = double_to_uint8( gcmd_Q(cmd) );
				cnc_par.pulse.ratio = q;
				gpo_setPulseRatio(q);
			}
			break;

		case 108:						   
				cnc_par.low_hv_ena = true;
				gpo_setVoltageLevel(true);	
			break;

		case 109:						   
				cnc_par.low_hv_ena = false;
				gpo_setVoltageLevel(false);	
			break;

		case 110:
			if (cmd->valid.flag.P && cmd->valid.flag.Q) {
				fb_setThld_Volt( gcmd_P(cmd), gcmd_Q(cmd) );
			}
			break;

		default:
			return false;
		}

		step_writeTaskId(N_reg);
		return true;
	}

	return false;
}

void cnc_turnOff() {
	gpo_disableVDP();
	gpo_apply();
}

// todo: value can set manual, it only G-Code value
//void cnc_turnOn() {
//	gpo_setPumpEnable(cnc_par.flags.pump_ena);
//	gpo_setDrumEnable(cnc_par.flags.drum_ena);
//	gpo_setVoltageEnable(cnc_par.flags.voltage_ena);
//	gpo_apply();
//	// todo: pause
//}

//static void init_string(const char* const str) {
//	cur_str = str;
//}

//static const char* get_string() { return cur_str; }

int cnc_getState() { return (int)state; }
bool cnc_isIdle() { return state == ST_IDLE; }
bool cnc_isIdleStop() { return state == ST_IDLE || state == ST_STOP; }

void cnc_runReq() {
#ifdef TEST_NUM
	run_req = (state == ST_IDLE || state == ST_STOP || state == ST_WAIT_BUTTON);
#else
	run_req = !cnc_isLocked() && (state == ST_IDLE || state == ST_STOP || state == ST_WAIT_BUTTON);
#endif
	stop_req = false;

	if (run_req) {
		bkp_clearContextReg();
		PRINT("run_req\n");
	}
}

void cnc_stopReq() {
	stop_req = state != ST_IDLE && state != ST_STOP;
	run_req = false;

#ifdef DEBUG
	if (stop_req)
		PRINT("stop_req\n");
#endif
}

void cnc_cancelReq() {
	cancel_req = state != ST_IDLE;

#ifdef DEBUG
	if (cancel_req)
		PRINT("cancel_req\n");
#endif
}

void cnc_revReq() {
	rev_req = state == ST_STOP;
}

bool cnc_run() { return state > ST_IDLE && state < ST_ERROR; }
bool cnc_stop() { return state == ST_STOP; }
bool cnc_pause() { return state == ST_PAUSE; }
bool cnc_error() { return state >= ST_ERROR; }

// Rollback
int cnc_setRollbackLength(float value) {
	if (state == ST_IDLE) {
		rb_len = value;
		return 0;
	}
	else
		return -1;
}

float cnc_getRollbackLength() { return rb_len; }

void cnc_setRollbackAttempts(uint8_t value) {
	if (state == ST_IDLE)
		rb_attempts = value;
}

uint8_t cnc_getRollbackAttempt() { return rb_attempt; }
uint8_t cnc_getRollbackAttempts() { return rb_attempts; }

// clock / mm
float cnc_getT() { return T; }
// clock / mm
float cnc_getCurrentT() { return T_cur; }
// clock / mm
void cnc_setSpeedT(double value) {
	T = T_reg = value;
}

// F - mm / min
void cnc_setSpeed(float F) {
	cnc_setSpeedT( speed_to_period(F) );
}

// mm / min
float cnc_speed() { return (FPGA_CLOCK * 60.0) / T  ; }

void cnc_printState() {
#ifdef DEBUG
	fpga_globalSnapshot();
	int id = fpga_getTaskID();
	int fpga_x = fpga_getPos(0);
	int fpga_y = fpga_getPos(1);

	if (pa_plane() == PLANE_XY)
		PRINT("N:%d [%d, %d] H:%d [%d, %d] f:%x\n", (int)N_reg, (int)mtr_pt.x, (int)mtr_pt.y, id, fpga_x, fpga_y, status);
	else {
		int fpga_u = fpga_getPos(2);
		int fpga_v = fpga_getPos(3);

		if (pa_plane() == PLANE_XYUV) {
			fpoint_t test, uv_test;

			test.x = uv_motor_to_X(mtr_pt.x, mtr_uv_pt.x);
			test.y = uv_motor_to_Y(mtr_pt.y, mtr_uv_pt.y);
			uv_test.x = uv_motor_to_U(mtr_pt.x, mtr_uv_pt.x);
			uv_test.y = uv_motor_to_V(mtr_pt.y, mtr_uv_pt.y);


			decimal_t X = float2fix(test.x);
			decimal_t Y = float2fix(test.y);
			decimal_t U = float2fix(uv_test.x);
			decimal_t V = float2fix(uv_test.y);

			PRINT("N:%d M[%d, %d, %d, %d] ([%s%d.%03d, %s%d.%03d, %s%d.%03d, %s%d.%03d]) H:%d [%d, %d, %d, %d] f:%x\n",
				(int)N_reg,
				(int)mtr_pt.x, (int)mtr_pt.y, (int)mtr_uv_pt.x, (int)mtr_uv_pt.y,
				X.sign ? "-" : "", X.value, X.rem,
				Y.sign ? "-" : "", Y.value, Y.rem,
				U.sign ? "-" : "", U.value, U.rem,
				V.sign ? "-" : "", V.value, V.rem,
				id,
				fpga_x, fpga_y, fpga_u, fpga_v,
				status
			);
		}
		else
			PRINT("Soft: N=%d [%d, %d, %d, %d] Hard: N=%d [%d, %d, %d, %d] F=%x\n",
				(int)N_reg,
				(int)mtr_pt.x, (int)mtr_pt.y, (int)mtr_uv_pt.x, (int)mtr_uv_pt.y,
				id,
				fpga_x, fpga_y, fpga_u, fpga_v,
				status
			);
	}
#endif
}
