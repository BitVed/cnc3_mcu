#ifndef INC_STEP_DIR_H_
#define INC_STEP_DIR_H_

#include "my_types.h"

// STEP/DIR reload value in FPGA header.sv. The counter includes zero
#define SD_T_MIN	(100U)
#define SD_T_MAX	(UINT32_MAX)

// Direct phase defaults and legacy direct-move limits
#define T_MIN (2)
#define T_MAX (0x7FFFFFFF)
#define T_MIN_DEFAULT (FPGA_CLOCK / 300) // clocks per step. Steps frequency is 300 Hz
#define T_MAX_DEFAULT (T_MAX)

bool step_ready();
bool step_isStopped();

void step_block();
void step_unblock();
void step_setImitEna(bool value);
bool step_getImitEna();
void read_imit_fifo_task();

void step_writePause(uint32_t str_num, uint32_t T);
void step_writeTaskId(uint32_t str_num);
void step_write(uint32_t str_num, bool frame_sync, AXIS_T axis, bool fin, int32_t N, uint32_t T);
//bool step_write_reg(unsigned index, double ts, int32_t N);
void step_write_req(uint32_t str_num);

bool step_writeBlock(uint32_t str_num, double ticks, point_t xy, point_t uv, AXIS_T lead);
void step_writeXYUV(uint32_t str_num, double ts, int32_t Nx, int32_t Ny, int32_t Nu, int32_t Nv);
//void step_writeXY(uint32_t str_num, uint32_t ts, int32_t Nx, int32_t Ny);
void step_setPos(int str_num, const point_t* const pt, const point_t* const uv_pt);
context_t step_getContext();
void step_clear();

void step_setTmin(uint32_t T);
void step_setTmax(uint32_t T);
uint32_t step_Tmin();
uint32_t step_Tmax();

void step_setSdMode(bool enabled);

#endif /* INC_STEP_DIR_H_ */
