#ifndef INC_ENC_RECALC_POS_H_
#define INC_ENC_RECALC_POS_H_

#include "my_types.h"
#include "line2.h"
#include "arc2.h"

void enc_clearEncModeRegs();
void enc_resetEncMode();

void enc_setEncMode(bool ena);
bool enc_isEncMode();

//size_t enc_recalc_pos(
//		point_t* const mtr_pt, const point_t* const mtr_uv_pt,
//		const line_t* const line, const arc_t* const arc, const size_t step_id,
//		bool* const is_last, bool* const error);

// True on success. A changed position requires a new projection onto the path.
bool enc_update_xy(point_t *pos, bool *changed);

#endif /* INC_ENC_RECALC_POS_H_ */
