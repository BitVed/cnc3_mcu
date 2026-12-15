#include "controls.h"

struct {
	uint32_t start:1;
} buttons;

void ctrl_startButtonClick() { buttons.start = 1; }

bool ctrl_startButtonClicked() {
	bool res = buttons.start;
	buttons.start = 0;
	return res;
}

bool alt_bp_btn_clicked() {
	return false;
}
