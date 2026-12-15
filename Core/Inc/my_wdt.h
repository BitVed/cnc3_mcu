#ifndef INC_MY_WDT_H_
#define INC_MY_WDT_H_

#include "my_types.h"

#define PC_WDT_PERIOD (1000)

void soft_wdt_reset();
bool soft_wdt();
void soft_wdt_task();
void soft_wdt_clear();
void soft_wdt_enable(bool value);
bool soft_wdt_isEnabled();

bool hard_wdt();
void hard_wdt_check();

#endif /* INC_MY_WDT_H_ */
