#ifndef INC_COM_TASK_H_
#define INC_COM_TASK_H_

void com_task();
void burst_write_irq();

bool burst_write_err();
void burst_write_err_clr();

#endif /* INC_COM_TASK_H_ */
