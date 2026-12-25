#ifndef RS485_TASK_H
#define RS485_TASK_H

#include <stdbool.h>

/* Create the task after kernel initialization and before starting the scheduler. */
bool RS485Task_Create(void);

#endif
