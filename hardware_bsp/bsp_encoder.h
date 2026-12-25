#ifndef BSP_ENCODER_H
#define BSP_ENCODER_H

#include <stdint.h>

void BSP_Encoder_Init(void);
/* Poll frequently. Returns +1 or -1 per step, or 0 if there is no step. */
int8_t BSP_Encoder_Poll(void);

#endif
