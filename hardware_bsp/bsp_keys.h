#ifndef BSP_KEYS_H
#define BSP_KEYS_H

#include <stdint.h>

enum
{
    BSP_KEY_FUNC         = 1U << 0,
    BSP_KEY_ENCODER      = 1U << 1,
    BSP_KEY_1            = 1U << 2,
    BSP_KEY_2            = 1U << 3,
    BSP_KEY_ENCODER_HOLD = 1U << 4
};

void BSP_Keys_Init(void);
/* The encoder button reports a short press on release or a hold once per press. */
uint8_t BSP_Keys_Poll(void);

#endif
