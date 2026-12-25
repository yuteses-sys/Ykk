#include "bsp_encoder.h"
#include "main.h"

/* One detent on the panel completes a full quadrature cycle. */
#define ENCODER_EDGES_PER_STEP 4

static uint8_t previous_ab;
static int8_t edge_count;

static uint8_t Encoder_ReadAB(void)
{
    /* PE0 and PE1 are on the same port. Sample both in one read. */
    const uint32_t levels = EC11_A_GPIO_Port->IDR;
    const uint8_t a = (levels & EC11_A_Pin) != 0U ? 2U : 0U;
    const uint8_t b = (levels & EC11_B_Pin) != 0U ? 1U : 0U;
    return a | b;
}

void BSP_Encoder_Init(void)
{
    previous_ab = Encoder_ReadAB();
    edge_count = 0;
}

int8_t BSP_Encoder_Poll(void)
{
    static const int8_t transitions[16] =
    {
         0, -1,  1,  0,
         1,  0,  0, -1,
        -1,  0,  0,  1,
         0,  1, -1,  0
    };
    const uint8_t current_ab = Encoder_ReadAB();
    const int8_t edge = transitions[(previous_ab << 2U) | current_ab];

    if ((previous_ab ^ current_ab) == 3U)
    {
        edge_count = 0;
    }
    previous_ab = current_ab;
    edge_count += edge;

    if (edge_count >= ENCODER_EDGES_PER_STEP)
    {
        edge_count = 0;
        return 1;
    }
    if (edge_count <= -ENCODER_EDGES_PER_STEP)
    {
        edge_count = 0;
        return -1;
    }
    return 0;
}
