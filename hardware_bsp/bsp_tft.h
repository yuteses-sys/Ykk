#ifndef BSP_TFT_H
#define BSP_TFT_H

#include "main.h"

/* ST7735S, 128 x 160 module in landscape orientation.
 * Match offsets, color order and inversion to the actual panel revision.
 */
#define TFT_WIDTH          160U
#define TFT_HEIGHT         128U
#define TFT_X_OFFSET       1U
#define TFT_Y_OFFSET       2U
#define TFT_MADCTL         0x60U  /* MX | MV. Add 0x08 for BGR panels. */
#define TFT_INVERT_COLORS  0U

#define TFT_BLACK  0x0000U
#define TFT_RED    0xF800U
#define TFT_GREEN  0x07E0U
#define TFT_BLUE   0x001FU
#define TFT_WHITE  0xFFFFU

/* Call from a single foreground context after GPIO and SPI1 initialization. */
HAL_StatusTypeDef BSP_TFT_Init(void);
HAL_StatusTypeDef BSP_TFT_FillScreen(uint16_t color);
HAL_StatusTypeDef BSP_TFT_FillRect(uint16_t x, uint16_t y, uint16_t width,
                                 uint16_t height, uint16_t color);
/* Scale 1 is 6 x 8 pixels per character. Lowercase is shown in uppercase.
 * Text is single-line, with an opaque background to overwrite old values.
 */
HAL_StatusTypeDef BSP_TFT_DrawText(uint16_t x, uint16_t y, const char *text,
                                 uint16_t fg, uint16_t bg, uint8_t scale);

#endif
