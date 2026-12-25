#include "bsp_tft.h"
#include "spi.h"
#include <stddef.h>

enum
{
    TFT_CMD_SLPOUT = 0x11,
    TFT_CMD_NORON = 0x13,
    TFT_CMD_INVOFF = 0x20,
    TFT_CMD_INVON = 0x21,
    TFT_CMD_DISPON = 0x29,
    TFT_CMD_CASET = 0x2A,
    TFT_CMD_RASET = 0x2B,
    TFT_CMD_RAMWR = 0x2C,
    TFT_CMD_MADCTL = 0x36,
    TFT_CMD_COLMOD = 0x3A
};

#define TFT_SPI_TIMEOUT_MS  25U
#define TFT_BATCH_PIXELS    128U
#define TFT_GLYPH_WIDTH     6U
#define TFT_GLYPH_HEIGHT    8U
#define TFT_MAX_TEXT_SCALE  4U

static uint8_t tft_ready;
static uint8_t pixel_buffer[TFT_BATCH_PIXELS * 2U];

static const char glyph_chars[] = " 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ.-+:/%=_?!";
/* Five columns per glyph, bit 0 is the top pixel. */
static const uint8_t glyphs[][5] =
{
    {0x00, 0x00, 0x00, 0x00, 0x00},
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, {0x00, 0x42, 0x7F, 0x40, 0x00},
    {0x62, 0x51, 0x49, 0x49, 0x46}, {0x22, 0x41, 0x49, 0x49, 0x36},
    {0x18, 0x14, 0x12, 0x7F, 0x10}, {0x27, 0x45, 0x45, 0x45, 0x39},
    {0x3E, 0x49, 0x49, 0x49, 0x32}, {0x01, 0x61, 0x11, 0x09, 0x07},
    {0x36, 0x49, 0x49, 0x49, 0x36}, {0x26, 0x49, 0x49, 0x49, 0x3E},
    {0x7E, 0x09, 0x09, 0x09, 0x7E}, {0x7F, 0x49, 0x49, 0x49, 0x36},
    {0x3E, 0x41, 0x41, 0x41, 0x22}, {0x7F, 0x41, 0x41, 0x22, 0x1C},
    {0x7F, 0x49, 0x49, 0x49, 0x41}, {0x7F, 0x09, 0x09, 0x09, 0x01},
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, {0x7F, 0x08, 0x08, 0x08, 0x7F},
    {0x00, 0x41, 0x7F, 0x41, 0x00}, {0x20, 0x40, 0x41, 0x3F, 0x01},
    {0x7F, 0x08, 0x14, 0x22, 0x41}, {0x7F, 0x40, 0x40, 0x40, 0x40},
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, {0x7F, 0x04, 0x08, 0x10, 0x7F},
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, {0x7F, 0x09, 0x09, 0x09, 0x06},
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, {0x7F, 0x09, 0x19, 0x29, 0x46},
    {0x26, 0x49, 0x49, 0x49, 0x32}, {0x01, 0x01, 0x7F, 0x01, 0x01},
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, {0x1F, 0x20, 0x40, 0x20, 0x1F},
    {0x3F, 0x40, 0x38, 0x40, 0x3F}, {0x63, 0x14, 0x08, 0x14, 0x63},
    {0x07, 0x08, 0x70, 0x08, 0x07}, {0x61, 0x51, 0x49, 0x45, 0x43},
    {0x00, 0x60, 0x60, 0x00, 0x00}, {0x08, 0x08, 0x08, 0x08, 0x08},
    {0x08, 0x08, 0x3E, 0x08, 0x08}, {0x00, 0x36, 0x36, 0x00, 0x00},
    {0x40, 0x30, 0x08, 0x06, 0x01}, {0x63, 0x13, 0x08, 0x64, 0x63},
    {0x14, 0x14, 0x14, 0x14, 0x14}, {0x40, 0x40, 0x40, 0x40, 0x40},
    {0x02, 0x01, 0x51, 0x09, 0x06}, {0x00, 0x00, 0x5F, 0x00, 0x00}
};

static void TFT_Select(GPIO_PinState state)
{
    HAL_GPIO_WritePin(TFT_CS_GPIO_Port, TFT_CS_Pin, state);
}

static HAL_StatusTypeDef TFT_WriteCommand(uint8_t command, const uint8_t *data, uint16_t size)
{
    HAL_StatusTypeDef status;

    HAL_GPIO_WritePin(TFT_DC_GPIO_Port, TFT_DC_Pin, GPIO_PIN_RESET);
    status = HAL_SPI_Transmit(&hspi1, &command, 1U, TFT_SPI_TIMEOUT_MS);
    if (status == HAL_OK && size != 0U)
    {
        HAL_GPIO_WritePin(TFT_DC_GPIO_Port, TFT_DC_Pin, GPIO_PIN_SET);
        status = HAL_SPI_Transmit(&hspi1, (uint8_t *)data, size, TFT_SPI_TIMEOUT_MS);
    }
    return status;
}

static HAL_StatusTypeDef TFT_SendCommand(uint8_t command, const uint8_t *data, uint16_t size)
{
    HAL_StatusTypeDef status;

    TFT_Select(GPIO_PIN_RESET);
    status = TFT_WriteCommand(command, data, size);
    TFT_Select(GPIO_PIN_SET);
    return status;
}

HAL_StatusTypeDef BSP_TFT_Init(void)
{
    static const struct
    {
        uint8_t command;
        uint8_t size;
        uint8_t data[16];
        uint8_t delay_ms;
    } init[] =
    {
        {TFT_CMD_SLPOUT, 0U, {0U}, 120U},
        /* ST7735S Frame Rate Control */
        {0xB1, 3U, {0x05, 0x3C, 0x3C}, 0U},
        {0xB2, 3U, {0x05, 0x3C, 0x3C}, 0U},
        {0xB3, 6U, {0x05, 0x3C, 0x3C, 0x05, 0x3C, 0x3C}, 0U},
        /* Column Inversion */
        {0xB4, 1U, {0x03}, 0U},
        /* ST7735S Power Sequence */
        {0xC0, 3U, {0x28, 0x08, 0x04}, 0U},
        {0xC1, 1U, {0xC0}, 0U},
        {0xC2, 2U, {0x0D, 0x00}, 0U},
        {0xC3, 2U, {0x8D, 0x2A}, 0U},
        {0xC4, 2U, {0x8D, 0xEE}, 0U},
        /* VCOM */
        {0xC5, 1U, {0x1A}, 0U},
        /* Memory Access Control */
        {TFT_CMD_MADCTL, 1U, {TFT_MADCTL}, 0U},
        /* ST7735S Gamma Sequence */
        {0xE0, 16U, {0x04, 0x22, 0x07, 0x0A, 0x2E, 0x30, 0x25, 0x2A,
                     0x28, 0x26, 0x2E, 0x3A, 0x00, 0x01, 0x03, 0x13}, 0U},
        {0xE1, 16U, {0x04, 0x16, 0x06, 0x0D, 0x2D, 0x26, 0x23, 0x27,
                     0x27, 0x25, 0x2D, 0x3B, 0x00, 0x01, 0x04, 0x13}, 0U},
        /* 16-bit RGB565 */
        {TFT_CMD_COLMOD, 1U, {0x05}, 0U},
        {TFT_INVERT_COLORS ? TFT_CMD_INVON : TFT_CMD_INVOFF, 0U, {0U}, 0U},
        {TFT_CMD_NORON, 0U, {0U}, 10U},
        {TFT_CMD_DISPON, 0U, {0U}, 20U}
    };
    HAL_StatusTypeDef status;
    size_t index;

    tft_ready = 0U;
    TFT_Select(GPIO_PIN_SET);
    HAL_GPIO_WritePin(TFT_RST_GPIO_Port, TFT_RST_Pin, GPIO_PIN_RESET);
    HAL_Delay(50U);
    HAL_GPIO_WritePin(TFT_RST_GPIO_Port, TFT_RST_Pin, GPIO_PIN_SET);
    HAL_Delay(120U);

    for (index = 0U; index < sizeof(init) / sizeof(init[0]); index++)
    {
        status = TFT_SendCommand(init[index].command, init[index].data, init[index].size);
        if (status != HAL_OK)
        {
            return status;
        }
        if (init[index].delay_ms != 0U)
        {
            HAL_Delay(init[index].delay_ms);
        }
    }
    tft_ready = 1U;
    return HAL_OK;
}

/* Sends CASET/RASET with individual CS pulses, then starts RAMWR with CS held low.
 * The caller must pull CS high after the pixel transfer completes.
 */
static HAL_StatusTypeDef TFT_BeginPixels(uint16_t x, uint16_t y,
                                         uint16_t width, uint16_t height)
{
    const uint16_t x0 = x + TFT_X_OFFSET;
    const uint16_t y0 = y + TFT_Y_OFFSET;
    const uint16_t x1 = x0 + width - 1U;
    const uint16_t y1 = y0 + height - 1U;
    const uint8_t columns[] = {(uint8_t)(x0 >> 8), (uint8_t)x0,
                               (uint8_t)(x1 >> 8), (uint8_t)x1};
    const uint8_t rows[] = {(uint8_t)(y0 >> 8), (uint8_t)y0,
                            (uint8_t)(y1 >> 8), (uint8_t)y1};
    HAL_StatusTypeDef status;

    status = TFT_SendCommand(TFT_CMD_CASET, columns, sizeof(columns));
    if (status == HAL_OK)
    {
        status = TFT_SendCommand(TFT_CMD_RASET, rows, sizeof(rows));
    }
    if (status == HAL_OK)
    {
        TFT_Select(GPIO_PIN_RESET);
        status = TFT_WriteCommand(TFT_CMD_RAMWR, NULL, 0U);
        HAL_GPIO_WritePin(TFT_DC_GPIO_Port, TFT_DC_Pin, GPIO_PIN_SET);
    }
    return status;
}

HAL_StatusTypeDef BSP_TFT_FillRect(uint16_t x, uint16_t y, uint16_t width,
                                 uint16_t height, uint16_t color)
{
    uint32_t pixels;
    uint16_t index;
    HAL_StatusTypeDef status;

    if (tft_ready == 0U || x >= TFT_WIDTH || y >= TFT_HEIGHT)
    {
        return HAL_ERROR;
    }
    if (width > TFT_WIDTH - x)
    {
        width = TFT_WIDTH - x;
    }
    if (height > TFT_HEIGHT - y)
    {
        height = TFT_HEIGHT - y;
    }
    pixels = (uint32_t)width * height;
    if (pixels == 0U)
    {
        return HAL_OK;
    }

    for (index = 0U; index < TFT_BATCH_PIXELS && index < pixels; index++)
    {
        pixel_buffer[2U * index] = (uint8_t)(color >> 8);
        pixel_buffer[2U * index + 1U] = (uint8_t)color;
    }

    status = TFT_BeginPixels(x, y, width, height);
    while (status == HAL_OK && pixels != 0U)
    {
        const uint16_t count = (pixels > TFT_BATCH_PIXELS) ? TFT_BATCH_PIXELS : (uint16_t)pixels;
        status = HAL_SPI_Transmit(&hspi1, pixel_buffer, 2U * count, TFT_SPI_TIMEOUT_MS);
        pixels -= count;
    }
    TFT_Select(GPIO_PIN_SET);
    return status;
}

HAL_StatusTypeDef BSP_TFT_FillScreen(uint16_t color)
{
    return BSP_TFT_FillRect(0U, 0U, TFT_WIDTH, TFT_HEIGHT, color);
}

static const uint8_t *TFT_FindGlyph(char character)
{
    size_t index;

    if (character >= 'a' && character <= 'z')
    {
        character = (char)(character - 'a' + 'A');
    }
    for (index = 0U; glyph_chars[index] != '\0'; index++)
    {
        if (glyph_chars[index] == character)
        {
            return glyphs[index];
        }
    }
    return glyphs[sizeof(glyphs) / sizeof(glyphs[0]) - 2U]; /* '?' */
}

static HAL_StatusTypeDef TFT_DrawGlyph(uint16_t x, uint16_t y, const uint8_t *glyph,
                                      uint16_t fg, uint16_t bg, uint8_t scale)
{
    const uint16_t width = TFT_GLYPH_WIDTH * scale;
    const uint16_t height = TFT_GLYPH_HEIGHT * scale;
    HAL_StatusTypeDef status;
    uint16_t row;

    status = TFT_BeginPixels(x, y, width, height);
    for (row = 0U; row < height && status == HAL_OK; row++)
    {
        const uint8_t mask = (uint8_t)(1U << (row / scale));
        uint16_t column;

        for (column = 0U; column < width; column++)
        {
            const uint16_t glyph_column = column / scale;
            const uint16_t color = (glyph_column < TFT_GLYPH_WIDTH - 1U &&
                                    (glyph[glyph_column] & mask) != 0U) ? fg : bg;
            pixel_buffer[2U * column] = (uint8_t)(color >> 8);
            pixel_buffer[2U * column + 1U] = (uint8_t)color;
        }
        status = HAL_SPI_Transmit(&hspi1, pixel_buffer, 2U * width, TFT_SPI_TIMEOUT_MS);
    }
    TFT_Select(GPIO_PIN_SET);
    return status;
}

HAL_StatusTypeDef BSP_TFT_DrawText(uint16_t x, uint16_t y, const char *text,
                                 uint16_t fg, uint16_t bg, uint8_t scale)
{
    const uint16_t advance = TFT_GLYPH_WIDTH * scale;
    HAL_StatusTypeDef status = HAL_OK;

    if (tft_ready == 0U || text == NULL || scale == 0U || scale > TFT_MAX_TEXT_SCALE ||
        x >= TFT_WIDTH || y >= TFT_HEIGHT || TFT_GLYPH_HEIGHT * scale > TFT_HEIGHT - y)
    {
        return HAL_ERROR;
    }
    while (*text != '\0' && advance <= TFT_WIDTH - x && status == HAL_OK)
    {
        status = TFT_DrawGlyph(x, y, TFT_FindGlyph(*text), fg, bg, scale);
        text++;
        x += advance;
    }
    return status;
}
