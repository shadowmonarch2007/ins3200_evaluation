#ifndef __SSD1306_H__
#define __SSD1306_H__

#include <stddef.h>
#include <stdint.h>
#include "stm32f4xx_hal.h"
#include "ssd1306_fonts.h"

/* SSD1306 I2C address */
#ifndef SSD1306_I2C_ADDR
#define SSD1306_I2C_ADDR        0x78 // 0x3C << 1
#endif

/* SSD1306 width in pixels */
#ifndef SSD1306_WIDTH
#define SSD1306_WIDTH           128
#endif

/* SSD1306 LCD height in pixels */
#ifndef SSD1306_HEIGHT
#define SSD1306_HEIGHT          64
#endif

typedef enum {
    SSD1306_COLOR_BLACK = 0x00, /*!< Black color, no pixel */
    SSD1306_COLOR_WHITE = 0x01  /*!< White color, pixel is on */
} SSD1306_COLOR_t;

typedef struct {
    uint16_t CurrentX;
    uint16_t CurrentY;
    uint8_t Inverted;
    uint8_t Initialized;
} SSD1306_t;

extern I2C_HandleTypeDef hi2c1;

uint8_t ssd1306_Init(void);
void ssd1306_Fill(SSD1306_COLOR_t color);
void ssd1306_UpdateScreen(void);
void ssd1306_DrawPixel(uint8_t x, uint8_t y, SSD1306_COLOR_t color);
char ssd1306_WriteChar(char ch, FontDef Font, SSD1306_COLOR_t color);
char ssd1306_WriteString(char* str, FontDef Font, SSD1306_COLOR_t color);
void ssd1306_SetCursor(uint8_t x, uint8_t y);

// Scroll functions
void ssd1306_StartScrollRight(uint8_t start, uint8_t stop);
void ssd1306_StartScrollLeft(uint8_t start, uint8_t stop);
void ssd1306_StopScroll(void);

#endif // __SSD1306_H__
