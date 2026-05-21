#include "ssd1306.h"

static uint8_t SSD1306_Buffer[SSD1306_WIDTH * SSD1306_HEIGHT / 8];
static SSD1306_t SSD1306;
static uint8_t SSD1306_I2C_ADDR_ACTUAL = 0x78;

static void ssd1306_WriteCommand(uint8_t command) {
    HAL_I2C_Mem_Write(&hi2c1, SSD1306_I2C_ADDR_ACTUAL, 0x00, 1, &command, 1, 10);
}

uint8_t ssd1306_Init(void) {
    HAL_Delay(100);

    // Check if device is ready at 0x78
    if (HAL_I2C_IsDeviceReady(&hi2c1, 0x78, 1, 10) == HAL_OK) {
        SSD1306_I2C_ADDR_ACTUAL = 0x78;
    } else if (HAL_I2C_IsDeviceReady(&hi2c1, 0x7A, 1, 10) == HAL_OK) {
        SSD1306_I2C_ADDR_ACTUAL = 0x7A;
    } else {
        return 1; // Device not found
    }

    ssd1306_WriteCommand(0xAE); // Display off
    ssd1306_WriteCommand(0x20); // Set Memory Addressing Mode
    ssd1306_WriteCommand(0x02); // Page Addressing Mode
    ssd1306_WriteCommand(0xB0); // Set Page Start Address
    ssd1306_WriteCommand(0xC0); // Set COM Output Scan Direction (Normal)
    ssd1306_WriteCommand(0x00); // ---set low column address
    ssd1306_WriteCommand(0x10); // ---set high column address
    ssd1306_WriteCommand(0x40); // --set start line address
    ssd1306_WriteCommand(0x81); // --set contrast control register
    ssd1306_WriteCommand(0xFF);
    ssd1306_WriteCommand(0xA0); // --set segment re-map (Normal)
    ssd1306_WriteCommand(0xA6); // --set normal display
    ssd1306_WriteCommand(0xA8); // --set multiplex ratio(1 to 64)
    ssd1306_WriteCommand(0x3F);
    ssd1306_WriteCommand(0xA4); // 0xa4,Output follows RAM content
    ssd1306_WriteCommand(0xD3); // -set display offset
    ssd1306_WriteCommand(0x00); // -not offset
    ssd1306_WriteCommand(0xD5); // --set display clock
    ssd1306_WriteCommand(0x80); // --set divide ratio
    ssd1306_WriteCommand(0xD9); // --set pre-charge period
    ssd1306_WriteCommand(0xF1);
    ssd1306_WriteCommand(0xDA); // --set com pins hardware configuration
    ssd1306_WriteCommand(0x12); // 0x12 for Alternative COM pins (Standard for 128x64 Landscape)
    ssd1306_WriteCommand(0xDB); // --set vcomh
    ssd1306_WriteCommand(0x40); // 0x40,0.77xVcc
    ssd1306_WriteCommand(0x8D); // --set DC-DC enable
    ssd1306_WriteCommand(0x14);
    ssd1306_WriteCommand(0xAF); // --turn on SSD1306 panel

    ssd1306_Fill(SSD1306_COLOR_BLACK);
    ssd1306_UpdateScreen();

    SSD1306.CurrentX = 0;
    SSD1306.CurrentY = 0;
    SSD1306.Initialized = 1;

    return 0;
}

void ssd1306_Fill(SSD1306_COLOR_t color) {
    uint32_t i;
    for(i = 0; i < sizeof(SSD1306_Buffer); i++) {
        SSD1306_Buffer[i] = (color == SSD1306_COLOR_BLACK) ? 0x00 : 0xFF;
    }
}

void ssd1306_UpdateScreen(void) {
    uint8_t i;
    for(i = 0; i < 8; i++) {
        ssd1306_WriteCommand(0xB0 + i);
        ssd1306_WriteCommand(0x00);
        ssd1306_WriteCommand(0x10);
        HAL_I2C_Mem_Write(&hi2c1, SSD1306_I2C_ADDR_ACTUAL, 0x40, 1, &SSD1306_Buffer[SSD1306_WIDTH * i], SSD1306_WIDTH, 100);
    }
}

void ssd1306_DrawPixel(uint8_t x, uint8_t y, SSD1306_COLOR_t color) {
    if(x >= SSD1306_WIDTH || y >= SSD1306_HEIGHT) {
        return;
    }
    if(color == SSD1306_COLOR_WHITE) {
        SSD1306_Buffer[x + (y / 8) * SSD1306_WIDTH] |= (1 << (y % 8));
    } else {
        SSD1306_Buffer[x + (y / 8) * SSD1306_WIDTH] &= ~(1 << (y % 8));
    }
}

char ssd1306_WriteChar(char ch, FontDef Font, SSD1306_COLOR_t color) {
    uint32_t i, b, j;
    if (ch < 32 || ch > 126) return 0;
    if (SSD1306_WIDTH <= (SSD1306.CurrentX + Font.FontWidth) ||
        SSD1306_HEIGHT <= (SSD1306.CurrentY + Font.FontHeight)) {
        return 0;
    }
    for(i = 0; i < Font.FontHeight; i++) {
        b = Font.data[(ch - 32) * Font.FontHeight + i];
        for(j = 0; j < Font.FontWidth; j++) {
            if((b << (j + (16 - Font.FontWidth))) & 0x8000) {
                ssd1306_DrawPixel(SSD1306.CurrentX + j, (SSD1306.CurrentY + i), (SSD1306_COLOR_t) color);
            } else {
                ssd1306_DrawPixel(SSD1306.CurrentX + j, (SSD1306.CurrentY + i), (SSD1306_COLOR_t)!color);
            }
        }
    }
    SSD1306.CurrentX += Font.FontWidth + 2;
    return ch;
}

char ssd1306_WriteString(char* str, FontDef Font, SSD1306_COLOR_t color) {
    while (*str) {
        if (ssd1306_WriteChar(*str, Font, color) != *str) {
            return *str;
        }
        str++;
    }
    return *str;
}

void ssd1306_SetCursor(uint8_t x, uint8_t y) {
    SSD1306.CurrentX = x;
    SSD1306.CurrentY = y;
}

void ssd1306_StartScrollRight(uint8_t start, uint8_t stop) {
    ssd1306_WriteCommand(0x26);
    ssd1306_WriteCommand(0x00);
    ssd1306_WriteCommand(start);
    ssd1306_WriteCommand(0x00);
    ssd1306_WriteCommand(stop);
    ssd1306_WriteCommand(0x00);
    ssd1306_WriteCommand(0xFF);
    ssd1306_WriteCommand(0x2F);
}

void ssd1306_StartScrollLeft(uint8_t start, uint8_t stop) {
    ssd1306_WriteCommand(0x27);
    ssd1306_WriteCommand(0x00);
    ssd1306_WriteCommand(start);
    ssd1306_WriteCommand(0x00);
    ssd1306_WriteCommand(stop);
    ssd1306_WriteCommand(0x00);
    ssd1306_WriteCommand(0xFF);
    ssd1306_WriteCommand(0x2F);
}

void ssd1306_StopScroll(void) {
    ssd1306_WriteCommand(0x2E);
}
