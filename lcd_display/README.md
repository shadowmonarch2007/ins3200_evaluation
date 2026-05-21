# STM32 SSD1306 OLED Display Project

## Overview
This project demonstrates how to interface an STM32F407 microcontroller with an SSD1306 OLED display (128x64) over I2C. The firmware configures the display with specific orientation and rendering settings to show a custom-formatted string ("leturtsnI") and applies a hardware horizontal scrolling effect. It also includes basic initialization for USB CDC (Virtual COM Port) functionality.

## Hardware Requirements
- **Microcontroller**: STM32F407 Evaluation Board (or similar STM32F4 series)
- **Display**: SSD1306 128x64 OLED Display
- **Interface**: I2C (using `I2C1`)

## Features
- **OLED Initialization & Control**: Uses a custom SSD1306 driver to initialize and manage the display.
- **Custom Text Rendering**: Prints custom text in an inverted, high-contrast landscape layout to handle specific physical display orientations.
- **Hardware Scrolling**: Implements native SSD1306 continuous horizontal right-scrolling.
- **USB Device Mode**: Pre-configured USB peripheral for future expansion or debugging.

## Software & Dependencies
- **IDE**: STM32CubeIDE
- **Firmware Library**: STM32 HAL (Hardware Abstraction Layer)
- **Middleware**: STM32 USB Device Library

## Setup and Usage
1. Connect the SSD1306 OLED display to the STM32F407 board as follows:
   - **VCC**: Connect to 3.3V
   - **GND**: Connect to GND
   - **SCL**: Connect to `PB8` (I2C1_SCL)
   - **SDA**: Connect to `PB9` (I2C1_SDA)
2. For USB Virtual COM Port (CDC) functionality, connect via the USB OTG FS pins (typically exposed via the USB device port on the board):
   - **USB D- (DM)**: `PA11`
   - **USB D+ (DP)**: `PA12`
3. Open the project directory (`lcd_display`) in **STM32CubeIDE**.
4. Build the project to generate the binary.
5. Flash the firmware to your STM32F407 microcontroller.
6. Upon reset, the display will initialize, render the configured text, and begin scrolling horizontally.

## Project Structure
- `Core/Src/main.c`: Main application loop, system clock configuration, and peripheral initializations (I2C, USB).
- `Core/Src/ssd1306.c` & `Core/Inc/ssd1306.h`: Driver implementation for the SSD1306 OLED display.
- `Core/Inc/ssd1306_fonts.h`: Font definitions used for text rendering on the display.
- `Middlewares/ST/STM32_USB_Device_Library/`: ST's USB Device middleware.

## License
This software is licensed under terms that can be found in the LICENSE file in the root directory of this software component.
