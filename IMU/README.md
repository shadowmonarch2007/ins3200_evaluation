# Instrutel IMU Monitoring System 🚀

![STM32](https://img.shields.io/badge/STM32-F407VGT6-blue.svg)
![Sensor](https://img.shields.io/badge/Sensor-BNO055-green.svg)
![Interface](https://img.shields.io/badge/Interface-USB_CDC-orange.svg)

A professional-grade firmware and visualization system for the **BNO055 9-Axis Absolute Orientation Sensor** running on the **STM32F407** platform. This project provides high-frequency data streaming of Euler angles and gravity vectors over a Virtual COM Port (USB CDC), featuring a robust calibration management system.

---

## 🛠 Hardware Configuration

### Components
*   **Microcontroller:** STM32F407VGT6 (Discovery or custom board).
*   **Sensor:** Bosch BNO055 IMU (Intelligent 9-axis Absolute Orientation).
*   **Connection:** I2C1 (Standard 100kHz).

### Wiring Diagram
| BNO055 Pin | STM32 Pin | Description |
| :--- | :--- | :--- |
| **VCC** | 3.3V | Power Supply |
| **GND** | GND | Ground |
| **SCL** | **PB8** | I2C1 Clock |
| **SDA** | **PB9** | I2C1 Data |
| **COM3** | GND | I2C Address Select (0x28) |

---

## 🏗 Project Architecture

The firmware is designed for modularity and efficiency:
*   `Core/Src/main.c`: Primary application logic and USB transmission.
*   `Core/Src/bno055.c`: Driver implementation for the sensor.
*   `USB_DEVICE/`: ST Middlewares for Virtual COM Port functionality.

### Key Logic: The "Calibration Latch"
The system monitors the BNO055's internal calibration status. Once the system reaches full calibration (**Sys:3**), it "latches" into high-performance mode, switching from calibration feedback to full Euler + Gravity data streaming.

---

## 🚀 How to Run

### 1. Build & Flash
1.  Open the project in **STM32CubeIDE**.
2.  Connect your STM32 board via the ST-LINK port.
3.  Click **Build** (Hammer icon) and then **Run** (Play icon).
4.  Verify the onboard LEDs or I2C scanner output (sent via USB).

### 2. Connect via USB
1.  Once flashed, connect a USB cable to the **USB OTG FS** port of the STM32.
2.  Your PC will recognize it as a **COM Port** (e.g., `COM3` on Windows or `/dev/ttyACM0` on Linux).

---

## 💻 Quick Reference: Terminal Commands

If you prefer using the command line on Linux:

### 1. Identify the COM Port
```bash
ls /dev/ttyACM*
# Usually returns /dev/ttyACM0
```

### 2. Monitor Serial Data (Raw)
```bash
# Using screen
screen /dev/ttyACM0 115200

# Using minicom
minicom -D /dev/ttyACM0 -b 115200

# Using stty (view in cat)
stty -F /dev/ttyACM0 115200 raw -echo
cat /dev/ttyACM0
```

### 3. Build & Flash (via STM32CubeProgrammer CLI)
```bash
# Flash the .elf file
STM32_Programmer_CLI -c port=SWD -w Debug/IMU.elf -rst
```

---

## 📊 Data Format

The system output is optimized for both human readability and machine parsing:

**Calibration Phase:**
`CALIB Sys:0 G:3 A:1 M:2 | H:120.45 R:-5.20 P:12.30`

**Operational Phase (Latched):**
`H:120.45 R:-5.20 P:12.30 | GravX:0.02 Y:0.45 Z:9.81`

---

## 🧭 Calibration Guide
To achieve 100% accuracy, follow these steps when the device starts:
1.  **Gyroscope:** Place the device on a flat, stable surface for 2-3 seconds.
2.  **Magnetometer:** Move the device in a "figure-8" motion in the air.
3.  **Accelerometer:** Rotate the device into 6 different stable positions (like the faces of a cube).

---

## 🌐 Web Dashboard (Optional)
This project is compatible with the **Instrutel IMU Dashboard**. To use it:
1.  Open Chrome or Edge.
2.  Open `dashboard.html` from this repository.
3.  Click **Connect** and select the STM32 COM Port.
4.  Watch the 3D visualization of your device in real-time!

---

Developed with ❤️ by **Tharun Kanna**
