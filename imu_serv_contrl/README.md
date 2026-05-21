#  Instrutel IMU Control System

[![STM32](https://img.shields.io/badge/STM32-F407VGT6-blue.svg)](https://www.st.com/en/microcontrollers-microprocessors/stm32f407-417.html)
[![Sensor](https://img.shields.io/badge/Sensor-BNO055-orange.svg)](https://www.bosch-sensortec.com/products/smart-sensors/bno055/)
[![Interface](https://img.shields.io/badge/Interface-USB--CDC-green.svg)](#)

A high-fidelity orientation tracking and multi-servo stabilization system developed for **Instrutel Systems**. This project integrates a Bosch BNO055 9-axis absolute orientation sensor with an STM32F407 microcontroller to provide real-time motion tracking, PWM servo control, and a modern web-based telemetry dashboard.

---

##  Key Features

*   **9-Axis Data Fusion**: Uses the BNO055's onboard processor to deliver stable Euler angles (Roll, Pitch, Yaw) without complex host-side math.
*   **Dual-Mode Control**:
    *   **Auto Mode**: Servos automatically track the IMU orientation for stabilization or mirroring.
    *   **Manual Mode**: Precise angle control via USB commands or dashboard sliders.
*   **High-Speed Telemetry**: Real-time 10Hz status updates streamed over USB Virtual COM Port (CDC).
*   **Web Dashboard**: A premium, dark-themed dashboard using the **Web Serial API** for 3D visualization and real-time control.
*   **Zero-Latency Logic**: Optimized main loop with asynchronous command processing.

---

## 🛠 Hardware Configuration

### Components
1.  **MCU**: STM32F407VGT6 (Discovery Board or similar).
2.  **IMU**: Bosch BNO055 (Absolute Orientation Sensor).
3.  **Actuators**: 3x High-torque PWM Servos.

### Wiring Diagram
| Component | Pin | Function |
| :--- | :--- | :--- |
| **BNO055** | `PB8` | I2C1 SCL |
| **BNO055** | `PB9` | I2C1 SDA |
| **Servo 1** | `PD12` | TIM4_CH1 (Roll) |
| **Servo 2** | `PD13` | TIM4_CH2 (Pitch) |
| **Servo 3** | `PD14` | TIM4_CH3 (Yaw) |
| **USB** | `PA11/PA12` | USB OTG FS (CDC) |

---

##  Software & Deployment

### 1. Build & Flash
The firmware is developed using **STM32CubeIDE**.
1. Open the project in STM32CubeIDE.
2. Build the project (Ctrl + B).
3. Connect your STM32 via ST-LINK.
4. Flash the firmware (Run > Resume).

### 2. The Dashboard
To launch the control interface:
1. Open `control_dashboard.html` in a modern browser (Chrome/Edge recommended for Web Serial support).
2. Click **"Connect to STM32"**.
3. Select the "STM32 Virtual ComPort" from the list.
4. Watch the 3D "instrutel" logo rotate in real-time as you move the IMU!

---

##  Command Interface
You can also control the system via any Serial Terminal (Baud: 115200).

| Command | Action |
| :--- | :--- |
| `auto` / `1` | Enable IMU-based Auto tracking |
| `manual` / `0` | Enable Manual slider control |
| `s1 <0-180>` | Set Servo 1 Angle |
| `s2 <0-180>` | Set Servo 2 Angle |
| `s3 <0-180>` | Set Servo 3 Angle |
| `inv <1/2/3>` | Invert the direction of a specific channel |
| `all <a1> <a2> <a3>` | Set all three servo angles at once |

---

## 📂 Project Structure
```text
├── Core/
│   ├── Src/
│   │   ├── main.c           # Main application logic & Command parser
│   │   ├── bno055.c         # BNO055 Driver implementation
│   │   └── servo_control.c  # PWM Servo abstraction layer
│   └── Inc/
│       ├── bno055.h
│       └── servo_control.h
├── USB_DEVICE/              # USB CDC Middleware
├── control_dashboard.html   # Web Serial Dashboard
└── imu_serv_contrl.ioc      # STM32CubeMX Configuration
```

---

##  Technical Specifications
*   **I2C Speed**: 400kHz (Fast Mode)
*   **PWM Frequency**: 50Hz (20ms Period)
*   **Resolution**: 0.1° Orientation Accuracy
*   **Baud Rate**: 115200 (USB CDC)

---
