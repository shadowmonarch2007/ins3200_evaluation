#include "imu_handler.h"
#include "bno055.h"
#include "usbd_cdc_if.h"
#include <stdio.h>
#include <string.h>

static BNO055_Euler_t euler;
static BNO055_Gravity_t gravity;
static BNO055_Calib_t calib;
static uint8_t bno_ready = 0;
static uint8_t calibrated_once = 0;

void IMU_Handler_Init(I2C_HandleTypeDef *hi2c) {
    bno_ready = BNO055_Init(hi2c);
}

void IMU_Handler_Process(I2C_HandleTypeDef *hi2c) {
    if (bno_ready) {
        BNO055_ReadCalibration(hi2c, &calib);
        
        BNO055_ReadEuler(hi2c, &euler);
        BNO055_ReadGravity(hi2c, &gravity);
        
        // Convert floats to ints to bypass the -u _printf_float requirement
        int h_int = (int)euler.heading; int h_dec = (int)(euler.heading * 100) % 100; h_dec = h_dec < 0 ? -h_dec : h_dec;
        int r_int = (int)euler.roll;    int r_dec = (int)(euler.roll * 100) % 100;    r_dec = r_dec < 0 ? -r_dec : r_dec;
        int p_int = (int)euler.pitch;   int p_dec = (int)(euler.pitch * 100) % 100;   p_dec = p_dec < 0 ? -p_dec : p_dec;
        int x_int = (int)gravity.x;     int x_dec = (int)(gravity.x * 100) % 100;     x_dec = x_dec < 0 ? -x_dec : x_dec;
        int y_int = (int)gravity.y;     int y_dec = (int)(gravity.y * 100) % 100;     y_dec = y_dec < 0 ? -y_dec : y_dec;
        int z_int = (int)gravity.z;     int z_dec = (int)(gravity.z * 100) % 100;     z_dec = z_dec < 0 ? -z_dec : z_dec;

        // Latch - once Sys:3 is reached, never go back to calibration mode
        if (calib.sys == 3) calibrated_once = 1;

        char msg[160];
        if (!calibrated_once) {
            // Still calibrating — show progress + live angles
            sprintf(msg, "CALIB Sys:%d G:%d A:%d M:%d | H:%d.%02d R:%d.%02d P:%d.%02d\r\n", 
                    calib.sys, calib.gyro, calib.accel, calib.mag,
                    h_int, h_dec, r_int, r_dec, p_int, p_dec);
        } else {
            // Fully calibrated — stream all data
            sprintf(msg, "H:%d.%02d R:%d.%02d P:%d.%02d | GravX:%d.%02d Y:%d.%02d Z:%d.%02d\r\n",
                    h_int, h_dec, r_int, r_dec, p_int, p_dec,
                    x_int, x_dec, y_int, y_dec, z_int, z_dec);
        }
        CDC_Transmit_FS((uint8_t*)msg, strlen(msg));
    } else {
        char msg[] = "ERROR: BNO055 not found! Scanning I2C bus...\r\n";
        CDC_Transmit_FS((uint8_t*)msg, strlen(msg));
        HAL_Delay(50);
        
        uint8_t devices_found = 0;
        for (uint8_t i = 1; i < 128; i++) {
            if (HAL_I2C_IsDeviceReady(hi2c, (uint16_t)(i << 1), 2, 10) == HAL_OK) {
                char found_msg[50];
                sprintf(found_msg, "-> Found I2C Device at address: 0x%02X\r\n", i);
                CDC_Transmit_FS((uint8_t*)found_msg, strlen(found_msg));
                devices_found++;
                HAL_Delay(20);
            }
        }
        
        if (devices_found == 0) {
            char no_msg[] = "-> No I2C devices found at all. Check 3.3V power and SDA/SCL wiring!\r\n";
            CDC_Transmit_FS((uint8_t*)no_msg, strlen(no_msg));
        }

        HAL_Delay(2000); // Wait longer before retrying
        
        // Attempt to re-init
        bno_ready = BNO055_Init(hi2c);
    }
}
