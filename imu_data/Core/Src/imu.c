#include "imu.h"
#include "rs485.h"
#include <stdio.h>
#include <string.h>

#define BNO055_CHIP_ID_ADDR  0x00
#define BNO055_CHIP_ID       0xA0
#define EULER_H_LSB          0x1A
#define OPR_MODE_REG         0x3D
#define CONFIG_MODE          0x00
#define NDOF_MODE            0x0C
#define IMU_MODE             0x08
#define CALIB_STAT_REG       0x35

static I2C_HandleTypeDef *imu_i2c;
static uint8_t imu_addr = 0;
static uint8_t sensor_ready = 0;
static uint8_t error_count = 0;
static uint8_t needs_tare = 1;
static float base_yaw = 0.0f;
static float base_pitch = 0.0f;
static IMU_Data_t imu_data;
static char log_buffer[128];

void IMU_AttachBus(I2C_HandleTypeDef *hi2c)
{
    imu_i2c = hi2c;
}

/* CRC-16/MODBUS (Polynomial 0x8005, Init 0xFFFF) - Industry standard for RS485 */
static uint16_t UARTTilt_CRC16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;

    for(uint16_t i = 0; i < len; i++)
    {
        crc ^= data[i];

        for(uint8_t j = 0; j < 8; j++)
        {
            if(crc & 0x0001)
            {
                crc >>= 1;
                crc ^= 0xA001;
            }
            else
            {
                crc >>= 1;
            }
        }
    }

    return crc;
}

static HAL_StatusTypeDef IMU_ScanAndInit(void)
{
    /* 1. GPIO Initialization for RST Pin (PC15) */
    __HAL_RCC_GPIOC_CLK_ENABLE();
    GPIO_InitTypeDef GPIO_InitStruct_RST = {0};
    GPIO_InitStruct_RST.Pin = GPIO_PIN_15;
    GPIO_InitStruct_RST.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct_RST.Pull = GPIO_NOPULL;
    GPIO_InitStruct_RST.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct_RST);

    /* 2. Hardware Reset: Pulse RST (PC15) LOW then HIGH */
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_RESET);
    HAL_Delay(10);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_SET);
    HAL_Delay(700);

    /* 3. I2C Peripheral Initialization/Recovery */
    imu_i2c->Instance = I2C1;
    imu_i2c->Init.Timing = 0x00503D58;
    imu_i2c->Init.OwnAddress1 = 0;
    imu_i2c->Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    imu_i2c->Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    imu_i2c->Init.OwnAddress2 = 0;
    imu_i2c->Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    imu_i2c->Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    imu_i2c->Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    
    HAL_I2C_DeInit(imu_i2c);
    if (HAL_I2C_Init(imu_i2c) != HAL_OK) return HAL_ERROR;

    if (HAL_I2CEx_ConfigAnalogFilter(imu_i2c, I2C_ANALOGFILTER_ENABLE) != HAL_OK) return HAL_ERROR;
    if (HAL_I2CEx_ConfigDigitalFilter(imu_i2c, 0) != HAL_OK) return HAL_ERROR;

    /* 4. Scan all I2C addresses for BNO055 */
    for(uint16_t i=1; i<128; i++)
    {
        if(HAL_I2C_IsDeviceReady(imu_i2c, i << 1, 1, 5) == HAL_OK)
        {
            uint8_t id = 0;
            HAL_I2C_Mem_Read(imu_i2c, i << 1, BNO055_CHIP_ID_ADDR, 1, &id, 1, 10);

            if(id == BNO055_CHIP_ID)
            {
                imu_addr = i << 1;
                /* 5. Configure sensor into NDOF fusion mode */
                uint8_t mode = CONFIG_MODE;
                HAL_I2C_Mem_Write(imu_i2c, imu_addr, OPR_MODE_REG, 1, &mode, 1, 10);
                HAL_Delay(50);
                mode = NDOF_MODE;
                HAL_I2C_Mem_Write(imu_i2c, imu_addr, OPR_MODE_REG, 1, &mode, 1, 10);
                HAL_Delay(50);
                return HAL_OK;
            }
        }
    }
    return HAL_ERROR;
}

void IMU_Process(void)
{
    /* 1. PERSISTENT SCANNING */
    if (!sensor_ready)
    {
        if (IMU_ScanAndInit() == HAL_OK)
        {
            sensor_ready = 1;
            needs_tare = 1; /* Zero the launcher on first valid lock */
            RS485_Transmit(">>> ATGM ENCODER READY - SYSTEM LOCKED <<<\r\n");
        }
        else
        {
            RS485_Transmit("SEARCHING FOR SENSOR...\r\n");
            HAL_Delay(500);
        }
    }
    /* 2. CONTINUOUS DATA STREAM */
    else
    {
        uint8_t buffer[6];

        /* Euler Angles - Read 6 bytes for Yaw, Roll, Pitch */
        if(HAL_I2C_Mem_Read(imu_i2c, imu_addr, EULER_H_LSB, 1, buffer, 6, 50) == HAL_OK)
        {
            float current_yaw = ((int16_t)((buffer[1] << 8) | buffer[0])) / 16.0f;
            float current_pitch = ((int16_t)((buffer[5] << 8) | buffer[4])) / 16.0f;

            if (needs_tare)
            {
                base_yaw = current_yaw;
                base_pitch = current_pitch;
                needs_tare = 0;
            }

            /* Calculate relative angles */
            float rel_yaw = current_yaw - base_yaw;
            float rel_pitch = current_pitch - base_pitch;

            /* Normalize to 0.01 degree resolution (0 to 35999) */
            int32_t deg100_x = (int32_t)(rel_yaw * 100.0f);
            int32_t deg100_y = (int32_t)(rel_pitch * 100.0f);

            /* Keep in 0-35999 range */
            imu_data.x_out = (deg100_x % 36000 + 36000) % 36000;
            imu_data.y_out = (deg100_y % 36000 + 36000) % 36000;

            /* Read Calibration Status */
            uint8_t calib = 0;
            HAL_I2C_Mem_Read(imu_i2c, imu_addr, CALIB_STAT_REG, 1, &calib, 1, 10);

            error_count = 0;

            /* Build data payload with indicated decimal points (0.01 deg precision) */
            char data_str[64];
            sprintf(data_str, "$x:%d.%02d,y:%d.%02d,c:%02X", 
                    (int)(imu_data.x_out / 100), (int)(imu_data.x_out % 100),
                    (int)(imu_data.y_out / 100), (int)(imu_data.y_out % 100), 
                    calib);

            /* Compute CRC-16/MODBUS over the data payload */
            uint16_t crc = UARTTilt_CRC16((uint8_t*)data_str, strlen(data_str));

            /* Final packet */
            sprintf(log_buffer, "%s;%04X\n", data_str, crc);
            RS485_Transmit(log_buffer);
        }
        else
        {
            error_count++;
            /* Only declare disconnected after 3 consecutive failures */
            if(error_count >= 3)
            {
                RS485_Transmit("SENSOR DISCONNECTED!\r\n");
                sensor_ready = 0;
                error_count = 0;
            }
        }
    }
}
