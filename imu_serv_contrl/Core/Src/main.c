/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "bno055.h"
#include "servo_control.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim4;

/* USER CODE BEGIN PV */
uint8_t control_mode = 0; // 0: Manual, 1: Auto
float manual_angle1 = 90.0f;
float manual_angle2 = 90.0f;
float manual_angle3 = 90.0f;

float current_roll, current_pitch, current_yaw;
uint32_t last_tick = 0;
int8_t inv1 = 1, inv2 = 1, inv3 = 1; // Direction multipliers
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM4_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_TIM4_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
  if (BNO055_Init(&hi2c1) != HAL_OK) {
      const char *err = "\r\n[ERROR] BNO055 NOT FOUND!\r\nCheck wiring (SDA=PB9, SCL=PB8)\r\n";
      HAL_Delay(1000); // Wait for USB to be ready
      CDC_Transmit_FS((uint8_t*)err, strlen(err));
  } else {
      const char *msg = "\r\n[OK] BNO055 Initialized\r\n";
      HAL_Delay(1000);
      CDC_Transmit_FS((uint8_t*)msg, strlen(msg));
  }
  Servo_Init(&htim4);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // Always read IMU data so it's visible in status
    BNO055_ReadEuler(&current_roll, &current_pitch, &current_yaw);

    if (control_mode == 1) {
        // Auto Mode: Control servos using IMU data
        float s1 = 90.0f + (inv1 * current_roll);
        float s2 = 90.0f + (inv2 * current_pitch);
        float s3 = 90.0f + (inv3 * (current_yaw / 2.0f - 90.0f));
        
        Servo_SetAngle(TIM_CHANNEL_1, s1);
        Servo_SetAngle(TIM_CHANNEL_2, s2);
        Servo_SetAngle(TIM_CHANNEL_3, s3);
    } else {
        // Manual Mode: Control servos using user-defined angles
        Servo_SetAngle(TIM_CHANNEL_1, manual_angle1);
        Servo_SetAngle(TIM_CHANNEL_2, manual_angle2);
        Servo_SetAngle(TIM_CHANNEL_3, manual_angle3);
    }
    
    // Send status every 100ms (10Hz)
    if (HAL_GetTick() - last_tick > 100) {
        last_tick = HAL_GetTick();
        uint8_t c_sys, c_gyro, c_accel, c_mag;
        BNO055_GetCalibration(&c_sys, &c_gyro, &c_accel, &c_mag);
        
        static char status_msg[128];
        int len = snprintf(status_msg, sizeof(status_msg),
                           "\r\n--- Status ---\r\n"
                           "Mode: %s | CAL: S:%d G:%d A:%d M:%d %s\r\n"
                           "IMU: R:%d, P:%d, Y:%d\r\n"
                           "Servos: S1:%d, S2:%d, S3:%d\r\n",
                           control_mode == 1 ? "AUTO" : "MANUAL",
                           c_sys, c_gyro, c_accel, c_mag,
                           (c_sys < 3) ? "(!)" : "(OK)",
                           (int)current_roll, (int)current_pitch, (int)current_yaw,
                           (int)(control_mode == 1 ? current_roll + 90.0f : manual_angle1),
                           (int)(control_mode == 1 ? current_pitch + 90.0f : manual_angle2),
                           (int)(control_mode == 1 ? current_yaw / 2.0f : manual_angle3));
        CDC_Transmit_FS((uint8_t*)status_msg, len);
    }
    
    // Removed HAL_Delay for zero latency
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 84-1;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 20000-1;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/**
 * @brief Process commands received from USB/Serial
 * @param cmd String containing the command
 * Commands:
 * - "auto": Enable IMU-based control
 * - "manual": Enable manual angle control
 * - "s1 <angle>": Set Servo 1 angle (0-180)
 * - "s2 <angle>": Set Servo 2 angle (0-180)
 * - "s3 <angle>": Set Servo 3 angle (0-180)
 * - "all <a1> <a2> <a3>": Set all servo angles
 */
void Process_Command(char *cmd) {
    static char confirm[64];
    if (strcmp(cmd, "auto") == 0 || strcmp(cmd, "1") == 0) {
        control_mode = 1;
        snprintf(confirm, sizeof(confirm), "\r\n>> Mode: AUTO\r\n");
    } else if (strcmp(cmd, "manual") == 0 || strcmp(cmd, "0") == 0) {
        control_mode = 0;
        snprintf(confirm, sizeof(confirm), "\r\n>> Mode: MANUAL\r\n");
    } else if (strncmp(cmd, "s1 ", 3) == 0) {
        manual_angle1 = atof(cmd + 3);
        snprintf(confirm, sizeof(confirm), "\r\n>> S1: %d\r\n", (int)manual_angle1);
    } else if (strncmp(cmd, "s2 ", 3) == 0) {
        manual_angle2 = atof(cmd + 3);
        snprintf(confirm, sizeof(confirm), "\r\n>> S2: %d\r\n", (int)manual_angle2);
    } else if (strncmp(cmd, "s3 ", 3) == 0) {
        manual_angle3 = atof(cmd + 3);
        snprintf(confirm, sizeof(confirm), "\r\n>> S3: %d\r\n", (int)manual_angle3);
    } else if (strncmp(cmd, "all ", 4) == 0) {
        sscanf(cmd + 4, "%f %f %f", &manual_angle1, &manual_angle2, &manual_angle3);
        snprintf(confirm, sizeof(confirm), "\r\n>> All set\r\n");
    } else if (strncmp(cmd, "inv ", 4) == 0) {
        int ch = atoi(cmd + 4);
        if (ch == 1) inv1 *= -1;
        if (ch == 2) inv2 *= -1;
        if (ch == 3) inv3 *= -1;
        snprintf(confirm, sizeof(confirm), "\r\n>> Inverted Ch %d\r\n", ch);
    } else {
        return; // Unknown command
    }
    CDC_Transmit_FS((uint8_t*)confirm, strlen(confirm));
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
