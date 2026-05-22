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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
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
UART_HandleTypeDef huart6;

/* USER CODE BEGIN PV */
/* ── USART6 RX ring buffer (ISR-safe, F407 → LoRa-E5 response relay) ──── */
#define LORA_RX_BUF_SIZE  512U
static volatile uint8_t  lora_rx_buf[LORA_RX_BUF_SIZE];
static volatile uint32_t lora_rx_head = 0;   /* written by ISR / polled read */
static volatile uint32_t lora_rx_tail = 0;   /* consumed in main loop        */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART6_UART_Init(void);
/* USER CODE BEGIN PFP */
void Process_Command(char *cmd);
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
  MX_USART6_UART_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
  extern uint8_t CDC_Transmit_FS(uint8_t* Buf, uint16_t Len);
  /* Ring buffer shared with usbd_cdc_if.c (ISR fills, we drain) */
  extern volatile uint8_t  cdc_rx_ring[];
  extern volatile uint32_t cdc_rx_head;
  extern volatile uint32_t cdc_rx_tail;
  #define CDC_RX_RING_SZ  256U

  /* Command accumulator */
  static char     cmd_buf[64];
  static uint32_t cmd_idx  = 0;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /* ── Drain CDC RX ring buffer (filled by USB ISR) ─────────────── */
    while (cdc_rx_tail != cdc_rx_head)
    {
        char c = (char)cdc_rx_ring[cdc_rx_tail];
        cdc_rx_tail = (cdc_rx_tail + 1U) % CDC_RX_RING_SZ;

        /* Echo character back so the user can see what they type */
        uint8_t ec = (uint8_t)c;
        CDC_Transmit_FS(&ec, 1);
        HAL_Delay(1); /* yield for TX to complete */

        if (c == '\r' || c == '\n')
        {
            if (cmd_idx > 0)
            {
                cmd_buf[cmd_idx] = '\0';
                cmd_idx = 0;
                CDC_Transmit_FS((uint8_t*)"\n", 1);
                HAL_Delay(1);
                Process_Command(cmd_buf);
            }
        }
        else if (c == '\b' || c == 127) /* backspace */
        {
            if (cmd_idx > 0)
            {
                cmd_idx--;
                CDC_Transmit_FS((uint8_t*)" \b", 2);
            }
        }
        else if (cmd_idx < 63U)
        {
            /* Only accept valid command chars: alphanumeric, space, ?, /, < >
             * Reject banner border chars (+  - |) that minicom may echo back */
            if ((c >= 'a' && c <= 'z') ||
                (c >= 'A' && c <= 'Z') ||
                (c >= '0' && c <= '9') ||
                c == ' ' || c == '?' || c == '/' || c == '<' || c == '>')
            {
                cmd_buf[cmd_idx++] = c;
            }
            /* silently discard +  -  |  =  *  and other non-command chars */
        }
    }

    /* ── USART6 RX is now handled via Interrupt (USART6_IRQHandler) ─ */

    /* ── Flush LoRa RX ring → USB CDC in bursts ───────────────────── */
    if (lora_rx_tail != lora_rx_head)
    {
        static uint8_t cdc_tx_buf[64];
        uint16_t chunk = 0;
        while (lora_rx_tail != lora_rx_head && chunk < 64U)
        {
            cdc_tx_buf[chunk++] = lora_rx_buf[lora_rx_tail];
            lora_rx_tail = (lora_rx_tail + 1U) % LORA_RX_BUF_SIZE;
        }
        CDC_Transmit_FS(cdc_tx_buf, chunk);
    }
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
  /* SYSCLK = PLLCLK = 168 MHz
   * APB1   = HCLK/4  = 42 MHz
   * APB2   = HCLK/2  = 84 MHz
   * PLLQ   = 7       → USB FS clock = 8/8*336/7 = 48 MHz ✓
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource    = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider   = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider  = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider  = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */
  /* Enable RXNE interrupt for LoRa-E5 reception to prevent overruns */
  __HAL_UART_ENABLE_IT(&huart6, UART_IT_RXNE);
  HAL_NVIC_SetPriority(USART6_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(USART6_IRQn);
  /* USER CODE END USART6_Init 2 */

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/**
 * @brief USART6 Interrupt Handler
 */
void USART6_IRQHandler(void)
{
    USART_TypeDef *uart6 = huart6.Instance;
    uint32_t sr = uart6->SR;

    if (sr & USART_SR_ORE)
    {
        volatile uint32_t dummy = uart6->SR;
        dummy = uart6->DR;
        (void)dummy;
    }

    if (sr & USART_SR_RXNE)
    {
        uint8_t rx_byte = (uint8_t)(uart6->DR & 0xFF);
        uint32_t next_head = (lora_rx_head + 1U) % LORA_RX_BUF_SIZE;
        if (next_head != lora_rx_tail)
        {
            lora_rx_buf[lora_rx_head] = rx_byte;
            lora_rx_head = next_head;
        }
    }
}

/**
 * @brief  Send a raw string over USART6 to the LoRa-E5.
 *         Adds '\n' terminator so the LoRa-E5 UART receive loop detects it.
 */
static void LORA_SendStr(const char *s)
{
    HAL_UART_Transmit(&huart6, (uint8_t*)s, (uint16_t)strlen(s), 200);
    uint8_t nl = '\n';
    HAL_UART_Transmit(&huart6, &nl, 1, 50);
}

/**
 * @brief  Process a command received from the USB CDC terminal.
 *
 *  Supported commands
 *  ──────────────────
 *  1 … 7        – Switch LoRa mode shortcut (forwards single byte to LoRa-E5)
 *  mode <n>     – Same as above
 *  cfg          – Tell LoRa-E5 to enter config/standby mode
 *  start        – Tell LoRa-E5 to resume PingPong
 *  stop         – Tell LoRa-E5 to halt PingPong
 *  status       – Ask LoRa-E5 to print its current radio parameters
 *  lora <data>  – Send arbitrary bytes to LoRa-E5 UART
 *  help / ?     – Print this help
 */
void Process_Command(char *cmd)
{
    /* ── Trim trailing CR/LF/spaces ──────────────────────────────────── */
    uint32_t len = strlen(cmd);
    while (len > 0 &&
           (cmd[len-1] == ' ' || cmd[len-1] == '\r' || cmd[len-1] == '\n'))
    {
        cmd[--len] = '\0';
    }
    /* Trim leading spaces */
    char *t = cmd;
    while (*t == ' ') { t++; len--; }

    if (len == 0) { return; }

    /* ── Mode shortcut: single digit '1'–'8' ─────────────────────────── */
    if (len == 1 && t[0] >= '1' && t[0] <= '8')
    {
        uint8_t nl[2] = {'\r', '\n'};
        HAL_UART_Transmit(&huart6, (uint8_t*)&t[0], 1, 100);
        HAL_UART_Transmit(&huart6, nl, 2, 50);
        return;
    }

    /* ── mode <n> ─────────────────────────────────────────────────────── */
    if (strncmp(t, "mode ", 5) == 0 && t[5] >= '1' && t[5] <= '8')
    {
        uint8_t nl[2] = {'\r', '\n'};
        HAL_UART_Transmit(&huart6, (uint8_t*)&t[5], 1, 100);
        HAL_UART_Transmit(&huart6, nl, 2, 50);
        return;
    }

    /* ── cfg  →  enter config / standby mode ─────────────────────────── */
    if (strcmp(t, "cfg") == 0)
    {
        LORA_SendStr("CFG");
        return;
    }

    /* ── start  →  resume PingPong ───────────────────────────────────── */
    if (strcmp(t, "start") == 0)
    {
        LORA_SendStr("START");
        return;
    }

    /* ── stop  →  halt PingPong ──────────────────────────────────────── */
    if (strcmp(t, "stop") == 0)
    {
        LORA_SendStr("STOP");
        return;
    }

    /* ── status  →  request radio param printout ─────────────────────── */
    if (strcmp(t, "status") == 0)
    {
        LORA_SendStr("STATUS");
        return;
    }

    /* ── lora <raw>  →  forward raw bytes ───────────────────────────── */
    if (strncmp(t, "lora ", 5) == 0)
    {
        const char *payload = t + 5;
        HAL_UART_Transmit(&huart6, (uint8_t*)payload, (uint16_t)strlen(payload), 200);
        return;
    }

    /* ── baud <rate>  →  change USART6 baud rate dynamically ─────────── */
    if (strncmp(t, "baud ", 5) == 0)
    {
        uint32_t new_baud = 0;
        const char *p = t + 5;
        while (*p >= '0' && *p <= '9') {
            new_baud = new_baud * 10 + (*p - '0');
            p++;
        }
        if (new_baud > 0) {
            HAL_UART_DeInit(&huart6);
            huart6.Init.BaudRate = new_baud;
            HAL_UART_Init(&huart6);
            
            extern uint8_t CDC_Transmit_FS(uint8_t* Buf, uint16_t Len);
            static char msg[64];
            snprintf(msg, sizeof(msg), "\r\n[F407] UART6 Baud rate changed to %lu\r\n", new_baud);
            CDC_Transmit_FS((uint8_t*)msg, (uint16_t)strlen(msg));
        }
        return;
    }

    /* ── help / ? → forward to LoRa-E5 ──────────────────────────────── */
    if (strcmp(t, "help") == 0 || strcmp(t, "?") == 0)
    {
        LORA_SendStr("HELP");
        return;
    }

    /* ── Unknown: silently forward to LoRa-E5 as-is ─────────────────── */
    LORA_SendStr(t);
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
