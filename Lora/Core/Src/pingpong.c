/**
 ******************************************************************************
 * @file    pingpong.c
 * @brief   PingPong LoRa application.
 *
 *  Role selection
 *  ──────────────
 *  Define MASTER_BOARD in your IDE preprocessor (Project → C/C++ Build →
 *  Settings → MCU GCC Compiler → Preprocessor) for the board that
 *  initiates communication by sending "PING".
 *  Leave it undefined for the board that listens first and replies "PONG".
 *
 *  State machine (MASTER)
 *  ──────────────────────
 *  IDLE → TX "PING" → wait TX_DONE → RX → wait RX_DONE
 *       → if payload == "PONG" : log, repeat
 *       → else                 : ignore, retry
 *
 *  State machine (SLAVE)
 *  ──────────────────────
 *  IDLE → RX → wait RX_DONE
 *       → if payload == "PING" : TX "PONG" → wait TX_DONE → back to RX
 *       → else                 : back to RX
 *
 *  UART debug (115 200 baud, PB6 TX / PB7 RX – adjust for your board)
 *  Prints: "[PING-TX]", "[PONG-RX] RSSI=-65 SNR=7", "[RX TIMEOUT]", etc.
 ******************************************************************************
 */

#include "pingpong.h"
#include "subghz_phy.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>

/* ─── UART handle for debug output ──────────────────────────────────────── */
UART_HandleTypeDef huart1;  /* USART1 for debug output */

/* ─── Payload strings ────────────────────────────────────────────────────── */
static const uint8_t PingMsg[] = { 'P', 'I', 'N', 'G' };
static const uint8_t PongMsg[] = { 'P', 'O', 'N', 'G' };

/* ─── Rx buffer ──────────────────────────────────────────────────────────── */
static uint8_t RxBuffer[PINGPONG_BUFFER_SIZE + 1]; /* +1 for safety */
static uint8_t RxSize;

/* ─── Internal state ─────────────────────────────────────────────────────── */
typedef enum {
    APP_IDLE = 0,
    APP_TX,
    APP_RX,
    APP_WAIT,
} AppState_t;

static AppState_t AppState = APP_IDLE;

/* ─── Debug UART ─────────────────────────────────────────────────────────── */
static void MX_USART1_UART_Init(void)
{
    huart1.Instance          = USART1;
    huart1.Init.BaudRate     = 115200;
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE; /* Disabled! */
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart1) != HAL_OK) {
        Error_Handler();
    }
}

static void DBG_Print(const char *str)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)str,
                      (uint16_t)strlen(str), 100);
}

static void DBG_Printf(const char *fmt, ...)
{
    char buf[80];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    DBG_Print(buf);
}

/* ─── Read received buffer from radio ───────────────────────────────────── */
static void ReadRxPayload(void)
{
    uint8_t offset = 0;
    uint8_t rxStatus[2] = {0};
    /* GetRxBufferStatus returns: [0]=PayloadLengthRx, [1]=RxStartBufferPointer */
    HAL_SUBGHZ_ExecGetCmd(&hsubghz, 0x13, rxStatus, 2);
    RxSize  = rxStatus[0];
    offset  = rxStatus[1];
    if (RxSize > PINGPONG_BUFFER_SIZE) RxSize = PINGPONG_BUFFER_SIZE;
    memset(RxBuffer, 0, sizeof(RxBuffer));
    HAL_SUBGHZ_ReadBuffer(&hsubghz, offset, RxBuffer, RxSize);
}

/* ─── Public API ─────────────────────────────────────────────────────────── */

void PingPong_Init(void)
{
    MX_USART1_UART_Init();

    DBG_Print("\r\n=============================\r\n");
    DBG_Print(" LoRa PingPong — Booting...\r\n");
    DBG_Print(" UART debug initialized on PB6/PB7.\r\n");
    DBG_Print(" Initializing LoRa Radio...\r\n");

    Radio_Init();

    DBG_Print(" LoRa Radio initialized successfully!\r\n");
#ifdef MASTER_BOARD
    DBG_Print(" Role : MASTER (PING)\r\n");
#else
    DBG_Print(" Role : SLAVE  (PONG)\r\n");
#endif
    DBG_Print(" Freq : 868000000 Hz\r\n");
    DBG_Print(" SF   : 7\r\n");
    DBG_Print(" BW   : 125 kHz\r\n");
    DBG_Print("=============================\r\n\r\n");

    AppState = APP_IDLE;
}

void PingPong_Process(void)
{
    static uint32_t last_heartbeat = 0;
    static uint32_t state_time = 0;
    if (HAL_GetTick() - last_heartbeat > 2000)
    {
        last_heartbeat = HAL_GetTick();
        DBG_Print("=== UART Heartbeat: PB6/PB7 @ 115200 Baud ===\r\n");
    }

    switch (AppState)
    {
    /* ── IDLE ─────────────────────────────────────────────────────────── */
    case APP_IDLE:
#ifdef MASTER_BOARD
        /* Master sends PING first */
        Radio_SetTxConfig();
        DBG_Print("[TX] Sending PING...\r\n");
        Radio_Send((uint8_t *)PingMsg, sizeof(PingMsg));
        state_time = HAL_GetTick();
        AppState = APP_TX;
#else
        /* Slave listens first */
        Radio_SetRxConfig();
        Radio_Rx(RX_TIMEOUT_VALUE);
        DBG_Print("[RX] Listening...\r\n");
        state_time = HAL_GetTick();
        AppState = APP_RX;
#endif
        break;

    /* ── TX: wait for transmission complete ───────────────────────────── */
    case APP_TX:
        if (RadioState == RADIO_TX_DONE)
        {
            DBG_Print("[TX] Done. Switching to RX...\r\n");
            Radio_SetRxConfig();
            Radio_Rx(RX_TIMEOUT_VALUE);
            state_time = HAL_GetTick();
            AppState = APP_RX;
        }
        else if (RadioState == RADIO_TX_TIMEOUT || (HAL_GetTick() - state_time > 2000))
        {
            DBG_Print("[TX] TIMEOUT! Retrying...\r\n");
            AppState = APP_IDLE;
        }
        break;

    /* ── RX: wait for packet ──────────────────────────────────────────── */
    case APP_RX:
        if (RadioState == RADIO_RX_DONE)
        {
            ReadRxPayload();

#ifdef MASTER_BOARD
            /* Master expects "PONG" */
            if ((RxSize == sizeof(PongMsg)) &&
                (memcmp(RxBuffer, PongMsg, sizeof(PongMsg)) == 0))
            {
                DBG_Printf("[RX] PONG received!  RSSI=%d dBm  SNR=%d dB\r\n",
                           (int)Radio_GetLastRssi(), (int)Radio_GetLastSnr());
                HAL_Delay(500);           /* brief pause before next PING */
                AppState = APP_IDLE;      /* → send another PING           */
            }
            else
            {
                DBG_Print("[RX] Unknown payload. Ignoring.\r\n");
                Radio_Rx(RX_TIMEOUT_VALUE);
            }
#else
            /* Slave expects "PING" */
            if ((RxSize == sizeof(PingMsg)) &&
                (memcmp(RxBuffer, PingMsg, sizeof(PingMsg)) == 0))
            {
                DBG_Printf("[RX] PING received!  RSSI=%d dBm  SNR=%d dB\r\n",
                           (int)Radio_GetLastRssi(), (int)Radio_GetLastSnr());
                DBG_Print("[TX] Sending PONG...\r\n");
                Radio_SetTxConfig();
                Radio_Send((uint8_t *)PongMsg, sizeof(PongMsg));
                AppState = APP_TX;
            }
            else
            {
                DBG_Print("[RX] Unknown payload. Ignoring.\r\n");
                Radio_Rx(RX_TIMEOUT_VALUE);
                state_time = HAL_GetTick();
            }
#endif
        }
        else if (RadioState == RADIO_RX_TIMEOUT || (HAL_GetTick() - state_time > RX_TIMEOUT_VALUE + 100))
        {
            DBG_Print("[RX] Timeout.\r\n");
            AppState = APP_IDLE;  /* restart */
        }
        else if (RadioState == RADIO_RX_ERROR)
        {
            DBG_Print("[RX] CRC Error!\r\n");
            Radio_Rx(RX_TIMEOUT_VALUE);
            state_time = HAL_GetTick();
        }
        break;

    default:
        AppState = APP_IDLE;
        break;
    }
}

/* ─── HAL UART MSP (GPIO + clock) ────────────────────────────────────────── */
/*
 * USART1 pins for Seeed Studio LoRa-E5 module:
 *   PB6  → USART1_TX  (AF7)
 *   PB7  → USART1_RX  (AF7)
 */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    if (huart->Instance == USART1)
    {
        __HAL_RCC_USART1_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();

        GPIO_InitStruct.Pin       = GPIO_PIN_6 | GPIO_PIN_7;
        GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull      = GPIO_NOPULL;
        GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_LOW;
        GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
        HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        __HAL_RCC_USART1_CLK_DISABLE();
        HAL_GPIO_DeInit(GPIOB, GPIO_PIN_6 | GPIO_PIN_7);
    }
}
