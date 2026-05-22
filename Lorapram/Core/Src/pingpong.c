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
#include <stdlib.h>

/* ─── UART handle for debug output ──────────────────────────────────────── */
UART_HandleTypeDef huart1;  /* USART1 for debug output */

/* ─── Tx packet buffer ───────────────────────────────────────────────────── */
static uint8_t TxPacket[PINGPONG_BUFFER_SIZE];
static uint8_t TxLen;

/* ─── Rx buffer ──────────────────────────────────────────────────────────── */
static uint8_t RxBuffer[PINGPONG_BUFFER_SIZE + 1]; /* +1 for NUL terminator */
static uint8_t RxSize;

/* ─── Internal state ─────────────────────────────────────────────────────── */
typedef enum {
    APP_IDLE = 0,
    APP_TX,
    APP_RX,
    APP_WAIT,
} AppState_t;

static AppState_t AppState = APP_IDLE;

/* ─── Config mode flag ───────────────────────────────────────────────────── */
/* When set, PingPong is paused and the radio stays in standby.               */
static uint8_t config_mode = 0;

/* ─── String command receive buffer (from F407 via USART1) ──────────────── */
#define CMD_BUF_LEN  64U
static char     cmd_buf[CMD_BUF_LEN];
static uint32_t cmd_idx = 0;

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

/* ─── Radio param helpers ─────────────────────────────────────────────────── */
static uint16_t bw_to_khz(uint8_t bw)
{
    if (bw == 5) return 250;
    if (bw == 6) return 500;
    return 125; /* bw == 4 */
}

static const char* cr_to_str(uint8_t cr)
{
    switch(cr) {
        case 2: return "4/6";
        case 3: return "4/7";
        case 4: return "4/8";
        default: return "4/5";
    }
}

/* ─── Build TX packet ─────────────────────────────────────────────────────── */
/* (Ping/Pong removed for generic chat application) */

/* ─── CRC-16/CCITT ─────────────────────────────────────────────────── */
/*  Computes 16-bit CRC over the supplied data buffer.                        */
/*  Polynomial: 0x1021  Init: 0xFFFF  No input/output reflection              */
static uint16_t crc16_ccitt(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;
    while (len--)
    {
        crc ^= (uint16_t)(*data++) << 8;
        for (int i = 0; i < 8; i++)
        {
            if (crc & 0x8000U)
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            else
                crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* ─── LoRa Time On Air Calculation ────────────────────────────────────── */
static uint32_t Calculate_TOA_ms(uint8_t payload_len, uint8_t sf, uint16_t bw_khz)
{
    if (bw_khz == 0) return 0;
    uint32_t ts_us = (1UL << sf) * 1000UL / bw_khz;
    uint32_t t_preamble_us = 1225UL * ts_us / 100UL; /* 12.25 * ts */
    int32_t num = 8 * payload_len - 4 * sf + 44;
    int32_t den = 4 * (sf - 2);
    int32_t ceil_temp = 0;
    if (den > 0) {
        ceil_temp = (num + den - 1) / den;
    }
    if (ceil_temp < 0) ceil_temp = 0;
    uint32_t t_payload_us = (8UL + ceil_temp * 5UL) * ts_us;
    return (t_preamble_us + t_payload_us) / 1000UL;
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
    DBG_Print(" >> CP1: UART OK <<\r\n");
    DBG_Print("\r\n***************************************************\r\n");
    DBG_Print("* FIRMWARE VERSION: CHAT ONLY (HEARTBEAT REMOVED) *\r\n");
    DBG_Print("***************************************************\r\n\r\n");
    HAL_Delay(200);

    Radio_Init();

    DBG_Print(" >> CP2: Radio OK <<\r\n");
    DBG_Print(" LoRa Radio initialized successfully!\r\n");
#ifdef MASTER_BOARD
    DBG_Print(" Role : MASTER (PING)\r\n");
#else
    DBG_Print(" Role : SLAVE  (PONG)\r\n");
#endif
    DBG_Print(" Default Mode : 3 (Balanced General)\r\n");
    DBG_Print(" Freq : 865000000 Hz\r\n");
    DBG_Print("=============================\r\n\r\n");

    AppState = APP_IDLE;
}

void PingPong_Process(void)
{
    static uint32_t state_time = 0;
    static uint8_t mode_switch_pending = 0;
    static uint32_t mode_switch_time = 0;
    static uint8_t pending_new_mode = 0; /* mode to apply after MODESET TX is done */
    /* Removed heartbeat spam */
    /* ─── UART command receive (F407 → LoRa-E5 via USART1) ───────────────── */
    /* Supported bytes / strings:
     *   '1'...'7'  → Radio_ApplyMode(n)  (single-byte shortcut)
     *   "CFG\n"    → Enter config mode (radio standby, PingPong paused)
     *   "START\n"  → Exit config mode  (resume PingPong)
     *   "STOP\n"   → Halt PingPong     (radio idle, stay halted)
     *   "STATUS\n" → Print radio params
     */
    USART_TypeDef *uart = huart1.Instance;
    uint32_t isr = uart->ISR;

    /* Clear all UART errors (Overrun, Framing, Noise, Parity) to prevent lockups */
    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE))
    {
        uart->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    }

    /* Process all pending bytes to ensure perfectly smooth text entry */
    while (uart->ISR & USART_ISR_RXNE_RXFNE)
    {
        uint8_t rxb = (uint8_t)(uart->RDR & 0xFF);
        /* ── Single-byte shortcut '1'–'8' ───────────────────────── */
        if (cmd_idx == 0 && rxb >= '1' && rxb <= '8')
        {
            if (rxb == '8')
            {
                DBG_Printf("\r\n=== UART Settings ===\r\n"
                           "  BaudRate   : %lu\r\n"
                           "  WordLength : 8B\r\n"
                           "  StopBits   : 1\r\n"
                           "  Parity     : NONE\r\n"
                           "  HwFlowCtl  : NONE\r\n"
                           "=====================\r\n",
                           (unsigned long)huart1.Init.BaudRate);
                cmd_idx = 0; /* reset string buffer */
            }
            else
            {
                uint8_t mode = rxb - '0';
                static const char *mode_names[] = {
                    "",
                    "1: Ultra Long Range",
                    "2: Fast Data",
                    "3: Balanced General",
                    "4: Indoor Penetration",
                    "5: Low Power Battery",
                    "6: High Noise Environment",
                    "7: Sensor Streaming"
                };
                DBG_Printf("\r\n=== Queuing Mode Switch to %s ===\r\n", mode_names[mode]);
                /* IMPORTANT: Send MODESET on the CURRENT (old) mode so the Slave
                 * can receive it. Apply the new mode locally only after TX is done. */
                pending_new_mode = mode;
                TxLen = (uint8_t)snprintf((char*)TxPacket, sizeof(TxPacket), "MODESET|%d", (int)mode);
                Radio_SetTxConfig(); /* uses current (old) mode */
                Radio_Send(TxPacket, TxLen);
                DBG_Printf("[MODE] Broadcasting MODESET|%d on current mode...\r\n", (int)mode);
                state_time = HAL_GetTick();
                AppState = APP_TX;
                cmd_idx = 0;
            }
        }
        /* ── Multi-byte string command (terminated by '\n' or '\r') ──────── */
        else if (rxb == '\n' || rxb == '\r')
        {
            if (cmd_idx > 0)
            {
                DBG_Print("\r\n");
                cmd_buf[cmd_idx] = '\0';
                cmd_idx = 0;

                /* ─ CFG: enter config/standby mode ─────────────────────────── */
                if (strcmp(cmd_buf, "CFG") == 0)
                {
                    config_mode = 1;
                    AppState    = APP_WAIT; /* stop ongoing TX/RX */
                    Radio_Sleep();          /* park the radio     */
                    DBG_Print("\r\n[CFG] Config mode ENTERED. Radio in standby.\r\n"
                              "[CFG] Send 1-7 to change mode, then 'START' to resume.\r\n");
                }
                /* ─ START: exit config mode, resume PingPong ──────────────── */
                else if (strcmp(cmd_buf, "START") == 0)
                {
                    config_mode = 0;
                    Radio_Config(); /* re-arm with current params */
                    AppState = APP_IDLE;
                    DBG_Print("[CFG] Config mode EXITED. PingPong resuming.\r\n");
                }
                /* ─ STOP: halt PingPong, keep radio idle ─────────────────── */
                else if (strcmp(cmd_buf, "STOP") == 0)
                {
                    config_mode = 1;
                    AppState = APP_WAIT;
                    Radio_Sleep();
                    DBG_Print("[CFG] PingPong STOPPED. Send START to resume.\r\n");
                }
                /* ─ STATUS: print current radio parameters ────────────────── */
                else if (strcmp(cmd_buf, "STATUS") == 0)
                {
                    static const char *bw_str[] = {"125", "250", "500"};
                    uint8_t bw = Radio_GetCurrentBw();
                    const char *bw_s = (bw == 5) ? "250" : (bw == 6) ? "500" : "125";
                    DBG_Printf("\r\n=== LoRa-E5 Radio Status ===\r\n"
                               "  Freq   : %lu Hz\r\n"
                               "  SF     : %d\r\n"
                               "  BW     : %s kHz\r\n"
                               "  CR     : 4/%d\r\n"
                               "  TxPow  : %d dBm\r\n"
                               "  Config : %s\r\n"
                               "===========================\r\n",
                               (unsigned long)Radio_GetCurrentFreq(),
                               (int)Radio_GetCurrentSf(),
                               bw_s,
                               (int)Radio_GetCurrentCr() + 4,
                               (int)Radio_GetCurrentTxPow(),
                               config_mode ? "STANDBY" : "ACTIVE");
                    (void)bw_str; /* suppress unused warning */
                }
                else if (strncmp(cmd_buf, "MSG:", 4) == 0)
                {
                    TxLen = (uint8_t)snprintf((char*)TxPacket, sizeof(TxPacket), "%s", cmd_buf + 4);
                    Radio_SetTxConfig();
                    Radio_Send(TxPacket, TxLen);
                    state_time = HAL_GetTick();
                    AppState = APP_TX;
                    DBG_Printf("[TX] Sending Custom Message: %s\r\n", cmd_buf + 4);
                }
                else
                {
                    /* Pack: "usertext|freq|SF|BW_kHz|ChipUID|CRC:XXXX" */
                    uint8_t sf    = Radio_GetCurrentSf();
                    uint8_t bw    = Radio_GetCurrentBw();
                    uint32_t freq = Radio_GetCurrentFreq();
                    int8_t txpow  = Radio_GetCurrentTxPow();
                    /* BW code → kHz */
                    static const uint16_t bw_table[] = {7, 10, 15, 20, 31, 41, 62, 125, 250, 500};
                    uint16_t bw_khz = (bw < 10) ? bw_table[bw] : 125;
                    /* 96-bit chip UID */
                    uint32_t uid2 = HAL_GetUIDw2();
                    uint32_t uid1 = HAL_GetUIDw1();
                    uint32_t uid0 = HAL_GetUIDw0();
                    /* Compute CRC-16/CCITT over the user text */
                    uint16_t crc = crc16_ccitt((const uint8_t*)cmd_buf,
                                               (uint16_t)strlen(cmd_buf));
                    TxLen = (uint8_t)snprintf((char*)TxPacket, sizeof(TxPacket),
                        "%s|%lu|SF%d|%dkHz|%08lX%08lX%08lX|CRC:%04X",
                        cmd_buf,
                        (unsigned long)freq,
                        (int)sf,
                        (int)bw_khz,
                        (unsigned long)uid2,
                        (unsigned long)uid1,
                        (unsigned long)uid0,
                        (unsigned int)crc);
                    
                    DBG_Printf("\r\n[LOCAL] Input received. Transmitting %d bytes over LoRa...\r\n", (int)TxLen);
                    
                    Radio_SetTxConfig();
                    Radio_Send(TxPacket, TxLen);
                    state_time = HAL_GetTick();
                    AppState = APP_TX;
                    /* Print TX summary on local terminal */
                    DBG_Print("===== [TRANSMITTED MESSAGE] =====\r\n");
                    DBG_Printf("  Timestamp : %lu ms\r\n", (unsigned long)HAL_GetTick());
                    DBG_Printf("  Text      : %s\r\n", cmd_buf);
                    DBG_Printf("  Frequency : %lu Hz\r\n", (unsigned long)freq);
                    DBG_Printf("  SF        : SF%d\r\n", (int)sf);
                    DBG_Printf("  Bandwidth : %d kHz\r\n", (int)bw_khz);
                    DBG_Printf("  Chip UID  : %08lX%08lX%08lX\r\n",
                               (unsigned long)uid2, (unsigned long)uid1, (unsigned long)uid0);
                    DBG_Printf("  CRC-16    : 0x%04X\r\n", (unsigned int)crc);
                    DBG_Printf("  TX Power  : %d dBm\r\n", (int)txpow);
                    DBG_Print("=================================\r\n");
                }
            }
        }
        /* ── Accumulate printable chars into string buffer ──────────────── */
        else if (rxb >= 32 && rxb <= 126)
        {
            if (cmd_idx < CMD_BUF_LEN - 1U)
            {
                cmd_buf[cmd_idx++] = (char)rxb;
                DBG_Printf("%c", (char)rxb); /* echo character back */
            }
            else
            {
                cmd_idx = 0; /* overflow — reset */
            }
        }
        /* ── Handle Backspace ───────────────────────────────────────────── */
        else if (rxb == '\b' || rxb == 127)
        {
            if (cmd_idx > 0)
            {
                cmd_idx--;
                DBG_Print("\b \b");
            }
        }
    }

    /* If we are in config mode, skip the rest of the state machine */
    if (config_mode)
    {
        return;
    }

    /* After mode switch: wait 1s so both sides finish reconfiguring */
    if (mode_switch_pending && (HAL_GetTick() - mode_switch_time >= 1000))
    {
        mode_switch_pending = 0;
        DBG_Print("[MODE] Sync done. Restarting communication.\r\n");
        AppState = APP_IDLE;
    }

    switch (AppState)
    {
    /* ── IDLE: Automatically enter continuous RX ──────────────────────── */
    case APP_IDLE:
        Radio_SetRxConfig();
        Radio_Rx(0); /* 0 means continuous RX without timeout */
        AppState = APP_RX;
        break;

    /* ── TX: wait for transmission complete ───────────────────────────── */
    case APP_TX:
        if (RadioState == RADIO_TX_DONE)
        {
            /* If we just sent a MODESET packet, NOW apply mode locally */
            if (pending_new_mode > 0)
            {
                uint32_t tx_time = HAL_GetTick() - state_time;
                DBG_Printf("[MODE] TX done in %lu ms. Applying mode %d locally now.\r\n",
                           (unsigned long)tx_time, (int)pending_new_mode);
                Radio_ApplyMode(pending_new_mode);
                pending_new_mode = 0;
                mode_switch_pending = 1;
                mode_switch_time = HAL_GetTick();
                AppState = APP_WAIT; /* wait 1s for remote to also apply */
            }
            else
            {
                uint32_t tx_time = HAL_GetTick() - state_time;
                DBG_Printf("\r\n[TX] Sent successfully! (Time taken: %lu ms)\r\n", (unsigned long)tx_time);
                AppState = APP_IDLE; /* Go back to listening */
            }
        }
        else if (RadioState == RADIO_TX_TIMEOUT || (HAL_GetTick() - state_time > 5000))
        {
            pending_new_mode = 0; /* clear on failure too */
            DBG_Print("\r\n[TX] TIMEOUT! Retrying...\r\n");
            AppState = APP_IDLE;
        }
        break;

    /* ── RX: wait for packet ──────────────────────────────────────────── */
    case APP_RX:
        if (RadioState == RADIO_RX_DONE)
        {
            ReadRxPayload();
            RxBuffer[RxSize] = '\0'; /* Ensure null termination */

            /* ── Check for MODESET control packet first ─────────────── */
            if (strncmp((char*)RxBuffer, "MODESET|", 8) == 0)
            {
                int new_mode = (int)(RxBuffer[8] - '0');
                if (new_mode >= 1 && new_mode <= 7)
                {
                    static const char *mode_names[] = {
                        "", "1: Ultra Long Range", "2: Fast Data",
                        "3: Balanced General", "4: Indoor Penetration",
                        "5: Low Power Battery", "6: High Noise Environment",
                        "7: Sensor Streaming"
                    };
                    Radio_ApplyMode((uint8_t)new_mode);
                    DBG_Printf("\r\n[MODE SYNC] Remote changed mode to %s\r\n",
                               mode_names[new_mode]);
                    DBG_Printf("[MODE SYNC] Local radio updated to match.\r\n");
                }
                AppState = APP_IDLE;
            }
            /* ── Parse pipe-delimited user message packet ───────────── */
            else {
            /* Parse pipe-delimited packet: text|freq|SF|BW|ChipUID|CRC */
            char *pkt = (char*)RxBuffer;
            char *fields[6] = {NULL};
            int  nf = 0;
            char *tok = pkt;
            for (int i = 0; i < 6; i++)
            {
                fields[i] = tok;
                nf++;
                char *pipe = strchr(tok, '|');
                if (pipe == NULL) break;
                *pipe = '\0';
                tok = pipe + 1;
            }

            if (nf >= 6)
            {
                /* Verify CRC: recompute over received text and compare */
                uint16_t rx_crc_val = 0;
                const char *crc_field = fields[5]; /* e.g. "CRC:A3F2" */
                if (strncmp(crc_field, "CRC:", 4) == 0)
                {
                    /* Parse hex value after "CRC:" */
                    rx_crc_val = (uint16_t)strtoul(crc_field + 4, NULL, 16);
                }
                uint16_t computed_crc = crc16_ccitt((const uint8_t*)fields[0],
                                                    (uint16_t)strlen(fields[0]));
                int crc_ok = (rx_crc_val == computed_crc);

                /* Structured packet from our transmitter */
                DBG_Print("\r\n===== [RECEIVED MESSAGE] =====\r\n");
                DBG_Printf("  Timestamp : %lu ms\r\n", (unsigned long)HAL_GetTick());
                
                uint8_t sf = Radio_GetCurrentSf();
                uint8_t bw = Radio_GetCurrentBw();
                static const uint16_t bw_table[] = {7, 10, 15, 20, 31, 41, 62, 125, 250, 500};
                uint16_t bw_khz = (bw < 10) ? bw_table[bw] : 125;
                uint32_t rx_toa = Calculate_TOA_ms(RxSize, sf, bw_khz);
                DBG_Printf("  Time Taken: ~%lu ms (Air Time)\r\n", (unsigned long)rx_toa);

                DBG_Printf("  Text      : %s\r\n", fields[0]);
                DBG_Printf("  Frequency : %s Hz\r\n", fields[1]);
                DBG_Printf("  SF        : %s\r\n", fields[2]);
                DBG_Printf("  Bandwidth : %s\r\n", fields[3]);
                /* Show THIS board's own chip UID (Slave UID), not the sender's */
                DBG_Printf("  Chip UID  : %08lX%08lX%08lX\r\n",
                           (unsigned long)HAL_GetUIDw2(),
                           (unsigned long)HAL_GetUIDw1(),
                           (unsigned long)HAL_GetUIDw0());
                DBG_Printf("  CRC-16    : 0x%04X  [%s]\r\n",
                           (unsigned int)rx_crc_val, crc_ok ? "PASS" : "FAIL");
                DBG_Printf("  RSSI      : %d dBm\r\n", (int)Radio_GetLastRssi());
                DBG_Printf("  SNR       : %d dB\r\n",  (int)Radio_GetLastSnr());
                DBG_Print("==============================\r\n");
            }
            else
            {
                /* Raw/unformatted packet fallback */
                DBG_Printf("\r\n[RX Raw] %s\r\n", (char*)RxBuffer);
                DBG_Printf("  RSSI: %d dBm, SNR: %d dB\r\n",
                           (int)Radio_GetLastRssi(), (int)Radio_GetLastSnr());
            }

            /* Immediately return to listening */
            AppState = APP_IDLE;
            } /* end else (not MODESET) */
        }
        else if (RadioState == RADIO_RX_ERROR)
        {
            DBG_Print("\r\n[RX] CRC Error!\r\n");
            AppState = APP_IDLE;
        }
        else if (RadioState == RADIO_RX_TIMEOUT)
        {
            /* In continuous mode this rarely happens, but just in case */
            AppState = APP_IDLE;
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
