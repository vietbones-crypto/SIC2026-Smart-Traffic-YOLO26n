/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : He thong den giao thong thong minh AI Vision + STM32
  *                   - 4 LED 7 doan 74HC595 sang lien tuc toan chu ky
  *                   - LCD 1602 I2C (PCF8574) tren I2C2 (PB10/PB11)
  *                   - Giao tiep UART1 (PA9/PA10, 9600 baud) voi Raspberry Pi 4
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
    STATE_INIT = 0,
    STATE_AUTO_RED_GREEN,    // Tuyen A: DO   - Tuyen B: XANH
    STATE_AUTO_RED_YELLOW,   // Tuyen A: DO   - Tuyen B: VANG
    STATE_AUTO_GREEN_RED,    // Tuyen A: XANH - Tuyen B: DO
    STATE_AUTO_YELLOW_RED,   // Tuyen A: VANG - Tuyen B: DO
    STATE_PEDESTRIAN,        // Uu tien nguoi di bo (Do ca 2 tuyen)
    STATE_NIGHT_MODE         // Canh bao ban dem (Vang nhap nhay 1Hz, tat LED 7 doan)
} TrafficState_t;

typedef struct {
    uint8_t stablePressed;
    uint8_t lowSamples;
    uint8_t highSamples;
} ButtonDebounce_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Doi thanh 1U neu 2 cum LED 7 doan bi cam cheo so voi 2 cum den A/B */
#define SWAP_7SEG_LANES         0U

#ifndef RED_A_Pin
#define RED_A_Pin       GPIO_PIN_0
#define RED_A_GPIO_Port GPIOA
#define YEL_A_Pin       GPIO_PIN_1
#define YEL_A_GPIO_Port GPIOA
#define GRE_A_Pin       GPIO_PIN_2
#define GRE_A_GPIO_Port GPIOA
#define RED_B_Pin       GPIO_PIN_3
#define RED_B_GPIO_Port GPIOA
#define YEL_B_Pin       GPIO_PIN_4
#define YEL_B_GPIO_Port GPIOA
#define GRE_B_Pin       GPIO_PIN_5
#define GRE_B_GPIO_Port GPIOA
#endif

#ifndef DIG1_Pin
#define DIG1_Pin        GPIO_PIN_0
#define DIG2_Pin        GPIO_PIN_1
#define DIG3_Pin        GPIO_PIN_2
#define DIG4_Pin        GPIO_PIN_3
#define DS_Pin          GPIO_PIN_4
#define SHCP_Pin        GPIO_PIN_5
#define STCP_Pin        GPIO_PIN_6
#endif

#ifndef BTN_PED_Pin
#define BTN_PED_Pin         GPIO_PIN_12
#define BTN_PED_GPIO_Port   GPIOB
#define BTN_NIGHT_Pin       GPIO_PIN_13
#define BTN_NIGHT_GPIO_Port GPIOB
#endif

#define DEFAULT_TIME_YELLOW     3U
#define DEFAULT_TIME_GREEN      10U  /* Mac dinh 10s moi lan khi khong co xe */
#define MIN_TIME_GREEN          10U
#define MAX_TIME_GREEN          30U  /* Thoi gian uu tien / khoa tran toi da 30s */
#define TIME_PEDESTRIAN_CROSS   10U  /* Thoi gian nguoi di bo qua duong: 10s */
#define BUTTON_DEBOUNCE_MS      20U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define DIG_ALL_MASK   (DIG1_Pin | DIG2_Pin | DIG3_Pin | DIG4_Pin)
#define PIN_HIGH(pin)  (GPIOB->BSRR = (uint32_t)(pin))
#define PIN_LOW(pin)   (GPIOB->BSRR = ((uint32_t)(pin)) << 16U)
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* ---- 1. Module LED 7 Doan 74HC595 ---- */
static const uint8_t SEG_CODE[10] = {
    0xC0, 0xF9, 0xA4, 0xB0, 0x99, 0x92, 0x82, 0xF8, 0x80, 0x90
};
#define SEG_BLANK 0xFF

#if SWAP_7SEG_LANES
static const uint16_t DIG_PIN[4] = { DIG3_Pin, DIG4_Pin, DIG1_Pin, DIG2_Pin };
#else
static const uint16_t DIG_PIN[4] = { DIG1_Pin, DIG2_Pin, DIG3_Pin, DIG4_Pin };
#endif

static volatile uint8_t digit_buf[4] = { 0, 0, 0, 0 };
static volatile uint8_t display_on = 1;
static uint8_t scan_idx = 0;

/* ---- 2. Module FSM & Bo dem thoi gian ---- */
volatile TrafficState_t currentState = STATE_INIT;
volatile uint8_t timeLaneA = 0;
volatile uint8_t timeLaneB = 0;
uint8_t cfgGreenA     = DEFAULT_TIME_GREEN;
uint8_t cfgGreenB     = DEFAULT_TIME_GREEN;
uint8_t cfgYellowTime = DEFAULT_TIME_YELLOW;
volatile uint8_t nextGreenA = DEFAULT_TIME_GREEN;
volatile uint8_t nextGreenB = DEFAULT_TIME_GREEN;
static volatile uint8_t isConfigPending = 0;
static volatile uint8_t pedestrianRequested = 0;
static TrafficState_t nextStateAfterPed = STATE_AUTO_RED_GREEN;
volatile uint8_t emergencyLane = 0; /* 0: Binh thuong | 1: Uu tien A | 2: Uu tien B */

/* ---- 3. Module Nut nhan ---- */
static ButtonDebounce_t pedBtn = {0, 0, 0};
static ButtonDebounce_t nightBtn = {0, 0, 0};

/* ---- 4. Module UART ---- */
#define RX_BUFFER_SIZE 64
static char rx_buffer[RX_BUFFER_SIZE];
static char cmd_buffer[RX_BUFFER_SIZE];
static uint8_t rx_index = 0;
static uint8_t rx_byte = 0;
static volatile uint8_t cmd_ready_flag = 0;

/* ---- 5. Module LCD 1602 I2C (I2C2: PB10/PB11) ---- */
static uint8_t lcd_addr = (0x27U << 1);
static uint8_t lcd_ready = 0;
volatile uint8_t lcd_update_flag = 1;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void led7seg_init(void);
void led7seg_set_time(uint8_t secA, uint8_t secB);
void led7seg_enable(uint8_t on);
void led7seg_scan(void);
void FSM_Init(void);
void FSM_Run_1s(void);
void FSM_UpdateOutputs(void);
void FSM_TriggerPedestrian(void);
void FSM_TriggerEmergency(uint8_t lane);
void FSM_SetNightMode(void);
void FSM_SetAutoMode(void);
void FSM_ConfigNextCycleAI(int greenA, int greenB);
void Button_DebounceTask1ms(void);
void UART_App_Init(void);
void UART_Process_Command(void);
void UART_SendString(const char *str);
void LCD_Init(void);
void LCD_UpdateScreen(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* ============================================================================
 * MODULE 1: QUET 4 LED 7 DOAN QUA 74HC595 (SANG LIEN TUC TOAN CHU KY)
 * ============================================================================ */
static inline void digits_off(void) {
    PIN_HIGH(DIG_ALL_MASK);
}

static void hc595_send(uint8_t data) {
    for (int8_t i = 7; i >= 0; i--) {
        if ((data >> i) & 0x01U) { PIN_HIGH(DS_Pin); }
        else                     { PIN_LOW(DS_Pin);  }
        PIN_HIGH(SHCP_Pin);
        PIN_LOW(SHCP_Pin);
    }
    PIN_HIGH(STCP_Pin);
    PIN_LOW(STCP_Pin);
}

void led7seg_init(void) {
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_AFIO_REMAP_SWJ_NOJTAG(); /* Giai phong PB3, PB4 khoi JTAG */
    digits_off();
    PIN_LOW(SHCP_Pin);
    PIN_LOW(STCP_Pin);
    PIN_LOW(DS_Pin);
    hc595_send(SEG_BLANK);
    display_on = 1;
    scan_idx = 0;
}

void led7seg_set_time(uint8_t secA, uint8_t secB) {
    if (secA > 99U) secA = 99U;
    if (secB > 99U) secB = 99U;
    digit_buf[0] = secA / 10U;
    digit_buf[1] = secA % 10U;
    digit_buf[2] = secB / 10U;
    digit_buf[3] = secB % 10U;
}

void led7seg_enable(uint8_t on) {
    display_on = (on != 0U) ? 1U : 0U;
    if (!display_on) {
        digits_off();
    }
}

void led7seg_scan(void) {
    digits_off();
    if (display_on) {
        hc595_send(SEG_CODE[digit_buf[scan_idx]]);
        PIN_LOW(DIG_PIN[scan_idx]);
    } else {
        hc595_send(SEG_BLANK);
    }
    scan_idx = (uint8_t)((scan_idx + 1U) & 0x03U);
}

/* ============================================================================
 * MODULE 2: MAY TRANG THAI HUU HAN (FSM)
 * ============================================================================ */
void FSM_UpdateOutputs(void) {
    if (currentState == STATE_NIGHT_MODE) {
        HAL_GPIO_WritePin(GPIOA, RED_A_Pin | GRE_A_Pin | RED_B_Pin | GRE_B_Pin, GPIO_PIN_RESET);
        HAL_GPIO_TogglePin(GPIOA, YEL_A_Pin | YEL_B_Pin);
        return;
    }

    HAL_GPIO_WritePin(GPIOA, RED_A_Pin | YEL_A_Pin | GRE_A_Pin |
                             RED_B_Pin | YEL_B_Pin | GRE_B_Pin, GPIO_PIN_RESET);

    switch (currentState) {
        case STATE_AUTO_RED_GREEN:
            HAL_GPIO_WritePin(RED_A_GPIO_Port, RED_A_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(GRE_B_GPIO_Port, GRE_B_Pin, GPIO_PIN_SET);
            break;
        case STATE_AUTO_RED_YELLOW:
            HAL_GPIO_WritePin(RED_A_GPIO_Port, RED_A_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(YEL_B_GPIO_Port, YEL_B_Pin, GPIO_PIN_SET);
            break;
        case STATE_AUTO_GREEN_RED:
            HAL_GPIO_WritePin(GRE_A_GPIO_Port, GRE_A_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(RED_B_GPIO_Port, RED_B_Pin, GPIO_PIN_SET);
            break;
        case STATE_AUTO_YELLOW_RED:
            HAL_GPIO_WritePin(YEL_A_GPIO_Port, YEL_A_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(RED_B_GPIO_Port, RED_B_Pin, GPIO_PIN_SET);
            break;
        case STATE_PEDESTRIAN:
            HAL_GPIO_WritePin(RED_A_GPIO_Port, RED_A_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(RED_B_GPIO_Port, RED_B_Pin, GPIO_PIN_SET);
            break;
        default:
            break;
    }
}

static void FSM_ApplyPendingConfig(void) {
    if (isConfigPending) {
        cfgGreenA = nextGreenA;
        cfgGreenB = nextGreenB;
        isConfigPending = 0;
    }
}

void FSM_Init(void) {
    cfgGreenA = DEFAULT_TIME_GREEN;
    cfgGreenB = DEFAULT_TIME_GREEN;
    nextGreenA = DEFAULT_TIME_GREEN;
    nextGreenB = DEFAULT_TIME_GREEN;
    isConfigPending = 0;
    currentState = STATE_AUTO_GREEN_RED;
    timeLaneA = cfgGreenA;
    timeLaneB = cfgGreenA + cfgYellowTime;
    pedestrianRequested = 0;
    emergencyLane = 0;
    nextStateAfterPed = STATE_AUTO_RED_GREEN;
    FSM_UpdateOutputs();
    lcd_update_flag = 1;
}

void FSM_Run_1s(void) {
    if (currentState == STATE_NIGHT_MODE) {
        FSM_UpdateOutputs();
        return;
    }

    if (timeLaneA > 0U) timeLaneA--;
    if (timeLaneB > 0U) timeLaneB--;

    switch (currentState) {
        case STATE_AUTO_RED_GREEN:
            if (pedestrianRequested && emergencyLane == 0U && timeLaneB > 3U) {
                timeLaneB = 3U;
                timeLaneA = 3U + cfgYellowTime;
            }
            if (timeLaneB == 0U) {
                /* Het pha Xanh uu tien Lan B -> quay lai binh thuong */
                if (emergencyLane == 2U) {
                    emergencyLane = 0U;
                    lcd_update_flag = 1;
                }
                currentState = STATE_AUTO_RED_YELLOW;
                timeLaneB = cfgYellowTime;
                timeLaneA = cfgYellowTime;
            }
            break;

        case STATE_AUTO_RED_YELLOW:
            if (timeLaneB == 0U) {
                if (pedestrianRequested && emergencyLane == 0U) {
                    currentState = STATE_PEDESTRIAN;
                    nextStateAfterPed = STATE_AUTO_GREEN_RED;
                    timeLaneA = TIME_PEDESTRIAN_CROSS;
                    timeLaneB = TIME_PEDESTRIAN_CROSS;
                    lcd_update_flag = 1;
                } else if (emergencyLane == 1U) {
                    /* Mo Xanh uu tien Lan A (30s), Lan B dung Do ve 00 */
                    currentState = STATE_AUTO_GREEN_RED;
                    timeLaneA = MAX_TIME_GREEN;
                    timeLaneB = 0U;
                    lcd_update_flag = 1;
                } else {
                    FSM_ApplyPendingConfig();
                    currentState = STATE_AUTO_GREEN_RED;
                    timeLaneA = cfgGreenA;
                    timeLaneB = cfgGreenA + cfgYellowTime;
                    lcd_update_flag = 1;
                }
            }
            break;

        case STATE_AUTO_GREEN_RED:
            if (pedestrianRequested && emergencyLane == 0U && timeLaneA > 3U) {
                timeLaneA = 3U;
                timeLaneB = 3U + cfgYellowTime;
            }
            if (timeLaneA == 0U) {
                /* Het pha Xanh uu tien Lan A -> quay lai binh thuong */
                if (emergencyLane == 1U) {
                    emergencyLane = 0U;
                    lcd_update_flag = 1;
                }
                currentState = STATE_AUTO_YELLOW_RED;
                timeLaneA = cfgYellowTime;
                timeLaneB = cfgYellowTime;
            }
            break;

        case STATE_AUTO_YELLOW_RED:
            if (timeLaneA == 0U) {
                if (pedestrianRequested && emergencyLane == 0U) {
                    currentState = STATE_PEDESTRIAN;
                    nextStateAfterPed = STATE_AUTO_RED_GREEN;
                    timeLaneA = TIME_PEDESTRIAN_CROSS;
                    timeLaneB = TIME_PEDESTRIAN_CROSS;
                    lcd_update_flag = 1;
                } else if (emergencyLane == 2U) {
                    /* Mo Xanh uu tien Lan B (30s), Lan A dung Do ve 00 */
                    currentState = STATE_AUTO_RED_GREEN;
                    timeLaneB = MAX_TIME_GREEN;
                    timeLaneA = 0U;
                    lcd_update_flag = 1;
                } else {
                    FSM_ApplyPendingConfig();
                    currentState = STATE_AUTO_RED_GREEN;
                    timeLaneB = cfgGreenB;
                    timeLaneA = cfgGreenB + cfgYellowTime;
                    lcd_update_flag = 1;
                }
            }
            break;

        case STATE_PEDESTRIAN:
            if (timeLaneA == 0U && timeLaneB == 0U) {
                pedestrianRequested = 0;
                FSM_ApplyPendingConfig();
                currentState = nextStateAfterPed;
                if (currentState == STATE_AUTO_GREEN_RED) {
                    timeLaneA = cfgGreenA;
                    timeLaneB = cfgGreenA + cfgYellowTime;
                } else {
                    timeLaneB = cfgGreenB;
                    timeLaneA = cfgGreenB + cfgYellowTime;
                }
                lcd_update_flag = 1;
            }
            break;

        default:
            FSM_Init();
            break;
    }

    FSM_UpdateOutputs();
}

void FSM_TriggerPedestrian(void) {
    if (currentState != STATE_NIGHT_MODE && emergencyLane == 0U) {
        pedestrianRequested = 1;
        lcd_update_flag = 1;
    }
}

void FSM_SetNightMode(void) {
    currentState = STATE_NIGHT_MODE;
    timeLaneA = 0;
    timeLaneB = 0;
    emergencyLane = 0;
    pedestrianRequested = 0;
    FSM_UpdateOutputs();
    lcd_update_flag = 1;
}

void FSM_SetAutoMode(void) {
    FSM_Init();
}

void FSM_ConfigNextCycleAI(int greenA, int greenB) {
    if (greenA < (int)MIN_TIME_GREEN) greenA = MIN_TIME_GREEN;
    if (greenA > (int)MAX_TIME_GREEN) greenA = MAX_TIME_GREEN;
    if (greenB < (int)MIN_TIME_GREEN) greenB = MIN_TIME_GREEN;
    if (greenB > (int)MAX_TIME_GREEN) greenB = MAX_TIME_GREEN;

    /* Khoa ngat ngan de tranh xung dot voi TIM3 1ms khi cap nhat 2 lan */
    __disable_irq();
    if (nextGreenA != (uint8_t)greenA || nextGreenB != (uint8_t)greenB) {
        nextGreenA = (uint8_t)greenA;
        nextGreenB = (uint8_t)greenB;
        if (emergencyLane == 0U) {
            lcd_update_flag = 1;
        }
    }
    isConfigPending = 1;
    __enable_irq();
}

void FSM_TriggerEmergency(uint8_t lane) {
    if (currentState == STATE_NIGHT_MODE) return;

    __disable_irq(); /* Khoa ngat ngan de tranh xung dot voi TIM3 1ms */
    pedestrianRequested = 0;
    emergencyLane = lane;
    lcd_update_flag = 1;

    if (lane == 1U) {
        /* Xe cuu thuong o Lan A */
        if (currentState == STATE_AUTO_RED_GREEN) {
            /* Lan B dang Xanh -> cat ngay sang Vang 3s, sau do Lan B ve Do 00 & Lan A Xanh 30s */
            currentState = STATE_AUTO_RED_YELLOW;
            timeLaneA = cfgYellowTime;
            timeLaneB = cfgYellowTime;
        } else if (currentState == STATE_AUTO_YELLOW_RED || currentState == STATE_PEDESTRIAN) {
            /* Mo Xanh Lan A 30s ngay, Lan B dung Do ve 00 */
            currentState = STATE_AUTO_GREEN_RED;
            timeLaneA = MAX_TIME_GREEN;
            timeLaneB = 0U;
        } else if (currentState == STATE_AUTO_GREEN_RED) {
            /* Lan A dang Xanh -> keo dai neu < 20s va dua Lan B ve 00 ngay */
            if (timeLaneA < 20U) {
                timeLaneA = MAX_TIME_GREEN;
            }
            timeLaneB = 0U;
        }
    } else if (lane == 2U) {
        /* Xe cuu thuong o Lan B */
        if (currentState == STATE_AUTO_GREEN_RED) {
            /* Lan A dang Xanh -> cat ngay sang Vang 3s, sau do Lan A ve Do 00 & Lan B Xanh 30s */
            currentState = STATE_AUTO_YELLOW_RED;
            timeLaneA = cfgYellowTime;
            timeLaneB = cfgYellowTime;
        } else if (currentState == STATE_AUTO_RED_YELLOW || currentState == STATE_PEDESTRIAN) {
            /* Mo Xanh Lan B 30s ngay, Lan A dung Do ve 00 */
            currentState = STATE_AUTO_RED_GREEN;
            timeLaneB = MAX_TIME_GREEN;
            timeLaneA = 0U;
        } else if (currentState == STATE_AUTO_RED_GREEN) {
            /* Lan B dang Xanh -> keo dai neu < 20s va dua Lan A ve 00 ngay */
            if (timeLaneB < 20U) {
                timeLaneB = MAX_TIME_GREEN;
            }
            timeLaneA = 0U;
        }
    }
    __enable_irq();

    led7seg_set_time(timeLaneA, timeLaneB);
    FSM_UpdateOutputs();
}

/* ============================================================================
 * MODULE 3: CHONG DOI NUT NHAN (PB12: PEDESTRIAN | PB13: NIGHT MODE)
 * ============================================================================ */
static uint8_t Button_PollOne(ButtonDebounce_t *btn, GPIO_TypeDef *port, uint16_t pin) {
    if (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET) {
        btn->highSamples = 0;
        if (!btn->stablePressed) {
            if (++btn->lowSamples >= BUTTON_DEBOUNCE_MS) {
                btn->stablePressed = 1;
                btn->lowSamples = 0;
                return 1U;
            }
        }
    } else {
        btn->lowSamples = 0;
        if (btn->stablePressed) {
            if (++btn->highSamples >= BUTTON_DEBOUNCE_MS) {
                btn->stablePressed = 0;
                btn->highSamples = 0;
            }
        }
    }
    return 0U;
}

void Button_DebounceTask1ms(void) {
    if (Button_PollOne(&pedBtn, BTN_PED_GPIO_Port, BTN_PED_Pin)) {
        FSM_TriggerPedestrian();
    }
    if (Button_PollOne(&nightBtn, BTN_NIGHT_GPIO_Port, BTN_NIGHT_Pin)) {
        if (currentState == STATE_NIGHT_MODE) {
            FSM_SetAutoMode();
        } else {
            FSM_SetNightMode();
        }
    }
}

/* ============================================================================
 * MODULE 4: GIAO TIEP UART (NHAN LENH TU PI 4 + TU PHUC HOI LOI ORE)
 * ============================================================================ */
void UART_App_Init(void) {
    rx_index = 0;
    cmd_ready_flag = 0;
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
}

void UART_SendString(const char *str) {
    HAL_UART_Transmit(&huart1, (uint8_t *)str, (uint16_t)strlen(str), 100);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        if (rx_byte == '\r' || rx_byte == '\n') {
            if (rx_index > 0U) {
                rx_buffer[rx_index] = '\0';
                if (!cmd_ready_flag) {
                    memcpy(cmd_buffer, rx_buffer, rx_index + 1U);
                    cmd_ready_flag = 1;
                }
                rx_index = 0;
            }
        } else {
            if (rx_index < (RX_BUFFER_SIZE - 1U)) {
                rx_buffer[rx_index++] = (char)rx_byte;
            } else {
                rx_index = 0;
            }
        }
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        rx_index = 0;
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    }
}

void UART_Process_Command(void) {
    if (!cmd_ready_flag) return;

    int a = 0, b = 0, c = 0;
    char laneChar = 0;

    if (sscanf(cmd_buffer, "N,%d,%d", &a, &b) == 2) {
        FSM_ConfigNextCycleAI(a, b);
        UART_SendString("[UART] OK: N\r\n");
    }
    else if (sscanf(cmd_buffer, "E,%d", &a) == 1 && (a == 1 || a == 2)) {
        FSM_TriggerEmergency((uint8_t)a);
        UART_SendString((a == 1) ? "[UART] OK: EMG LANE A\r\n" : "[UART] OK: EMG LANE B\r\n");
    }
    else if (sscanf(cmd_buffer, "E,%c", &laneChar) == 1 &&
             (laneChar == 'A' || laneChar == 'a' || laneChar == 'B' || laneChar == 'b')) {
        uint8_t lane = (laneChar == 'A' || laneChar == 'a') ? 1U : 2U;
        FSM_TriggerEmergency(lane);
        UART_SendString((lane == 1U) ? "[UART] OK: EMG LANE A\r\n" : "[UART] OK: EMG LANE B\r\n");
    }
    else if (sscanf(cmd_buffer, "SET %d %d %d", &a, &b, &c) == 3) {
        FSM_ConfigNextCycleAI(b, b);
        UART_SendString("[UART] OK: Updated Next Cycle (Max 30s)\r\n");
    }
    else if (strcmp(cmd_buffer, "GET STATUS") == 0) {
        char msg[96];
        snprintf(msg, sizeof(msg), "[STATUS] State:%d | A:%ds B:%ds | NextA:%ds NextB:%ds | EMG:%d\r\n",
                 (int)currentState, timeLaneA, timeLaneB, nextGreenA, nextGreenB, emergencyLane);
        UART_SendString(msg);
    }

    cmd_ready_flag = 0;
}

/* ============================================================================
 * MODULE 5: MAN HINH LCD 1602 I2C (PCF8574) DUNG I2C2 (PB10: SCL, PB11: SDA)
 * ============================================================================ */
#define LCD_BACKLIGHT   0x08U
#define LCD_ENABLE_BIT  0x04U
#define LCD_RS_DATA     0x01U

static void LCD_WriteNibble(uint8_t nibble) {
    uint8_t buf[2];
    uint8_t data = (nibble & 0xF0U) | LCD_BACKLIGHT;
    buf[0] = data | LCD_ENABLE_BIT;
    buf[1] = data;
    HAL_I2C_Master_Transmit(&hi2c2, lcd_addr, buf, 2, 50);
}

static void LCD_SendByte(uint8_t val, uint8_t rs) {
    uint8_t hi = (val & 0xF0U);
    uint8_t lo = (uint8_t)((val << 4U) & 0xF0U);
    uint8_t ctrl = LCD_BACKLIGHT | (rs ? LCD_RS_DATA : 0x00U);
    uint8_t buf[4];
    buf[0] = hi | ctrl | LCD_ENABLE_BIT;
    buf[1] = hi | ctrl;
    buf[2] = lo | ctrl | LCD_ENABLE_BIT;
    buf[3] = lo | ctrl;
    HAL_I2C_Master_Transmit(&hi2c2, lcd_addr, buf, 4, 50);
}

static void LCD_SendCmd(uint8_t cmd) {
    LCD_SendByte(cmd, 0U);
}

static void LCD_SendData(uint8_t data) {
    LCD_SendByte(data, 1U);
}

static void LCD_PrintRow(uint8_t row, const char *str) {
    if (!lcd_ready) return;
    LCD_SendCmd((row == 0U) ? 0x80U : 0xC0U);
    uint8_t ended = 0;
    for (uint8_t i = 0; i < 16U; i++) {
        if (!ended && str[i] == '\0') {
            ended = 1;
        }
        LCD_SendData(ended ? (uint8_t)' ' : (uint8_t)str[i]);
    }
}

void LCD_Init(void) {
    HAL_Delay(150);
    /* Tu dong do dia chi module I2C PCF8574 (0x27 hoac 0x3F) */
    if (HAL_I2C_IsDeviceReady(&hi2c2, (0x27U << 1), 3, 30) == HAL_OK) {
        lcd_addr = (0x27U << 1);
        lcd_ready = 1;
    } else if (HAL_I2C_IsDeviceReady(&hi2c2, (0x3FU << 1), 3, 30) == HAL_OK) {
        lcd_addr = (0x3FU << 1);
        lcd_ready = 1;
    } else {
        lcd_ready = 0;
        return; /* Khong co LCD thi bo qua, khong lam treo mach */
    }

    /* Khoi tao chuan 4-bit HD44780 */
    LCD_WriteNibble(0x30U); HAL_Delay(5);
    LCD_WriteNibble(0x30U); HAL_Delay(1);
    LCD_WriteNibble(0x30U); HAL_Delay(1);
    LCD_WriteNibble(0x20U); HAL_Delay(1);

    LCD_SendCmd(0x28U); /* 4-bit, 2 dong, font 5x8 */
    LCD_SendCmd(0x08U); /* Tat man hinh tam */
    LCD_SendCmd(0x01U); /* Xoa trang man hinh */
    HAL_Delay(2);
    LCD_SendCmd(0x06U); /* Tu dong dich con tro sang phai */
    LCD_SendCmd(0x0CU); /* Bat man hinh, tat con tro */
}

void LCD_UpdateScreen(void) {
    if (!lcd_update_flag || !lcd_ready) return;
    lcd_update_flag = 0;

    char line0[17];
    char line1[17];

    if (currentState == STATE_NIGHT_MODE) {
        snprintf(line0, sizeof(line0), "** NIGHT MODE **");
        snprintf(line1, sizeof(line1), "YELLOW BLINK 1Hz");
    } else if (emergencyLane > 0U) {
        snprintf(line0, sizeof(line0), "!! EMERGENCY !! ");
        snprintf(line1, sizeof(line1), "PRIO LANE:%c 30s ", (emergencyLane == 1U) ? 'A' : 'B');
    } else if (currentState == STATE_PEDESTRIAN) {
        snprintf(line0, sizeof(line0), "PEDESTRIAN CROSS");
        snprintf(line1, sizeof(line1), "NEXT A:%02ds B:%02ds", nextGreenA, nextGreenB);
    } else if (pedestrianRequested) {
        snprintf(line0, sizeof(line0), "PEDESTRIAN WAIT ");
        snprintf(line1, sizeof(line1), "NEXT A:%02ds B:%02ds", nextGreenA, nextGreenB);
    } else {
        const char *active = (currentState == STATE_AUTO_GREEN_RED ||
                              currentState == STATE_AUTO_YELLOW_RED) ? "A" : "B";
        snprintf(line0, sizeof(line0), "AI RUN:%s   STM32", active);
        snprintf(line1, sizeof(line1), "NEXT A:%02ds B:%02ds", nextGreenA, nextGreenB);
    }

    LCD_PrintRow(0U, line0);
    LCD_PrintRow(1U, line1);
}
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
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */
  led7seg_init();
  FSM_Init();
  UART_App_Init();
  LCD_Init();
  led7seg_set_time(timeLaneA, timeLaneB);
  HAL_TIM_Base_Start_IT(&htim3);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    UART_Process_Command();
    LCD_UpdateScreen();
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  static uint16_t ms = 0;
  if (htim->Instance == TIM3)
  {
    led7seg_scan();
    Button_DebounceTask1ms();
    if (++ms >= 1000U)
    {
      ms = 0;
      FSM_Run_1s();
    }
    if (currentState == STATE_NIGHT_MODE)
    {
      led7seg_enable(0);
    }
    else
    {
      led7seg_enable(1);
      led7seg_set_time(timeLaneA, timeLaneB);
    }
  }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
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
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
