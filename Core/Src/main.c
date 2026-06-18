#include "main.h"
#include <stdint.h>

/* ============================================================
   PROJECT: STM32F411CEU6 Expandable Smart Security Alarm System

   MCU    : STM32F411CEU6 BlackPill
   OLED   : 1.3 inch IIC/I2C OLED, usually SH1106
   I2C    : I2C1, PB6 = SCL, PB7 = SDA, address 0x3C

   INPUTS:
   PB0  = Reed switch / magnetic sensor
   PB1  = IR obstacle avoidance module digital OUT
   PB8  = IR infrared light sensor module digital OUT / DO
   PB9  = ARM / DISARM push button
   PB10 = Spare digital input 1 with internal pull-up
   PB12 = Spare digital input 2 with internal pull-up
   PB2  = Unused because the BlackPill has an onboard BOOT1 pull-down

   OUTPUTS:
   PA0  = Red LED
   PA1  = Yellow LED
   PA2  = Green LED
   PA3  = Active buzzer module reserved, held HIGH/OFF
   PA4  = Spare digital output 1
   PA5  = Main passive buzzer PWM output, TIM2_CH1
   PA6  = Reserved active-low output, held HIGH/OFF
   PA7  = Spare digital output 2
   PA8  = RGB red PWM, TIM1_CH1
   PA9  = RGB green PWM, TIM1_CH2
   PA10 = RGB blue PWM, TIM1_CH3
   PB6/PB7 = OLED display I2C

   DEFAULT MODULE LOGIC:
   PA3 active-buzzer output = reserved and held HIGH/OFF
   PA6 reserved output       = held HIGH/OFF
   IR obstacle module      = active LOW
   IR light sensor module  = active LOW
   RGB module              = common-anode +5 V, driven through 3 NPN transistors

   SYSTEM FLOW:
   Boot self-test -> Standby -> ARM countdown -> Armed monitoring
   -> PA5 PWM warning tones -> multi-sensor security alert -> Disarm

   IMPORTANT:
   The polarity macros below allow module behavior to be changed without
   changing the rest of the program.
   ============================================================ */

/* ===================== USER CONFIG ===================== */

#define OLED_ADDR                       (0x3C << 1)
#define OLED_COLUMN_OFFSET              2

#define OLED_WIDTH                      128
#define OLED_HEIGHT                     64
#define OLED_PAGES                      8

/* Standard traffic LEDs */
#define LED_PORT                        GPIOA
#define RED_LED_PIN                     GPIO_PIN_0
#define YELLOW_LED_PIN                  GPIO_PIN_1
#define GREEN_LED_PIN                   GPIO_PIN_2

/* PA3 active-low buzzer output is reserved and kept OFF. */
#define YL44_BUZZER_PORT                GPIOA
#define YL44_BUZZER_PIN                 GPIO_PIN_3
#define YL44_ACTIVE_LOW                 1U

/* Spare digital outputs reserved for future use */
#define SPARE_OUTPUT_1_PORT             GPIOA
#define SPARE_OUTPUT_1_PIN              GPIO_PIN_4
#define SPARE_OUTPUT_2_PORT             GPIOA
#define SPARE_OUTPUT_2_PIN              GPIO_PIN_7

/* Main passive buzzer PWM output */
#define PASSIVE_BUZZER_PORT             GPIOA
#define PASSIVE_BUZZER_PIN              GPIO_PIN_5
#define PASSIVE_BUZZER_CHANNEL          TIM_CHANNEL_1

/* Reserved active-low output; held OFF by this program */
#define ALARM_MODULE_PORT               GPIOA
#define ALARM_MODULE_PIN                GPIO_PIN_6
#define ALARM_MODULE_ACTIVE_LOW         1U

/* 10 mm common-anode RGB LED module, driven by three NPN transistors.
   PA8/PA9/PA10 therefore use normal active-HIGH PWM from the STM32. */
#define RGB_RED_CHANNEL                 TIM_CHANNEL_1
#define RGB_GREEN_CHANNEL               TIM_CHANNEL_2
#define RGB_BLUE_CHANNEL                TIM_CHANNEL_3
#define RGB_PWM_MAX                     999U
#define RGB_USING_NPN_DRIVERS           1U

/* Digital inputs */
#define INPUT_PORT                      GPIOB
#define REED_PIN                        GPIO_PIN_0
#define IR_OBSTACLE_PIN                 GPIO_PIN_1
#define IR_LIGHT_PIN                    GPIO_PIN_8
#define ARM_BUTTON_PIN                  GPIO_PIN_9
#define SPARE_INPUT_1_PIN               GPIO_PIN_10
#define SPARE_INPUT_2_PIN               GPIO_PIN_12

#define REED_ACTIVE_STATE               GPIO_PIN_SET
#define IR_OBSTACLE_ACTIVE_STATE        GPIO_PIN_RESET
#define IR_LIGHT_ACTIVE_STATE           GPIO_PIN_RESET
#define ARM_BUTTON_ACTIVE_STATE         GPIO_PIN_RESET
#define SPARE_INPUT_1_ACTIVE_STATE      GPIO_PIN_RESET
#define SPARE_INPUT_2_ACTIVE_STATE      GPIO_PIN_RESET

/* Sensor status bit masks */
#define SENSOR_REED_MASK                0x01U
#define SENSOR_IR_OBSTACLE_MASK         0x02U
#define SENSOR_IR_LIGHT_MASK            0x04U

#define I2C_SPEED_HZ                    100000
#define DEBOUNCE_DELAY_MS               30
#define PWM_TIMER_TICK_HZ               1000000UL

/* Passive-buzzer tone settings. Adjust these values if another frequency is louder. */
#define TONE_STARTUP_HZ                  2800U
#define TONE_ARMING_HZ                   2200U
#define TONE_ARMED_HZ                    3000U
#define TONE_DISARM_HZ                   1200U
#define TONE_IR_OBSTACLE_HZ              2200U
#define TONE_IR_LIGHT_HZ                 2800U
#define TONE_DOOR_ALARM_HZ               3400U
#define TONE_MULTI_LOW_HZ                1800U
#define TONE_MULTI_HIGH_HZ               3600U

/* ======================================================= */

I2C_HandleTypeDef hi2c1;
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;

typedef enum
{
    SYSTEM_STANDBY = 0,
    SYSTEM_ARMING,
    SYSTEM_ARMED
} SystemState_t;

SystemState_t systemState = SYSTEM_STANDBY;
uint32_t alarmCount = 0;
uint8_t lastSensorMask = 0;

/* ===================== FUNCTION PROTOTYPES ===================== */

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);

void LED_All_Off(void);
void Red_LED_On(void);
void Yellow_LED_On(void);
void Green_LED_On(void);
void Red_LED_Blink(uint8_t times, uint16_t delayMs);
void LED_SelfTest(void);

void RGB_SetColor(uint8_t red, uint8_t green, uint8_t blue);
void RGB_Off(void);
void RGB_SelfTest(void);

void YL44_On(void);
void YL44_Off(void);
void YL44_Beep(uint8_t times, uint16_t onMs, uint16_t offMs);
void PassiveAlarmPattern(uint32_t frequencyHz, uint8_t flashes, uint16_t onMs, uint16_t offMs);
void PassiveSirenAlarmPattern(uint8_t cycles, uint16_t stepMs);

void AlarmModule_On(void);
void AlarmModule_Off(void);
void AlarmModule_Beep(uint8_t times, uint16_t onMs, uint16_t offMs);
void All_Active_Buzzers_Off(void);

void PassiveBuzzer_Start(uint32_t frequencyHz);
void PassiveBuzzer_Stop(void);
void PassiveBuzzer_Beep(uint32_t frequencyHz, uint8_t times, uint16_t onMs, uint16_t offMs);
void PassiveBuzzer_Siren(uint8_t cycles);

uint8_t Reed_IsActive(void);
uint8_t IR_Obstacle_IsActive(void);
uint8_t IR_Light_IsActive(void);
uint8_t ArmButton_IsPressed(void);
uint8_t SpareInput1_IsActive(void);
uint8_t SpareInput2_IsActive(void);
uint8_t ReadSensorMask(void);

void SpareOutput1_Set(uint8_t state);
void SpareOutput2_Set(uint8_t state);
void System_StandbyMode(void);
void System_ArmingCountdown(void);
void System_ArmedMode(void);

void OLED_Command(uint8_t cmd);
void OLED_Init(void);
void OLED_Fill(uint8_t color);
void OLED_Update(void);
void OLED_SetCursor(uint8_t x, uint8_t y);
void OLED_Putc(char c);
void OLED_Puts(const char *str);
void OLED_Show4Lines(const char *line1, const char *line2, const char *line3, const char *line4);
void OLED_ShowAlarmCount(const char *line1, const char *line2, const char *line3);
void OLED_TestScreen(void);

void Error_Handler(void);

/* ===================== OLED VARIABLES ===================== */

static uint8_t OLED_Buffer[OLED_WIDTH * OLED_PAGES];
static uint8_t OLED_CurrentX = 0;
static uint8_t OLED_CurrentY = 0;

/* ===================== COMPACT 5x7 FONT ===================== */
/* This table supports characters used by this project: space, A-Z, 0-9, colon, plus. */

typedef struct
{
    char c;
    uint8_t data[5];
} FontChar_t;

static const FontChar_t FontTable[] = {
    {' ', {0x00,0x00,0x00,0x00,0x00}},
    {'+', {0x08,0x08,0x3E,0x08,0x08}},
    {':', {0x00,0x36,0x36,0x00,0x00}},
    {'0', {0x3E,0x51,0x49,0x45,0x3E}},
    {'1', {0x00,0x42,0x7F,0x40,0x00}},
    {'2', {0x42,0x61,0x51,0x49,0x46}},
    {'3', {0x21,0x41,0x45,0x4B,0x31}},
    {'4', {0x18,0x14,0x12,0x7F,0x10}},
    {'5', {0x27,0x45,0x45,0x45,0x39}},
    {'6', {0x3C,0x4A,0x49,0x49,0x30}},
    {'7', {0x01,0x71,0x09,0x05,0x03}},
    {'8', {0x36,0x49,0x49,0x49,0x36}},
    {'9', {0x06,0x49,0x49,0x29,0x1E}},
    {'A', {0x7E,0x11,0x11,0x11,0x7E}},
    {'B', {0x7F,0x49,0x49,0x49,0x36}},
    {'C', {0x3E,0x41,0x41,0x41,0x22}},
    {'D', {0x7F,0x41,0x41,0x22,0x1C}},
    {'E', {0x7F,0x49,0x49,0x49,0x41}},
    {'F', {0x7F,0x09,0x09,0x09,0x01}},
    {'G', {0x3E,0x41,0x49,0x49,0x7A}},
    {'H', {0x7F,0x08,0x08,0x08,0x7F}},
    {'I', {0x00,0x41,0x7F,0x41,0x00}},
    {'J', {0x20,0x40,0x41,0x3F,0x01}},
    {'K', {0x7F,0x08,0x14,0x22,0x41}},
    {'L', {0x7F,0x40,0x40,0x40,0x40}},
    {'M', {0x7F,0x02,0x0C,0x02,0x7F}},
    {'N', {0x7F,0x04,0x08,0x10,0x7F}},
    {'O', {0x3E,0x41,0x41,0x41,0x3E}},
    {'P', {0x7F,0x09,0x09,0x09,0x06}},
    {'Q', {0x3E,0x41,0x51,0x21,0x5E}},
    {'R', {0x7F,0x09,0x19,0x29,0x46}},
    {'S', {0x46,0x49,0x49,0x49,0x31}},
    {'T', {0x01,0x01,0x7F,0x01,0x01}},
    {'U', {0x3F,0x40,0x40,0x40,0x3F}},
    {'V', {0x1F,0x20,0x40,0x20,0x1F}},
    {'W', {0x7F,0x20,0x18,0x20,0x7F}},
    {'X', {0x63,0x14,0x08,0x14,0x63}},
    {'Y', {0x07,0x08,0x70,0x08,0x07}},
    {'Z', {0x61,0x51,0x49,0x45,0x43}}
};

static const uint8_t *Font_GetChar(char c)
{
    uint16_t i;
    static const uint8_t unknown[5] = {0x00,0x00,0x00,0x00,0x00};

    if (c >= 'a' && c <= 'z')
    {
        c = c - 32;
    }

    for (i = 0; i < (sizeof(FontTable) / sizeof(FontTable[0])); i++)
    {
        if (FontTable[i].c == c)
        {
            return FontTable[i].data;
        }
    }

    return unknown;
}

/* ===================== MAIN PROGRAM ===================== */

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_I2C1_Init();
    MX_TIM1_Init();
    MX_TIM2_Init();

    LED_All_Off();
    RGB_Off();
    All_Active_Buzzers_Off();
    PassiveBuzzer_Stop();
    SpareOutput1_Set(0);
    SpareOutput2_Set(0);

    HAL_Delay(100);

    /* OLED connection check. A blinking green LED means OLED was not found. */
    if (HAL_I2C_IsDeviceReady(&hi2c1, OLED_ADDR, 3, 100) != HAL_OK)
    {
        while (1)
        {
            HAL_GPIO_TogglePin(GPIOA, GREEN_LED_PIN);
            HAL_Delay(300);
        }
    }

    OLED_Init();
    OLED_TestScreen();

    /* Visual and sound startup self-test */
    LED_SelfTest();
    RGB_SelfTest();

    OLED_Show4Lines("SYSTEM BOOT",
                    "OUTPUT TEST",
                    "PASSIVE BUZZER",
                    "PLEASE WAIT");

    /* All application sounds are generated by PA5 TIM2_CH1 PWM. */
    PassiveBuzzer_Beep(TONE_STARTUP_HZ, 1, 700, 150);

    All_Active_Buzzers_Off();
    PassiveBuzzer_Stop();
    RGB_Off();

    HAL_Delay(700);
    systemState = SYSTEM_STANDBY;

    while (1)
    {
        if (systemState == SYSTEM_STANDBY)
        {
            System_StandbyMode();
        }
        else if (systemState == SYSTEM_ARMING)
        {
            System_ArmingCountdown();
            systemState = SYSTEM_ARMED;
        }
        else
        {
            System_ArmedMode();
        }
    }
}

/* ===================== LED / RGB / SPARE OUTPUT FUNCTIONS ===================== */

void LED_All_Off(void)
{
    HAL_GPIO_WritePin(LED_PORT,
                      RED_LED_PIN | YELLOW_LED_PIN | GREEN_LED_PIN,
                      GPIO_PIN_RESET);
}

void Red_LED_On(void)
{
    HAL_GPIO_WritePin(LED_PORT, RED_LED_PIN, GPIO_PIN_SET);
}

void Yellow_LED_On(void)
{
    HAL_GPIO_WritePin(LED_PORT, YELLOW_LED_PIN, GPIO_PIN_SET);
}

void Green_LED_On(void)
{
    HAL_GPIO_WritePin(LED_PORT, GREEN_LED_PIN, GPIO_PIN_SET);
}

void Red_LED_Blink(uint8_t times, uint16_t delayMs)
{
    uint8_t i;

    for (i = 0; i < times; i++)
    {
        HAL_GPIO_WritePin(LED_PORT, RED_LED_PIN, GPIO_PIN_SET);
        HAL_Delay(delayMs);
        HAL_GPIO_WritePin(LED_PORT, RED_LED_PIN, GPIO_PIN_RESET);
        HAL_Delay(delayMs);
    }
}

void LED_SelfTest(void)
{
    LED_All_Off();

    Red_LED_On();
    HAL_Delay(200);
    LED_All_Off();

    Yellow_LED_On();
    HAL_Delay(200);
    LED_All_Off();

    Green_LED_On();
    HAL_Delay(200);
    LED_All_Off();
}

void RGB_SetColor(uint8_t red, uint8_t green, uint8_t blue)
{
    uint32_t redPulse;
    uint32_t greenPulse;
    uint32_t bluePulse;

    redPulse   = ((uint32_t)red   * RGB_PWM_MAX) / 255U;
    greenPulse = ((uint32_t)green * RGB_PWM_MAX) / 255U;
    bluePulse  = ((uint32_t)blue  * RGB_PWM_MAX) / 255U;

#if !RGB_USING_NPN_DRIVERS
    /* Direct common-anode connection is active LOW. */
    redPulse   = RGB_PWM_MAX - redPulse;
    greenPulse = RGB_PWM_MAX - greenPulse;
    bluePulse  = RGB_PWM_MAX - bluePulse;
#endif

    __HAL_TIM_SET_COMPARE(&htim1, RGB_RED_CHANNEL, redPulse);
    __HAL_TIM_SET_COMPARE(&htim1, RGB_GREEN_CHANNEL, greenPulse);
    __HAL_TIM_SET_COMPARE(&htim1, RGB_BLUE_CHANNEL, bluePulse);
}

void RGB_Off(void)
{
    RGB_SetColor(0, 0, 0);
}

void RGB_SelfTest(void)
{
    RGB_SetColor(255, 0, 0);
    HAL_Delay(250);
    RGB_SetColor(0, 255, 0);
    HAL_Delay(250);
    RGB_SetColor(0, 0, 255);
    HAL_Delay(250);
    RGB_SetColor(255, 255, 255);
    HAL_Delay(250);
    RGB_Off();
}

void SpareOutput1_Set(uint8_t state)
{
    HAL_GPIO_WritePin(SPARE_OUTPUT_1_PORT,
                      SPARE_OUTPUT_1_PIN,
                      state ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void SpareOutput2_Set(uint8_t state)
{
    HAL_GPIO_WritePin(SPARE_OUTPUT_2_PORT,
                      SPARE_OUTPUT_2_PIN,
                      state ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* ===================== RESERVED ACTIVE-BUZZER OUTPUT FUNCTIONS ===================== */

static void DigitalModule_Write(GPIO_TypeDef *port,
                                uint16_t pin,
                                uint8_t on,
                                uint8_t activeLow)
{
    GPIO_PinState state;

    if (activeLow)
    {
        state = on ? GPIO_PIN_RESET : GPIO_PIN_SET;
    }
    else
    {
        state = on ? GPIO_PIN_SET : GPIO_PIN_RESET;
    }

    HAL_GPIO_WritePin(port, pin, state);
}

void YL44_On(void)
{
    DigitalModule_Write(YL44_BUZZER_PORT, YL44_BUZZER_PIN, 1, YL44_ACTIVE_LOW);
}

void YL44_Off(void)
{
    DigitalModule_Write(YL44_BUZZER_PORT, YL44_BUZZER_PIN, 0, YL44_ACTIVE_LOW);
}

void YL44_Beep(uint8_t times, uint16_t onMs, uint16_t offMs)
{
    uint8_t i;

    for (i = 0; i < times; i++)
    {
        YL44_On();
        HAL_Delay(onMs);
        YL44_Off();
        HAL_Delay(offMs);
    }
}

/* Red LED blinks while PA5 generates a continuous PWM alarm tone. */
void PassiveAlarmPattern(uint32_t frequencyHz,
                         uint8_t flashes,
                         uint16_t onMs,
                         uint16_t offMs)
{
    uint8_t i;

    /* PA3 and PA6 remain silent. */
    All_Active_Buzzers_Off();
    HAL_GPIO_WritePin(LED_PORT,
                      YELLOW_LED_PIN | GREEN_LED_PIN,
                      GPIO_PIN_RESET);

    /* Keep the PWM tone running while only the red LED blinks. */
    PassiveBuzzer_Start(frequencyHz);

    for (i = 0; i < flashes; i++)
    {
        HAL_GPIO_WritePin(LED_PORT, RED_LED_PIN, GPIO_PIN_SET);
        HAL_Delay(onMs);

        HAL_GPIO_WritePin(LED_PORT, RED_LED_PIN, GPIO_PIN_RESET);
        HAL_Delay(offMs);
    }

    PassiveBuzzer_Stop();
}

/* Alternating-frequency siren for two or more active sensors. */
void PassiveSirenAlarmPattern(uint8_t cycles, uint16_t stepMs)
{
    uint8_t i;

    All_Active_Buzzers_Off();
    HAL_GPIO_WritePin(LED_PORT,
                      YELLOW_LED_PIN | GREEN_LED_PIN,
                      GPIO_PIN_RESET);

    for (i = 0; i < cycles; i++)
    {
        HAL_GPIO_WritePin(LED_PORT, RED_LED_PIN, GPIO_PIN_SET);
        PassiveBuzzer_Start(TONE_MULTI_LOW_HZ);
        HAL_Delay(stepMs);

        HAL_GPIO_WritePin(LED_PORT, RED_LED_PIN, GPIO_PIN_RESET);
        PassiveBuzzer_Start(TONE_MULTI_HIGH_HZ);
        HAL_Delay(stepMs);
    }

    PassiveBuzzer_Stop();
}

void AlarmModule_On(void)
{
    DigitalModule_Write(ALARM_MODULE_PORT,
                        ALARM_MODULE_PIN,
                        1,
                        ALARM_MODULE_ACTIVE_LOW);
}

void AlarmModule_Off(void)
{
    DigitalModule_Write(ALARM_MODULE_PORT,
                        ALARM_MODULE_PIN,
                        0,
                        ALARM_MODULE_ACTIVE_LOW);
}

void AlarmModule_Beep(uint8_t times, uint16_t onMs, uint16_t offMs)
{
    uint8_t i;

    for (i = 0; i < times; i++)
    {
        AlarmModule_On();
        HAL_Delay(onMs);
        AlarmModule_Off();
        HAL_Delay(offMs);
    }
}

void All_Active_Buzzers_Off(void)
{
    YL44_Off();
    AlarmModule_Off();
}

/* ===================== MAIN PASSIVE-BUZZER PWM FUNCTIONS ===================== */

void PassiveBuzzer_Start(uint32_t frequencyHz)
{
    uint32_t period;

    if (frequencyHz < 100)
    {
        frequencyHz = 100;
    }

    if (frequencyHz > 10000)
    {
        frequencyHz = 10000;
    }

    period = PWM_TIMER_TICK_HZ / frequencyHz;

    if (period < 2)
    {
        period = 2;
    }

    HAL_TIM_PWM_Stop(&htim2, PASSIVE_BUZZER_CHANNEL);

    __HAL_TIM_SET_AUTORELOAD(&htim2, period - 1);
    __HAL_TIM_SET_COMPARE(&htim2, PASSIVE_BUZZER_CHANNEL, period / 2);
    __HAL_TIM_SET_COUNTER(&htim2, 0);

    HAL_TIM_PWM_Start(&htim2, PASSIVE_BUZZER_CHANNEL);
}

void PassiveBuzzer_Stop(void)
{
    HAL_TIM_PWM_Stop(&htim2, PASSIVE_BUZZER_CHANNEL);
    HAL_GPIO_WritePin(PASSIVE_BUZZER_PORT, PASSIVE_BUZZER_PIN, GPIO_PIN_RESET);
}

void PassiveBuzzer_Beep(uint32_t frequencyHz, uint8_t times, uint16_t onMs, uint16_t offMs)
{
    uint8_t i;

    for (i = 0; i < times; i++)
    {
        PassiveBuzzer_Start(frequencyHz);
        HAL_Delay(onMs);
        PassiveBuzzer_Stop();
        HAL_Delay(offMs);
    }
}

void PassiveBuzzer_Siren(uint8_t cycles)
{
    uint8_t i;

    for (i = 0; i < cycles; i++)
    {
        PassiveBuzzer_Start(1000);
        HAL_Delay(120);
        PassiveBuzzer_Start(1800);
        HAL_Delay(120);
    }

    PassiveBuzzer_Stop();
}

/* ===================== INPUT FUNCTIONS ===================== */

static uint8_t Input_IsActive(uint16_t pin, GPIO_PinState activeState)
{
    if (HAL_GPIO_ReadPin(INPUT_PORT, pin) == activeState)
    {
        HAL_Delay(DEBOUNCE_DELAY_MS);

        if (HAL_GPIO_ReadPin(INPUT_PORT, pin) == activeState)
        {
            return 1;
        }
    }

    return 0;
}

uint8_t Reed_IsActive(void)
{
    return Input_IsActive(REED_PIN, REED_ACTIVE_STATE);
}

uint8_t IR_Obstacle_IsActive(void)
{
    return Input_IsActive(IR_OBSTACLE_PIN, IR_OBSTACLE_ACTIVE_STATE);
}

uint8_t IR_Light_IsActive(void)
{
    return Input_IsActive(IR_LIGHT_PIN, IR_LIGHT_ACTIVE_STATE);
}

uint8_t ArmButton_IsPressed(void)
{
    return Input_IsActive(ARM_BUTTON_PIN, ARM_BUTTON_ACTIVE_STATE);
}

uint8_t SpareInput1_IsActive(void)
{
    return Input_IsActive(SPARE_INPUT_1_PIN, SPARE_INPUT_1_ACTIVE_STATE);
}

uint8_t SpareInput2_IsActive(void)
{
    return Input_IsActive(SPARE_INPUT_2_PIN, SPARE_INPUT_2_ACTIVE_STATE);
}

uint8_t ReadSensorMask(void)
{
    uint8_t mask = 0;

    if (Reed_IsActive())
    {
        mask |= SENSOR_REED_MASK;
    }

    if (IR_Obstacle_IsActive())
    {
        mask |= SENSOR_IR_OBSTACLE_MASK;
    }

    if (IR_Light_IsActive())
    {
        mask |= SENSOR_IR_LIGHT_MASK;
    }

    return mask;
}

/* ===================== SYSTEM MODE FUNCTIONS ===================== */

void System_StandbyMode(void)
{
    uint32_t previousBlinkTime = 0;

    OLED_Show4Lines("SYSTEM STANDBY",
                    "PRESS ARM BTN",
                    "PB9 TO START",
                    "SENSORS PAUSED");

    All_Active_Buzzers_Off();
    PassiveBuzzer_Stop();
    LED_All_Off();
    RGB_SetColor(0, 0, 255);   /* Blue = standby */

    while (systemState == SYSTEM_STANDBY)
    {
        if ((HAL_GetTick() - previousBlinkTime) >= 300U)
        {
            previousBlinkTime = HAL_GetTick();
            HAL_GPIO_TogglePin(LED_PORT, YELLOW_LED_PIN);
        }

        if (HAL_GPIO_ReadPin(INPUT_PORT, ARM_BUTTON_PIN) == ARM_BUTTON_ACTIVE_STATE)
        {
            HAL_Delay(DEBOUNCE_DELAY_MS);

            if (HAL_GPIO_ReadPin(INPUT_PORT, ARM_BUTTON_PIN) == ARM_BUTTON_ACTIVE_STATE)
            {
                OLED_Show4Lines("BUTTON PRESSED",
                                "ARM REQUEST",
                                "RELEASE BUTTON",
                                "PLEASE WAIT");

                while (HAL_GPIO_ReadPin(INPUT_PORT, ARM_BUTTON_PIN) == ARM_BUTTON_ACTIVE_STATE)
                {
                    HAL_Delay(10);
                }

                HAL_Delay(DEBOUNCE_DELAY_MS);
                HAL_GPIO_WritePin(LED_PORT, YELLOW_LED_PIN, GPIO_PIN_RESET);
                systemState = SYSTEM_ARMING;
                return;
            }
        }

        /* Spare inputs are available even in standby. */
        SpareOutput1_Set(SpareInput1_IsActive());
        SpareOutput2_Set(SpareInput2_IsActive());
        HAL_Delay(5);
    }
}

void System_ArmingCountdown(void)
{
    int8_t count;

    LED_All_Off();
    Yellow_LED_On();
    RGB_SetColor(255, 255, 0);   /* Yellow */
    All_Active_Buzzers_Off();

    for (count = 5; count >= 1; count--)
    {
        if (count == 5)
        {
            OLED_Show4Lines("ARMING SYSTEM", "COUNTDOWN: 5", "LEAVE AREA", "SENSORS SOON");
        }
        else if (count == 4)
        {
            OLED_Show4Lines("ARMING SYSTEM", "COUNTDOWN: 4", "LEAVE AREA", "SENSORS SOON");
        }
        else if (count == 3)
        {
            OLED_Show4Lines("ARMING SYSTEM", "COUNTDOWN: 3", "LEAVE AREA", "SENSORS SOON");
        }
        else if (count == 2)
        {
            OLED_Show4Lines("ARMING SYSTEM", "COUNTDOWN: 2", "LEAVE AREA", "SENSORS SOON");
        }
        else
        {
            OLED_Show4Lines("ARMING SYSTEM", "COUNTDOWN: 1", "LEAVE AREA", "SENSORS SOON");
        }

        PassiveBuzzer_Beep(TONE_ARMING_HZ, 1, 300, 50);
        HAL_Delay(650);
    }

    LED_All_Off();
    Green_LED_On();
    RGB_SetColor(0, 255, 0);

    OLED_Show4Lines("SYSTEM ARMED",
                    "3 SENSORS ON",
                    "IR IR REED",
                    "GREEN NORMAL");

    PassiveBuzzer_Beep(TONE_ARMED_HZ, 2, 250, 150);

    lastSensorMask = 0;
    HAL_Delay(700);
}

void System_ArmedMode(void)
{
    uint8_t sensorMask;

    while (systemState == SYSTEM_ARMED)
    {
        /* PB9 ARM button is also used to disarm. */
        if (ArmButton_IsPressed())
        {
            while (ArmButton_IsPressed())
            {
                HAL_Delay(50);
            }

            All_Active_Buzzers_Off();
            PassiveBuzzer_Stop();
            LED_All_Off();
            RGB_SetColor(0, 0, 255);

            OLED_Show4Lines("SYSTEM DISARMED",
                            "RETURNING TO",
                            "STANDBY MODE",
                            "ALARMS OFF");

            PassiveBuzzer_Beep(TONE_DISARM_HZ, 1, 500, 100);

            HAL_Delay(700);
            systemState = SYSTEM_STANDBY;
            return;
        }

        sensorMask = ReadSensorMask();

        /* Count only a new or changed alarm condition, not every loop. */
        if ((sensorMask != 0U) && (sensorMask != lastSensorMask))
        {
            alarmCount++;
        }
        lastSensorMask = sensorMask;

        if (sensorMask == 0U)
        {
            LED_All_Off();
            Green_LED_On();
            RGB_SetColor(0, 255, 0);

            All_Active_Buzzers_Off();
            PassiveBuzzer_Stop();

            OLED_ShowAlarmCount("SYSTEM ARMED",
                                "STATUS NORMAL",
                                "3 SENSORS OK");

            HAL_Delay(250);
        }
        else if (sensorMask == SENSOR_IR_OBSTACLE_MASK)
        {
            LED_All_Off();
            RGB_SetColor(255, 255, 0);   /* Yellow */

            OLED_ShowAlarmCount("WARNING",
                                "OBSTACLE FOUND",
                                "IR MODULE PB1");

            /* Slow single warning pulse, repeated while active. */
            PassiveAlarmPattern(TONE_IR_OBSTACLE_HZ, 1, 350, 300);
        }
        else if (sensorMask == SENSOR_IR_LIGHT_MASK)
        {
            LED_All_Off();
            RGB_SetColor(0, 0, 255);     /* Blue */

            OLED_ShowAlarmCount("IR LIGHT ALERT",
                                "LIGHT DETECTED",
                                "IR MODULE PB8");

            /* Two short warning pulses, repeated while active. */
            PassiveAlarmPattern(TONE_IR_LIGHT_HZ, 2, 250, 160);
            HAL_Delay(300);
        }
        else if (sensorMask == SENSOR_REED_MASK)
        {
            LED_All_Off();
            RGB_SetColor(255, 0, 0);     /* Red */

            OLED_ShowAlarmCount("DOOR ALARM",
                                "DOOR OPEN",
                                "MAGNET NOT FOUND");

            /* Strong door alarm pattern, repeated while door is open. */
            PassiveAlarmPattern(TONE_DOOR_ALARM_HZ, 3, 300, 150);
        }
        else
        {
            /* Two or three sensors active = highest alarm level. */
            LED_All_Off();
            RGB_SetColor(255, 0, 255);   /* Magenta */

            OLED_ShowAlarmCount("SECURITY ALERT",
                                "MULTI SENSOR",
                                "PWM SIREN PA5");

            /* Fast red flashing with an alternating PA5 PWM siren. */
            PassiveSirenAlarmPattern(6, 140);
        }

        /* Spare inputs do not affect the alarm logic. For testing,
           PB10 mirrors to PA4 and PB12 mirrors to PA7. */
        SpareOutput1_Set(SpareInput1_IsActive());
        SpareOutput2_Set(SpareInput2_IsActive());
    }
}

/* ===================== OLED FUNCTIONS ===================== */

void OLED_Command(uint8_t cmd)
{
    uint8_t data[2];

    data[0] = 0x00;
    data[1] = cmd;

    HAL_I2C_Master_Transmit(&hi2c1, OLED_ADDR, data, 2, 100);
}

void OLED_Init(void)
{
    HAL_Delay(100);

    OLED_Command(0xAE);
    OLED_Command(0xD5); OLED_Command(0x80);
    OLED_Command(0xA8); OLED_Command(0x3F);
    OLED_Command(0xD3); OLED_Command(0x00);
    OLED_Command(0x40);
    OLED_Command(0xAD); OLED_Command(0x8B);
    OLED_Command(0xA1);
    OLED_Command(0xC8);
    OLED_Command(0xDA); OLED_Command(0x12);
    OLED_Command(0x81); OLED_Command(0xFF);
    OLED_Command(0xD9); OLED_Command(0x1F);
    OLED_Command(0xDB); OLED_Command(0x40);
    OLED_Command(0xA4);
    OLED_Command(0xA6);
    OLED_Command(0xAF);

    OLED_Fill(0);
    OLED_Update();
}

void OLED_Fill(uint8_t color)
{
    uint16_t i;

    for (i = 0; i < sizeof(OLED_Buffer); i++)
    {
        OLED_Buffer[i] = color ? 0xFF : 0x00;
    }
}

void OLED_Update(void)
{
    uint8_t page;
    uint8_t x;
    uint8_t i;
    uint8_t packet[17];

    for (page = 0; page < OLED_PAGES; page++)
    {
        OLED_Command(0xB0 + page);
        OLED_Command(0x00 + (OLED_COLUMN_OFFSET & 0x0F));
        OLED_Command(0x10 + ((OLED_COLUMN_OFFSET >> 4) & 0x0F));

        for (x = 0; x < OLED_WIDTH; x += 16)
        {
            packet[0] = 0x40;

            for (i = 0; i < 16; i++)
            {
                packet[i + 1] = OLED_Buffer[(page * OLED_WIDTH) + x + i];
            }

            HAL_I2C_Master_Transmit(&hi2c1, OLED_ADDR, packet, 17, 100);
        }
    }
}

void OLED_SetCursor(uint8_t x, uint8_t y)
{
    OLED_CurrentX = x;
    OLED_CurrentY = y;
}

void OLED_Putc(char c)
{
    uint8_t i;
    uint16_t index;
    const uint8_t *fontData;

    fontData = Font_GetChar(c);

    if ((OLED_CurrentX + 6) >= OLED_WIDTH)
    {
        OLED_CurrentX = 0;
        OLED_CurrentY += 8;
    }

    if ((OLED_CurrentY + 8) >= OLED_HEIGHT)
    {
        return;
    }

    for (i = 0; i < 5; i++)
    {
        index = OLED_CurrentX + ((OLED_CurrentY / 8) * OLED_WIDTH);

        if (index < sizeof(OLED_Buffer))
        {
            OLED_Buffer[index] = fontData[i];
        }

        OLED_CurrentX++;
    }

    index = OLED_CurrentX + ((OLED_CurrentY / 8) * OLED_WIDTH);

    if (index < sizeof(OLED_Buffer))
    {
        OLED_Buffer[index] = 0x00;
    }

    OLED_CurrentX++;
}

void OLED_Puts(const char *str)
{
    while (*str)
    {
        OLED_Putc(*str);
        str++;
    }
}

void OLED_Show4Lines(const char *line1, const char *line2, const char *line3, const char *line4)
{
    OLED_Fill(0);

    OLED_SetCursor(0, 0);
    OLED_Puts(line1);

    OLED_SetCursor(0, 16);
    OLED_Puts(line2);

    OLED_SetCursor(0, 32);
    OLED_Puts(line3);

    OLED_SetCursor(0, 48);
    OLED_Puts(line4);

    OLED_Update();
}

void OLED_ShowAlarmCount(const char *line1, const char *line2, const char *line3)
{
    char countText[16];

    OLED_Fill(0);

    OLED_SetCursor(0, 0);
    OLED_Puts(line1);

    OLED_SetCursor(0, 16);
    OLED_Puts(line2);

    OLED_SetCursor(0, 32);
    OLED_Puts(line3);

    countText[0] = 'C';
    countText[1] = 'O';
    countText[2] = 'U';
    countText[3] = 'N';
    countText[4] = 'T';
    countText[5] = ':';
    countText[6] = ' ';
    countText[7] = (char)('0' + ((alarmCount / 100) % 10));
    countText[8] = (char)('0' + ((alarmCount / 10) % 10));
    countText[9] = (char)('0' + (alarmCount % 10));
    countText[10] = '\0';

    OLED_SetCursor(0, 48);
    OLED_Puts(countText);

    OLED_Update();
}

void OLED_TestScreen(void)
{
    OLED_Show4Lines("STM32F411CEU6",
                    "SECURITY SYSTEM",
                    "3 SENSOR 3 BUZZ",
                    "RGB PWM 4 SPARE");
}

/* ===================== I2C1 INITIALIZATION ===================== */

static void MX_I2C1_Init(void)
{
    __HAL_RCC_I2C1_CLK_ENABLE();

    hi2c1.Instance = I2C1;
    hi2c1.Init.ClockSpeed = I2C_SPEED_HZ;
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
}

/* ===================== TIM1 RGB PWM INITIALIZATION ===================== */

static void MX_TIM1_Init(void)
{
    TIM_OC_InitTypeDef sConfigOC = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

    __HAL_RCC_TIM1_CLK_ENABLE();

    /* 16 MHz / (15 + 1) / (999 + 1) = 1 kHz PWM. */
    htim1.Instance = TIM1;
    htim1.Init.Prescaler = 15;
    htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim1.Init.Period = RGB_PWM_MAX;
    htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
    {
        Error_Handler();
    }

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;

    if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
    {
        Error_Handler();
    }

    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 0;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
    sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;

    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, RGB_RED_CHANNEL) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, RGB_GREEN_CHANNEL) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, RGB_BLUE_CHANNEL) != HAL_OK)
    {
        Error_Handler();
    }

    sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
    sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
    sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
    sBreakDeadTimeConfig.DeadTime = 0;
    sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
    sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
    sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;

    if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_TIM_PWM_Start(&htim1, RGB_RED_CHANNEL) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_TIM_PWM_Start(&htim1, RGB_GREEN_CHANNEL) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_TIM_PWM_Start(&htim1, RGB_BLUE_CHANNEL) != HAL_OK)
    {
        Error_Handler();
    }

    RGB_Off();
}

/* ===================== TIM2 PWM INITIALIZATION ===================== */

static void MX_TIM2_Init(void)
{
    TIM_OC_InitTypeDef sConfigOC = {0};

    __HAL_RCC_TIM2_CLK_ENABLE();

    htim2.Instance = TIM2;

    /* HSI system clock = 16 MHz.
       Prescaler 16-1 gives timer tick = 1 MHz.
       PWM frequency is changed later by updating ARR in PassiveBuzzer_Start(). */
    htim2.Init.Prescaler = 16 - 1;
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 1000 - 1;
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
    {
        Error_Handler();
    }

    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 500;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

    if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, PASSIVE_BUZZER_CHANNEL) != HAL_OK)
    {
        Error_Handler();
    }

    PassiveBuzzer_Stop();
}

/* ===================== GPIO INITIALIZATION ===================== */

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* Preload safe output levels before enabling output mode. */
    HAL_GPIO_WritePin(GPIOA,
                      RED_LED_PIN |
                      YELLOW_LED_PIN |
                      GREEN_LED_PIN |
                      SPARE_OUTPUT_1_PIN |
                      SPARE_OUTPUT_2_PIN,
                      GPIO_PIN_RESET);

    /* PA3 and PA6 are reserved active-LOW outputs, so HIGH means OFF. */
    HAL_GPIO_WritePin(GPIOA,
                      YL44_BUZZER_PIN | ALARM_MODULE_PIN,
                      GPIO_PIN_SET);

    /* PA0-PA4, PA6 and PA7 are normal push-pull outputs. */
    GPIO_InitStruct.Pin = RED_LED_PIN |
                          YELLOW_LED_PIN |
                          GREEN_LED_PIN |
                          YL44_BUZZER_PIN |
                          SPARE_OUTPUT_1_PIN |
                          ALARM_MODULE_PIN |
                          SPARE_OUTPUT_2_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PA5 = TIM2_CH1 passive buzzer PWM. */
    GPIO_InitStruct.Pin = PASSIVE_BUZZER_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PA8/PA9/PA10 = TIM1 CH1/CH2/CH3 RGB PWM. */
    GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PB0 reed, PB1 IR obstacle, PB8 IR light, PB9 ARM button,
       PB10 spare input 1 and PB12 spare input 2. */
    GPIO_InitStruct.Pin = REED_PIN |
                          IR_OBSTACLE_PIN |
                          IR_LIGHT_PIN |
                          ARM_BUTTON_PIN |
                          SPARE_INPUT_1_PIN |
                          SPARE_INPUT_2_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* PB6/PB7 = I2C1 OLED. */
    GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

/* ===================== SYSTEM CLOCK INITIALIZATION ===================== */

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();

    /* Simple stable HSI 16 MHz clock */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK |
                                  RCC_CLOCKTYPE_SYSCLK |
                                  RCC_CLOCKTYPE_PCLK1 |
                                  RCC_CLOCKTYPE_PCLK2;

    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
    {
        Error_Handler();
    }
}

/* ===================== ERROR HANDLER ===================== */

void Error_Handler(void)
{
    volatile uint32_t delay;

    PassiveBuzzer_Stop();
    All_Active_Buzzers_Off();
    RGB_Off();

    while (1)
    {
        HAL_GPIO_TogglePin(GPIOA, RED_LED_PIN);

        /* Busy-wait is used because an error may occur before SysTick is usable. */
        for (delay = 0; delay < 800000UL; delay++)
        {
            __NOP();
        }
    }
}
