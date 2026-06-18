# STM32F411CEU6 Smart Security Alarm System

A multi-sensor embedded security system developed for the SKEE3223 / SEEE3223 Microprocessor assignment using the STM32F411CEU6 BlackPill.

## Main Features

- ARM/DISARM control using PB9
- Reed-switch door monitoring on PB0
- IR obstacle detection on PB1
- MH Sensor Series digital input on PB8
- 1.3-inch I2C OLED on PB6/PB7
- Red, yellow and green status LEDs
- RGB status indication using TIM1 PWM on PA8/PA9/PA10
- Passive-buzzer tones using TIM2_CH1 on PA5
- Individual and multi-sensor alarm states
- Alarm-event counter
- Two spare inputs and two spare outputs

## Repository Contents

- `Core/Src/main.c` - complete application source code
- `STM32F411CEU6_Smart_Security_System.ioc` - STM32CubeMX configuration
- `docs/Pin_Map.txt` - final pin map
- `docs/Flowchart.png` - project flowchart
- `docs/Project_Report_Draft.docx` - report draft with screenshot/photo placeholders

## Important Input Logic

- PB0 reed switch: HIGH means door open / magnet absent
- PB1 IR obstacle sensor: LOW means detected
- PB8 MH sensor: LOW means active
- PB9 push button: LOW means pressed

## Build Environment

- STM32CubeMX
- Keil uVision / MDK-ARM
- STM32F4 HAL drivers
- HSI system clock: 16 MHz

## Author

Aidil Badrillah
