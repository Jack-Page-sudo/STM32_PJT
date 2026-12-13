# STM32 ADC-PWM Control System

## 1. 프로젝트 개요

STM32F103RB를 기반으로 아날로그 입력 신호를 취득하여 PWM 듀티를 제어하고, UART 및 SPI 통신을 통해 출력 정보와 운전 상태를 전달하는 임베디드 제어 시스템이다.

Proteus 시뮬레이션과 Nucleo-F103RB 실보드를 이용하여 시스템의 동작을 검증하였으며, Analog Discovery 2를 활용하여 신호 측정 및 디버깅을 수행하였다.

## 2. 개발 환경

- MCU: STM32F103RB
- Board: Nucleo-F103RB
- Simulation MCU: STM32F103C8
- IDE: Visual Studio Code
- Build Tool: PlatformIO
- Framework: STM32 HAL
- Configuration Tool: STM32CubeMX
- Simulation Tool: Proteus
- Measurement Tool: Analog Discovery 2 / WaveForms

## 3. 시스템 요구사양 및 설정값

| 항목 | 설정값 |
|---|---|
| SYSCLK | 72 MHz |
| HSE | 8 MHz |
| PLL | ×9 |
| APB1 | 36 MHz |
| APB2 | 72 MHz |
| ADC | ADC1 Channel 1, 12-bit |
| ADC Sampling | 1 kHz, 1 Channel |
| ADC Trigger | TIM3 TRGO |
| TIM3 PSC | 71 |
| TIM3 ARR | 999 |
| PWM | TIM2 Channel 1 |
| PWM Frequency | 20 kHz |
| TIM2 PSC | 0 |
| TIM2 ARR | 3599 |
| PWM Duty | 0~100% |
| UART | USART2, 115200 bps, 8N1 |
| GPIO | RUN / STOP 제어 |
| SPI | SPI1 Master, TX Only |
| SPI Clock | 562.5 kHz |
| SPI Mode | Mode 0, MSB First, 8-bit |
| UART / SPI 전송 주기 | 100 ms |

필수 주변장치인 ADC, PWM, UART와 선택 주변장치인 GPIO, SPI를 포함하여 총 5종의 주변장치를 사용하였다.

## 4. 시스템 동작

1. ADC를 통해 0~3.3 V 범위의 아날로그 입력을 1 ms 주기로 취득한다.
2. 12-bit ADC 데이터를 PWM CCR 값으로 변환한다.
3. GPIO가 RUN 상태이면 입력값에 비례하여 PWM 듀티를 제어한다.
4. GPIO가 STOP 상태이면 PWM 출력을 0%로 제어한다.
5. UART를 통해 CCR, Duty 및 예상 평균 출력전압을 전송한다.
6. SPI를 통해 RUN 또는 STOP 상태를 100 ms 주기로 전송한다.

## 5. 핀 매핑

| 기능 | Nucleo-F103RB | Proteus-F103C8 |
|---|---|---|
| ADC Input | PA1 | PA1 |
| PWM Output | PA0 | PA0 |
| UART TX | PA2 | PA2 |
| ADC Timing Check | PB0 | PB0 |
| GPIO RUN/STOP | PC7 | PB12 |
| SPI SCK | PA5 | PA5 |
| SPI MOSI | PA7 | PA7 |
| SPI CS | PB6 | PB6 |

STM32F103C8의 패키지 핀 제한으로 인해 RUN/STOP 입력 핀을 PC7에서 PB12로 변경하였으며, 조건부 컴파일을 적용하여 하나의 소스코드로 두 환경을 지원하도록 구성하였다.

## 6. 저장소 구성

- PJT/: STM32 소스코드 및 설정 파일
- Proteus/: Proteus 시뮬레이션 프로젝트
- WaveForms/: Analog Discovery 2 측정 환경 설정
- README.md: 프로젝트 설명
- .gitignore: Git 관리 제외 파일 설정

## 7. 빌드 방법

PJT 폴더를 PlatformIO 프로젝트로 열어 다음 환경에 맞게 빌드한다.

- 실보드: pio run -e nucleo_f103rb
- Proteus: pio run -e bluepill_f103c8

Proteus 시뮬레이션 실행 시 bluepill_f103c8 환경에서 생성된 firmware.elf 파일을 MCU의 Program File로 지정한다.

## 8. 시연 동영상

- YouTube URL: https://youtu.be/LFngszb_PL0
- 공개 방식: 전체 공개
- 영상 길이: 4분 58초

## 9. 최종 제출 버전

- Release Tag: v1.0-final