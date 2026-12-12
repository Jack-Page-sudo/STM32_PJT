
/* USER CODE BEGIN Header */
/*
 * ==========================================================
 * Project : ADC - PWM - UART - GPIO - SPI Control System
 * MCU     : STM32F103RB
 * Board   : Nucleo-F103RB
 * Library : STM32Cube HAL
 *
 * [시스템 동작]
 * 1. ADC 아날로그 입력 취득
 * 2. GPIO 운전 허가 신호 확인
 * 3. ADC 입력값 Scale 변환
 * 4. PWM 출력 Duty 제어
 * 5. UART로 PWM 출력값 전송
 * 6. SPI로 RUN / STOP 상태 전송
 *
 * [요구사항]
 * ADC  : 1 kHz / 12bit
 * PWM  : 20 kHz / 0~100%
 * UART : USART2 / 115200 bps / 8N1
 * GPIO : RUN / STOP
 * SPI  : SPI1 / Mode 0 / 562.5kHz
 *
 * [핀 배정]
 * PA0 : PWM Output      (A0)
 * PA1 : ADC Input       (A1)
 * PA2 : USART2 TX
 * PB0 : ADC Test        (A3)
 * PC7 : RUN / STOP      (D9)
 * PA5 : SPI1 SCK        (D13)
 * PA7 : SPI1 MOSI       (D11)
 * PB6 : SPI1 CS         (D10)
 *
 * [운전 조건]
 * GPIO 0 : STOP / PWM 0%
 * GPIO 1 : RUN  / ADC 비례 PWM 출력
 *
 * [SPI 송신]
 * GPIO 0 : "STOP"
 * GPIO 1 : "RUN"
 *
 * [미사용 기능]
 * I2C, DMA, IWDG, RTC
 * 내장 LED 별도 제어 미사용
 * ==========================================================
 */
/* USER CODE END Header */

#include "main.h"

/* USER CODE BEGIN Includes */
#include <stdio.h>
/* USER CODE END Includes */


/* ==========================================================
 * 주변장치 Handle 선언
 * ========================================================== */

ADC_HandleTypeDef hadc1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
UART_HandleTypeDef huart2;
SPI_HandleTypeDef hspi1;


/* USER CODE BEGIN PD */

/* ADC 입력 범위 : 12bit */
#define ADC_MIN             0U
#define ADC_MAX             4095U

/* ADC 기준 전압 : 3.3V */
#define ADC_REF_MV          3300U

/* PWM 출력 범위 */
#define PWM_MIN             0U
#define PWM_MAX             3600U

/* GPIO 운전 허가 입력 */
#ifdef PROTEUS_SIMULATION

    // Proteus STM32F103C8
    #define RUN_GPIO_PORT GPIOB
    #define RUN_GPIO_PIN  GPIO_PIN_12

#else

    // Nucleo STM32F103RB
    #define RUN_GPIO_PORT GPIOC
    #define RUN_GPIO_PIN  GPIO_PIN_7

#endif

/* SPI Chip Select 출력 */
#define SPI_CS_PORT         GPIOB
#define SPI_CS_PIN          GPIO_PIN_6

/* UART 전송 주기 : 100ms */
#define UART_PERIOD_MS      100U

/* SPI 전송 주기 : 100ms */
#define SPI_PERIOD_MS       100U

/* USER CODE END PD */


/* USER CODE BEGIN PV */

/* ADC 입력값 : 0~4095 */
static volatile uint32_t ADC_Input = 0;

/* Scale 변환 결과 : 0~3600 */
static volatile uint32_t Scale_Output = 0;

/* 실제 PWM 출력 지령값 : 0~3600 */
static volatile uint32_t PWM_Output = 0;

/* ADC 변환 완료 횟수 */
static volatile uint32_t ADC_Count = 0;

/* 운전 상태 : 0 = STOP, 1 = RUN */
static volatile uint8_t Run_Status = 0;

/* UART 전송 기준 시간 */
static uint32_t UART_PreviousTick = 0;

/* SPI 전송 기준 시간 */
static uint32_t SPI_PreviousTick = 0;

/* UART 송신 버퍼 */
static char UART_Buffer[160];

/* SPI 송신 성공 횟수 */
static volatile uint32_t SPI_Tx_Count = 0;

/* SPI 송신 실패 횟수 */
static volatile uint32_t SPI_Error_Count = 0;

/* SPI 최종 전송 결과 */
static volatile HAL_StatusTypeDef SPI_Result = HAL_ERROR;

/* USER CODE END PV */


/* ==========================================================
 * 함수 선언
 * ========================================================== */

void SystemClock_Config(void);

static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_SPI1_Init(void);

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);


/* USER CODE BEGIN PFP */

static uint32_t Scale_Convert(
    uint32_t Input,
    uint32_t Input_Min,
    uint32_t Input_Max,
    uint32_t Output_Min,
    uint32_t Output_Max
);

static void UART_Monitor(void);

static void SPI_Status_Transmit(void);

/* USER CODE END PFP */


/* ==========================================================
 * MAIN FUNCTION
 * ========================================================== */

int main(void)
{
    /* HAL Library 초기화 */
    HAL_Init();

    /* SYSCLK 72MHz 설정 */
    SystemClock_Config();

    /* 주변장치 초기화 */
    MX_GPIO_Init();
    MX_ADC1_Init();
    MX_TIM2_Init();
    MX_TIM3_Init();
    MX_USART2_UART_Init();
    MX_SPI1_Init();


    /* USER CODE BEGIN 2 */

    /* ------------------------------------------------------
     * ADC Calibration
     * ADC 내부 변환 오차 보정
     * ------------------------------------------------------ */

    if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK)
    {
        Error_Handler();
    }


    /* ------------------------------------------------------
     * PWM 출력 시작
     *
     * TIM2 Channel 1
     * PA0 / 20kHz
     * 초기 출력 0%
     * ------------------------------------------------------ */

    if (HAL_TIM_PWM_Start(
            &htim2,
            TIM_CHANNEL_1) != HAL_OK)
    {
        Error_Handler();
    }


    /* ------------------------------------------------------
     * ADC Interrupt 활성화
     * ------------------------------------------------------ */

    if (HAL_ADC_Start_IT(&hadc1) != HAL_OK)
    {
        Error_Handler();
    }


    /* ------------------------------------------------------
     * ADC Trigger Timer 시작
     *
     * TIM3 : 1ms마다 Update Event
     * ADC  : 1kHz Sampling
     * ------------------------------------------------------ */

    if (HAL_TIM_Base_Start(&htim3) != HAL_OK)
    {
        Error_Handler();
    }


    /* ------------------------------------------------------
     * UART 초기 메시지 전송
     * ------------------------------------------------------ */

    const char Start_Message[] =
        "\r\n"
        "========================================\r\n"
        " ADC-PWM-UART-GPIO-SPI CONTROL SYSTEM\r\n"
        "========================================\r\n"
        "SYSCLK       : 72 MHz\r\n"
        "ADC          : PA1 / 1 kHz\r\n"
        "PWM          : PA0 / 20 kHz\r\n"
        "UART         : USART2 / 115200 / 8N1\r\n"
        "UART MODE    : TX ONLY\r\n"
        "GPIO INPUT   : PC7 / RUN-STOP\r\n"
        "SPI          : SPI1 / 562.5 kHz\r\n"
        "SPI MODE     : MODE 0\r\n"
        "SPI SCK      : PA5\r\n"
        "SPI MOSI     : PA7\r\n"
        "SPI CS       : PB6\r\n"
        "========================================\r\n\r\n";

    HAL_UART_Transmit(
        &huart2,
        (uint8_t *)Start_Message,
        sizeof(Start_Message) - 1U,
        100
    );


    /* 통신 전송 기준 시간 초기화 */

    UART_PreviousTick = HAL_GetTick();

    SPI_PreviousTick = HAL_GetTick();

    /* USER CODE END 2 */


    /* USER CODE BEGIN WHILE */

    while (1)
    {
        /* USER CODE END WHILE */

        /* USER CODE BEGIN 3 */

        /*
         * ADC 취득 및 PWM 제어
         * -> ADC Interrupt에서 처리
         *
         * UART 및 SPI 통신
         * -> Main Loop에서 처리
         */

        SPI_Status_Transmit();

        UART_Monitor();
    }

    /* USER CODE END 3 */
}


/* USER CODE BEGIN 4 */

/* ==========================================================
 * SCALE CONVERSION FUNCTION
 *
 * 입력 범위를 원하는 출력 범위로 선형 변환
 *
 * Output =
 * (Input - Input_Min) x (Output_Max - Output_Min)
 * -----------------------------------------------
 *             (Input_Max - Input_Min)
 *
 * + Output_Min
 *
 * 정수 반올림 및 상하한 제한 적용
 * ========================================================== */

static uint32_t Scale_Convert(
    uint32_t Input,
    uint32_t Input_Min,
    uint32_t Input_Max,
    uint32_t Output_Min,
    uint32_t Output_Max)
{
    /* 잘못된 범위 설정 방지 */

    if ((Input_Max <= Input_Min) ||
        (Output_Max < Output_Min))
    {
        return Output_Min;
    }


    /* 입력 하한 제한 */

    if (Input <= Input_Min)
    {
        return Output_Min;
    }


    /* 입력 상한 제한 */

    if (Input >= Input_Max)
    {
        return Output_Max;
    }


    uint32_t Input_Range =
        Input_Max - Input_Min;

    uint32_t Output_Range =
        Output_Max - Output_Min;


    /* 64bit 연산으로 Overflow 방지 */

    uint64_t Numerator =
        (uint64_t)(Input - Input_Min)
        * Output_Range;


    /* 반올림 적용 */

    return (uint32_t)(
        (Numerator + Input_Range / 2U)
        / Input_Range
    ) + Output_Min;
}


/* ==========================================================
 * ADC CONVERSION COMPLETE CALLBACK
 *
 * 실행 주기 : 1ms
 *
 * 1. ADC 입력값 취득
 * 2. GPIO 운전 허가 신호 확인
 * 3. ADC 입력값 Scale 변환
 * 4. RUN / STOP에 따른 PWM 출력 결정
 * 5. PWM CCR 갱신
 * 6. ADC Sampling 확인용 GPIO Toggle
 * ========================================================== */

void HAL_ADC_ConvCpltCallback(
    ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        /* --------------------------------------------------
         * 1. ADC 입력값 취득
         *
         * 0~3.3V -> 0~4095
         * -------------------------------------------------- */

        ADC_Input = HAL_ADC_GetValue(hadc);


        /* --------------------------------------------------
         * 2. GPIO 운전 허가 신호 확인
         *
         * PC7 HIGH : RUN
         * PC7 LOW  : STOP
         * -------------------------------------------------- */

        Run_Status = (
            HAL_GPIO_ReadPin(
                RUN_GPIO_PORT,
                RUN_GPIO_PIN
            ) == GPIO_PIN_SET
        ) ? 1U : 0U;


        /* --------------------------------------------------
         * 3. ADC -> PWM Scale 변환
         *
         * Input  : 0~4095
         * Output : 0~3600
         *
         * 정지 상태에서도 Scale 연산은 계속 수행
         * -------------------------------------------------- */

        Scale_Output = Scale_Convert(
            ADC_Input,
            ADC_MIN,
            ADC_MAX,
            PWM_MIN,
            PWM_MAX
        );


        /* --------------------------------------------------
         * 4. RUN / STOP 조건에 따른 출력 제어
         * -------------------------------------------------- */

        if (Run_Status == 1U)
        {
            /* RUN : ADC 비례 출력 */

            PWM_Output = Scale_Output;
        }
        else
        {
            /* STOP : PWM 출력 강제 0% */

            PWM_Output = 0U;
        }


        /* --------------------------------------------------
         * 5. 실제 PWM 출력값 갱신
         *
         * 주파수 : 20kHz
         * Duty   : 0~100%
         * -------------------------------------------------- */

        __HAL_TIM_SET_COMPARE(
            &htim2,
            TIM_CHANNEL_1,
            PWM_Output
        );


        /* ADC 변환 횟수 증가 */

        ADC_Count++;


        /* --------------------------------------------------
         * 6. ADC Sampling 확인용 GPIO Toggle
         *
         * PB0 반전 간격 : 1ms
         * 사각파 주기   : 2ms
         * 사각파 주파수 : 500Hz
         * -------------------------------------------------- */

        HAL_GPIO_TogglePin(
            GPIOB,
            GPIO_PIN_0
        );
    }
}


/* ==========================================================
 * UART MONITOR FUNCTION
 *
 * 전송 주기 : 100ms
 * USART2 / PA2 / 115200 bps / 8N1
 *
 * 출력 데이터
 * - OUT CCR
 * - DUTY
 * - VAVG_EST
 * ========================================================== */

static void UART_Monitor(void)
{
    uint32_t CurrentTick = HAL_GetTick();


    /* UART 전송 주기 확인 */

    if ((CurrentTick - UART_PreviousTick)
        >= UART_PERIOD_MS)
    {
        UART_PreviousTick = CurrentTick;


        /* 현재 PWM 출력 지령값 복사 */

        uint32_t PWM_Value = PWM_Output;


        /* --------------------------------------------------
         * Duty 변환
         *
         * 0~3600 -> 0~1000
         *
         * 1000 = 100.0%
         *  500 =  50.0%
         * -------------------------------------------------- */

        uint32_t Duty_x10 = Scale_Convert(
            PWM_Value,
            PWM_MIN,
            PWM_MAX,
            0U,
            1000U
        );


        /* --------------------------------------------------
         * PWM 평균전압 계산
         *
         * Vavg = 3.3V x Duty
         *
         * 실제 측정값이 아닌 계산값
         * -------------------------------------------------- */

        uint32_t Output_mV = Scale_Convert(
            PWM_Value,
            PWM_MIN,
            PWM_MAX,
            0U,
            ADC_REF_MV
        );


        /* UART 송신 문자열 생성 */

        int Length = snprintf(
            UART_Buffer,
            sizeof(UART_Buffer),

            "OUT CCR:%4lu | "
            "DUTY:%3lu.%lu%% | "
            "VAVG_EST:%lu.%03luV\r\n",

            (unsigned long)PWM_Value,

            (unsigned long)(Duty_x10 / 10U),
            (unsigned long)(Duty_x10 % 10U),

            (unsigned long)(Output_mV / 1000U),
            (unsigned long)(Output_mV % 1000U)
        );


        /* UART 데이터 송신 */

        if ((Length > 0) &&
            (Length < (int)sizeof(UART_Buffer)))
        {
            HAL_UART_Transmit(
                &huart2,
                (uint8_t *)UART_Buffer,
                (uint16_t)Length,
                100
            );
        }
    }
}


/* ==========================================================
 * SPI STATUS TRANSMIT FUNCTION
 *
 * STM32 : SPI Master
 * AD2   : SPI Spy / Analyzer
 *
 * Speed     : 562.5kHz
 * Mode      : Mode 0
 * Data Size : 8bit
 * Bit Order : MSB First
 * Period    : 100ms
 *
 * RUN  = 0x52 0x55 0x4E
 * STOP = 0x53 0x54 0x4F 0x50
 *
 * CS LOW  : 통신 시작
 * CS HIGH : 통신 종료
 * ========================================================== */

static void SPI_Status_Transmit(void)
{
    uint32_t CurrentTick = HAL_GetTick();


    /* SPI 전송 주기 확인 */

    if ((CurrentTick - SPI_PreviousTick)
        >= SPI_PERIOD_MS)
    {
        SPI_PreviousTick = CurrentTick;


        /* 현재 운전 상태 복사 */

        uint8_t Current_Status = Run_Status;


        /* 운전 상태별 송신 데이터 */

        uint8_t Run_Data[] = {
            'R', 'U', 'N'
        };

        uint8_t Stop_Data[] = {
            'S', 'T', 'O', 'P'
        };


        /* --------------------------------------------------
         * SPI 통신 시작
         *
         * CS = LOW
         * -------------------------------------------------- */

        HAL_GPIO_WritePin(
            SPI_CS_PORT,
            SPI_CS_PIN,
            GPIO_PIN_RESET
        );


        /* --------------------------------------------------
         * RUN 상태 송신
         * -------------------------------------------------- */

        if (Current_Status == 1U)
        {
            SPI_Result = HAL_SPI_Transmit(
                &hspi1,
                Run_Data,
                sizeof(Run_Data),
                10
            );
        }


        /* --------------------------------------------------
         * STOP 상태 송신
         * -------------------------------------------------- */

        else
        {
            SPI_Result = HAL_SPI_Transmit(
                &hspi1,
                Stop_Data,
                sizeof(Stop_Data),
                10
            );
        }


        /* --------------------------------------------------
         * SPI 통신 종료
         *
         * CS = HIGH
         *
         * 전송 오류가 발생해도 CS를 해제한다.
         * -------------------------------------------------- */

        HAL_GPIO_WritePin(
            SPI_CS_PORT,
            SPI_CS_PIN,
            GPIO_PIN_SET
        );


        /* --------------------------------------------------
         * SPI 전송 결과 확인
         * -------------------------------------------------- */

        if (SPI_Result == HAL_OK)
        {
            /* STM32 내부 전송 완료 */

            SPI_Tx_Count++;
        }
        else
        {
            /* 전송 오류 횟수 기록 */

            SPI_Error_Count++;

            /*
             * SPI 오류가 발생해도
             * 기존 ADC / PWM / UART 동작은 유지한다.
             */
        }
    }
}

/* USER CODE END 4 */


/* ==========================================================
 * SYSTEM CLOCK CONFIGURATION
 *
 * HSE     = 8MHz
 * PLL     = x9
 * SYSCLK  = 72MHz
 *
 * AHB     = 72MHz
 * APB1    = 36MHz
 * APB2    = 72MHz
 *
 * TIM2 / TIM3 Clock = 72MHz
 * ADC Clock         = 12MHz
 * USART2 Clock      = 36MHz
 * SPI1 Clock        = 72MHz
 * ========================================================== */

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};

    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};


    /* HSE 외부 Clock 설정 */

    RCC_OscInitStruct.OscillatorType =
        RCC_OSCILLATORTYPE_HSE;

    RCC_OscInitStruct.HSEState =
        RCC_HSE_BYPASS;

    RCC_OscInitStruct.HSEPredivValue =
        RCC_HSE_PREDIV_DIV1;

    RCC_OscInitStruct.PLL.PLLState =
        RCC_PLL_ON;

    RCC_OscInitStruct.PLL.PLLSource =
        RCC_PLLSOURCE_HSE;

    RCC_OscInitStruct.PLL.PLLMUL =
        RCC_PLL_MUL9;

    if (HAL_RCC_OscConfig(
            &RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }


    /* BUS Clock 설정 */

    RCC_ClkInitStruct.ClockType =
        RCC_CLOCKTYPE_HCLK |
        RCC_CLOCKTYPE_SYSCLK |
        RCC_CLOCKTYPE_PCLK1 |
        RCC_CLOCKTYPE_PCLK2;

    RCC_ClkInitStruct.SYSCLKSource =
        RCC_SYSCLKSOURCE_PLLCLK;

    RCC_ClkInitStruct.AHBCLKDivider =
        RCC_SYSCLK_DIV1;

    RCC_ClkInitStruct.APB1CLKDivider =
        RCC_HCLK_DIV2;

    RCC_ClkInitStruct.APB2CLKDivider =
        RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(
            &RCC_ClkInitStruct,
            FLASH_LATENCY_2) != HAL_OK)
    {
        Error_Handler();
    }


    /* ADC Clock = 72MHz / 6 = 12MHz */

    PeriphClkInit.PeriphClockSelection =
        RCC_PERIPHCLK_ADC;

    PeriphClkInit.AdcClockSelection =
        RCC_ADCPCLK2_DIV6;

    if (HAL_RCCEx_PeriphCLKConfig(
            &PeriphClkInit) != HAL_OK)
    {
        Error_Handler();
    }
}


/* ==========================================================
 * ADC1 INITIALIZATION
 *
 * PA1 / ADC1_IN1
 * Resolution : 12bit
 * Sampling   : 1kHz
 * Trigger    : TIM3 TRGO
 * ========================================================== */

static void MX_ADC1_Init(void)
{
    ADC_ChannelConfTypeDef sConfig = {0};

    hadc1.Instance = ADC1;


    /* 단일 채널 사용 */

    hadc1.Init.ScanConvMode =
        ADC_SCAN_DISABLE;

    hadc1.Init.ContinuousConvMode =
        DISABLE;

    hadc1.Init.DiscontinuousConvMode =
        DISABLE;


    /* TIM3 Trigger 사용 */

    hadc1.Init.ExternalTrigConv =
        ADC_EXTERNALTRIGCONV_T3_TRGO;

    hadc1.Init.DataAlign =
        ADC_DATAALIGN_RIGHT;

    hadc1.Init.NbrOfConversion = 1;


    if (HAL_ADC_Init(&hadc1) != HAL_OK)
    {
        Error_Handler();
    }


    /* ADC Channel 1 / PA1 */

    sConfig.Channel = ADC_CHANNEL_1;

    sConfig.Rank = ADC_REGULAR_RANK_1;

    sConfig.SamplingTime =
        ADC_SAMPLETIME_55CYCLES_5;


    if (HAL_ADC_ConfigChannel(
            &hadc1,
            &sConfig) != HAL_OK)
    {
        Error_Handler();
    }
}


/* ==========================================================
 * TIM2 PWM INITIALIZATION
 *
 * PA0 / TIM2_CH1
 *
 * Frequency =
 * 72MHz / ((PSC+1) x (ARR+1))
 *
 * = 72MHz / (1 x 3600)
 * = 20kHz
 *
 * Period : 50us
 * ========================================================== */

static void MX_TIM2_Init(void)
{
    TIM_MasterConfigTypeDef sMasterConfig = {0};

    TIM_OC_InitTypeDef sConfigOC = {0};


    htim2.Instance = TIM2;

    htim2.Init.Prescaler = 0;

    htim2.Init.CounterMode =
        TIM_COUNTERMODE_UP;

    htim2.Init.Period =
        PWM_MAX - 1U;

    htim2.Init.ClockDivision =
        TIM_CLOCKDIVISION_DIV1;

    htim2.Init.AutoReloadPreload =
        TIM_AUTORELOAD_PRELOAD_ENABLE;


    if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
    {
        Error_Handler();
    }


    sMasterConfig.MasterOutputTrigger =
        TIM_TRGO_RESET;

    sMasterConfig.MasterSlaveMode =
        TIM_MASTERSLAVEMODE_DISABLE;


    if (HAL_TIMEx_MasterConfigSynchronization(
            &htim2,
            &sMasterConfig) != HAL_OK)
    {
        Error_Handler();
    }


    /* PWM Mode 1 */

    sConfigOC.OCMode =
        TIM_OCMODE_PWM1;

    /* 초기 출력 0% */

    sConfigOC.Pulse = 0;

    sConfigOC.OCPolarity =
        TIM_OCPOLARITY_HIGH;

    sConfigOC.OCFastMode =
        TIM_OCFAST_DISABLE;


    if (HAL_TIM_PWM_ConfigChannel(
            &htim2,
            &sConfigOC,
            TIM_CHANNEL_1) != HAL_OK)
    {
        Error_Handler();
    }


    /* PA0 PWM GPIO 초기화 */

    HAL_TIM_MspPostInit(&htim2);
}


/* ==========================================================
 * TIM3 INITIALIZATION
 *
 * ADC Trigger Timer
 *
 * Frequency =
 * 72MHz / ((71+1) x (999+1))
 *
 * = 1000Hz
 *
 * Trigger Period : 1ms
 * ========================================================== */

static void MX_TIM3_Init(void)
{
    TIM_ClockConfigTypeDef sClockSourceConfig = {0};

    TIM_MasterConfigTypeDef sMasterConfig = {0};


    htim3.Instance = TIM3;

    htim3.Init.Prescaler = 71;

    htim3.Init.CounterMode =
        TIM_COUNTERMODE_UP;

    htim3.Init.Period = 999;

    htim3.Init.ClockDivision =
        TIM_CLOCKDIVISION_DIV1;

    htim3.Init.AutoReloadPreload =
        TIM_AUTORELOAD_PRELOAD_DISABLE;


    if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
    {
        Error_Handler();
    }


    sClockSourceConfig.ClockSource =
        TIM_CLOCKSOURCE_INTERNAL;


    if (HAL_TIM_ConfigClockSource(
            &htim3,
            &sClockSourceConfig) != HAL_OK)
    {
        Error_Handler();
    }


    /* Update Event -> ADC Trigger */

    sMasterConfig.MasterOutputTrigger =
        TIM_TRGO_UPDATE;

    sMasterConfig.MasterSlaveMode =
        TIM_MASTERSLAVEMODE_DISABLE;


    if (HAL_TIMEx_MasterConfigSynchronization(
            &htim3,
            &sMasterConfig) != HAL_OK)
    {
        Error_Handler();
    }
}


/* ==========================================================
 * USART2 INITIALIZATION
 *
 * PA2 : TX
 * PA3 : 미사용
 *
 * Baud Rate : 115200
 * Data Bits : 8
 * Parity    : None
 * Stop Bits : 1
 * Mode      : TX ONLY
 * ========================================================== */

static void MX_USART2_UART_Init(void)
{
    huart2.Instance = USART2;

    huart2.Init.BaudRate = 115200;

    huart2.Init.WordLength =
        UART_WORDLENGTH_8B;

    huart2.Init.StopBits =
        UART_STOPBITS_1;

    huart2.Init.Parity =
        UART_PARITY_NONE;

    huart2.Init.Mode =
        UART_MODE_TX;

    huart2.Init.HwFlowCtl =
        UART_HWCONTROL_NONE;

    huart2.Init.OverSampling =
        UART_OVERSAMPLING_16;


    if (HAL_UART_Init(&huart2) != HAL_OK)
    {
        Error_Handler();
    }
}


/* ==========================================================
 * SPI1 INITIALIZATION
 *
 * Master Mode
 *
 * PA5 : SCK
 * PA7 : MOSI
 * PB6 : Software CS
 *
 * Clock = 72MHz / 128
 *       = 562.5kHz
 *
 * SPI Mode 0
 * CPOL = 0
 * CPHA = 0
 *
 * Data Size : 8bit
 * Bit Order : MSB First
 * Direction : 1-Line 송신
 * ========================================================== */

static void MX_SPI1_Init(void)
{
    hspi1.Instance = SPI1;


    /* STM32를 SPI Master로 설정 */

    hspi1.Init.Mode =
        SPI_MODE_MASTER;


    /* 단일 데이터 라인 사용 */

    hspi1.Init.Direction =
        SPI_DIRECTION_1LINE;


    /* 데이터 크기 : 8bit */

    hspi1.Init.DataSize =
        SPI_DATASIZE_8BIT;


    /* CPOL = 0 */

    hspi1.Init.CLKPolarity =
        SPI_POLARITY_LOW;


    /* CPHA = 0 */

    hspi1.Init.CLKPhase =
        SPI_PHASE_1EDGE;


    /* CS를 Software GPIO로 직접 제어 */

    hspi1.Init.NSS =
        SPI_NSS_SOFT;


    /* Clock = 72MHz / 128 = 562.5kHz */

    hspi1.Init.BaudRatePrescaler =
        SPI_BAUDRATEPRESCALER_128;


    /* 상위 비트부터 전송 */

    hspi1.Init.FirstBit =
        SPI_FIRSTBIT_MSB;


    /* TI Mode 미사용 */

    hspi1.Init.TIMode =
        SPI_TIMODE_DISABLE;


    /* CRC 계산 미사용 */

    hspi1.Init.CRCCalculation =
        SPI_CRCCALCULATION_DISABLE;

    hspi1.Init.CRCPolynomial = 7;


    /* SPI 초기화 */

    if (HAL_SPI_Init(&hspi1) != HAL_OK)
    {
        Error_Handler();
    }
}


/* ==========================================================
 * GPIO INITIALIZATION
 *
 * PB0 : ADC Sampling 측정용 출력
 * PC7 : RUN / STOP 입력
 * PB6 : SPI Chip Select 출력
 *
 * PC7 HIGH : RUN
 * PC7 LOW  : STOP
 *
 * SPI CS HIGH : 통신 대기
 * SPI CS LOW  : 통신 시작
 * ========================================================== */

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};


    /* GPIO Clock 활성화 */

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();


    /* ------------------------------------------------------
     * PB0 : ADC Sampling 측정용 출력
     * ------------------------------------------------------ */

    HAL_GPIO_WritePin(
        GPIOB,
        GPIO_PIN_0,
        GPIO_PIN_RESET
    );

    GPIO_InitStruct.Pin =
        GPIO_PIN_0;

    GPIO_InitStruct.Mode =
        GPIO_MODE_OUTPUT_PP;

    GPIO_InitStruct.Pull =
        GPIO_NOPULL;

    GPIO_InitStruct.Speed =
        GPIO_SPEED_FREQ_HIGH;

    HAL_GPIO_Init(
        GPIOB,
        &GPIO_InitStruct
    );


    /* ------------------------------------------------------
     * PC7 : RUN / STOP 입력
     *
     * HIGH : RUN
     * LOW  : STOP
     *
     * Internal Pull-down
     * ------------------------------------------------------ */

    GPIO_InitStruct.Pin =
        RUN_GPIO_PIN;

    GPIO_InitStruct.Mode =
        GPIO_MODE_INPUT;

    GPIO_InitStruct.Pull =
        GPIO_PULLDOWN;

    HAL_GPIO_Init(
        RUN_GPIO_PORT,
        &GPIO_InitStruct
    );


    /* ------------------------------------------------------
     * PB6 : SPI Chip Select 출력
     *
     * 초기 상태 HIGH
     * ------------------------------------------------------ */

    HAL_GPIO_WritePin(
        SPI_CS_PORT,
        SPI_CS_PIN,
        GPIO_PIN_SET
    );

    GPIO_InitStruct.Pin =
        SPI_CS_PIN;

    GPIO_InitStruct.Mode =
        GPIO_MODE_OUTPUT_PP;

    GPIO_InitStruct.Pull =
        GPIO_NOPULL;

    GPIO_InitStruct.Speed =
        GPIO_SPEED_FREQ_HIGH;

    HAL_GPIO_Init(
        SPI_CS_PORT,
        &GPIO_InitStruct
    );
}


/* ==========================================================
 * ERROR HANDLER
 * ========================================================== */

void Error_Handler(void)
{
    __disable_irq();

    while (1)
    {
        /* 초기화 오류 발생 시 정지 */
    }
}


#ifdef USE_FULL_ASSERT

void assert_failed(
    uint8_t *file,
    uint32_t line)
{
    (void)file;
    (void)line;
}

#endif
