/* USER CODE BEGIN Header */
/*
 * [PROJECT] STM32F103RB / Nucleo-F103RB / STM32Cube HAL
 * [SYSTEM] ADC -> Scale -> RUN/STOP -> PWM, UART/SPI 상태 전송
 * [ADC] PA1(A1), 12bit, 1 kHz / PB0(A3): 샘플링 확인
 * [PWM] PA0(A0), TIM2 CH1, 20 kHz, Duty 0~100%
 * [UART] PA2, USART2 TX, 115200 bps, 8N1
 * [GPIO] PC7(D9): HIGH=RUN, LOW=STOP (Proteus: PB12)
 * [SPI] PA5(D13): SCK, PA7(D11): MOSI, PB6(D10): CS
 *       SPI1, Mode 0, 562.5 kHz, RUN/STOP 송신
 */
/* USER CODE END Header */

#include "main.h"

/* USER CODE BEGIN Includes */
#include <stdio.h>
/* USER CODE END Includes */

/* ==================== [SYSTEM] 주변장치 핸들 ==================== */

ADC_HandleTypeDef hadc1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
UART_HandleTypeDef huart2;
SPI_HandleTypeDef hspi1;

/* USER CODE BEGIN PD */

/* [ADC] 12bit 입력 범위 및 기준 전압 */
#define ADC_MIN             0U
#define ADC_MAX             4095U

#define ADC_REF_MV          3300U

/* [PWM] CCR 범위: 0~3600 */
#define PWM_MIN             0U
#define PWM_MAX             3600U

/* [GPIO][PROTEUS] 운전 입력 핀 분기 */
#ifdef PROTEUS_SIMULATION

    // STM32F103C8 시뮬레이션
    #define RUN_GPIO_PORT GPIOB
    #define RUN_GPIO_PIN  GPIO_PIN_12

#else

    // Nucleo-F103RB 실보드
    #define RUN_GPIO_PORT GPIOC
    #define RUN_GPIO_PIN  GPIO_PIN_7

#endif

/* [SPI] 소프트웨어 CS 핀 */
#define SPI_CS_PORT         GPIOB
#define SPI_CS_PIN          GPIO_PIN_6

/* [UART][SPI] 송신 주기: 100 ms */
#define UART_PERIOD_MS      100U

#define SPI_PERIOD_MS       100U

/* USER CODE END PD */

/* USER CODE BEGIN PV */

/* [ADC] 변환값 (0~4095) */
static volatile uint32_t ADC_Input = 0;

/* [SCALE] 변환 결과 (0~3600) */
static volatile uint32_t Scale_Output = 0;

/* [PWM] 최종 CCR 지령 */
static volatile uint32_t PWM_Output = 0;

/* [ADC] 변환 완료 횟수 */
static volatile uint32_t ADC_Count = 0;

/* [GPIO] 0: STOP / 1: RUN */
static volatile uint8_t Run_Status = 0;

/* [UART][SPI] 송신 기준 시간 */
static uint32_t UART_PreviousTick = 0;

static uint32_t SPI_PreviousTick = 0;

/* [UART] 송신 버퍼 */
static char UART_Buffer[160];

/* [SPI] 송신 성공/실패 횟수 및 결과 */
static volatile uint32_t SPI_Tx_Count = 0;

static volatile uint32_t SPI_Error_Count = 0;

static volatile HAL_StatusTypeDef SPI_Result = HAL_ERROR;

/* USER CODE END PV */

/* ==================== [SYSTEM] 함수 선언 ==================== */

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

/* ==================== [MAIN] 초기화 및 메인 루프 ==================== */

int main(void)
{

    HAL_Init();

    SystemClock_Config();

    /* [SYSTEM] 주변장치 초기화 */
    MX_GPIO_Init();
    MX_ADC1_Init();
    MX_TIM2_Init();
    MX_TIM3_Init();
    MX_USART2_UART_Init();
    MX_SPI1_Init();

    /* USER CODE BEGIN 2 */

    /* [ADC] 내부 변환 오차 보정 */

    if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK)
    {
        Error_Handler();
    }

    /* [PWM] TIM2 CH1 출력 시작 (초기 Duty 0%) */

    if (HAL_TIM_PWM_Start(
            &htim2,
            TIM_CHANNEL_1) != HAL_OK)
    {
        Error_Handler();
    }

    /* [ADC] 변환 완료 인터럽트 활성화 */

    if (HAL_ADC_Start_IT(&hadc1) != HAL_OK)
    {
        Error_Handler();
    }

    /* [TIMER][ADC] TIM3 시작: 1 ms 주기 트리거 */

    if (HAL_TIM_Base_Start(&htim3) != HAL_OK)
    {
        Error_Handler();
    }

    /* [UART] 초기 설정 정보 송신 */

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

    /* [UART][SPI] 송신 기준 시간 초기화 */

    UART_PreviousTick = HAL_GetTick();

    SPI_PreviousTick = HAL_GetTick();

    /* USER CODE END 2 */

    /* USER CODE BEGIN WHILE */

    while (1)
    {
        /* USER CODE END WHILE */

        /* USER CODE BEGIN 3 */

        /* [MAIN] ADC/PWM은 인터럽트, UART/SPI는 메인 루프에서 처리 */

        SPI_Status_Transmit();

        UART_Monitor();
    }

    /* USER CODE END 3 */
}

/* USER CODE BEGIN 4 */

/* ==================== [SCALE] 선형 변환 ====================
 * 입력 범위를 출력 범위로 변환 (상하한 제한, 정수 반올림)
 */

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

    /* 입력 범위 제한 */

    if (Input <= Input_Min)
    {
        return Output_Min;
    }

    if (Input >= Input_Max)
    {
        return Output_Max;
    }

    uint32_t Input_Range =
        Input_Max - Input_Min;

    uint32_t Output_Range =
        Output_Max - Output_Min;

    /* 64bit 중간 연산으로 곱셈 오버플로 방지 */

    uint64_t Numerator =
        (uint64_t)(Input - Input_Min)
        * Output_Range;

    /* 정수 반올림 */

    return (uint32_t)(
        (Numerator + Input_Range / 2U)
        / Input_Range
    ) + Output_Min;
}

/* ==================== [ADC][CALLBACK] 변환 완료 ====================
 * 1 ms 주기: ADC 취득 -> RUN/STOP 확인 -> PWM CCR 갱신
 */

void HAL_ADC_ConvCpltCallback(
    ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        /* [ADC] 0~3.3 V -> 0~4095 */

        ADC_Input = HAL_ADC_GetValue(hadc);

        /* [GPIO] HIGH: RUN / LOW: STOP */

        Run_Status = (
            HAL_GPIO_ReadPin(
                RUN_GPIO_PORT,
                RUN_GPIO_PIN
            ) == GPIO_PIN_SET
        ) ? 1U : 0U;

        /* [SCALE] STOP 상태에서도 0~4095 -> 0~3600 변환 */

        Scale_Output = Scale_Convert(
            ADC_Input,
            ADC_MIN,
            ADC_MAX,
            PWM_MIN,
            PWM_MAX
        );

        /* [PWM] RUN: 비례 출력 / STOP: 0% */

        if (Run_Status == 1U)
        {

            PWM_Output = Scale_Output;
        }
        else
        {

            PWM_Output = 0U;
        }

        /* [PWM] TIM2 CH1 CCR 갱신 */

        __HAL_TIM_SET_COMPARE(
            &htim2,
            TIM_CHANNEL_1,
            PWM_Output
        );

        ADC_Count++;

        /* [ADC] PB0 토글: 반전 간격 1 ms, 주기 2 ms (500 Hz) */

        HAL_GPIO_TogglePin(
            GPIOB,
            GPIO_PIN_0
        );
    }
}

/* ==================== [UART] 모니터링 (100 ms) ==================== */

static void UART_Monitor(void)
{
    uint32_t CurrentTick = HAL_GetTick();

    if ((CurrentTick - UART_PreviousTick)
        >= UART_PERIOD_MS)
    {
        UART_PreviousTick = CurrentTick;

        uint32_t PWM_Value = PWM_Output;

        /* Duty 0~100.0%를 정수 0~1000으로 변환 */

        uint32_t Duty_x10 = Scale_Convert(
            PWM_Value,
            PWM_MIN,
            PWM_MAX,
            0U,
            1000U
        );

        /* 평균전압 추정값: 3.3 V x Duty (실측값 아님) */

        uint32_t Output_mV = Scale_Convert(
            PWM_Value,
            PWM_MIN,
            PWM_MAX,
            0U,
            ADC_REF_MV
        );

        /* CCR, Duty, 평균전압 추정값 문자열 생성 */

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

/* ==================== [SPI] 운전 상태 송신 (100 ms) ====================
 * RUN: 52 55 4E / STOP: 53 54 4F 50 (HEX)
 */

static void SPI_Status_Transmit(void)
{
    uint32_t CurrentTick = HAL_GetTick();

    if ((CurrentTick - SPI_PreviousTick)
        >= SPI_PERIOD_MS)
    {
        SPI_PreviousTick = CurrentTick;

        uint8_t Current_Status = Run_Status;

        uint8_t Run_Data[] = {
            'R', 'U', 'N'
        };

        uint8_t Stop_Data[] = {
            'S', 'T', 'O', 'P'
        };

        /* CS LOW: 송신 시작 */

        HAL_GPIO_WritePin(
            SPI_CS_PORT,
            SPI_CS_PIN,
            GPIO_PIN_RESET
        );

        if (Current_Status == 1U)
        {
            SPI_Result = HAL_SPI_Transmit(
                &hspi1,
                Run_Data,
                sizeof(Run_Data),
                10
            );
        }

        else
        {
            SPI_Result = HAL_SPI_Transmit(
                &hspi1,
                Stop_Data,
                sizeof(Stop_Data),
                10
            );
        }

        /* CS HIGH: 오류 발생 시에도 CS 해제 */

        HAL_GPIO_WritePin(
            SPI_CS_PORT,
            SPI_CS_PIN,
            GPIO_PIN_SET
        );

        /* 송신 결과 집계 (오류 시 다른 기능 유지) */

        if (SPI_Result == HAL_OK)
        {

            SPI_Tx_Count++;
        }
        else
        {

            SPI_Error_Count++;

        }
    }
}

/* USER CODE END 4 */

/* ==================== [SYSTEM] 클럭 설정 ====================
 * HSE 8 MHz x PLL 9 = SYSCLK 72 MHz
 * AHB 72 MHz / APB1 36 MHz / APB2 72 MHz
 * TIM2/TIM3 72 MHz / ADC 12 MHz / USART2 36 MHz / SPI1 72 MHz
 */

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};

    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

    /* HSE Bypass 및 PLL 설정 */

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

    /* 버스 분주비 설정 */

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

    /* [ADC] 72 MHz / 6 = 12 MHz */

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

/* ==================== [ADC] ADC1 초기화 ====================
 * PA1 / 12bit / TIM3 TRGO 1 kHz / 샘플링 55.5 cycles
 */

static void MX_ADC1_Init(void)
{
    ADC_ChannelConfTypeDef sConfig = {0};

    hadc1.Instance = ADC1;

    hadc1.Init.ScanConvMode =
        ADC_SCAN_DISABLE;

    hadc1.Init.ContinuousConvMode =
        DISABLE;

    hadc1.Init.DiscontinuousConvMode =
        DISABLE;

    hadc1.Init.ExternalTrigConv =
        ADC_EXTERNALTRIGCONV_T3_TRGO;

    hadc1.Init.DataAlign =
        ADC_DATAALIGN_RIGHT;

    hadc1.Init.NbrOfConversion = 1;

    if (HAL_ADC_Init(&hadc1) != HAL_OK)
    {
        Error_Handler();
    }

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

/* ==================== [PWM] TIM2 초기화 ====================
 * PA0 / CH1: 72 MHz / (1 x 3600) = 20 kHz (50 us)
 */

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

    /* PWM Mode 1, 초기 Duty 0% */

    sConfigOC.OCMode =
        TIM_OCMODE_PWM1;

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

    /* PA0 PWM 핀 초기화 */

    HAL_TIM_MspPostInit(&htim2);
}

/* ==================== [TIMER][ADC] TIM3 초기화 ====================
 * 72 MHz / (72 x 1000) = 1 kHz (1 ms)
 */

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

    /* Update Event를 ADC 트리거로 출력 */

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

/* ==================== [UART] USART2 초기화 ====================
 * PA2 TX / 115200 bps / 8N1 / RX 미사용
 */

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

/* ==================== [SPI] SPI1 초기화 ====================
 * Master / 1-Line / Mode 0 / 8bit / MSB First
 * 72 MHz / 128 = 562.5 kHz / 소프트웨어 CS (PB6)
 */

static void MX_SPI1_Init(void)
{
    hspi1.Instance = SPI1;

    hspi1.Init.Mode =
        SPI_MODE_MASTER;

    hspi1.Init.Direction =
        SPI_DIRECTION_1LINE;

    hspi1.Init.DataSize =
        SPI_DATASIZE_8BIT;

    hspi1.Init.CLKPolarity =
        SPI_POLARITY_LOW;

    hspi1.Init.CLKPhase =
        SPI_PHASE_1EDGE;

    hspi1.Init.NSS =
        SPI_NSS_SOFT;

    hspi1.Init.BaudRatePrescaler =
        SPI_BAUDRATEPRESCALER_128;

    hspi1.Init.FirstBit =
        SPI_FIRSTBIT_MSB;

    hspi1.Init.TIMode =
        SPI_TIMODE_DISABLE;

    hspi1.Init.CRCCalculation =
        SPI_CRCCALCULATION_DISABLE;

    hspi1.Init.CRCPolynomial = 7;

    if (HAL_SPI_Init(&hspi1) != HAL_OK)
    {
        Error_Handler();
    }
}

/* ==================== [GPIO] 핀 초기화 ==================== */

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* [ADC] PB0: 샘플링 확인 출력 (초기 LOW) */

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

    /* [GPIO][PROTEUS] RUN/STOP 입력: PC7 또는 PB12, 내부 Pull-down */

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

    /* [SPI] PB6: CS 출력 (초기 HIGH) */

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

/* ==================== [ERROR] 오류 처리 ==================== */

void Error_Handler(void)
{
    __disable_irq();

    while (1)
    {
        /* 오류 발생 시 인터럽트 차단 및 정지 */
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
