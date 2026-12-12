
/*
 * ==========================================================
 * stm32f1xx_hal_msp.c
 *
 * Peripheral Hardware Initialization
 *
 * PA0 : TIM2_CH1 PWM
 * PA1 : ADC1_IN1
 * PA2 : USART2 TX
 * PA5 : SPI1 SCK
 * PA7 : SPI1 MOSI
 * PB6 : SPI CS (main.c GPIO 초기화)
 *
 * I2C 미사용
 * DMA 미사용
 * UART RX 미사용
 * ==========================================================
 */

#include "main.h"


/* ==========================================================
 * GLOBAL MSP INITIALIZATION
 * ========================================================== */

void HAL_MspInit(void)
{
    /* AFIO Clock 활성화 */

    __HAL_RCC_AFIO_CLK_ENABLE();


    /* Power Clock 활성화 */

    __HAL_RCC_PWR_CLK_ENABLE();


    /* JTAG 비활성화 / SWD 유지 */

    __HAL_AFIO_REMAP_SWJ_NOJTAG();
}


/* ==========================================================
 * ADC1 HARDWARE INITIALIZATION
 *
 * PA1 : ADC1_IN1
 * Analog Input
 * ========================================================== */

void HAL_ADC_MspInit(
    ADC_HandleTypeDef *hadc)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};


    if (hadc->Instance == ADC1)
    {
        /* ADC1 및 GPIOA Clock 활성화 */

        __HAL_RCC_ADC1_CLK_ENABLE();

        __HAL_RCC_GPIOA_CLK_ENABLE();


        /* PA1 아날로그 입력 */

        GPIO_InitStruct.Pin =
            GPIO_PIN_1;

        GPIO_InitStruct.Mode =
            GPIO_MODE_ANALOG;

        GPIO_InitStruct.Pull =
            GPIO_NOPULL;


        HAL_GPIO_Init(
            GPIOA,
            &GPIO_InitStruct
        );


        /* ADC Interrupt 설정 */

        HAL_NVIC_SetPriority(
            ADC1_2_IRQn,
            1,
            0
        );


        HAL_NVIC_EnableIRQ(
            ADC1_2_IRQn
        );
    }
}


/* ==========================================================
 * TIM2 PWM CLOCK INITIALIZATION
 * ========================================================== */

void HAL_TIM_PWM_MspInit(
    TIM_HandleTypeDef *htim_pwm)
{
    if (htim_pwm->Instance == TIM2)
    {
        /* TIM2 Clock 활성화 */

        __HAL_RCC_TIM2_CLK_ENABLE();
    }
}


/* ==========================================================
 * TIM3 BASE TIMER INITIALIZATION
 * ========================================================== */

void HAL_TIM_Base_MspInit(
    TIM_HandleTypeDef *htim_base)
{
    if (htim_base->Instance == TIM3)
    {
        /* TIM3 Clock 활성화 */

        __HAL_RCC_TIM3_CLK_ENABLE();
    }
}


/* ==========================================================
 * PWM OUTPUT GPIO INITIALIZATION
 *
 * PA0 : TIM2 Channel 1
 * ========================================================== */

void HAL_TIM_MspPostInit(
    TIM_HandleTypeDef *htim)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};


    if (htim->Instance == TIM2)
    {
        /* GPIOA Clock 활성화 */

        __HAL_RCC_GPIOA_CLK_ENABLE();


        /* PA0 Alternate Function Push Pull */

        GPIO_InitStruct.Pin =
            GPIO_PIN_0;

        GPIO_InitStruct.Mode =
            GPIO_MODE_AF_PP;

        GPIO_InitStruct.Speed =
            GPIO_SPEED_FREQ_HIGH;


        HAL_GPIO_Init(
            GPIOA,
            &GPIO_InitStruct
        );
    }
}


/* ==========================================================
 * USART2 HARDWARE INITIALIZATION
 *
 * PA2 : TX
 * PA3 : 미사용
 * ========================================================== */

void HAL_UART_MspInit(
    UART_HandleTypeDef *huart)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};


    if (huart->Instance == USART2)
    {
        /* USART2 Clock 활성화 */

        __HAL_RCC_USART2_CLK_ENABLE();


        /* GPIOA Clock 활성화 */

        __HAL_RCC_GPIOA_CLK_ENABLE();


        /* AFIO Clock 활성화 */

        __HAL_RCC_AFIO_CLK_ENABLE();


        /* USART2 기본 핀 매핑 사용 */

        __HAL_AFIO_REMAP_USART2_DISABLE();


        /* PA2 UART TX */

        GPIO_InitStruct.Pin =
            GPIO_PIN_2;

        GPIO_InitStruct.Mode =
            GPIO_MODE_AF_PP;

        GPIO_InitStruct.Speed =
            GPIO_SPEED_FREQ_HIGH;


        HAL_GPIO_Init(
            GPIOA,
            &GPIO_InitStruct
        );
    }
}


/* ==========================================================
 * SPI1 HARDWARE INITIALIZATION
 *
 * PA5 : SPI1 SCK
 * PA7 : SPI1 MOSI
 *
 * PA6 MISO 미사용
 *
 * Alternate Function Push Pull
 * 외부 Pull-up 저항 불필요
 * ========================================================== */

void HAL_SPI_MspInit(
    SPI_HandleTypeDef *hspi)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};


    if (hspi->Instance == SPI1)
    {
        /* ----------------------------------------------
         * SPI1 Clock 활성화
         * ---------------------------------------------- */

        __HAL_RCC_SPI1_CLK_ENABLE();


        /* ----------------------------------------------
         * GPIOA Clock 활성화
         * ---------------------------------------------- */

        __HAL_RCC_GPIOA_CLK_ENABLE();


        /* ----------------------------------------------
         * AFIO Clock 활성화
         * ---------------------------------------------- */

        __HAL_RCC_AFIO_CLK_ENABLE();


        /* ----------------------------------------------
         * SPI1 기본 핀 매핑 사용
         *
         * PA5 : SCK
         * PA7 : MOSI
         * ---------------------------------------------- */

        __HAL_AFIO_REMAP_SPI1_DISABLE();


        /* ----------------------------------------------
         * SPI1 SCK / MOSI 출력 설정
         *
         * Push Pull 방식
         * ---------------------------------------------- */

        GPIO_InitStruct.Pin =
            GPIO_PIN_5 |
            GPIO_PIN_7;

        GPIO_InitStruct.Mode =
            GPIO_MODE_AF_PP;

        GPIO_InitStruct.Pull =
            GPIO_NOPULL;

        GPIO_InitStruct.Speed =
            GPIO_SPEED_FREQ_HIGH;


        HAL_GPIO_Init(
            GPIOA,
            &GPIO_InitStruct
        );
    }
}
