
/*
 * ==========================================================
 * stm32f1xx_it.c
 *
 * Interrupt Service Routine
 *
 * ADC1 Interrupt 사용
 * UART Polling 방식
 * SPI Polling 방식
 * DMA 미사용
 * ==========================================================
 */

#include "main.h"
#include "stm32f1xx_it.h"


/* ==========================================================
 * External Handle
 * ========================================================== */

extern ADC_HandleTypeDef hadc1;


/* ==========================================================
 * CORTEX-M3 INTERRUPT HANDLERS
 * ========================================================== */

void NMI_Handler(void)
{
    while (1)
    {
    }
}


void HardFault_Handler(void)
{
    while (1)
    {
    }
}


void MemManage_Handler(void)
{
    while (1)
    {
    }
}


void BusFault_Handler(void)
{
    while (1)
    {
    }
}


void UsageFault_Handler(void)
{
    while (1)
    {
    }
}


void SVC_Handler(void)
{
}


void DebugMon_Handler(void)
{
}


void PendSV_Handler(void)
{
}


/* ==========================================================
 * SYSTEM TICK INTERRUPT
 * ========================================================== */

void SysTick_Handler(void)
{
    HAL_IncTick();
}


/* ==========================================================
 * ADC1 INTERRUPT HANDLER
 * ========================================================== */

void ADC1_2_IRQHandler(void)
{
    HAL_ADC_IRQHandler(&hadc1);
}
