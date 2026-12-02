/** stm32c0xx_it.c — обробники переривань Cortex-M0+ (ЛР3: + EXTI кнопки, USART2 RX; ЛР4: + FreeRTOS) */
#include "main.h"
#include "platform_isr.h"
#include "platform.h"
#include "FreeRTOS.h"
#include "task.h"

void NMI_Handler(void)       { while (1) { } }
void HardFault_Handler(void) { while (1) { } }
/* SVC_Handler і PendSV_Handler — у порті FreeRTOS (FreeRTOSConfig.h: vPortSVCHandler, xPortPendSVHandler).
 * SysTick спільний: HAL_IncTick() (HAL_GetTick, мітки часу ЛР3) + тік ядра FreeRTOS. */
extern void xPortSysTickHandler(void);
void SysTick_Handler(void)
{
  HAL_IncTick();
  if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
    uint32_t t0 = plat_cycles();
    xPortSysTickHandler();
    plat_tick_cost(plat_cycles() - t0);
  }
}

/* Кнопка MODE, PA10 -> EXTI10 (лінії 4..15 мають спільний вектор).
 * Сам обробник лише фіксує мітку часу (Platform/platform.c). */
void EXTI4_15_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(BOARD_BTN_PIN); }

/* USART2: RXNE -> кільцевий буфер, ORE -> лічильник */
void USART2_IRQHandler(void) { plat_uart_isr(); }
