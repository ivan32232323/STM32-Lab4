/** stm32c0xx_it.c — обробники переривань Cortex-M0+ (ЛР3: + EXTI кнопки, USART2 RX; ЛР4: + FreeRTOS) */
#include "main.h"
#include <stdio.h>
#include "platform_isr.h"
#include "platform.h"
#ifndef SUPERLOOP
#include "FreeRTOS.h"
#include "task.h"
#endif

void NMI_Handler(void)       { while (1) { } }
/* ЛР4: HardFault друкує PC/LR збою (стек MSP або PSP — залежно від EXC_RETURN), щоб падіння задачі
 * не виглядало як «тихе» зависання */
__attribute__((used, noreturn)) void hardfault_report(uint32_t *sp)
{
  char l[64];
  snprintf(l, sizeof l, "\r\nFATAL hardfault pc=0x%08lx lr=0x%08lx\r\n", (unsigned long)sp[6], (unsigned long)sp[5]);
  plat_puts_raw(l);
  while (1) { }
}
__attribute__((naked)) void HardFault_Handler(void)
{
  __asm volatile ("movs r0, #4\n mov r1, lr\n tst r0, r1\n beq 1f\n mrs r0, psp\n b hardfault_report\n1: mrs r0, msp\n b hardfault_report\n");
}
#ifdef SUPERLOOP
void SVC_Handler(void)       { }
void PendSV_Handler(void)    { }
void SysTick_Handler(void)   { HAL_IncTick(); }
#else
/* SVC_Handler і PendSV_Handler — у порті FreeRTOS (FreeRTOSConfig.h: vPortSVCHandler, xPortPendSVHandler).
 * SysTick спільний: HAL_IncTick() (HAL_GetTick, мітки часу ЛР3) + тік ядра FreeRTOS. */
extern void xPortSysTickHandler(void);
void SysTick_Handler(void)
{
  HAL_IncTick();
  if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) return;
  if (!g_os_tick_meas) { xPortSysTickHandler(); return; }
  /* вимір вартості тіку (команда ctxsw, 1 с): імпульс на PA15 для аналізатора + такти */
  plat_probe(PROBE_EVT, 1);
  uint32_t t0 = plat_cycles();
  xPortSysTickHandler();
  plat_tick_cost(plat_cycles() - t0);
  plat_probe(PROBE_EVT, 0);
}
#endif

/* Кнопка MODE, PA10 -> EXTI10 (лінії 4..15 мають спільний вектор).
 * Сам обробник лише фіксує мітку часу (Platform/platform.c). */
void EXTI4_15_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(BOARD_BTN_PIN); }

/* USART2: RXNE -> кільцевий буфер, ORE -> лічильник */
void USART2_IRQHandler(void) { plat_uart_isr(); }
