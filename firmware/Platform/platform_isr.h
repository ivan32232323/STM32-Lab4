/**
 * platform_isr.h — точки входу Platform/ для Core/ (обробники переривань і
 * старт). App/ цей заголовок не включає (tools/check_deps.py).
 */
#ifndef PLATFORM_ISR_H
#define PLATFORM_ISR_H

void plat_uart_isr(void);     /* з USART2_IRQHandler                      */
void plat_stack_paint(void);  /* першим рядком main(), до HAL_Init()       */

/* ЛР4: реалізовані в App/app.c — ISR будить свою задачу (FromISR + portYIELD_FROM_ISR) */
void plat_btn_isr_hook(void); /* перший фронт кнопки                       */
void plat_rx_isr_hook(void);  /* кінець рядка / кільце RX наполовину        */
void plat_tick_cost(uint32_t cyc);   /* тривалість обробки тіку ядра       */
extern volatile int g_os_tick_meas;  /* 1 — міряти тік (App/app.c, команда ctxsw) */

#endif
