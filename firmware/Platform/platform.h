/**
 * platform.h — «порт» платформи для прикладного шару.
 *
 * Це ЄДИНИЙ заголовок Platform/, який дозволено включати з App/.
 * Він не містить жодного типу HAL; реалізація — Platform/platform.c,
 * у хостових тестах — tests/doubles/fake_platform.c.
 *
 * ЛР3: додано лічильник тактів (замість DWT CYCCNT, якого немає в Cortex-M0+),
 * мітки часу подій з ISR (кнопка, кінець рядка UART), керування стендовою
 * фікстурою (генератор натискань, утримання SDA), stack painting і heap.
 */
#ifndef PLATFORM_H
#define PLATFORM_H

#include <stdint.h>
#include "bus.h"

typedef enum { SERVO_PAN = 0, SERVO_TILT = 1 } servo_id_t;
/* Службові GPIO для логічного аналізатора (docs/pinout.md):
 * CTRL — тривалість ctrl_task, EVT — реакція на кнопку, LONG — довга операція */
typedef enum { PROBE_LONG = 0, PROBE_CTRL = 1, PROBE_EVT = 2 } probe_id_t;
/* Виходи на стендову фікстуру (chips/bench-fixture) */
typedef enum { FIX_STIM_EN = 0, FIX_FAULT_SDA = 1 } fixture_id_t;

/* ------------------------------------------------------------------ час */
uint32_t plat_millis(void);
void     plat_delay_ms(uint32_t ms);
uint32_t plat_sysclk_hz(void);
/* Лічильник тактів ядра (48 МГц), 32 біти: переповнення кожні 89.5 с.
 * Різниця двох беззнакових значень коректна для інтервалів < 89.5 с. */
uint32_t plat_cycles(void);
/* Мікросекунди від старту, 32 біти: переповнення кожні 71.6 хв (лог EVT t_us) */
uint32_t plat_us(void);
/* Скільки разів спрацював захист монотонності лічильника (діагностика) */
uint32_t plat_tick_fixes(void);
void     plat_os_tick_rate(uint32_t hz);   /* ЛР4: узгодити HAL uwTick з configTICK_RATE_HZ */

/* UART (VCP) */
void plat_puts(const char *s);
void plat_puts_raw(const char *s);   /* ЛР4: аварійний вивід без HAL (FATAL) */
int  plat_getc(void);                 /* -1, якщо байта немає */
void plat_uart_rx_irq(int on);        /* 1 = RXNE-переривання + кільцевий буфер, 0 = опитування */
/* Мітка часу (такти) кінця рядка, зафіксована в ISR; 1 — є мітка */
int  plat_uart_eol_stamp(uint32_t *cyc);
typedef struct { uint32_t rx_bytes, ore, ring_ovf, ring_max; } uart_stats_t;
void plat_uart_stats(uart_stats_t *s);

/* Аналоговий вхід (потенціометр) */
int  plat_adc_read(uint16_t *value);

/* Серво: ширина імпульсу в мкс (TIM3: 1 тік = 1 мкс) */
void     plat_servo_set_us(servo_id_t ch, uint32_t us);
uint32_t plat_servo_get_us(servo_id_t ch);

void plat_led(int on);
void plat_led_toggle(void);
int  plat_button_pressed(void);       /* 1 = натиснута (активний 0 на піні) */
/* Подія кнопки з EXTI: 1 — була хоч одна (спадний фронт), *cyc — мітка ПЕРШОЇ
 * після попереднього виклику, *edges — скільки фронтів було (брязкіт) */
int  plat_button_event(uint32_t *cyc, uint32_t *edges);
void plat_probe(probe_id_t p, int level);
void plat_fixture(fixture_id_t f, int on);

/* Пам'ять */
uint32_t plat_stack_used(void);       /* байт, за stack painting           */
uint32_t plat_stack_reserved(void);   /* _Min_Stack_Size з лінкер-скрипта  */
void     plat_heap(uint32_t *arena, uint32_t *used, uint32_t *free_b);
void     plat_reset(void);            /* NVIC_SystemReset                  */

/* Шини для драйверів Devices/ */
const i2c_bus_t *plat_i2c_hw(void);   /* HAL I2C1 PB8/PB9                    */
const i2c_bus_t *plat_i2c_sw(void);   /* bit-bang на тих самих пінах         */
const spi_dev_t *plat_flash_spi(void);/* SPI1 PB3/PB4/PB5 + CS# PB10         */

/* Діагностика останньої помилки HAL I2C (HAL_I2C_GetError) */
uint32_t plat_i2c_hw_last_error(void);

#endif
