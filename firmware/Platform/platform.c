/**
 * platform.c — реалізація platform.h над STM32 HAL (Nucleo-C031C6).
 * Тут і лише тут прикладний код «зустрічається» з HAL.
 */
#include "platform.h"
#include "platform_isr.h"
#ifndef SUPERLOOP
#include "FreeRTOS.h"
#include "task.h"
#endif
#include "platform_isr.h"
#include "board.h"
#include <stdio.h>

/* ------------------------------------------------------------------ час */
uint32_t plat_millis(void)          { return HAL_GetTick(); }
/* ЛР4: після старту ядра — блокування задачі (vTaskDelay), а не зайняте очікування HAL_Delay */
void plat_delay_ms(uint32_t ms)
{
#ifdef SUPERLOOP
  HAL_Delay(ms); return;
#else
  if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) { HAL_Delay(ms); return; }
  TickType_t t = (TickType_t)((ms * configTICK_RATE_HZ + 999u) / 1000u);
  vTaskDelay(t ? t : 1u);
#endif
}

#ifdef SUPERLOOP   /* у super loop переривання нікого не будять */
void plat_btn_isr_hook(void) { }
void plat_rx_isr_hook(void) { }
#endif

/* ЛР4: SysTick спільний для HAL і FreeRTOS (той самий період); при тіку 100 Гц HAL
 * додає до uwTick 10 мс за переривання (uwTickFreq). Викликати до vTaskStartScheduler. */
void plat_os_tick_rate(uint32_t hz) { uwTickFreq = (HAL_TickFreqTypeDef)(1000u / hz); }
uint32_t plat_sysclk_hz(void)       { return HAL_RCC_GetSysClockFreq(); }

/* Cortex-M0+ не має блоку DWT, тож «лічильник циклів» складаємо з двох частин:
 * uwTick (мс, інкремент у SysTick_Handler) і SysTick->VAL (24 біти, рахує вниз
 * від LOAD = 47999 з частотою ядра). Читання атомарне (PRIMASK); якщо SysTick
 * уже перезавантажився, але переривання ще не обслужене (PENDSTSET), а VAL
 * встиг стати великим, — додаємо пропущену мілісекунду. Ціна виклику ≈ 40 тактів
 * (виміряно: STAT name=perf_cost, docs/metrics/). */
static volatile uint32_t tick_last, tick_fixes;

#ifdef DIAG_TICK
/* Діагностична збірка (make DIAG_TICK=1): записати сирі читання, коли «сирий»
 * лічильник іде назад, і вивести їх (docs/metrics/debug/). */
typedef struct { uint32_t m, v, p, pm, pv, pp, t; } diag_t;
static diag_t diag[8];
static uint32_t diag_n, diag_total, dpm, dpv, dpp, dpc, diag_calls;
static void diag_raw(uint32_t m, uint32_t v, uint32_t p, uint32_t c)
{
  diag_calls++;
  if (diag_calls > 1 && (int32_t)(c - dpc) < 0) {
    diag_total++;
    if (diag_n < 8) { diag_t x = { m, v, p, dpm, dpv, dpp, (uint32_t)(dpc - c) }; diag[diag_n++] = x; }
  }
  dpm = m; dpv = v; dpp = p; dpc = c;
}
void plat_tick_diag(void)
{
  char l[120];
  for (uint32_t i = 0; i < diag_n; i++) {
    snprintf(l, sizeof l, "DIAG i=%lu ms=%lu val=%lu pend=%lu | prev ms=%lu val=%lu pend=%lu | back_cyc=%lu\r\n",
             (unsigned long)i, (unsigned long)diag[i].m, (unsigned long)diag[i].v, (unsigned long)diag[i].p,
             (unsigned long)diag[i].pm, (unsigned long)diag[i].pv, (unsigned long)diag[i].pp, (unsigned long)diag[i].t);
    plat_puts(l);
  }
  snprintf(l, sizeof l, "DIAG total_back=%lu calls=%lu\r\n", (unsigned long)diag_total, (unsigned long)diag_calls);
  plat_puts(l);
  diag_n = 0;
}
#endif

static inline void tick_read(uint32_t *ms, uint32_t *sub)
{
  uint32_t pm = __get_PRIMASK();
  __disable_irq();
  uint32_t m = uwTick, v = SysTick->VAL, load = SysTick->LOAD;
  uint32_t step = uwTickFreq;                     /* мс за період SysTick: 1 (1 кГц) або 10 (100 Гц, ЛР4 §7.2.6) */
  uint32_t cpm = step == 1u ? load + 1u : (load + 1u) / step;   /* тактів на мілісекунду (без ділення при 1 кГц) */
  if ((SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) && v > (load >> 1)) m += step;
  /* Захист монотонності. Виміряно в ЛР3 (docs/lab3-report.md, проблема 2): у Wokwi
   * трапляються читання, коли VAL уже перезавантажився, а uwTick ще ні і PENDSTSET
   * не видно, — значення «відстрибує» назад на 1 мс. Якщо нове значення менше за
   * попереднє менш ніж на період SysTick — це саме такий випадок: додаємо 1 мс. */
  uint32_t c = m * cpm + (load - v);
  int32_t d = (int32_t)(c - tick_last);
  if (d < 0 && d > -(int32_t)(load + 1u)) { m += step; c += load + 1u; tick_fixes++; }
#ifdef DIAG_TICK
  diag_raw(m, v, (uint32_t)d, c);                  /* після виправлення: чи лишились кроки назад */
#endif
  tick_last = c;
  __set_PRIMASK(pm);
  *ms = m;
  *sub = load - v;                /* тактів від початку поточного періоду SysTick */
}

uint32_t plat_cycles(void)
{
  uint32_t ms, sub;
  tick_read(&ms, &sub);
  uint32_t load = SysTick->LOAD + 1u;
  return ms * (uwTickFreq == 1u ? load : load / uwTickFreq) + sub;   /* mod 2^32 — узгоджено для різниць */
}

uint32_t plat_tick_fixes(void) { return tick_fixes; }

uint32_t plat_us(void)
{
  uint32_t ms, sub;
  tick_read(&ms, &sub);
  return ms * 1000u + sub / (HAL_RCC_GetHCLKFreq() / 1000000u);
}

/* ------------------------------------------------- кнопка (EXTI10, спад) */
static volatile uint32_t btn_cyc, btn_edges;
static volatile uint8_t  btn_pending;
volatile uint32_t plat_isr_masked;

void HAL_GPIO_EXTI_Falling_Callback(uint16_t pin)      /* контекст ISR */
{
  if (pin != BOARD_BTN_PIN) return;
  if (__get_PRIMASK()) plat_isr_masked++;          /* ЛР4: ISR увійшов при PRIMASK=1 — так не буває на реальному M0+ */
  btn_edges++;
  if (!btn_pending) { btn_cyc = plat_cycles(); btn_pending = 1; plat_btn_isr_hook(); }   /* перший фронт: розбудити задачу btn */
}

int plat_button_event(uint32_t *cyc, uint32_t *edges)
{
  if (!btn_pending) return 0;
  /* критична секція: три змінні мають бути узгоджені між собою */
  __disable_irq();
  *cyc = btn_cyc; *edges = btn_edges;
  btn_edges = 0; btn_pending = 0;
  __enable_irq();
  return 1;
}

/* ------------------------------------------------------- фікстура стенда */
void plat_fixture(fixture_id_t f, int on)
{
  GPIO_TypeDef *port = f == FIX_STIM_EN ? BOARD_STIM_EN_PORT : BOARD_FAULT_SDA_PORT;
  uint16_t pin       = f == FIX_STIM_EN ? BOARD_STIM_EN_PIN  : BOARD_FAULT_SDA_PIN;
  if (on) port->BSRR = pin; else port->BRR = pin;
}

/* ---------------------------------------------------------------- пам'ять */
extern uint32_t _estack, _Min_Stack_Size, _end;
#define STACK_PATTERN 0xDEADBEEFu
static uint32_t *stack_bottom(void) { return (uint32_t *)((uint32_t)&_estack - (uint32_t)&_Min_Stack_Size); }

/* Викликається першим рядком main(): заповнити резерв стека шаблоном,
 * не чіпаючи поточний кадр (16 слів запасу нижче SP). */
void plat_stack_paint(void)
{
  uint32_t *p = stack_bottom();
  uint32_t *sp = (uint32_t *)__get_MSP();
  while (p < sp - 16) *p++ = STACK_PATTERN;
}

uint32_t plat_stack_used(void)
{
  uint32_t *p = stack_bottom();
  while (p < &_estack && *p == STACK_PATTERN) p++;
  return (uint32_t)&_estack - (uint32_t)p;     /* == reserved -> вихід за межі резерву */
}
uint32_t plat_stack_reserved(void) { return (uint32_t)&_Min_Stack_Size; }

uint32_t sysmem_heap_arena(void);               /* Core/Src/sysmem.c */
void plat_heap(uint32_t *arena, uint32_t *used, uint32_t *free_b)
{
  /* Без mallinfo(): див. sysmem_heap_arena(). used — верхня межа (усе виділене через _sbrk) */
  *arena = sysmem_heap_arena(); *used = *arena; *free_b = 0;
}

/* ЛР4: скид викликається із задачі (стек PSP). Модель Wokwi після NVIC_SystemReset лишала CONTROL.SPSEL = 1
 * і не стартувала знову (сценарії E7/E8, проблема 10), тож перед скидом — назад на MSP, SysTick і переривання вимкнено. */
void plat_reset(void)
{
  __disable_irq();
  SysTick->CTRL = 0;
  __set_CONTROL(0);
  __ISB();
  NVIC_SystemReset();
}

/* ----------------------------------------------------------------- UART */
/* ЛР4: аварійний вивід (FATAL у хуках ОС / HardFault) — напряму в TDR, минаючи HAL і м'ютекс:
 * якщо збій стався, поки інша задача була всередині HAL_UART_Transmit, HAL відповів би BUSY */
void plat_puts_raw(const char *s)
{
  while (*s) { while (!(USART2->ISR & USART_ISR_TXE_TXFNF)) { } USART2->TDR = (uint8_t)*s++; }
  while (!(USART2->ISR & USART_ISR_TC)) { }
}

void plat_puts(const char *s)
{
  const char *e = s;
  while (*e) e++;
  if (e != s) HAL_UART_Transmit(&huart2, (const uint8_t *)s, (uint16_t)(e - s), 100);
}

/* Прийом: або RXNE-переривання з кільцевим буфером (за замовчуванням), або
 * опитування з головного циклу, як у ЛР2 (для експерименту «потік команд»).
 * USART2 на C031 не має FIFO: апаратний буфер — 1 байт, при 115200 Бод
 * наступний байт приходить через 86.8 мкс; якщо його не забрати — ORE. */
#define RXQ_SIZE 128u
#define EOLQ_SIZE 8u
static volatile uint8_t  rxq[RXQ_SIZE];
static volatile uint16_t rx_head, rx_tail;
static volatile uint32_t eolq[EOLQ_SIZE];
static volatile uint8_t  eol_head, eol_tail;
static volatile uint32_t rx_bytes, rx_ore, rx_ovf, rx_max;
static uint8_t rx_irq;

static void eol_push(uint32_t t)
{
  uint8_t n = (uint8_t)((eol_head + 1u) % EOLQ_SIZE);
  if (n != eol_tail) { eolq[eol_head] = t; eol_head = n; }
}

void plat_uart_isr(void)                                  /* USART2_IRQHandler */
{
  uint32_t isr = USART2->ISR;
  if (isr & USART_ISR_ORE) { USART2->ICR = USART_ICR_ORECF; rx_ore++; }
  if (isr & USART_ISR_RXNE_RXFNE) {
    uint8_t c = (uint8_t)USART2->RDR;
    uint16_t n = (uint16_t)((rx_head + 1u) % RXQ_SIZE);
    rx_bytes++;
    if (n == rx_tail) { rx_ovf++; return; }
    rxq[rx_head] = c; rx_head = n;
    uint32_t fill = (rx_head + RXQ_SIZE - rx_tail) % RXQ_SIZE;
    if (fill > rx_max) rx_max = fill;
    if (c == '\n' || c == '\r') { eol_push(plat_cycles()); plat_rx_isr_hook(); }
    else if (fill >= RXQ_SIZE / 2u) plat_rx_isr_hook();   /* кільце наполовину: розбудити cmd, не чекаючи кінця рядка */
  }
}

void plat_uart_rx_irq(int on)
{
  rx_irq = (uint8_t)(on != 0);
  if (on) {
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    SET_BIT(USART2->CR1, USART_CR1_RXNEIE_RXFNEIE);
    HAL_NVIC_SetPriority(USART2_IRQn, BOARD_IRQ_PRIO_UART, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
  } else {
    CLEAR_BIT(USART2->CR1, USART_CR1_RXNEIE_RXFNEIE);
    HAL_NVIC_DisableIRQ(USART2_IRQn);
  }
}

int plat_getc(void)
{
  if (rx_irq) {
    if (rx_tail == rx_head) return -1;
    int c = rxq[rx_tail];
    rx_tail = (uint16_t)((rx_tail + 1u) % RXQ_SIZE);
    return c;
  }
  if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE)) { __HAL_UART_CLEAR_OREFLAG(&huart2); rx_ore++; }
  if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) {
    int c = (int)(huart2.Instance->RDR & 0xFFu);
    rx_bytes++;
    if (c == '\n' || c == '\r') eol_push(plat_cycles());   /* мітка = момент, коли цикл ПОБАЧИВ байт */
    return c;
  }
  return -1;
}

int plat_uart_eol_stamp(uint32_t *cyc)
{
  if (eol_tail == eol_head) return 0;
  *cyc = eolq[eol_tail];
  eol_tail = (uint8_t)((eol_tail + 1u) % EOLQ_SIZE);
  return 1;
}

void plat_uart_stats(uart_stats_t *s)
{
  s->rx_bytes = rx_bytes; s->ore = rx_ore; s->ring_ovf = rx_ovf; s->ring_max = rx_max;
}

/* ------------------------------------------------------------------ ADC */
/* ЛР4: регістровий доступ замість HAL_ADC_Start/PollForConversion/Stop (−0.6 КБ flash,
 * ядро FreeRTOS інакше не вміщалось). Конфігурація (канал, 12 біт, 39.5 циклу) — HAL_ADC_Init у main.c.
 * Послідовність та сама, що в HAL: увімкнути -> ADSTART -> EOC -> DR -> вимкнути. */
int plat_adc_read(uint16_t *value)
{
  /* Очікування — лічильником ітерацій, а не plat_cycles(): у Wokwi один виклик лічильника
   * тактів «коштує» ~39 мкс модельного часу (BENCH, docs/lab4-report.md, проблема 5). */
  ADC_TypeDef *a = hadc1.Instance;
  uint32_t guard = 20000u;
  if (!(a->CR & ADC_CR_ADEN)) {
    a->ISR = ADC_ISR_ADRDY;
    a->CR |= ADC_CR_ADEN;
    while (!(a->ISR & ADC_ISR_ADRDY)) if (!--guard) return BUS_TIMEOUT;
  }
  a->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
  a->CR |= ADC_CR_ADSTART;
  while (!(a->ISR & ADC_ISR_EOC)) if (!--guard) return BUS_TIMEOUT;
  *value = (uint16_t)a->DR;
  a->CR |= ADC_CR_ADDIS;                              /* як HAL_ADC_Stop: вимкнути до наступного виміру */
  while (a->CR & ADC_CR_ADEN) if (!--guard) return BUS_TIMEOUT;
  return BUS_OK;
}

/* ---------------------------------------------------------------- серво */
static uint32_t servo_ch(servo_id_t ch) { return ch == SERVO_PAN ? TIM_CHANNEL_1 : TIM_CHANNEL_2; }
void plat_servo_set_us(servo_id_t ch, uint32_t us) { __HAL_TIM_SET_COMPARE(&htim3, servo_ch(ch), us); }
uint32_t plat_servo_get_us(servo_id_t ch)          { return __HAL_TIM_GET_COMPARE(&htim3, servo_ch(ch)); }

/* ----------------------------------------------------------------- GPIO */
void plat_led(int on)    { HAL_GPIO_WritePin(BOARD_LED_PORT, BOARD_LED_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET); }
void plat_led_toggle(void) { HAL_GPIO_TogglePin(BOARD_LED_PORT, BOARD_LED_PIN); }
int  plat_button_pressed(void) { return HAL_GPIO_ReadPin(BOARD_BTN_PORT, BOARD_BTN_PIN) == GPIO_PIN_RESET; }

void plat_probe(probe_id_t p, int level)        /* один запис у BSRR/BRR */
{
  static GPIO_TypeDef *const port[3] = { BOARD_PROBE_LONG_PORT, BOARD_PROBE_CTRL_PORT, BOARD_PROBE_EVT_PORT };
  static const uint16_t pin[3] = { BOARD_PROBE_LONG_PIN, BOARD_PROBE_CTRL_PIN, BOARD_PROBE_EVT_PIN };
  if (level) port[p]->BSRR = pin[p]; else port[p]->BRR = pin[p];
}

/* ============================================================ I2C (HAL) */
#if BOARD_I2C_HAL
static int hal_to_bus(HAL_StatusTypeDef st, const I2C_HandleTypeDef *h)
{
  if (st == HAL_OK) return BUS_OK;
  if (h && (h->ErrorCode & HAL_I2C_ERROR_AF)) return BUS_NACK;
  if (st == HAL_TIMEOUT || (h && (h->ErrorCode & HAL_I2C_ERROR_TIMEOUT))) return BUS_TIMEOUT;
  return BUS_ERROR;
}

static int hw_i2c_write(void *ctx, uint8_t a, const uint8_t *d, size_t n)
{
  I2C_HandleTypeDef *h = ctx;
  return hal_to_bus(HAL_I2C_Master_Transmit(h, (uint16_t)(a << 1), (uint8_t *)d, (uint16_t)n, 10), h);
}

static int hw_i2c_write_read(void *ctx, uint8_t a, const uint8_t *w, size_t wn, uint8_t *r, size_t rn)
{
  I2C_HandleTypeDef *h = ctx;
  if (wn == 1)   /* адреса регістру + repeated START + читання */
    return hal_to_bus(HAL_I2C_Mem_Read(h, (uint16_t)(a << 1), w[0], I2C_MEMADD_SIZE_8BIT, r, (uint16_t)rn, 10), h);
  int st = hal_to_bus(HAL_I2C_Master_Transmit(h, (uint16_t)(a << 1), (uint8_t *)w, (uint16_t)wn, 10), h);
  if (st != BUS_OK) return st;
  return hal_to_bus(HAL_I2C_Master_Receive(h, (uint16_t)(a << 1), r, (uint16_t)rn, 10), h);
}

static const i2c_bus_t i2c_hw = { hw_i2c_write, hw_i2c_write_read, &hi2c1 };
const i2c_bus_t *plat_i2c_hw(void) { return &i2c_hw; }
uint32_t plat_i2c_hw_last_error(void) { return HAL_I2C_GetError(&hi2c1); }
#else
const i2c_bus_t *plat_i2c_hw(void) { return NULL; }   /* немає: див. BOARD_I2C_HAL у board.h */
uint32_t plat_i2c_hw_last_error(void) { return 0; }
#endif

/* ======================================================= I2C (bit-bang) */
/* Обхід дефекту моделі I2C STM32C0 у Wokwi (немає тактів SCL у фазі
 * читання, див. docs/captures/analysis.md §A1). Ті самі піни PB8/PB9,
 * open-drain + pull-up, напівперіод ≈ 5 мкс (~100 кГц). На реальній
 * платі використовується plat_i2c_hw(). */
#define SW_HALF_LOOPS 1u   /* підібрано за LA: див. analysis.md §A3 */
static int sw_active;

static void sw_delay(void) { for (volatile uint32_t i = 0; i < SW_HALF_LOOPS; i++) { } }
#define SCL_H() (BOARD_I2C_PORT->BSRR = BOARD_I2C_SCL_PIN)
#define SCL_L() (BOARD_I2C_PORT->BRR  = BOARD_I2C_SCL_PIN)
#define SDA_H() (BOARD_I2C_PORT->BSRR = BOARD_I2C_SDA_PIN)   /* відпустити (OD) */
#define SDA_L() (BOARD_I2C_PORT->BRR  = BOARD_I2C_SDA_PIN)
#define SDA_R() ((BOARD_I2C_PORT->IDR & BOARD_I2C_SDA_PIN) != 0u)

static void sw_attach(void)
{
  if (sw_active) return;
#if BOARD_I2C_HAL
  HAL_I2C_DeInit(&hi2c1);
#endif
  GPIO_InitTypeDef g = {0};
  g.Pin = BOARD_I2C_SCL_PIN | BOARD_I2C_SDA_PIN;
  g.Mode = GPIO_MODE_OUTPUT_OD; g.Pull = GPIO_PULLUP; g.Speed = GPIO_SPEED_FREQ_HIGH;
  SDA_H(); SCL_H();
  HAL_GPIO_Init(BOARD_I2C_PORT, &g);
  sw_active = 1;
}
/* SDA як вхід під час читання: модель Wokwi не повертає рівень OD-виходу в IDR */
static void sda_input(int in)
{
  uint32_t pos = 9u * 2u;   /* PB9 */
  uint32_t m = BOARD_I2C_PORT->MODER & ~(3u << pos);
  BOARD_I2C_PORT->MODER = in ? m : (m | (1u << pos));
}
/* Перед START шина має бути вільна (SDA = 1). Якщо SDA утримується в 0
 * (несправний slave або фікстура FAULT_SDA), чекаємо так само, як HAL чекає
 * прапорець BUSY (I2C_TIMEOUT_BUSY = 25 мс), — це блокувальне очікування. */
#define SW_BUSY_TIMEOUT_MS 25u
static int sw_bus_free(void)
{
  uint32_t t0 = HAL_GetTick();
  sda_input(1);
  while (!SDA_R()) {
    if (HAL_GetTick() - t0 >= SW_BUSY_TIMEOUT_MS) { sda_input(0); return 0; }
#ifndef SUPERLOOP
    /* ЛР4, проблема «голодування»: у ЛР3 це очікування крутилось у циклі; у задачі ctrl
     * (пріоритет 4) воно забирало ВЕСЬ процесор (25 мс зайнятості при періоді 20 мс) —
     * cmd не міг виконати навіть «fault off». Тепер задача блокується на 1 тік між перевірками. */
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) vTaskDelay(1);
#endif
  }
  sda_input(0);
  return 1;
}
static void sw_start(void) { sda_input(0); SDA_H(); SCL_H(); sw_delay(); SDA_L(); sw_delay(); SCL_L(); }
static void sw_stop(void)  { sda_input(0); SDA_L(); sw_delay(); SCL_H(); sw_delay(); SDA_H(); sw_delay(); }
static int sw_wbyte(uint8_t b)                      /* 1 = ACK */
{
  sda_input(0);
  for (int i = 7; i >= 0; i--) {
    if (b & (1u << i)) SDA_H(); else SDA_L();
    sw_delay(); SCL_H(); sw_delay(); SCL_L();
  }
  SDA_H(); sda_input(1); sw_delay(); SCL_H(); sw_delay();
  int ack = !SDA_R();
  SCL_L(); sda_input(0);
  return ack;
}
static uint8_t sw_rbyte(int ack)
{
  uint8_t b = 0;
  SDA_H(); sda_input(1);
  for (int i = 0; i < 8; i++) {
    sw_delay(); SCL_H(); sw_delay();
    b = (uint8_t)((b << 1) | (SDA_R() ? 1u : 0u));
    SCL_L();
  }
  sda_input(0);
  if (ack) SDA_L(); else SDA_H();
  sw_delay(); SCL_H(); sw_delay(); SCL_L(); SDA_H();
  return b;
}
static int sw_i2c_write(void *ctx, uint8_t a, const uint8_t *d, size_t n)
{
  (void)ctx; sw_attach();
  if (!sw_bus_free()) return BUS_TIMEOUT;
  sw_start();
  int st = sw_wbyte((uint8_t)(a << 1)) ? BUS_OK : BUS_NACK;
  for (size_t i = 0; st == BUS_OK && i < n; i++) if (!sw_wbyte(d[i])) st = BUS_NACK;
  sw_stop();
  return st;
}
static int sw_i2c_write_read(void *ctx, uint8_t a, const uint8_t *w, size_t wn, uint8_t *r, size_t rn)
{
  (void)ctx; sw_attach();
  if (!sw_bus_free()) return BUS_TIMEOUT;
  sw_start();
  int st = sw_wbyte((uint8_t)(a << 1)) ? BUS_OK : BUS_NACK;
  for (size_t i = 0; st == BUS_OK && i < wn; i++) if (!sw_wbyte(w[i])) st = BUS_NACK;
  if (st == BUS_OK) {
    sw_start();                                    /* repeated START */
    if (!sw_wbyte((uint8_t)((a << 1) | 1u))) st = BUS_NACK;
    for (size_t i = 0; st == BUS_OK && i < rn; i++) r[i] = sw_rbyte(i + 1 < rn);
  }
  sw_stop();
  return st;
}
static const i2c_bus_t i2c_sw = { sw_i2c_write, sw_i2c_write_read, 0 };
const i2c_bus_t *plat_i2c_sw(void) { return &i2c_sw; }

/* ================================================================= SPI */
static void spi_select(void *ctx, int active)
{
  (void)ctx;
  if (active) BOARD_FLASH_CS_PORT->BRR = BOARD_FLASH_CS_PIN;   /* CS# low  */
  else        BOARD_FLASH_CS_PORT->BSRR = BOARD_FLASH_CS_PIN;  /* CS# high */
}

static int spi_transfer(void *ctx, const uint8_t *tx, uint8_t *rx, size_t n)
{
  /* ЛР4: регістровий обмін байтами замість HAL_SPI_TransmitReceive (−1.2 КБ flash).
   * Налаштування SPI1 (режим 0, 8 біт, дільник) — HAL_SPI_Init у main.c. */
  SPI_TypeDef *s = ((SPI_HandleTypeDef *)ctx)->Instance;
  volatile uint8_t *dr = (volatile uint8_t *)&s->DR;      /* 8-бітний доступ до FIFO */
  s->CR2 |= SPI_CR2_FRXTH;                                /* RXNE на кожен байт */
  if (!(s->CR1 & SPI_CR1_SPE)) s->CR1 |= SPI_CR1_SPE;
  for (size_t i = 0; i < n; i++) {
    uint32_t guard = 100000u;
    while (!(s->SR & SPI_SR_TXE)) if (!--guard) return BUS_TIMEOUT;
    *dr = tx ? tx[i] : 0xFFu;                             /* фіктивні байти = 0xFF */
    while (!(s->SR & SPI_SR_RXNE)) if (!--guard) return BUS_TIMEOUT;
    uint8_t b = *dr;
    if (rx) rx[i] = b;
  }
  while (s->SR & SPI_SR_BSY) { }
  return BUS_OK;
}

static void spi_delay_us(void *ctx, uint32_t us)
{
  (void)ctx;
  uint32_t ms = (us + 999u) / 1000u;   /* SysTick 1 мс — достатньо для tPP/tSE */
  plat_delay_ms(ms ? ms : 1u);        /* ЛР4: задача блокується, процесор віддається іншим */
}

static const spi_dev_t flash_spi = { spi_select, spi_transfer, spi_delay_us, &hspi1 };
const spi_dev_t *plat_flash_spi(void) { return &flash_spi; }
