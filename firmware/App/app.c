/**
 * app.c — ЛР4: прошивка Motion-Mirroring Teleoperator на FreeRTOS.
 *
 * Той самий продукт, що й у ЛР3 (тег lab3), ті самі драйвери і прикладна логіка
 * (attitude, servo_map, traj, selftest, cli, perf, evlog); змінено організацію
 * виконання: замість одного циклу — задачі з пріоритетами (docs/rtos-design.md).
 *
 *   задача  пріор.  запуск                         що робить
 *   btn       5     сповіщення з EXTI ISR           реакція на кнопку (FR-07), вимір ctxsw
 *   ctrl      4     xTaskDelayUntil 20 мс           ADC + IMU + fusion + серво, запис/відтворення (FR-01…06, 09, 11)
 *   cmd       3     сповіщення з USART ISR          розбір команд, відповіді
 *   store     3     черга qStore                    запис/читання сторінок траєкторії у W25Q64
 *   log       2     черга qEv / тайм-аут 1 с        рядки EVT, MODE, ALARM, телеметрія TEL (FR-10)
 *   hog       2     сповіщення                      лише для експериментів §7.2 (інверсія, голодування)
 *   long      1     черга qLong                     dump, erase n, rec check — довгі операції
 *   IDLE      0     ядро                            простій (з нього рахується LOAD)
 *
 * Спільні ресурси: UART TX — м'ютекс mUart (рядок цілком), SPI flash — м'ютекс mFlash
 * (сторінка / сектор). I²C має одного власника — ctrl. ISR лише ставлять мітку часу
 * і будять свою задачу.
 * Командний інтерфейс і формати рядків — як у ЛР3 (нові команди лише додано).
 * Не знає про HAL: лише platform.h, Devices/, App/ і FreeRTOS.
 */
#include "app.h"
#include "platform.h"
#include "selftest.h"
#include "attitude.h"
#include "servo_map.h"
#include "cli.h"
#include "perf.h"
#include "evlog.h"
#include "traj.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include <stdio.h>
#include <string.h>

#ifndef FW_GIT
#define FW_GIT "nogit"
#endif

#define IMU_LOST_MS      100u     /* FR-09 */
#define DEBOUNCE_MS      20u      /* FR-07 */
#define REPROBE_MS       500u
#define CTRL_TOL_US      1000u    /* FR-04: 20 ± 1 мс */
#define SCRATCH_BASE     0x020000u

/* пріоритети (чим жорсткіший дедлайн — тим вищий) */
enum { PRIO_LONG = 1, PRIO_LOG = 2, PRIO_HOG = 2, PRIO_CMD = 3, PRIO_STORE = 3, PRIO_CTRL = 4, PRIO_BTN = 5 };
/* стеки, слів (4 Б); підібрано за виміряним high water mark (команда tasks) */
#ifndef STK_BTN
#define STK_BTN   96
#endif
#ifndef STK_CTRL
#define STK_CTRL  128
#endif
#ifndef STK_CMD
#define STK_CMD   320
#endif
#ifndef STK_STORE
#define STK_STORE 112
#endif
#ifndef STK_LOG
#define STK_LOG   232
#endif
#ifndef STK_HOG
#define STK_HOG   48
#endif
#ifndef STK_LONG
#define STK_LONG  256
#endif
enum { T_IDLE = 0, T_BTN, T_CTRL, T_CMD, T_STORE, T_LOG, T_HOG, T_LONG, T_N };
static const char *const TASK_NAME[T_N] = { "IDLE", "btn", "ctrl", "cmd", "store", "log", "hog", "long" };
static const uint16_t TASK_STK[T_N] = { configMINIMAL_STACK_SIZE, STK_BTN, STK_CTRL, STK_CMD, STK_STORE, STK_LOG, STK_HOG, STK_LONG };

typedef enum { M_MANUAL = 0, M_MIRROR, M_RECORD, M_PLAY, M_COUNT } app_mode_t;
static const char *const MODE_NAME[M_COUNT] = { "MANUAL", "MIRROR", "RECORD", "PLAYBACK" };

/* ------------------------------------------------------------ вимірювання (ті самі імена, що в ЛР3) */
enum {
  S_LOOP, S_CTRL, S_IMU, S_FUSION, S_ADC, S_CLI, S_TEL, S_EVLOG, S_BTN_LAT, S_BTN, S_CMD_LAT,
  S_REC_ERASE, S_REC_FLUSH, S_PLAY_LOAD, S_DUMP, S_ERASE, S_IMU_LOST, S_LONG_STEP, S_PERF,
  S_TICK, S_CTXSW, S_COUNT
};
static perf_stat_t g_s[S_COUNT] = {
  { .name = "loop" }, { .name = "ctrl" }, { .name = "imu_read" }, { .name = "fusion" }, { .name = "adc" }, { .name = "cli" }, { .name = "tel" }, { .name = "evlog" },
  { .name = "btn_latency" }, { .name = "btn_task" }, { .name = "cmd_latency" }, { .name = "rec_erase" }, { .name = "rec_flush" }, { .name = "play_load" },
  { .name = "dump" }, { .name = "erase_sector" }, { .name = "imu_lost_react" }, { .name = "long_step" }, { .name = "perf_cost" },
  { .name = "os_tick" }, { .name = "ctxsw" },
};
static perf_jit_t g_jit;
static uint32_t g_mhz, g_cyc_ms;
static uint32_t g_load_x10, g_load_max_x10;
static uint32_t g_btn_bounce, g_btn_count, g_i2c_err, g_imu_bad, g_flash_err;
static volatile uint32_t g_ev_total, g_ev_drop;

/* --------------------------------------------------------------- ОС */
static TaskHandle_t hBtn, hCtrl, hCmd, hStore, hLog, hHog, hLong;
static QueueHandle_t qEv, qMode, qStore, qLong;
static SemaphoreHandle_t mUart, mFlash, invMutex, invSem;
#define NB_BTN   1u
#define NB_CTXSW 2u

/* --------------------------------------------------------------- стан */
static selftest_ctx_t g_st;
static attitude_t     g_att;
static servo_filter_t g_pan, g_tilt;
static volatile app_mode_t g_mode = M_MANUAL;
static volatile int g_tel = 1, g_evlog_on = 1, g_btn_test, g_imu_lost;
static int      g_imu_first_seen, g_adc_first_seen;
static volatile uint32_t g_telp = 1000u;
static volatile uint16_t g_pot;
static volatile uint32_t g_period_ms = 20u, g_rate_req, g_stats_req;
static uint32_t g_imu_last_ok_ms, g_imu_fail_cyc, g_reprobe_ms;
static uint32_t g_btn_last_cyc;
static int      g_btn_seen;
static volatile int g_rx_poll;

/* FR-11: два буфери сторінок — або запис (ctrl заповнює, store програмує), або відтворення
 * (store читає наперед, ctrl бере зразки). dump / rec check — окремий буфер задачі long. */
static uint8_t  g_buf[2][TRAJ_PAGE_SIZE];
static uint8_t  g_dbuf[TRAJ_PAGE_SIZE];
static volatile int g_rec_active, g_rec_ready;
static uint8_t  g_rb;
static uint16_t g_rec_n, g_rec_seq;
static uint32_t g_rec_total;
static volatile int16_t g_play_n[2];  /* -1 — завантажується, 0 — немає запису, >0 — зразків */
static uint8_t  g_play_cur;
static uint16_t g_play_i, g_play_seq;
static uint16_t g_dump_seq;
static uint32_t g_dump_lines;

enum { ST_REC_ERASE, ST_FLUSH, ST_PLAY_LOAD, ST_INV };
typedef struct { uint8_t op, buf; uint16_t seq, n; } store_msg_t;
enum { L_DUMP, L_ERASE, L_CHECK, L_INV, L_SELFTEST };
typedef struct { uint8_t op; uint8_t arg; } long_msg_t;

/* експерименти §7.2 */
static volatile int g_starve;
static volatile uint32_t g_ctxsw_t0, g_inv_t0, g_inv_hold, g_inv_wait;
static volatile int g_inv_got;
#define TR_N 32u
static uint32_t g_tr_cyc[TR_N];
static uint8_t  g_tr_id[TR_N];
static volatile uint32_t g_tr_n;
static volatile int g_tr_on;
static uint32_t g_snap_run[T_N], g_snap_total;

static inline uint32_t cyc(void) { return plat_cycles(); }
static uint32_t us_of(uint32_t c) { return c / g_mhz; }
static int os_running(void) { return xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED; }

static void say(const char *s)
{
  if (!os_running()) { plat_puts(s); return; }
  xSemaphoreTake(mUart, portMAX_DELAY);
  plat_puts(s);
  xSemaphoreGive(mUart);
}

static void ev(ev_id_t id, int32_t arg)
{
  ev_t e = { plat_us(), arg, (uint8_t)id };
  taskENTER_CRITICAL(); g_ev_total++; taskEXIT_CRITICAL();
  if (xQueueSend(qEv, &e, 0) != pdPASS) { taskENTER_CRITICAL(); g_ev_drop++; taskEXIT_CRITICAL(); }
}

static void flash_lock(void)   { if (os_running()) xSemaphoreTake(mFlash, portMAX_DELAY); }
static void flash_unlock(void) { if (os_running()) xSemaphoreGive(mFlash); }

/* ------------------------------------------------------------ ISR -> задачі (виклик з Platform/) */
static inline uint32_t primask(void) { uint32_t r; __asm volatile ("mrs %0, primask" : "=r"(r)); return r; }
volatile uint32_t g_os_heal;
extern volatile uint32_t plat_isr_masked;
void plat_btn_isr_hook(void)
{
  if (!os_running() || !hBtn || primask()) return;   /* PRIMASK=1: вхід посеред критичної секції (Wokwi), задача сама опитає за ≤ 10 мс */
  BaseType_t woken = pdFALSE;
  xTaskNotifyFromISR(hBtn, NB_BTN, eSetBits, &woken);
  portYIELD_FROM_ISR(woken);
}

void plat_rx_isr_hook(void)
{
  if (!os_running() || !hCmd || primask()) return;   /* PRIMASK=1: вхід посеред критичної секції (Wokwi), задача сама опитає за ≤ 10 мс */
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR(hCmd, &woken);
  portYIELD_FROM_ISR(woken);
}

volatile int g_os_tick_meas;
void plat_tick_cost(uint32_t c) { perf_add(&g_s[S_TICK], c); }

void trace_switch_in(uint8_t id)
{
  if (g_tr_on && g_tr_n < TR_N) { g_tr_cyc[g_tr_n] = plat_cycles(); g_tr_id[g_tr_n] = id; g_tr_n++; }
}

void app_assert_failed(int line)
{
  char l[40];
  snprintf(l, sizeof l, "FATAL assert line=%d\r\n", line);
  plat_puts_raw(l);
  __asm volatile ("cpsid i");
  for (;;) { }
}

void vApplicationStackOverflowHook(TaskHandle_t t, char *name)
{
  (void)t;
  char l[48];
  snprintf(l, sizeof l, "FATAL stack overflow in %s\r\n", name);
  plat_puts_raw(l);
  __asm volatile ("cpsid i");
  for (;;) { }
}

void vApplicationMallocFailedHook(void)
{
  char l[64];
  snprintf(l, sizeof l, "FATAL malloc failed (OS heap) free=%lu total=%lu\r\n",
           (unsigned long)xPortGetFreeHeapSize(), (unsigned long)configTOTAL_HEAP_SIZE);
  plat_puts_raw(l);
  __asm volatile ("cpsid i");
  for (;;) { }
}

/* ------------------------------------------------------------ флеш (FR-11) */
static int flash_read_page(uint16_t seq, uint8_t *buf, uint16_t *n)
{
  flash_lock();
  int st = w25q_read(&g_st.flash, traj_page_addr(seq), buf, TRAJ_PAGE_SIZE);
  flash_unlock();
  if (st != BUS_OK) { g_flash_err++; return TRAJ_BAD; }
  return traj_check(buf, seq, n);
}

static void store_send(uint8_t op, uint8_t buf, uint16_t seq, uint16_t n)
{
  store_msg_t m = { op, buf, seq, n };
  if (xQueueSend(qStore, &m, 0) != pdPASS) g_flash_err++;
}

/* --- запис: виконується в ctrl, повільна частина — у store */
static void rec_flush(void)
{
  if (!g_rec_n) return;
  store_send(ST_FLUSH, g_rb, g_rec_seq, g_rec_n);
  g_rb ^= 1u; g_rec_seq++; g_rec_n = 0;
}

static void rec_start(void)
{
  g_rec_ready = 0; g_rec_active = 1; g_rec_n = 0; g_rec_seq = 0; g_rec_total = 0; g_rb = 0;
  store_send(ST_REC_ERASE, 0, 0, 0);                 /* стирання 2 секторів — у store, ctrl не чекає */
}

static void rec_stop(void)
{
  if (!g_rec_active) return;
  rec_flush();
  g_rec_active = 0;
  ev(EV_REC_DONE, (int32_t)g_rec_total);
}

static void rec_sample(void)
{
  if (!g_rec_ready) return;                          /* сектори ще стираються */
  traj_sample_t s = { (uint16_t)plat_servo_get_us(SERVO_PAN), (uint16_t)plat_servo_get_us(SERVO_TILT) };
  traj_put(g_buf[g_rb], g_rec_n++, s);
  g_rec_total++;
  if (g_rec_n == TRAJ_PER_PAGE) rec_flush();
  if (g_rec_total >= TRAJ_TARGET || g_rec_seq >= TRAJ_PAGES) rec_stop();
}

/* --- відтворення: ctrl бере зразки з поточного буфера, store читає наступну сторінку наперед */
static void play_start(void)
{
  g_play_cur = 0; g_play_i = 0;
  g_play_n[0] = g_play_n[1] = -1;
  store_send(ST_PLAY_LOAD, 0, 1, 0);                 /* seq=1: почати з першої сторінки */
  store_send(ST_PLAY_LOAD, 1, 0, 0);
}

static void play_step(void)
{
  int16_t n = g_play_n[g_play_cur];
  if (n < 0) return;                                 /* сторінка ще читається: тримаємо положення */
  if (n == 0) { plat_servo_set_us(SERVO_PAN, SERVO_MID_US); plat_servo_set_us(SERVO_TILT, SERVO_MID_US); return; }
  traj_sample_t s = traj_get(g_buf[g_play_cur], g_play_i++);
  plat_servo_set_us(SERVO_PAN, s.pan_us);
  plat_servo_set_us(SERVO_TILT, s.tilt_us);
  if (g_play_i >= (uint16_t)n) {
    g_play_n[g_play_cur] = -1;
    store_send(ST_PLAY_LOAD, g_play_cur, 0, 0);
    g_play_cur ^= 1u; g_play_i = 0;
  }
}

/* -------------------------------------------------------------- режими (лише в ctrl) */
static void set_mode(app_mode_t m)
{
  if (g_mode == M_RECORD) rec_stop();
  g_mode = m;
  if (m == M_RECORD) rec_start();
  if (m == M_PLAY) play_start();
  if (m == M_MIRROR || m == M_RECORD) servo_filter_init(&g_pan, (int32_t)plat_servo_get_us(SERVO_PAN));
  ev(EV_MODE, (int32_t)m);                           /* рядок MODE;… друкує log */
}

static void request_mode(uint8_t m)                  /* з btn / cmd: 0xFF — наступний */
{
  xQueueSend(qMode, &m, 0);
}

/* ------------------------------------------------------------- ctrl */
static int imu_valid(const mpu6050_data_t *d)
{
  uint32_t n = isqrt32((uint32_t)(d->ax_mg * d->ax_mg + d->ay_mg * d->ay_mg + d->az_mg * d->az_mg));
  return n >= 300u && n <= 3000u;
}

static void mirror_step(void)
{
  uint32_t now_ms = plat_millis();
  if (!g_st.imu_ok) {
    if (now_ms - g_reprobe_ms >= REPROBE_MS) {
      g_reprobe_ms = now_ms;
      uint8_t id = 0;
      if (mpu6050_read_id(&g_st.imu, &id) == BUS_OK && id == MPU6050_WHO_AM_I_VALUE &&
          mpu6050_init(&g_st.imu) == BUS_OK) {
        g_st.imu_ok = 1; g_imu_last_ok_ms = now_ms;
        ev(EV_IMU_FOUND, (int32_t)now_ms);
      }
    }
    plat_servo_set_us(SERVO_PAN, SERVO_MID_US); plat_servo_set_us(SERVO_TILT, SERVO_MID_US);
    return;
  }
  mpu6050_raw_t raw; mpu6050_data_t d;
  uint32_t t0 = cyc();
  int st = mpu6050_read_raw(&g_st.imu, &raw);
  uint32_t t1 = cyc();
  perf_add(&g_s[S_IMU], t1 - t0);
  int ok = st == BUS_OK;
  if (ok) { mpu6050_convert(&raw, &d); if (!imu_valid(&d)) { ok = 0; g_imu_bad++; } }
  if (ok) {
    attitude_update(&g_att, d.ax_mg, d.ay_mg, d.az_mg, d.gx_mdps, d.gy_mdps, g_period_ms);
    plat_servo_set_us(SERVO_PAN,  (uint32_t)servo_filter_step(&g_pan,  (int32_t)g_att.roll_deg,  g_period_ms));
    plat_servo_set_us(SERVO_TILT, (uint32_t)servo_filter_step(&g_tilt, (int32_t)g_att.pitch_deg, g_period_ms));
    perf_add(&g_s[S_FUSION], cyc() - t1);
    if (!g_imu_first_seen) { g_imu_first_seen = 1; ev(EV_IMU_FIRST, (int32_t)now_ms); }
    if (g_imu_lost) { g_imu_lost = 0; ev(EV_IMU_BACK, (int32_t)us_of(cyc() - g_imu_fail_cyc)); }
    g_imu_last_ok_ms = now_ms;
    g_imu_fail_cyc = 0;
    return;
  }
  g_i2c_err++;
  if (!g_imu_fail_cyc) { g_imu_fail_cyc = t0; ev(EV_IMU_FAIL, st); }
  if (!g_imu_lost && now_ms - g_imu_last_ok_ms > IMU_LOST_MS) {
    servo_filter_init(&g_pan, SERVO_MID_US); servo_filter_init(&g_tilt, SERVO_MID_US);
    plat_servo_set_us(SERVO_PAN, SERVO_MID_US); plat_servo_set_us(SERVO_TILT, SERVO_MID_US);
    uint32_t r = cyc() - g_imu_fail_cyc;
    perf_add(&g_s[S_IMU_LOST], r);
    g_imu_lost = 1;
    ev(EV_IMU_LOST, (int32_t)us_of(r));              /* рядок ALARM;… друкує log */
  }
  if (g_imu_lost) plat_led_toggle();
}

static void ctrl_step(void)
{
  uint32_t t0 = cyc();
  uint16_t pot = 0;
  plat_adc_read(&pot);
  g_pot = pot;
  perf_add(&g_s[S_ADC], cyc() - t0);
  if (!g_adc_first_seen) { g_adc_first_seen = 1; ev(EV_ADC_FIRST, (int32_t)plat_millis()); }
  switch (g_mode) {
  case M_MANUAL:
    plat_servo_set_us(SERVO_PAN, (uint32_t)servo_pot_to_us(pot));
    plat_servo_set_us(SERVO_TILT, SERVO_MID_US);
    break;
  case M_PLAY: play_step(); break;
  default:
    mirror_step();
    if (g_mode == M_RECORD && g_rec_active) rec_sample();
    break;
  }
}

static void stats_reset_now(void);

static void ctrl_task(void *arg)
{
  (void)arg;
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    xTaskDelayUntil(&last, pdMS_TO_TICKS(g_period_ms));
    uint32_t t0 = cyc();
    if (g_rate_req) {                                /* rate / stats reset — застосовуємо тут, щоб jit мав одного власника */
      g_period_ms = 1000u / g_rate_req; g_rate_req = 0;
      jit_init(&g_jit, "ctrl", g_period_ms * g_cyc_ms);
      last = xTaskGetTickCount();
    }
    if (g_stats_req) { g_stats_req = 0; jit_init(&g_jit, "ctrl", g_period_ms * g_cyc_ms); }
    jit_sample(&g_jit, t0, CTRL_TOL_US * g_mhz, g_mhz);
    uint8_t m;
    while (xQueueReceive(qMode, &m, 0) == pdPASS)
      set_mode(m == 0xFFu ? (app_mode_t)((g_mode + 1) % M_COUNT) : (app_mode_t)m);
    plat_probe(PROBE_CTRL, 1);
    ctrl_step();
    plat_probe(PROBE_CTRL, 0);
    perf_add(&g_s[S_CTRL], cyc() - t0);
    /* Перевищення періоду (E5: 500 Гц, тіло 2.6 мс > 2 мс): без «догоняння» і з гарантованою паузою
     * в один період — інакше задача з пріоритетом 4 ніколи не блокується і всі нижчі (cmd, log, IDLE)
     * голодують назавжди: не виконується навіть «rate 50» (проблема 7 у звіті). */
    if ((TickType_t)(xTaskGetTickCount() - last) >= pdMS_TO_TICKS(g_period_ms)) last = xTaskGetTickCount();
  }
}

/* ------------------------------------------------------------- btn */
static void button_handle(void)
{
  uint32_t t_ev, edges;
  if (!plat_button_event(&t_ev, &edges)) return;
  uint32_t t0 = cyc();
  if (g_btn_seen && t_ev - g_btn_last_cyc < DEBOUNCE_MS * g_cyc_ms) { g_btn_bounce += edges; return; }
  plat_probe(PROBE_EVT, 1);
  uint32_t lat = t0 - t_ev;
  g_btn_seen = 1; g_btn_last_cyc = t_ev;
  g_btn_bounce += edges - 1u;
  g_btn_count++;
  perf_add(&g_s[S_BTN_LAT], lat);
  ev(EV_BTN, (int32_t)us_of(lat));
  plat_led_toggle();
  if (!g_btn_test) request_mode(0xFFu);             /* сама зміна режиму — у ctrl, ≤ 1 період */
  plat_probe(PROBE_EVT, 0);
  perf_add(&g_s[S_BTN], cyc() - t0);
}

static void btn_task(void *arg)
{
  (void)arg;
  for (;;) {
    uint32_t bits = 0;
    /* Тайм-аут 10 мс — страховка від втраченого сповіщення (проблема «btn завис» у звіті):
     * якщо ISR не розбудив задачу, натискання все одно обробиться не пізніше ніж за 10 мс (FR-07: ≤ 50 мс). */
    xTaskNotifyWait(0, 0xFFFFFFFFu, &bits, pdMS_TO_TICKS(10));
    if (bits & NB_CTXSW) perf_add(&g_s[S_CTXSW], cyc() - g_ctxsw_t0);
    button_handle();
  }
}

/* ------------------------------------------------------------- store (SPI flash, траєкторія) */
static void store_task(void *arg)
{
  (void)arg;
  store_msg_t m;
  for (;;) {
    xQueueReceive(qStore, &m, portMAX_DELAY);
    uint32_t t0 = cyc();
    switch (m.op) {
    case ST_REC_ERASE:
      plat_probe(PROBE_LONG, 1);
      for (unsigned s = 0; s < TRAJ_SECTORS; s++) {
        flash_lock();
        if (w25q_sector_erase(&g_st.flash, TRAJ_BASE + s * 4096u) != BUS_OK) g_flash_err++;
        flash_unlock();
      }
      plat_probe(PROBE_LONG, 0);
      perf_add(&g_s[S_REC_ERASE], cyc() - t0);
      g_rec_ready = 1;
      ev(EV_REC_START, (int32_t)us_of(cyc() - t0));
      break;
    case ST_FLUSH:
      plat_probe(PROBE_LONG, 1);
      traj_seal(g_buf[m.buf], m.seq, m.n);
      flash_lock();
      if (w25q_page_program(&g_st.flash, traj_page_addr(m.seq), g_buf[m.buf], TRAJ_PAGE_SIZE) != BUS_OK) g_flash_err++;
      flash_unlock();
      plat_probe(PROBE_LONG, 0);
      perf_add(&g_s[S_REC_FLUSH], cyc() - t0);
      ev(EV_REC_PAGE, m.seq);
      break;
    case ST_PLAY_LOAD: {
      if (m.seq) g_play_seq = 0;
      uint16_t n = 0;
      int st = flash_read_page(g_play_seq, g_buf[m.buf], &n);
      if (st != TRAJ_OK && g_play_seq) { ev(EV_PLAY_WRAP, g_play_seq); g_play_seq = 0; st = flash_read_page(0, g_buf[m.buf], &n); }
      perf_add(&g_s[S_PLAY_LOAD], cyc() - t0);
      if (st == TRAJ_OK) g_play_seq++;
      g_play_n[m.buf] = st == TRAJ_OK ? (int16_t)n : 0;
      break;
    }
    case ST_INV: {                                   /* §7.2.1: висока задача чекає ресурс, який тримає long */
      SemaphoreHandle_t l = m.buf ? invSem : invMutex;
      uint32_t req = cyc();
      int got = xSemaphoreTake(l, pdMS_TO_TICKS(2000)) == pdTRUE;
      g_inv_wait = cyc() - req;
      if (got) xSemaphoreGive(l);
      g_inv_got = got + 1;                            /* рядок INV друкує long (у store малий стек) */
      break;
    }
    }
  }
}

/* ------------------------------------------------------------- long (dump / erase / rec check) */
static void dump_line(const traj_sample_t *s)
{
  char l[32];
  snprintf(l, sizeof l, "D;%lu;%u;%u\r\n", (unsigned long)g_dump_lines++, s->pan_us, s->tilt_us);
  say(l);
}

static void dump_run(void)
{
  uint32_t t0 = cyc();
  uint16_t n;
  ev(EV_DUMP_START, 0);
  plat_probe(PROBE_LONG, 1);
  g_dump_lines = 0;
  for (g_dump_seq = 0; g_dump_seq < TRAJ_PAGES && flash_read_page(g_dump_seq, g_dbuf, &n) == TRAJ_OK; g_dump_seq++)
    for (unsigned i = 0; i < n; i++) { traj_sample_t s = traj_get(g_dbuf, i); dump_line(&s); }
  plat_probe(PROBE_LONG, 0);
  perf_add(&g_s[S_DUMP], cyc() - t0);
  char l[80];
  snprintf(l, sizeof l, "DUMP lines=%lu pages=%u ms=%lu\r\n", (unsigned long)g_dump_lines, g_dump_seq,
           (unsigned long)us_of(cyc() - t0) / 1000u);
  say(l);
  ev(EV_DUMP_DONE, (int32_t)g_dump_lines);
}

static void erase_run(uint32_t n)
{
  ev(EV_ERASE_START, (int32_t)n);
  uint32_t t_all = cyc();
  for (uint32_t i = 0; i < n; i++) {
    uint32_t t0 = cyc();
    plat_probe(PROBE_LONG, 1);
    flash_lock();
    if (w25q_sector_erase(&g_st.flash, SCRATCH_BASE + i * 4096u) != BUS_OK) g_flash_err++;
    flash_unlock();
    plat_probe(PROBE_LONG, 0);
    perf_add(&g_s[S_ERASE], cyc() - t0);
  }
  ev(EV_ERASE_DONE, (int32_t)(us_of(cyc() - t_all) / 1000u));
}

static void rec_check(void)
{
  uint16_t pages = 0, n = 0;
  uint32_t samples = 0;
  int st = TRAJ_OK;
  while (pages < TRAJ_PAGES && (st = flash_read_page(pages, g_dbuf, &n)) == TRAJ_OK) { samples += n; pages++; }
  static const char *const why[] = { "ok", "erased_end", "crc_error", "seq_error", "bad_header" };
  char l[96];
  snprintf(l, sizeof l, "REC pages=%u samples=%lu end=%s seconds_x10=%lu\r\n", pages, (unsigned long)samples,
           why[-st], (unsigned long)(samples * g_period_ms / 100u));
  say(l);
}

static void spin_ms(uint32_t ms) { uint32_t t0 = cyc(); while (cyc() - t0 < ms * g_cyc_ms) { } }

static void inv_run(int use_sem)                     /* L = long (1) тримає ресурс 30 мс роботи CPU */
{
  SemaphoreHandle_t l = use_sem ? invSem : invMutex;
  g_inv_got = 0;
  xSemaphoreTake(l, portMAX_DELAY);
  g_inv_t0 = cyc();
  plat_probe(PROBE_LONG, 1);
  store_send(ST_INV, (uint8_t)use_sem, 0, 0);        /* H = store (3) прокидається і блокується на ресурсі */
  xTaskNotify(hHog, 100u, eSetValueWithOverwrite);   /* M = hog (2): 100 мс роботи CPU */
  spin_ms(30);
  g_inv_hold = cyc() - g_inv_t0;
  plat_probe(PROBE_LONG, 0);
  xSemaphoreGive(l);
  while (!g_inv_got) vTaskDelay(1);
  char ln[96];
  snprintf(ln, sizeof ln, "INV lock=%s wait_us=%lu hold_us=%lu got=%d\r\n", use_sem ? "semaphore" : "mutex",
           (unsigned long)us_of(g_inv_wait), (unsigned long)us_of(g_inv_hold), g_inv_got - 1);
  say(ln);
}

static void long_task(void *arg)
{
  (void)arg;
  long_msg_t m;
  for (;;) {
    xQueueReceive(qLong, &m, portMAX_DELAY);
    switch (m.op) {
    case L_DUMP:  dump_run(); break;
    case L_ERASE: erase_run(m.arg); break;
    case L_CHECK: rec_check(); break;
    case L_INV:   inv_run(m.arg); break;
    case L_SELFTEST:                                 /* I²C належить ctrl — його призупинено; рядки ST — під mUart */
      vTaskSuspend(hCtrl);
      xSemaphoreTake(mUart, portMAX_DELAY);
      flash_lock();
      selftest_run(&g_st);
      flash_unlock();
      xSemaphoreGive(mUart);
      vTaskResume(hCtrl);
      break;
    }
  }
}

/* ------------------------------------------------------------- hog (лише для §7.2) */
static void hog_task(void *arg)
{
  (void)arg;
  for (;;) {
    uint32_t ms = 0;
    xTaskNotifyWait(0, 0xFFFFFFFFu, &ms, portMAX_DELAY);
    uint32_t t0 = cyc();
    while (g_starve || cyc() - t0 < ms * g_cyc_ms) { }   /* не блокується: зайняте очікування */
  }
}

/* ------------------------------------------------------------- stats / tasks / trace */
static void print_stats(void)
{
  char l[200];
  for (unsigned i = 0; i < S_COUNT; i++)
    if (g_s[i].count) { perf_format(l, sizeof l, &g_s[i], g_mhz); say(l); }
  jit_format(l, sizeof l, &g_jit, g_mhz); say(l);
  jit_format_hist(l, sizeof l, &g_jit); say(l);
  uart_stats_t u;
  plat_uart_stats(&u);
  snprintf(l, sizeof l, "LOAD pct=%lu.%lu max_pct=%lu.%lu\r\n", (unsigned long)(g_load_x10 / 10), (unsigned long)(g_load_x10 % 10),
           (unsigned long)(g_load_max_x10 / 10), (unsigned long)(g_load_max_x10 % 10));
  say(l);
  snprintf(l, sizeof l, "CNT btn=%lu btn_bounce=%lu i2c_err=%lu imu_bad=%lu flash_err=%lu rx=%lu ore=%lu ring_ovf=%lu ring_max=%lu ev=%lu ev_drop=%lu tick_fix=%lu os_heal=%lu isr_masked=%lu\r\n",
           (unsigned long)g_btn_count, (unsigned long)g_btn_bounce, (unsigned long)g_i2c_err, (unsigned long)g_imu_bad,
           (unsigned long)g_flash_err, (unsigned long)u.rx_bytes, (unsigned long)u.ore, (unsigned long)u.ring_ovf,
           (unsigned long)u.ring_max, (unsigned long)g_ev_total, (unsigned long)g_ev_drop,
           (unsigned long)plat_tick_fixes(), (unsigned long)g_os_heal, (unsigned long)plat_isr_masked);
  say(l);
  uint32_t a, b, c;
  plat_heap(&a, &b, &c);
  snprintf(l, sizeof l, "STACK used=%lu reserved=%lu\r\nHEAP arena=%lu used=%lu free=%lu\r\n",
           (unsigned long)plat_stack_used(), (unsigned long)plat_stack_reserved(),
           (unsigned long)a, (unsigned long)b, (unsigned long)c);
  say(l);
  snprintf(l, sizeof l, "OSHEAP free=%lu min_ever_free=%lu total=%lu\r\n", (unsigned long)xPortGetFreeHeapSize(),
           (unsigned long)xPortGetMinimumEverFreeHeapSize(), (unsigned long)configTOTAL_HEAP_SIZE);
  say(l);
  snprintf(l, sizeof l, "CFG fw=%s mode=%s rate_hz=%lu telp=%lu btn=%s evlog=%d rtos=FreeRTOS-" tskKERNEL_VERSION_NUMBER " tick_hz=%lu\r\n",
           FW_GIT, MODE_NAME[g_mode], (unsigned long)(1000u / g_period_ms), (unsigned long)g_telp,
           g_btn_test ? "test" : "mode", g_evlog_on, (unsigned long)configTICK_RATE_HZ);
  say(l);
}

static unsigned tnum(TaskHandle_t h) { UBaseType_t k = uxTaskGetTaskNumber(h); return k < T_N ? (unsigned)k : 0u; }

static void print_tasks(void)
{
  TaskStatus_t ts[T_N + 1];
  uint32_t total = 0;
  UBaseType_t n = uxTaskGetSystemState(ts, T_N + 1, &total);
  uint32_t dt = total - g_snap_total;
  char l[120];
  for (UBaseType_t i = 0; i < n; i++) {
    unsigned k = tnum(ts[i].xHandle);
    uint32_t run = ts[i].ulRunTimeCounter - g_snap_run[k];
    uint32_t x10 = dt >= 1000u ? run / (dt / 1000u) : 0u;            /* ‰, 32-бітно (як LOAD у ЛР3) */
    if (x10 > 1000u) x10 = 1000u;
    static const char st_ch[] = "XRBSDI";
    snprintf(l, sizeof l, "TASK name=%s prio=%lu state=%c run_us=%lu pct=%lu.%lu\r\n", ts[i].pcTaskName,
             (unsigned long)ts[i].uxCurrentPriority, st_ch[ts[i].eCurrentState < 5 ? ts[i].eCurrentState : 5],
             (unsigned long)us_of(run), (unsigned long)(x10 / 10), (unsigned long)(x10 % 10));
    say(l);
    snprintf(l, sizeof l, "STACK task=%s free_min_words=%u size_words=%u\r\n", ts[i].pcTaskName,
             (unsigned)ts[i].usStackHighWaterMark, (unsigned)TASK_STK[k]);
    say(l);
  }
  snprintf(l, sizeof l, "TASKS n=%lu window_ms=%lu\r\n", (unsigned long)n, (unsigned long)(us_of(dt) / 1000u));
  say(l);
}

static void tasks_snapshot(void)
{
  TaskStatus_t ts[T_N + 1];
  uint32_t total = 0;
  UBaseType_t n = uxTaskGetSystemState(ts, T_N + 1, &total);
  for (UBaseType_t i = 0; i < n; i++) g_snap_run[tnum(ts[i].xHandle)] = ts[i].ulRunTimeCounter;
  g_snap_total = total;
}

static void print_trace(void)
{
  char l[48];
  uint32_t n = g_tr_n, t0 = n ? g_tr_cyc[0] : 0;
  snprintf(l, sizeof l, "TRACE n=%lu\r\n", (unsigned long)n);
  say(l);
  for (uint32_t i = 0; i < n; i++) {
    snprintf(l, sizeof l, "TR;%lu;%s\r\n", (unsigned long)us_of(g_tr_cyc[i] - t0), TASK_NAME[g_tr_id[i] < T_N ? g_tr_id[i] : 0]);
    say(l);
  }
}

static void stats_reset_now(void)
{
  for (unsigned i = 0; i < S_COUNT; i++) perf_reset(&g_s[i]);
  g_load_max_x10 = 0;
  g_stats_req = 1;
  tasks_snapshot();
}

/* ------------------------------------------------------------- cmd */
static int long_start(uint8_t op, uint8_t arg)
{
  /* як у ЛР3: під час запису флеш зайнята; довгі операції виконуються по черзі (у ЛР3 —
   * бо цикл стояв, тут — черга qLong), тож «erase» після «dump» не відкидається */
  long_msg_t m = { op, arg };
  if (g_rec_active || xQueueSend(qLong, &m, 0) != pdPASS) { say("ERR;busy\r\n"); return 0; }
  return 1;
}

static void handle(cli_result_t r)
{
  char l[64];
  switch (r.cmd) {
  case CMD_NONE: break;
  case CMD_HELP:
    say("cmds: st|mode [manual|mirror|record|play]|tel on|off|telp <ms>|rate <hz>|stats [reset]|ping\r\n"
        "  dump [sm]|erase <n> [sm]|rec check|fault on|off|stim on|off|btn mode|test\r\n"
        "      uart irq|poll | evlog on|off | i2c hw|sw | reset\r\n"
        "  LR4: tasks [reset]|trace on|off|ctxsw|inv mutex|sem|starve on|off|evflood <n>\r\n");
    break;
  case CMD_SELFTEST: if (!long_start(L_SELFTEST, 0)) return; break;   /* у cmd стек замалий (FATAL, проблема 9) */
  case CMD_MODE: request_mode(r.arg ? (uint8_t)(r.arg - 1) : 0xFFu); break;
  case CMD_TEL: g_tel = (int)r.arg; break;
  case CMD_TELP: g_telp = (uint32_t)r.arg; break;
  case CMD_RATE: g_rate_req = (uint32_t)r.arg; ev(EV_RATE, r.arg); break;
  case CMD_STATS: if (r.arg) stats_reset_now(); else print_stats(); break;
  case CMD_PING:
    snprintf(l, sizeof l, "PONG t_us=%lu\r\n", (unsigned long)plat_us());
    say(l);
    break;
  case CMD_DUMP: if (!long_start(L_DUMP, 0)) return; break;       /* «dump sm» = те саме: довга задача й так витісняється */
  case CMD_ERASE: if (!long_start(L_ERASE, (uint8_t)(r.arg & 0xFF))) return; break;
  case CMD_REC_CHECK: if (!long_start(L_CHECK, 0)) return; break;
  case CMD_FAULT: plat_fixture(FIX_FAULT_SDA, (int)r.arg); ev(EV_FAULT, r.arg); break;
  case CMD_STIM: plat_fixture(FIX_STIM_EN, (int)r.arg); ev(EV_STIM, r.arg); break;
  case CMD_BTN: g_btn_test = (int)r.arg; break;
  case CMD_UART: g_rx_poll = !r.arg; plat_uart_rx_irq((int)r.arg); ev(EV_UART_MODE, r.arg); break;
  case CMD_EVLOG: g_evlog_on = (int)r.arg; break;
  case CMD_I2C:
    if (!r.arg && !plat_i2c_hw()) { say("ERR;no_hal_i2c\r\n"); return; }
    g_st.imu.bus = r.arg ? plat_i2c_sw() : plat_i2c_hw();
    break;
  case CMD_RESET: say("RESET\r\n"); plat_delay_ms(5); plat_reset(); break;
  case CMD_TASKS: if (r.arg) tasks_snapshot(); else print_tasks(); break;
  case CMD_TRACE:
    if (r.arg) { g_tr_on = 0; g_tr_n = 0; g_tr_on = 1; }
    else { g_tr_on = 0; print_trace(); }
    break;
  case CMD_CTXSW:                                    /* cmd (3) -> btn (5): від xTaskNotify до першої інструкції btn */
    for (int i = 0; i < 100; i++) { g_ctxsw_t0 = cyc(); xTaskNotify(hBtn, NB_CTXSW, eSetBits); }
    g_os_tick_meas = 1; vTaskDelay(pdMS_TO_TICKS(1000)); g_os_tick_meas = 0;   /* 1000 тіків з виміром */
    break;
  case CMD_INV: if (!long_start(L_INV, (uint8_t)r.arg)) return; break;
  case CMD_STARVE:
    g_starve = (int)r.arg;
    if (r.arg) xTaskNotify(hHog, 0u, eSetValueWithOverwrite);
    break;
  case CMD_EVFLOOD:
    for (int32_t i = 0; i < r.arg; i++) ev(EV_FLOOD, i);
    snprintf(l, sizeof l, "EVFLOOD sent=%ld ev_drop=%lu\r\n", (long)r.arg, (unsigned long)g_ev_drop);
    say(l);
    break;
  default: say("ERR;unknown command, try 'help'\r\n"); return;
  }
  if (r.cmd != CMD_NONE && r.cmd != CMD_STATS && r.cmd != CMD_PING && r.cmd != CMD_HELP && r.cmd != CMD_TASKS) say("OK\r\n");
}

static void cmd_task(void *arg)
{
  (void)arg;
  cli_line_t line = { {0}, 0 };
  for (;;) {
    if (g_rx_poll) taskYIELD();                      /* «uart poll» (E3): опитування RDR без блокування, як цикл ЛР3 */
    else ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));   /* тайм-аут: страховка від втраченого сповіщення */
    int c;
    while ((c = plat_getc()) >= 0) {
      if (!cli_feed(&line, c)) continue;
      uint32_t t0 = cyc(), t_eol;
      int stamped = plat_uart_eol_stamp(&t_eol);
      cli_result_t r = cli_parse(line.buf);
      if (r.cmd == CMD_NONE) continue;
      if (stamped) perf_add(&g_s[S_CMD_LAT], t0 - t_eol);
      handle(r);
      perf_add(&g_s[S_CLI], cyc() - t0);
    }
  }
}

/* ------------------------------------------------------------- log (EVT / MODE / ALARM / TEL) */
static void tel_print(void)
{
  uint32_t t0 = cyc();
  if (g_mode == M_MANUAL) plat_led_toggle();
  char l[128];
  snprintf(l, sizeof l, "TEL;%lu;mode=%s;pot=%u;pitch=%d;roll=%d;pwm1=%lu;pwm2=%lu;imu=%s;load=%lu.%lu\r\n",
           (unsigned long)(plat_millis() / 1000u), MODE_NAME[g_mode], g_pot, (int)g_att.pitch_deg, (int)g_att.roll_deg,
           (unsigned long)plat_servo_get_us(SERVO_PAN), (unsigned long)plat_servo_get_us(SERVO_TILT),
           !g_st.imu_ok ? "none" : (g_imu_lost ? "lost" : "ok"),
           (unsigned long)(g_load_x10 / 10), (unsigned long)(g_load_x10 % 10));
  say(l);
  perf_add(&g_s[S_TEL], cyc() - t0);
}

static void log_task(void *arg)
{
  (void)arg;
  TickType_t next = xTaskGetTickCount() + pdMS_TO_TICKS(g_telp);
  uint32_t idle0 = ulTaskGetIdleRunTimeCounter(), w0 = cyc();
  for (;;) {
    TickType_t now = xTaskGetTickCount();
    TickType_t wait = (int32_t)(next - now) > 0 ? next - now : 0;
    ev_t e;
    if (xQueueReceive(qEv, &e, wait) == pdPASS) {
      uint32_t t0 = cyc();
      char l[64];
      if (e.id == EV_MODE) { snprintf(l, sizeof l, "MODE;%s\r\n", MODE_NAME[e.arg & 3]); say(l); }
      if (e.id == EV_IMU_LOST) say("ALARM;imu_lost;servo=neutral\r\n");
      if (g_evlog_on) { evlog_format(l, sizeof l, &e); say(l); }
      perf_add(&g_s[S_EVLOG], cyc() - t0);
      continue;
    }
    next += pdMS_TO_TICKS(g_telp);
    if ((int32_t)(next - xTaskGetTickCount()) <= 0) next = xTaskGetTickCount() + pdMS_TO_TICKS(g_telp);
    /* LOAD: 100 % − частка idle у вікні (≈ telp) */
    uint32_t idle = ulTaskGetIdleRunTimeCounter(), w = cyc();
    uint32_t win = w - w0, di = idle - idle0;
    if (win >= g_cyc_ms * 100u) {
      if (di > win) di = win;
      g_load_x10 = 1000u - di / (win / 1000u);
      if (g_load_x10 > 1000u) g_load_x10 = 1000u;
      if (g_load_x10 > g_load_max_x10) g_load_max_x10 = g_load_x10;
    }
    idle0 = idle; w0 = w;
    if (g_tel) tel_print();
  }
}

/* ------------------------------------------------------------- main */
static TaskHandle_t mk(TaskFunction_t f, unsigned k, UBaseType_t prio)
{
  TaskHandle_t h = NULL;
  if (xTaskCreate(f, TASK_NAME[k], TASK_STK[k], NULL, prio, &h) != pdPASS)
    vApplicationMallocFailedHook();                  /* не вистачило heap ОС (§7.2.5) */
  vTaskSetTaskNumber(h, k);
  return h;
}

void app_main(void)
{
  g_mhz = plat_sysclk_hz() / 1000000u;
  g_cyc_ms = g_mhz * 1000u;

  qEv    = xQueueCreate(EVLOG_SIZE, sizeof(ev_t));
  qMode  = xQueueCreate(4, sizeof(uint8_t));
  qStore = xQueueCreate(4, sizeof(store_msg_t));
  qLong  = xQueueCreate(4, sizeof(long_msg_t));
  mUart  = xSemaphoreCreateMutex();
  mFlash = xSemaphoreCreateMutex();
  invMutex = xSemaphoreCreateMutex();
  invSem = xSemaphoreCreateBinary();
  if (!(qEv && qMode && qStore && qLong && mUart && mFlash && invMutex && invSem)) vApplicationMallocFailedHook();
  xSemaphoreGive(invSem);

  ev(EV_BOOT, (int32_t)plat_millis());
  for (int i = 0; i < 64; i++) { uint32_t a = cyc(); perf_add(&g_s[S_PERF], cyc() - a); }
  plat_uart_rx_irq(1);

  say("\r\n=== LR4 Motion-Mirroring Teleoperator: FreeRTOS " tskKERNEL_VERSION_NUMBER " ===\r\nBUILD fw=" FW_GIT " cc=" __VERSION__ "\r\n");
  selftest_run(&g_st);                               /* до старту ядра, як у ЛР3 */
  ev(EV_ST_DONE, (int32_t)plat_millis());
  if (g_st.flash_ok) rec_check();
  say("type 'help' for commands\r\n");

  attitude_init(&g_att, 980);
  servo_filter_init(&g_pan, SERVO_MID_US);
  servo_filter_init(&g_tilt, SERVO_MID_US);
  jit_init(&g_jit, "ctrl", g_period_ms * g_cyc_ms);
  ev(EV_RATE, 50);

  hBtn   = mk(btn_task,   T_BTN,   PRIO_BTN);
  hCtrl  = mk(ctrl_task,  T_CTRL,  PRIO_CTRL);
  hCmd   = mk(cmd_task,   T_CMD,   PRIO_CMD);
  hStore = mk(store_task, T_STORE, PRIO_STORE);
  hLog   = mk(log_task,   T_LOG,   PRIO_LOG);
  hHog   = mk(hog_task,   T_HOG,   PRIO_HOG);
  hLong  = mk(long_task,  T_LONG,  PRIO_LONG);
  (void)hStore; (void)hLog; (void)hLong;

  plat_os_tick_rate(configTICK_RATE_HZ);
  vTaskStartScheduler();                             /* сюди не повертається */
  for (;;) { }
}
