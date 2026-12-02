/**
 * App_superloop/app.c — ЛР4: прошивка ЛР3 (тег lab3, super loop) у дереві ЛР4 — для чесного
 * порівняння на ОДНАКОВИХ драйверах (цілочисельний attitude, регістрові SPI/ADC, той самий
 * лічильник тактів). Відмінність від тегу lab3 — лише attitude_init(…, 980). Збірка: make SUPERLOOP=1.
 *
 * Далі — опис з ЛР3: прошивка Motion-Mirroring Teleoperator у моделі bare metal /
 * super loop з мітками часу (методичка п.4.1, рядок 3) і перериваннями лише
 * там, де без них не обійтися (мітка часу кнопки, прийом UART).
 *
 * Головний цикл (docs/tasks.md):
 *   1. cli_task     — розбір байтів UART, команди                  (подія)
 *   2. button_task  — реакція на кнопку MODE (мітка з EXTI)        (подія, дедлайн 50 мс)
 *   3. ctrl_task    — ADC + IMU + fusion + серво + запис/відтвор.  (20 мс, ±1 мс, FR-03/04)
 *   4. long_task    — крок довгої операції в режимі машини станів  (dump sm / erase sm)
 *   5. tel_task     — телеметрія FR-10                             (1 с)
 *   6. evlog_task   — один рядок EVT, якщо до ctrl є запас         (фон)
 * Кожна задача обгорнута вимірюванням (perf.h); «зайнятою» вважається
 * лише задача, яка справді виконала роботу (п.5.1, приклад 4).
 * Не знає про HAL: лише platform.h, Devices/ і App/.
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
#include <stdio.h>
#include <string.h>

#ifndef FW_GIT
#define FW_GIT "nogit"
#endif

#define IMU_LOST_MS      100u     /* FR-09 */
#define DEBOUNCE_MS      20u      /* FR-07 */
#define REPROBE_MS       500u     /* повторний пошук IMU, якщо його не було на старті */
#define CTRL_TOL_US      1000u    /* FR-04 / план тестування: період 20 ± 1 мс */
#define EVLOG_SLACK_US   5000u    /* рядок EVT 3.4…4.7 мс (виміряно, STAT evlog) — лише якщо до ctrl ≥ 5 мс */
#define DUMP_SLACK_US    2000u    /* рядок D; ≈ 1.4 мс */
#define SCRATCH_BASE     0x020000u /* область для «erase n» — окремо від траєкторії */

typedef enum { M_MANUAL = 0, M_MIRROR, M_RECORD, M_PLAY, M_COUNT } app_mode_t;
static const char *const MODE_NAME[M_COUNT] = { "MANUAL", "MIRROR", "RECORD", "PLAYBACK" };

/* ------------------------------------------------------------ вимірювання */
enum {
  S_LOOP, S_CTRL, S_IMU, S_FUSION, S_ADC, S_CLI, S_TEL, S_EVLOG, S_BTN_LAT, S_BTN, S_CMD_LAT,
  S_REC_ERASE, S_REC_FLUSH, S_PLAY_LOAD, S_DUMP, S_ERASE, S_IMU_LOST, S_LONG_STEP, S_PERF, S_COUNT
};
static perf_stat_t g_s[S_COUNT] = {
  { .name = "loop" }, { .name = "ctrl" }, { .name = "imu_read" }, { .name = "fusion" }, { .name = "adc" }, { .name = "cli" }, { .name = "tel" }, { .name = "evlog" },
  { .name = "btn_latency" }, { .name = "btn_task" }, { .name = "cmd_latency" }, { .name = "rec_erase" }, { .name = "rec_flush" }, { .name = "play_load" },
  { .name = "dump" }, { .name = "erase_sector" }, { .name = "imu_lost_react" }, { .name = "long_step" }, { .name = "perf_cost" },
};
static perf_jit_t g_jit;
static evlog_t g_ev;
static uint32_t g_mhz, g_cyc_ms;
static uint32_t g_busy, g_win0, g_load_x10, g_load_max_x10;
static uint32_t g_btn_bounce, g_btn_count, g_i2c_err, g_imu_bad, g_flash_err;

/* --------------------------------------------------------------- стан */
static selftest_ctx_t g_st;
static attitude_t     g_att;
static servo_filter_t g_pan, g_tilt;
static app_mode_t   g_mode = M_MANUAL;
static int      g_tel = 1, g_evlog_on = 1, g_btn_test, g_imu_lost, g_imu_first_seen, g_adc_first_seen;
static uint32_t g_telp = 1000u, g_t_tel;
static uint16_t g_pot;
static uint32_t g_period_ms = 20u, g_ctrl_period, g_ctrl_next;
static uint32_t g_imu_last_ok_ms, g_imu_fail_cyc, g_reprobe_ms;
static uint32_t g_btn_last_cyc;
static int      g_btn_seen;

/* FR-11: запис / відтворення */
static uint8_t  g_page[TRAJ_PAGE_SIZE];
static int      g_rec_active;
static uint16_t g_rec_n, g_rec_seq;   /* зразків у поточній сторінці, номер сторінки */
static uint32_t g_rec_total;
static uint16_t g_play_seq, g_play_i, g_play_n;
static int      g_play_ok;

/* Довга операція у вигляді машини станів */
typedef enum { L_NONE, L_DUMP, L_ERASE } long_t;
static long_t   g_long;
static uint32_t g_long_t0, g_long_i, g_long_n, g_long_poll_ms;
static uint16_t g_dump_seq, g_dump_i, g_dump_n;
static uint32_t g_dump_lines;

static inline uint32_t cyc(void) { return plat_cycles(); }
static uint32_t us_of(uint32_t c) { return c / g_mhz; }
static void say(const char *s) { plat_puts(s); }
static void ev(ev_id_t id, int32_t arg) { evlog_push(&g_ev, id, plat_us(), arg); }

/* ------------------------------------------------------------ флеш (FR-11) */
static int flash_read_page(uint16_t seq, uint8_t *buf, uint16_t *n)
{
  if (w25q_read(&g_st.flash, traj_page_addr(seq), buf, TRAJ_PAGE_SIZE) != BUS_OK) { g_flash_err++; return TRAJ_BAD; }
  return traj_check(buf, seq, n);
}

static void rec_flush(void)
{
  if (!g_rec_n) return;
  uint32_t t0 = cyc();
  plat_probe(PROBE_LONG, 1);
  traj_seal(g_page, g_rec_seq, g_rec_n);
  if (w25q_page_program(&g_st.flash, traj_page_addr(g_rec_seq), g_page, TRAJ_PAGE_SIZE) != BUS_OK) g_flash_err++;
  plat_probe(PROBE_LONG, 0);
  perf_add(&g_s[S_REC_FLUSH], cyc() - t0);
  ev(EV_REC_PAGE, g_rec_seq);
  g_rec_seq++;
  g_rec_n = 0;
}

static void rec_start(void)
{
  uint32_t t0 = cyc();
  plat_probe(PROBE_LONG, 1);
  for (unsigned s = 0; s < TRAJ_SECTORS; s++)       /* блокувально: 2 × tSE (45 мс тип., 400 мс макс.) */
    if (w25q_sector_erase(&g_st.flash, TRAJ_BASE + s * 4096u) != BUS_OK) g_flash_err++;
  plat_probe(PROBE_LONG, 0);
  uint32_t d = cyc() - t0;
  perf_add(&g_s[S_REC_ERASE], d);
  g_rec_active = 1; g_rec_n = 0; g_rec_seq = 0; g_rec_total = 0;
  ev(EV_REC_START, (int32_t)us_of(d));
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
  traj_sample_t s = { (uint16_t)plat_servo_get_us(SERVO_PAN), (uint16_t)plat_servo_get_us(SERVO_TILT) };
  traj_put(g_page, g_rec_n++, s);
  g_rec_total++;
  if (g_rec_n == TRAJ_PER_PAGE) rec_flush();
  if (g_rec_total >= TRAJ_TARGET || g_rec_seq >= TRAJ_PAGES) rec_stop();
}

static void play_step(void)
{
  if (g_play_i >= g_play_n) {                        /* потрібна наступна сторінка */
    uint32_t t0 = cyc();
    uint16_t n = 0;
    int st = flash_read_page(g_play_seq, g_page, &n);
    if (st != TRAJ_OK && g_play_seq) {               /* кінець запису -> з початку */
      ev(EV_PLAY_WRAP, g_play_seq);
      g_play_seq = 0;
      st = flash_read_page(0, g_page, &n);
    }
    perf_add(&g_s[S_PLAY_LOAD], cyc() - t0);
    g_play_ok = st == TRAJ_OK;
    g_play_i = 0; g_play_n = g_play_ok ? n : 0;
    if (g_play_ok) g_play_seq++;
  }
  if (!g_play_ok) {                                  /* запису немає: нейтраль */
    plat_servo_set_us(SERVO_PAN, SERVO_MID_US); plat_servo_set_us(SERVO_TILT, SERVO_MID_US);
    return;
  }
  traj_sample_t s = traj_get(g_page, g_play_i++);
  plat_servo_set_us(SERVO_PAN, s.pan_us);
  plat_servo_set_us(SERVO_TILT, s.tilt_us);
}

static void rec_check(void)
{
  uint16_t pages = 0, n = 0;
  uint32_t samples = 0;
  int st = TRAJ_OK;
  while (pages < TRAJ_PAGES && (st = flash_read_page(pages, g_page, &n)) == TRAJ_OK) { samples += n; pages++; }
  static const char *const why[] = { "ok", "erased_end", "crc_error", "seq_error", "bad_header" };
  char l[96];
  snprintf(l, sizeof l, "REC pages=%u samples=%lu end=%s seconds_x10=%lu\r\n", pages, (unsigned long)samples,
           why[-st], (unsigned long)(samples * g_period_ms / 100u));
  say(l);
  g_play_i = g_play_n = 0; g_play_seq = 0;           /* буфер сторінки використано */
}

/* -------------------------------------------------------------- режими */
static void set_mode(app_mode_t m)
{
  if (g_mode == M_RECORD) rec_stop();
  g_mode = m;
  if (m == M_RECORD) rec_start();
  if (m == M_PLAY) { g_play_seq = 0; g_play_i = g_play_n = 0; }
  if (m == M_MIRROR || m == M_RECORD) servo_filter_init(&g_pan, (int32_t)plat_servo_get_us(SERVO_PAN));
  ev(EV_MODE, (int32_t)m);
  char l[24];
  snprintf(l, sizeof l, "MODE;%s\r\n", MODE_NAME[m]);
  say(l);
}

/* ------------------------------------------------------------- ctrl_task */
static int imu_valid(const mpu6050_data_t *d)        /* 0.3…3 g: захист від «нулів» при затиснутій SDA */
{
  uint32_t n = isqrt32((uint32_t)(d->ax_mg * d->ax_mg + d->ay_mg * d->ay_mg + d->az_mg * d->az_mg));
  return n >= 300u && n <= 3000u;
}

static void mirror_step(void)
{
  uint32_t now_ms = plat_millis();
  if (!g_st.imu_ok) {                                /* IMU не знайдено на старті: шукаємо знову */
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
    /* FR-09: безпечний стан */
    servo_filter_init(&g_pan, SERVO_MID_US); servo_filter_init(&g_tilt, SERVO_MID_US);
    plat_servo_set_us(SERVO_PAN, SERVO_MID_US); plat_servo_set_us(SERVO_TILT, SERVO_MID_US);
    uint32_t r = cyc() - g_imu_fail_cyc;
    perf_add(&g_s[S_IMU_LOST], r);
    g_imu_lost = 1;
    ev(EV_IMU_LOST, (int32_t)us_of(r));
    say("ALARM;imu_lost;servo=neutral\r\n");
  }
  if (g_imu_lost) plat_led_toggle();
}

static void ctrl_task(void)
{
  uint32_t t0 = cyc();
  plat_adc_read(&g_pot);
  perf_add(&g_s[S_ADC], cyc() - t0);
  if (!g_adc_first_seen) { g_adc_first_seen = 1; ev(EV_ADC_FIRST, (int32_t)plat_millis()); }
  switch (g_mode) {
  case M_MANUAL: {
    int32_t us = servo_pot_to_us(g_pot);
    plat_servo_set_us(SERVO_PAN, (uint32_t)us);
    plat_servo_set_us(SERVO_TILT, SERVO_MID_US);
    break;
  }
  case M_PLAY: play_step(); break;
  default:
    mirror_step();
    if (g_mode == M_RECORD && g_rec_active) rec_sample();
    break;
  }
}

/* ------------------------------------------------------------- довгі операції */
static void dump_line(const traj_sample_t *s)
{
  char l[32];
  snprintf(l, sizeof l, "D;%lu;%u;%u\r\n", (unsigned long)g_dump_lines++, s->pan_us, s->tilt_us);
  say(l);
}

static void dump_report(uint32_t t0)
{
  char l[80];
  snprintf(l, sizeof l, "DUMP lines=%lu pages=%u ms=%lu\r\n", (unsigned long)g_dump_lines, g_dump_seq,
           (unsigned long)us_of(cyc() - t0) / 1000u);
  say(l);
  ev(EV_DUMP_DONE, (int32_t)g_dump_lines);
}

/* Блокувальний вивід усієї траєкторії: цикл стоїть ~2 с (1500 рядків × 1.4 мс) */
static void dump_blocking(void)
{
  uint32_t t0 = cyc();
  uint16_t n;
  ev(EV_DUMP_START, 0);
  plat_probe(PROBE_LONG, 1);
  g_dump_lines = 0;
  for (g_dump_seq = 0; g_dump_seq < TRAJ_PAGES && flash_read_page(g_dump_seq, g_page, &n) == TRAJ_OK; g_dump_seq++)
    for (unsigned i = 0; i < n; i++) { traj_sample_t s = traj_get(g_page, i); dump_line(&s); }
  plat_probe(PROBE_LONG, 0);
  perf_add(&g_s[S_DUMP], cyc() - t0);
  dump_report(t0);
  g_play_i = g_play_n = 0; g_play_seq = 0;
}

static void erase_blocking(uint32_t n)
{
  ev(EV_ERASE_START, (int32_t)n);
  uint32_t t_all = cyc();
  for (uint32_t i = 0; i < n; i++) {
    uint32_t t0 = cyc();
    plat_probe(PROBE_LONG, 1);
    if (w25q_sector_erase(&g_st.flash, SCRATCH_BASE + i * 4096u) != BUS_OK) g_flash_err++;
    plat_probe(PROBE_LONG, 0);
    perf_add(&g_s[S_ERASE], cyc() - t0);
  }
  ev(EV_ERASE_DONE, (int32_t)(us_of(cyc() - t_all) / 1000u));
}

/* Машина станів: один короткий крок за ітерацію циклу, і лише коли до ctrl є запас */
static int long_step(void)
{
  int32_t slack_us = (int32_t)(g_ctrl_next - cyc()) / (int32_t)g_mhz;
  if (g_long == L_DUMP) {
    if (slack_us < (int32_t)DUMP_SLACK_US) return 0;
    if (g_dump_i >= g_dump_n) {
      if (g_dump_seq >= TRAJ_PAGES || flash_read_page(g_dump_seq, g_page, &g_dump_n) != TRAJ_OK) {
        g_long = L_NONE; plat_probe(PROBE_LONG, 0);
        perf_add(&g_s[S_DUMP], cyc() - g_long_t0);
        dump_report(g_long_t0);
        g_play_i = g_play_n = 0; g_play_seq = 0;
        return 1;
      }
      g_dump_seq++; g_dump_i = 0;
      return 1;
    }
    traj_sample_t s = traj_get(g_page, g_dump_i++);
    dump_line(&s);
    return 1;
  }
  if (g_long == L_ERASE) {
    uint32_t ms = plat_millis();
    if (ms == g_long_poll_ms) return 0;              /* опитування BUSY не частіше 1 раз/мс */
    g_long_poll_ms = ms;
    int busy = 0;
    if (g_long_i && w25q_busy(&g_st.flash, &busy) != BUS_OK) g_flash_err++;
    if (busy) return 1;
    if (g_long_i >= g_long_n) {
      g_long = L_NONE; plat_probe(PROBE_LONG, 0);
      ev(EV_ERASE_DONE, (int32_t)(us_of(cyc() - g_long_t0) / 1000u));
      return 1;
    }
    if (w25q_sector_erase_start(&g_st.flash, SCRATCH_BASE + g_long_i * 4096u) != BUS_OK) g_flash_err++;
    g_long_i++;
    return 1;
  }
  return 0;
}

/* ------------------------------------------------------------- stats / mem */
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
  snprintf(l, sizeof l, "CNT btn=%lu btn_bounce=%lu i2c_err=%lu imu_bad=%lu flash_err=%lu rx=%lu ore=%lu ring_ovf=%lu ring_max=%lu ev=%lu ev_drop=%lu tick_fix=%lu\r\n",
           (unsigned long)g_btn_count, (unsigned long)g_btn_bounce, (unsigned long)g_i2c_err, (unsigned long)g_imu_bad,
           (unsigned long)g_flash_err, (unsigned long)u.rx_bytes, (unsigned long)u.ore, (unsigned long)u.ring_ovf,
           (unsigned long)u.ring_max, (unsigned long)g_ev.total, (unsigned long)g_ev.dropped,
           (unsigned long)plat_tick_fixes());
  say(l);
  uint32_t a, b, c;
  plat_heap(&a, &b, &c);
  snprintf(l, sizeof l, "STACK used=%lu reserved=%lu\r\nHEAP arena=%lu used=%lu free=%lu\r\n",
           (unsigned long)plat_stack_used(), (unsigned long)plat_stack_reserved(),
           (unsigned long)a, (unsigned long)b, (unsigned long)c);
  say(l);
  snprintf(l, sizeof l, "CFG fw=%s mode=%s rate_hz=%lu telp=%lu btn=%s evlog=%d\r\n", FW_GIT, MODE_NAME[g_mode],
           (unsigned long)(1000u / g_period_ms), (unsigned long)g_telp, g_btn_test ? "test" : "mode", g_evlog_on);
  say(l);
}

static void stats_reset(void)
{
  for (unsigned i = 0; i < S_COUNT; i++) perf_reset(&g_s[i]);
  jit_init(&g_jit, "ctrl", g_ctrl_period);
  g_load_max_x10 = 0;
}

static void set_rate(uint32_t hz)
{
  g_period_ms = 1000u / hz;
  g_ctrl_period = g_period_ms * g_cyc_ms;
  g_ctrl_next = cyc() + g_ctrl_period;
  jit_init(&g_jit, "ctrl", g_ctrl_period);
  ev(EV_RATE, (int32_t)hz);
}

/* ------------------------------------------------------------- команди */
static void handle(cli_result_t r)
{
  char l[64];
  /* g_page — спільний буфер сторінки (RAM 12 КБ): поки йде запис, читати флеш не можна */
  if ((g_rec_active || g_long != L_NONE) && (r.cmd == CMD_DUMP || r.cmd == CMD_REC_CHECK || r.cmd == CMD_ERASE)) {
    say("ERR;busy\r\n");
    return;
  }
  switch (r.cmd) {
  case CMD_NONE: break;
  case CMD_HELP:
    say("cmds: st | mode [manual|mirror|record|play] | tel on|off | telp <ms> | rate <hz> | stats [reset] | ping\r\n"
        "      dump [sm] | erase <n> [sm] | rec check | fault on|off | stim on|off | btn mode|test\r\n"
        "      uart irq|poll | evlog on|off | i2c hw|sw | reset\r\n");
    break;
  case CMD_SELFTEST: selftest_run(&g_st); break;
  case CMD_MODE: set_mode(r.arg ? (app_mode_t)(r.arg - 1) : (app_mode_t)((g_mode + 1) % M_COUNT)); break;
  case CMD_TEL: g_tel = (int)r.arg; break;
  case CMD_TELP: g_telp = (uint32_t)r.arg; break;
  case CMD_RATE: set_rate((uint32_t)r.arg); break;
  case CMD_STATS:
    if (r.arg) stats_reset(); else print_stats();
#ifdef DIAG_TICK
    { extern void plat_tick_diag(void); plat_tick_diag(); }
#endif
    break;
  case CMD_PING:
    snprintf(l, sizeof l, "PONG t_us=%lu\r\n", (unsigned long)plat_us());
    say(l);
    break;
  case CMD_DUMP:
    if (r.arg) {
      if (g_long == L_NONE) {
        g_long = L_DUMP; g_long_t0 = cyc(); g_dump_seq = 0; g_dump_i = g_dump_n = 0; g_dump_lines = 0;
        plat_probe(PROBE_LONG, 1); ev(EV_DUMP_START, 1);
      }
    } else dump_blocking();
    break;
  case CMD_ERASE:
    if (r.arg & CLI_SM_FLAG) {
      if (g_long == L_NONE) {
        g_long = L_ERASE; g_long_t0 = cyc(); g_long_i = 0; g_long_n = (uint32_t)(r.arg & 0xFF);
        plat_probe(PROBE_LONG, 1); ev(EV_ERASE_START, (int32_t)g_long_n);
      }
    } else erase_blocking((uint32_t)r.arg);
    break;
  case CMD_REC_CHECK: rec_check(); break;
  case CMD_FAULT: plat_fixture(FIX_FAULT_SDA, (int)r.arg); ev(EV_FAULT, r.arg); break;
  case CMD_STIM: plat_fixture(FIX_STIM_EN, (int)r.arg); ev(EV_STIM, r.arg); break;
  case CMD_BTN: g_btn_test = (int)r.arg; break;
  case CMD_UART: plat_uart_rx_irq((int)r.arg); ev(EV_UART_MODE, r.arg); break;
  case CMD_EVLOG: g_evlog_on = (int)r.arg; break;
  case CMD_I2C:
    if (!r.arg && !plat_i2c_hw()) { say("ERR;no_hal_i2c\r\n"); return; }
    g_st.imu.bus = r.arg ? plat_i2c_sw() : plat_i2c_hw();
    break;
  case CMD_RESET: say("RESET\r\n"); plat_delay_ms(5); plat_reset(); break;
  default: say("ERR;unknown command, try 'help'\r\n"); return;
  }
  if (r.cmd != CMD_NONE && r.cmd != CMD_STATS && r.cmd != CMD_PING && r.cmd != CMD_HELP) say("OK\r\n");
}

/* ------------------------------------------------------------- задачі циклу */
static uint32_t cli_task(cli_line_t *line)
{
  uint32_t busy = 0;
  int c;
  while ((c = plat_getc()) >= 0) {
    if (!cli_feed(line, c)) continue;
    uint32_t t0 = cyc(), t_eol;
    int stamped = plat_uart_eol_stamp(&t_eol);
    cli_result_t r = cli_parse(line->buf);
    if (r.cmd == CMD_NONE) continue;
    if (stamped) perf_add(&g_s[S_CMD_LAT], t0 - t_eol);
    handle(r);
    uint32_t d = cyc() - t0;
    perf_add(&g_s[S_CLI], d);
    busy += d;
  }
  return busy;
}

static uint32_t button_task(void)
{
  uint32_t t_ev, edges;
  if (!plat_button_event(&t_ev, &edges)) return 0;
  uint32_t t0 = cyc();
  if (g_btn_seen && t_ev - g_btn_last_cyc < DEBOUNCE_MS * g_cyc_ms) {   /* брязкіт / повтор у вікні 20 мс */
    g_btn_bounce += edges;
    return cyc() - t0;
  }
  plat_probe(PROBE_EVT, 1);                          /* фронт = початок реакції */
  uint32_t lat = t0 - t_ev;
  g_btn_seen = 1; g_btn_last_cyc = t_ev;
  g_btn_bounce += edges - 1u;
  g_btn_count++;
  perf_add(&g_s[S_BTN_LAT], lat);
  ev(EV_BTN, (int32_t)us_of(lat));
  plat_led_toggle();
  if (!g_btn_test) set_mode((app_mode_t)((g_mode + 1) % M_COUNT));
  plat_probe(PROBE_EVT, 0);
  uint32_t d = cyc() - t0;
  perf_add(&g_s[S_BTN], d);
  return d;
}

static uint32_t tel_task(void)
{
  uint32_t ms = plat_millis();
  if (!g_tel || ms - g_t_tel < g_telp) return 0;
  g_t_tel = ms;
  uint32_t t0 = cyc();
  if (g_mode == M_MANUAL) plat_led_toggle();
  char l[128];
  snprintf(l, sizeof l, "TEL;%lu;mode=%s;pot=%u;pitch=%d;roll=%d;pwm1=%lu;pwm2=%lu;imu=%s;load=%lu.%lu\r\n",
           (unsigned long)(ms / 1000u), MODE_NAME[g_mode], g_pot, (int)g_att.pitch_deg, (int)g_att.roll_deg,
           (unsigned long)plat_servo_get_us(SERVO_PAN), (unsigned long)plat_servo_get_us(SERVO_TILT),
           !g_st.imu_ok ? "none" : (g_imu_lost ? "lost" : "ok"),
           (unsigned long)(g_load_x10 / 10), (unsigned long)(g_load_x10 % 10));
  say(l);
  uint32_t d = cyc() - t0;
  perf_add(&g_s[S_TEL], d);
  return d;
}

static uint32_t evlog_task(void)
{
  if (!evlog_count(&g_ev)) return 0;
  int32_t slack_us = (int32_t)(g_ctrl_next - cyc()) / (int32_t)g_mhz;
  if (slack_us < (int32_t)EVLOG_SLACK_US) return 0;
  uint32_t t0 = cyc();
  ev_t e;
  evlog_pop(&g_ev, &e);
  if (g_evlog_on) { char l[64]; evlog_format(l, sizeof l, &e); say(l); }
  uint32_t d = cyc() - t0;
  perf_add(&g_s[S_EVLOG], d);
  return d;
}

/* ------------------------------------------------------------- main */
void app_main(void)
{
  g_mhz = plat_sysclk_hz() / 1000000u;
  g_cyc_ms = g_mhz * 1000u;
  evlog_init(&g_ev);
  ev(EV_BOOT, (int32_t)plat_millis());
  for (int i = 0; i < 64; i++) { uint32_t a = cyc(); perf_add(&g_s[S_PERF], cyc() - a); }   /* ціна виміру */
  plat_uart_rx_irq(1);

  say("\r\n=== LR3 Motion-Mirroring Teleoperator: bare metal super loop (LR4 tree) ===\r\nBUILD fw=" FW_GIT " cc=" __VERSION__ "\r\n");
  selftest_run(&g_st);
  ev(EV_ST_DONE, (int32_t)plat_millis());
  if (g_st.flash_ok) rec_check();                    /* цілісність запису після скиду / зникнення живлення */
  say("type 'help' for commands\r\n");

  attitude_init(&g_att, 980);
  servo_filter_init(&g_pan, SERVO_MID_US);
  servo_filter_init(&g_tilt, SERVO_MID_US);
  set_rate(50);
  stats_reset();

  cli_line_t line = { {0}, 0 };
  g_win0 = cyc();
  g_t_tel = plat_millis();

  for (;;) {
    uint32_t t_it = cyc(), busy = 0;

    busy += cli_task(&line);
    busy += button_task();

    uint32_t t0 = cyc();
    if ((int32_t)(t0 - g_ctrl_next) >= 0) {
      jit_sample(&g_jit, t0, CTRL_TOL_US * g_mhz, g_mhz);
      g_ctrl_next += g_ctrl_period;
      if ((int32_t)(t0 - g_ctrl_next) >= 0) g_ctrl_next = t0 + g_ctrl_period;   /* відстали: без «догоняння» */
      plat_probe(PROBE_CTRL, 1);
      ctrl_task();
      plat_probe(PROBE_CTRL, 0);
      uint32_t d = cyc() - t0;
      perf_add(&g_s[S_CTRL], d);
      busy += d;
    }

    if (g_long != L_NONE) {
      t0 = cyc();
      if (long_step()) { uint32_t d = cyc() - t0; perf_add(&g_s[S_LONG_STEP], d); busy += d; }
    }

    busy += tel_task();
    busy += evlog_task();

    /* завантаження CPU у вікні 1 с */
    g_busy += busy;
    uint32_t now = cyc(), win = now - g_win0;
    if (win >= g_mhz * 1000000u) {
      uint32_t b = g_busy > win ? win : g_busy;
      g_load_x10 = b / (win / 1000u);              /* ‰, 32-бітно */
      if (g_load_x10 > g_load_max_x10) g_load_max_x10 = g_load_x10;
      g_busy = 0; g_win0 = now;
    }
    perf_add(&g_s[S_LOOP], cyc() - t_it);
  }
}
