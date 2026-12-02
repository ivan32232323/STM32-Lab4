/**
 * evlog.h — журнал подій у RAM з відкладеним виводом (ЛР3, методичка п.5.2).
 *
 * Подія фіксується миттєво (мітка МК у мкс), а рядок
 *   EVT t_us=10234567 name=btn_press arg=412
 * виводиться в UART пізніше — по одному рядку за ітерацію циклу і лише тоді,
 * коли до наступного запуску ctrl_task є запас часу. Так вивід логу (≈3 мс
 * на рядок при блокувальній передачі 115200 Бод) не спотворює вимірювання.
 * Чисті функції, без UART — тестуються на хості.
 */
#ifndef EVLOG_H
#define EVLOG_H

#include <stdint.h>

typedef enum {
  EV_BOOT = 0, EV_ST_DONE, EV_IMU_FIRST, EV_ADC_FIRST, EV_BTN, EV_MODE,
  EV_IMU_FAIL, EV_IMU_LOST, EV_IMU_BACK, EV_IMU_FOUND,
  EV_REC_START, EV_REC_PAGE, EV_REC_DONE, EV_PLAY_WRAP,
  EV_DUMP_START, EV_DUMP_DONE, EV_ERASE_START, EV_ERASE_DONE,
  EV_FAULT, EV_STIM, EV_RATE, EV_UART_MODE, EV_FLOOD, EV_COUNT
} ev_id_t;

typedef struct { uint32_t t_us; int32_t arg; uint8_t id; } ev_t;

#define EVLOG_SIZE 32u

typedef struct {
  ev_t q[EVLOG_SIZE];
  uint8_t head, tail;
  uint32_t dropped, total;
} evlog_t;

void evlog_init(evlog_t *l);
void evlog_push(evlog_t *l, ev_id_t id, uint32_t t_us, int32_t arg);   /* переповнення -> dropped++ */
int  evlog_pop(evlog_t *l, ev_t *e);                                    /* 1 — подію взято */
unsigned evlog_count(const evlog_t *l);
const char *evlog_name(ev_id_t id);
int  evlog_format(char *buf, unsigned len, const ev_t *e);

#endif
