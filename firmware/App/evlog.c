#include "evlog.h"
#include <stdio.h>

static const char *const NAMES[EV_COUNT] = {
  "boot", "selftest_done", "imu_first_ok", "adc_first_ok", "btn_press", "mode",
  "imu_fail", "imu_lost", "imu_back", "imu_found",
  "rec_start", "rec_page", "rec_done", "play_wrap",
  "dump_start", "dump_done", "erase_start", "erase_done",
  "fault_sda", "stim", "rate", "uart_rx_mode", "flood",
};

void evlog_init(evlog_t *l) { l->head = l->tail = 0; l->dropped = l->total = 0; }

void evlog_push(evlog_t *l, ev_id_t id, uint32_t t_us, int32_t arg)
{
  uint8_t n = (uint8_t)((l->head + 1u) % EVLOG_SIZE);
  l->total++;
  if (n == l->tail) { l->dropped++; return; }
  l->q[l->head].t_us = t_us;
  l->q[l->head].arg = arg;
  l->q[l->head].id = (uint8_t)id;
  l->head = n;
}

int evlog_pop(evlog_t *l, ev_t *e)
{
  if (l->tail == l->head) return 0;
  *e = l->q[l->tail];
  l->tail = (uint8_t)((l->tail + 1u) % EVLOG_SIZE);
  return 1;
}

unsigned evlog_count(const evlog_t *l) { return (l->head + EVLOG_SIZE - l->tail) % EVLOG_SIZE; }

const char *evlog_name(ev_id_t id) { return (unsigned)id < EV_COUNT ? NAMES[id] : "?"; }

int evlog_format(char *buf, unsigned len, const ev_t *e)
{
  return snprintf(buf, len, "EVT t_us=%lu name=%s arg=%ld\r\n", (unsigned long)e->t_us,
                  evlog_name((ev_id_t)e->id), (long)e->arg);
}
