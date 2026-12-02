/**
 * attitude.h — кути нахилу (FR-01) і комплементарний фільтр.
 * ЛР4: цілочисельна реалізація (мілліградуси) замість float — після додавання ядра
 * FreeRTOS прошивка не вміщалась у 32 КБ flash, а програмний float на M0+ займав
 * ≈ 4 КБ (__aeabi_f*, atan2f, sqrtf). Похибка atan2 ≤ 0.1° (вимога FR-01 — ≤ 3°).
 */
#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <stdint.h>

typedef struct {
  int32_t pitch_md, roll_md;      /* мілліградуси (стан фільтра) */
  int32_t pitch_deg, roll_deg;    /* округлені градуси — для серво і телеметрії */
  int32_t alpha_pm;               /* вага гіроскопа, ‰ (980 = 0.98) */
  int     initialized;
} attitude_t;

/* atan2(y, x) у мілліградусах, −180000…180000; π/4·z − z(z−1)(0.2447 + 0.0663z), |похибка| ≤ 0.09° */
int32_t iatan2_md(int32_t y, int32_t x);

/* pitch = atan2(−ax, √(ay²+az²)), roll = atan2(ay, az) — AN3461 (NXP), eq. 25/26; мілліградуси */
void attitude_from_accel(int32_t ax_mg, int32_t ay_mg, int32_t az_mg, int32_t *pitch_md, int32_t *roll_md);

void attitude_init(attitude_t *a, int32_t alpha_permille);
/* gx/gy — мілі-°/с навколо X (roll) і Y (pitch), dt_ms — період */
void attitude_update(attitude_t *a, int32_t ax_mg, int32_t ay_mg, int32_t az_mg,
                     int32_t gx_mdps, int32_t gy_mdps, uint32_t dt_ms);

/* Цілочисельний квадратний корінь (для |a| у self-test) */
uint32_t isqrt32(uint32_t x);

#endif
