#include "attitude.h"

int32_t iatan2_md(int32_t y, int32_t x)
{
  if (!x && !y) return 0;
  int32_t ax = x < 0 ? -x : x, ay = y < 0 ? -y : y;
  int swap = ay > ax;
  int32_t num = swap ? ax : ay, den = swap ? ay : ax;
  while (num > 32767) { num >>= 1; den >>= 1; }       /* num << 15 має вміститися в int32 */
  int32_t z = (num << 15) / den;                        /* Q15, 0…1 */
  int32_t t = 14020 + ((3799 * z) >> 15);               /* (0.2447 + 0.0663z) рад -> мілліградуси */
  int32_t zz1 = (z * (z - 32768)) >> 15;                /* z(z−1), Q15, ≤ 0 */
  int32_t a = ((45000 * z) >> 15) - ((zz1 * t) >> 15);  /* мілліградуси, 0…45000 */
  if (swap) a = 90000 - a;
  if (x < 0) a = 180000 - a;
  return y < 0 ? -a : a;
}

void attitude_from_accel(int32_t ax, int32_t ay, int32_t az, int32_t *pitch_md, int32_t *roll_md)
{
  *pitch_md = iatan2_md(-ax, (int32_t)isqrt32((uint32_t)(ay * ay + az * az)));
  *roll_md  = iatan2_md(ay, az);
}

static int32_t round_deg(int32_t md) { return md >= 0 ? (md + 500) / 1000 : -((-md + 500) / 1000); }

void attitude_init(attitude_t *a, int32_t alpha_permille)
{
  a->pitch_md = a->roll_md = a->pitch_deg = a->roll_deg = 0;
  a->alpha_pm = alpha_permille;
  a->initialized = 0;
}

void attitude_update(attitude_t *a, int32_t ax, int32_t ay, int32_t az,
                     int32_t gx_mdps, int32_t gy_mdps, uint32_t dt_ms)
{
  int32_t p_acc, r_acc;
  attitude_from_accel(ax, ay, az, &p_acc, &r_acc);
  if (!a->initialized) {              /* перший зразок — лише акселерометр */
    a->pitch_md = p_acc; a->roll_md = r_acc; a->initialized = 1;
  } else {
    int32_t k = a->alpha_pm, dt = (int32_t)dt_ms;
    a->roll_md  = (k * (a->roll_md  + gx_mdps * dt / 1000) + (1000 - k) * r_acc) / 1000;
    a->pitch_md = (k * (a->pitch_md + gy_mdps * dt / 1000) + (1000 - k) * p_acc) / 1000;
  }
  a->pitch_deg = round_deg(a->pitch_md);
  a->roll_deg  = round_deg(a->roll_md);
}

uint32_t isqrt32(uint32_t x)
{
  uint32_t r = 0, bit = 1ul << 30;
  while (bit > x) bit >>= 2;
  while (bit) {
    if (x >= r + bit) { x -= r + bit; r = (r >> 1) + bit; }
    else r >>= 1;
    bit >>= 2;
  }
  return r;
}
