#!/usr/bin/env python3
"""la_plot_lab4.py — хронологія задач FreeRTOS із запису LA Wokwi (ЛР4, методичка п. 10: витіснення).

  python3 tools/la_plot_lab4.py docs/captures/lab4/lab4_LA_session.vcd docs/lab_4/img
Пін CTRL = тіло задачі ctrl (пріор. 4), LONG = операція задачі long/store (пріор. 1/3), EVT = обробка кнопки
задачею btn (пріор. 5). Якщо імпульс CTRL або EVT з'являється всередині LONG — довгу операцію витіснено.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from la_plot_lab3 import plot, ypos  # noqa: E402
from vcdlib import Vcd  # noqa: E402

CH = ['CTRL', 'EVT', 'BTN', 'LONG', 'UART_TX']


def main(vcd, outdir):
    os.makedirs(outdir, exist_ok=True)
    v = Vcd(vcd)
    longs = v.pulses('LONG')
    dump = max(longs, key=lambda p: p[1])                      # найдовша операція — dump
    t0d, wd = dump
    presses = [t for t in v.edges('BTN', level=0) if t0d < t < t0d + wd]
    # 1) dump цілком: CTRL іде кожні 20 мс, натискання обробляються
    first = presses[0] if presses else t0d
    evt = [t for t in v.edges('EVT', level=1) if t > first][0]
    plot(v, t0d - 0.1e9, t0d + 1.1e9, CH,
         f'FreeRTOS: dump ({wd / 1e9:.2f} с, LONG) не зупиняє ctrl (CTRL кожні 20 мс) і кнопку '
         f'(BTN→EVT {(evt - first) / 1e3:.0f} мкс)',
         os.path.join(outdir, 'la4_dump_preempted.png'), unit='ms',
         notes=[(first, evt + 2e6, ypos(CH, 'EVT'), f'{(evt - first) / 1e3:.0f} мкс')])
    # 2) зум: одна операція LONG (стирання сектора, ~46 мс) і імпульси CTRL усередині неї
    sect = [p for p in longs if 40e6 < p[1] < 60e6][0]
    ins = [t for t in v.edges('CTRL', level=1) if sect[0] < t < sect[0] + sect[1]]
    plot(v, sect[0] - 5e6, sect[0] + sect[1] + 25e6, CH,
         f'Витіснення: під час стирання сектора ({sect[1] / 1e6:.1f} мс, задача store) ctrl виконується '
         f'{len(ins)} раз(и) — CTRL усередині LONG',
         os.path.join(outdir, 'la4_erase_preempted.png'), unit='ms')
    # 3) зум: одне натискання під час dump (мкс)
    plot(v, first - 50e3, evt + 400e3, CH,
         f'Натискання під час dump: btn (пріор. 5) витісняє long (пріор. 1), реакція {(evt - first) / 1e3:.0f} мкс',
         os.path.join(outdir, 'la4_btn_during_dump.png'), unit='us',
         notes=[(first, evt, ypos(CH, 'EVT'), f'{(evt - first) / 1e3:.0f} мкс')])


if __name__ == '__main__':
    main(*sys.argv[1:3])
