#!/usr/bin/env python3
"""compare_lab4.py — ЛР4: зведення логів трьох прошивок в одних і тих самих сценаріях.

  docs/metrics/lab3tag/   — прошивка з тегу lab3 (super loop, як у ЛР3, HAL SPI/ADC, float)
  docs/metrics/superloop/ — make SUPERLOOP=1: той самий super loop на драйверах ЛР4 (чесна база)
  docs/metrics/lab4/      — FreeRTOS (поточна прошивка)

Час — лише з МК (STAT/JIT/EVT), як у ЛР3. Для кожної метрики — максимум (вердикт за ним),
медіана — доповненням. Результат: docs/metrics/comparison.json + друк markdown-таблиць.

  python3 tools/compare_lab4.py
"""
import json
import os
import re
import statistics
import sys

KV = re.compile(r'(\w+)=(\S+)')
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'docs', 'metrics')
FWS = ['lab3tag', 'superloop', 'lab4']
SCEN = ['S1', 'S2', 'S3', 'E1', 'E1SM', 'E3', 'E4', 'E5', 'E7', 'E8']


def num(v):
    try:
        return float(v) if ('.' in v or 'e' in v) else int(v)
    except ValueError:
        return v


def parse(path):
    """Блоки stats (STAT…CFG), задачі (TASK/STACK task=), події EVT, інші рядки."""
    r = {'blocks': [], 'tasks': [], 'evt': [], 'lines': [], 'inv': [], 'trace': [], 'oshp': []}
    cur, tasks = None, None
    for raw in open(path, encoding='utf-8', errors='replace'):
        s = raw.rstrip('\r\n')
        if not s or s.startswith('# '):
            continue
        tag = s.split(' ', 1)[0]
        kv = {k: num(v) for k, v in KV.findall(s)}
        if tag == 'STACK' and 'task' in kv:
            if tasks is None:
                tasks = {}
                r['tasks'].append(tasks)
            tasks.setdefault(kv['task'], {}).update(kv)
            continue
        if tag == 'TASK':
            if tasks is None:
                tasks = {}
                r['tasks'].append(tasks)
            tasks.setdefault(kv['name'], {}).update(kv)
            continue
        if tag == 'TASKS':
            if tasks is not None:
                tasks['_window_ms'] = kv.get('window_ms')
            tasks = None
            continue
        if tag in ('STAT', 'JIT', 'HIST', 'LOAD', 'CNT', 'STACK', 'HEAP', 'OSHEAP', 'CFG'):
            if cur is None or cur.get('_closed'):
                cur = {'stat': {}}
                r['blocks'].append(cur)
            if tag == 'STAT':
                cur['stat'][kv['name']] = kv
            else:
                cur[tag.lower()] = kv
            if tag == 'CFG':
                cur['_closed'] = True
            continue
        if tag == 'EVT':
            r['evt'].append(kv)
        elif tag == 'INV':
            r['inv'].append(kv)
        elif s.startswith('TR;'):
            p = s.split(';')
            r['trace'].append((int(p[1]), p[2]))
        else:
            r['lines'].append(s)
    return r


def last_block(r):
    full = [b for b in r['blocks'] if 'jit' in b and b['stat']]
    return full[-1] if full else None


def st(b, name, key='max_us'):
    v = (b or {}).get('stat', {}).get(name)
    return v.get(key) if v else None


def evt_args(r, name):
    return [e['arg'] for e in r['evt'] if e.get('name') == name and 'arg' in e]


def metrics(r):
    b = last_block(r)
    m = {}
    if not b:
        return m
    j, cnt, load = b.get('jit', {}), b.get('cnt', {}), b.get('load', {})
    lat = evt_args(r, 'btn_press')
    m['btn_lat_max_us'] = max(lat) if lat else st(b, 'btn_latency')
    m['btn_lat_med_us'] = statistics.median(lat) if lat else None
    m['btn_n'] = len(lat)
    m['jit_min_us'], m['jit_max_us'] = j.get('min_us'), j.get('max_us')
    m['ctrl_runs'], m['missed'], m['over_tol'] = j.get('n'), j.get('missed'), j.get('over_tol')
    m['ctrl_max_us'] = st(b, 'ctrl')
    m['ctrl_avg_us'] = st(b, 'ctrl', 'avg_us')
    m['fusion_max_us'] = st(b, 'fusion')
    m['imu_max_us'] = st(b, 'imu_read')
    m['loop_max_us'] = st(b, 'loop')
    m['cmd_lat_max_us'] = st(b, 'cmd_latency')
    m['tel_max_us'] = st(b, 'tel')
    m['dump_us'] = st(b, 'dump')
    m['erase_avg_us'] = st(b, 'erase_sector', 'avg_us')
    m['rec_erase_us'] = st(b, 'rec_erase')
    m['rec_flush_max_us'] = st(b, 'rec_flush')
    m['play_load_max_us'] = st(b, 'play_load')
    m['imu_lost_react_us'] = st(b, 'imu_lost_react')
    m['load_max_pct'] = load.get('max_pct')
    m['rx'], m['ring_ovf'], m['ore'] = cnt.get('rx'), cnt.get('ring_ovf'), cnt.get('ore')
    m['ev_drop'] = cnt.get('ev_drop')
    m['msp_used'] = (b.get('stack') or {}).get('used')
    m['msp_reserved'] = (b.get('stack') or {}).get('reserved')
    if b.get('osheap'):
        m['osheap_used'] = b['osheap']['total'] - b['osheap']['min_ever_free']
        m['osheap_total'] = b['osheap']['total']
    m['fw'] = (b.get('cfg') or {}).get('fw')
    if r['tasks']:
        t = r['tasks'][-1]
        m['tasks'] = {k: v for k, v in t.items() if not k.startswith('_')}
    lost = evt_args(r, 'imu_lost')
    if lost:
        m['imu_lost_evt_us'] = lost
    st_done = [e['arg'] for e in r['evt'] if e.get('name') == 'selftest_done']
    first = [e['arg'] for e in r['evt'] if e.get('name') in ('adc_first_ok',)]
    if st_done:
        m['selftest_done_ms'] = st_done
    if first:
        m['adc_first_ms'] = first
    return m


def fmt(v, unit=''):
    if v is None:
        return '—'
    if isinstance(v, float):
        if abs(v) >= 1e6:
            return f'{v / 1e6:.2f} с'
        if abs(v) >= 1e3 and unit == 'us':
            return f'{v / 1e3:.2f} мс'
        return f'{v:.1f}' + (' мкс' if unit == 'us' else '')
    if isinstance(v, int) and unit == 'us':
        return fmt(float(v), unit)
    return str(v)


def main():
    out = {}
    for fw in FWS:
        for sc in SCEN + ['OS', 'INV', 'STARVE', 'QFLOOD', 'E6', 'P', 'LA']:
            p = os.path.join(ROOT, fw, f'run_{sc}.log')
            if os.path.exists(p):
                out.setdefault(fw, {})[sc] = metrics(parse(p))
    rows = [('btn_lat_max_us', 'реакція на кнопку, max', 'us'), ('btn_lat_med_us', 'реакція, медіана', 'us'),
            ('jit_min_us', 'джитер ctrl, min', 'us'), ('jit_max_us', 'джитер ctrl, max', 'us'),
            ('missed', 'пропущено запусків ctrl', ''), ('over_tol', 'ctrl поза ±1 мс', ''),
            ('ctrl_max_us', 'ctrl_task, max', 'us'), ('cmd_lat_max_us', 'команда -> обробка, max', 'us'),
            ('load_max_pct', 'CPU max, %', ''), ('ring_ovf', 'UART RX відкинуто, Б', ''), ('dump_us', 'dump', 'us')]
    for sc in SCEN:
        print(f'\n### {sc}\n| Метрика | ' + ' | '.join(FWS) + ' |\n|---|' + '---|' * len(FWS))
        for key, title, unit in rows:
            print(f'| {title} | ' + ' | '.join(fmt(out.get(fw, {}).get(sc, {}).get(key), unit) for fw in FWS) + ' |')
    dst = os.path.join(ROOT, 'comparison.json')
    json.dump(out, open(dst, 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
    print('\n->', dst)


if __name__ == '__main__':
    sys.exit(main())
