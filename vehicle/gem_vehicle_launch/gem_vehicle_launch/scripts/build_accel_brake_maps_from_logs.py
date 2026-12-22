#!/usr/bin/env python3
"""Build accel_map.csv / brake_map.csv from accel_brake_map_calibrator log.csv files.

Each cell is the median measured acceleration of the samples that pass the calibrator's own
filters (speed > 0.1 m/s, |tire angle| < 0.2 rad, |jerk| < 0.7, pedal speed < 0.15, pedal within
+-0.03 of the row, speed within +-0.556 m/s of the column). The pedal values in the log are
already delayed by pedal_to_accel_delay.

Cells with fewer than --min-n samples are filled:
  - missing speeds: copied from the nearest measured speed in the same row;
  - accel rows below the lowest measured row (0, 0.1: joystick minimum is 0.21): --step below;
  - brake row 0 = accel row 0 (both mean "no pedal");
  - every column is made strictly increasing (accel) / decreasing (brake) by --step, as
    raw_vehicle_cmd_converter requires.

Use this instead of the calibrator's own saved map: on the GEM its online update did not
converge to the data (0.80 m/s^2 RMS error vs 0.17 for maps built from the same log).

usage: build_accel_brake_maps_from_logs.py LOG.csv [LOG.csv ...] -o OUT_DIR
"""
import argparse
import csv
import os
import sys

import numpy as np

V = [0.0, 1.39, 2.78, 4.17, 5.56, 6.94, 8.33, 9.72, 11.11, 12.5, 13.89]
AP = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5]
BP = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8]


def read_log(path):
    rows = []
    with open(path) as f:
        rd = csv.reader(f)
        header = [x.strip() for x in next(rd)]
        for x in rd:
            try:
                rows.append(dict(zip(header, [float(y) for y in x])))
            except ValueError:
                pass
    return rows


def nearest(values, x):
    i = int(np.argmin([abs(x - v) for v in values]))
    return i, abs(x - values[i])


def collect(rows):
    acc = {}
    brk = {}
    for r in rows:
        if not (r['velocity'] > 0.1 and abs(r['steer']) < 0.2 and abs(r['jerk']) < 0.7
                and abs(r['accel_pedal_speed']) < 0.15 and abs(r['brake_pedal_speed']) < 0.15):
            continue
        c, dv = nearest(V, r['velocity'])
        if dv > 0.556:
            continue
        if r['brake_pedal'] > 0.0:
            i, dp = nearest(BP, r['brake_pedal'])
            if dp <= 0.03:
                brk.setdefault((i, c), []).append(r['final_accel'])
        else:
            i, dp = nearest(AP, r['accel_pedal'])
            if dp <= 0.03:
                acc.setdefault((i, c), []).append(r['final_accel'])
    return acc, brk


def to_grid(cells, n_rows, min_n):
    m = np.full((n_rows, len(V)), np.nan)
    cnt = np.zeros((n_rows, len(V)), int)
    for (i, c), e in cells.items():
        cnt[i, c] = len(e)
        if len(e) >= min_n:
            m[i, c] = float(np.median(e))
    return m, cnt


def fill_speeds(m):
    for i in range(m.shape[0]):
        idx = np.where(~np.isnan(m[i]))[0]
        if len(idx) == 0:
            continue
        for c in range(m.shape[1]):
            if np.isnan(m[i, c]):
                m[i, c] = m[i, idx[np.argmin(abs(idx - c))]]


def save(path, pedals, m):
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['default'] + [f'{v:g}' for v in V])
        for p, row in zip(pedals, m):
            w.writerow([f'{p:g}'] + [f'{x:.3f}' for x in row])


def print_grid(name, pedals, m, cnt):
    print(f'\n{name} (0 - 5.56 m/s): value [samples]')
    for i, p in enumerate(pedals):
        print(f'{p:4.1f} ' + '  '.join(f'{m[i, c]:+.2f}[{cnt[i, c]:4d}]' for c in range(5)))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('logs', nargs='+', help='calibrator log.csv files')
    ap.add_argument('-o', '--out-dir', required=True)
    ap.add_argument('--min-n', type=int, default=10, help='min samples for a measured cell')
    ap.add_argument('--step', type=float, default=0.01, help='[m/s^2] step for filled cells')
    a = ap.parse_args()

    rows = []
    for p in a.logs:
        rows += read_log(p)
    acc, brk = collect(rows)
    if not acc:
        sys.exit('no usable accel samples in the logs')
    A, Ac = to_grid(acc, len(AP), a.min_n)
    B, Bc = to_grid(brk, len(BP), a.min_n)
    fill_speeds(A)
    fill_speeds(B)

    for c in range(len(V)):
        col = A[:, c]
        measured = np.where(~np.isnan(col))[0]
        if len(measured) == 0:
            sys.exit('no accel row has enough samples; drive more or lower --min-n')
        for i in range(measured[0] - 1, -1, -1):
            col[i] = col[i + 1] - a.step
        for i in range(1, len(AP)):
            if np.isnan(col[i]) or col[i] <= col[i - 1]:
                col[i] = col[i - 1] + a.step
    B[0, :] = A[0, :]
    for c in range(len(V)):
        col = B[:, c]
        for i in range(1, len(BP)):
            if np.isnan(col[i]) or col[i] >= col[i - 1]:
                col[i] = col[i - 1] - a.step

    os.makedirs(a.out_dir, exist_ok=True)
    save(os.path.join(a.out_dir, 'accel_map.csv'), AP, A)
    save(os.path.join(a.out_dir, 'brake_map.csv'), BP, B)
    used = sum(map(len, acc.values())) + sum(map(len, brk.values()))
    print(f'{len(rows)} log rows, {used} samples used')
    print_grid('accel_map', AP, A, Ac)
    print_grid('brake_map', BP, B, Bc)
    print(f'\nwrote {a.out_dir}/accel_map.csv and brake_map.csv')


if __name__ == '__main__':
    main()
