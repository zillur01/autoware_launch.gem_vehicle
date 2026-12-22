#!/usr/bin/env python3
"""Check (and optionally fix) accel_map.csv / brake_map.csv for autoware_raw_vehicle_cmd_converter.

The converter interpolates pedal from acceleration, so in every speed column:
  accel_map: acceleration must strictly INCREASE with pedal
  brake_map: acceleration must strictly DECREASE with pedal
otherwise it throws at runtime. The GEM throttle dead zone (~0..0.21) and map rows that got no
calibration data (still the default Lexus values) usually break this.

--fix: walks each column from the best-calibrated rows outward and pushes violating cells just
past their neighbour (by --step), sets brake row 0 = accel row 0 (both mean "no pedal").

usage: check_accel_brake_maps.py <map_dir> [--fix] [--step 0.01]
"""
import argparse
import csv
import os
import sys


def load(path):
    with open(path) as f:
        rows = [r for r in csv.reader(f) if r]
    header = rows[0]
    pedals = [float(r[0]) for r in rows[1:]]
    values = [[float(v) for v in r[1:]] for r in rows[1:]]
    return header, pedals, values


def save(path, header, pedals, values):
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(header)
        for p, row in zip(pedals, values):
            w.writerow([f'{p:g}'] + [f'{v:.3f}' for v in row])


def violations(values, increasing):
    bad = []
    for c in range(len(values[0])):
        for r in range(len(values) - 1):
            a, b = values[r][c], values[r + 1][c]
            if (increasing and not b > a) or (not increasing and not b < a):
                bad.append((r, c, a, b))
    return bad


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('map_dir')
    ap.add_argument('--fix', action='store_true')
    ap.add_argument('--step', type=float, default=0.01)
    args = ap.parse_args()

    acc_path = os.path.join(args.map_dir, 'accel_map.csv')
    brk_path = os.path.join(args.map_dir, 'brake_map.csv')
    ah, ap_, av = load(acc_path)
    bh, bp, bv = load(brk_path)
    speeds = ah[1:]

    if args.fix:
        # accel: trust the top rows (real throttle data), push lower rows down
        for c in range(len(av[0])):
            for r in range(len(av) - 2, -1, -1):
                av[r][c] = min(av[r][c], av[r + 1][c] - args.step)
        # brake row 0 == accel row 0, then each brake row below the previous one
        bv[0] = list(av[0])
        for c in range(len(bv[0])):
            for r in range(1, len(bv)):
                bv[r][c] = min(bv[r][c], bv[r - 1][c] - args.step)
        save(acc_path, ah, ap_, av)
        save(brk_path, bh, bp, bv)
        print(f'fixed and saved {acc_path} and {brk_path}')

    ok = True
    for name, pedals, values, inc in (('accel_map', ap_, av, True), ('brake_map', bp, bv, False)):
        bad = violations(values, inc)
        word = 'increase' if inc else 'decrease'
        if bad:
            ok = False
            print(f'{name}: {len(bad)} cells where acceleration does not {word} with pedal:')
            for r, c, a, b in bad:
                print(f'  speed {speeds[c].strip()} m/s: pedal {pedals[r]:g} -> {a:.3f}, '
                      f'pedal {pedals[r + 1]:g} -> {b:.3f}')
        else:
            print(f'{name}: OK')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
