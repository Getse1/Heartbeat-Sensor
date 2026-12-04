#!/usr/bin/env python3
"""
Beacon distance calibration, using the radar as the ruler.

1. Record: one person wears a beacon (the way it'll be worn in the demo) and WALKS slowly back
   and forth in front of the scanner, about 1 m to 5 m, for 1-2 minutes. Nobody else in view.
   Keep moving: standing still trips the radar's drop filter and loses the distance.

       python3 heartbeat_display.py --radar /dev/cu.usbmodemXXXX --log calib.csv

2. Fit:
       python3 calibrate.py calib.csv
       python3 calibrate.py calib.csv --beacon SQUAD-2      # just one board

3. Copy the printed RSSI_AT_1M, PATH_LOSS_N and MATCH_TOL_M into the top of heartbeat_display.py.

How it works: the log is replayed through heartbeat_display.py's own parsing and RSSI smoothing,
so it fits the same smoothed signal the display uses (that way the smoothing's bias is calibrated
out too). Each beacon reading is paired with the radar's distance to the one person in view, then
  rssi = RSSI_AT_1M - 10 * PATH_LOSS_N * log10(distance)
is fitted by least squares, giving every 25 cm of distance equal weight.
"""

import argparse
import math
import os
import statistics
import sys
import types

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # find heartbeat_display.py next to this file

try:
    import pygame  # noqa: F401  (heartbeat_display imports it; not needed here)
except ImportError:
    sys.modules["pygame"] = types.ModuleType("pygame")

import heartbeat_display as hd

WARMUP_S = 2.0      # skip readings this soon after a beacon (re)appears: smoothing still settling
RADAR_FRESH_S = 0.3 # a radar distance older than this doesn't count
BIN_M = 0.25        # distance bins for the fit
MIN_POINTS = 30     # a beacon needs at least this many paired readings


def collect(path, only=None):
    """Replay the log; return {beacon name: [(true distance m, smoothed rssi dBm), ...]}."""
    state = hd.State()
    pairs = {}
    first_heard = {}
    lines = skipped = 0
    with open(path) as f:
        for raw in f:
            raw = raw.strip()
            if "," not in raw:
                continue
            t_str, line = raw.split(",", 1)
            try:
                now = float(t_str)
            except ValueError:
                continue
            lines += 1

            if line.startswith("F,"):
                name = line.split(",")[1].strip()
                old = state.beacons.get(name)
                if old is None or now - old["last"] > hd.BEACON_TIMEOUT_S:
                    first_heard[name] = now          # parse_line will start this beacon fresh
            if not hd.parse_line(state, line, now):
                continue
            if not line.startswith("F,"):
                continue

            name = line.split(",")[1].strip()
            if only and name != only:
                continue
            if now - first_heard.get(name, now) < WARMUP_S:
                continue
            # the radar must see exactly one person, recently
            if state.last_radar is None or now - state.last_radar > RADAR_FRESH_S:
                skipped += 1
                continue
            contacts = list(state.targets)
            if state.range_contact:
                contacts.append((0.0, state.range_contact[0]))
            if len(contacts) != 1:
                skipped += 1
                continue
            d = math.hypot(*contacts[0])
            if d < 0.3:
                continue
            pairs.setdefault(name, []).append((d, state.beacons[name]["rssi"]))
    return pairs, lines, skipped


def fit(points):
    """Least squares of rssi against log10(d) on per-bin medians. Returns (RSSI_AT_1M, PATH_LOSS_N, n bins)."""
    bins = {}
    for d, r in points:
        bins.setdefault(int(d / BIN_M), []).append((d, r))
    xs, ys = [], []
    for group in bins.values():
        if len(group) < 3:
            continue
        xs.append(math.log10(statistics.median(d for d, _ in group)))
        ys.append(statistics.median(r for _, r in group))
    if len(xs) < 3:
        return None
    mx, my = statistics.fmean(xs), statistics.fmean(ys)
    sxx = sum((x - mx) ** 2 for x in xs)
    if sxx == 0:
        return None
    slope = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
    a = my - slope * mx
    return a, -slope / 10, len(xs)


def errors(points, a, n):
    """Distance error (m) of each reading if the display used RSSI_AT_1M=a, PATH_LOSS_N=n."""
    return sorted(abs(10 ** ((a - r) / (10 * n)) - d) for d, r in points)


def pct(vals, p):
    return vals[min(len(vals) - 1, int(len(vals) * p / 100))]


def report(name, points):
    ds = [d for d, _ in points]
    print(f"\n=== {name}: {len(points)} readings, radar distance {min(ds):.1f}-{max(ds):.1f} m")
    if max(ds) - min(ds) < 1.5:
        print("  ! only covers a short range of distances: walk from ~1 m out to ~4-5 m for a good fit")
    result = fit(points)
    if result is None:
        print("  ! not enough spread in distance to fit; record again with more walking in and out")
        return None
    a, n, nbins = result
    print(f"  fitted on {nbins} distance bins")
    if not 1.5 <= n <= 5:
        print(f"  ! PATH_LOSS_N = {n:.2f} is unusual (expect ~2-4): check only one person was in view")

    old = errors(points, hd.RSSI_AT_1M, hd.PATH_LOSS_N)
    new = errors(points, a, n)
    print(f"  current settings  (RSSI_AT_1M={hd.RSSI_AT_1M}, PATH_LOSS_N={hd.PATH_LOSS_N}): "
          f"typical error {statistics.median(old):.2f} m, 80% within {pct(old, 80):.2f} m")
    print(f"  calibrated        (RSSI_AT_1M={a:.0f}, PATH_LOSS_N={n:.1f}): "
          f"typical error {statistics.median(new):.2f} m, 80% within {pct(new, 80):.2f} m")
    return a, n, pct(new, 80)


def main():
    ap = argparse.ArgumentParser(description="Fit beacon distance settings from a heartbeat_display.py --log file.")
    ap.add_argument("log", help="CSV written by heartbeat_display.py --log")
    ap.add_argument("--beacon", help="only use this beacon, e.g. SQUAD-2")
    args = ap.parse_args()

    pairs, lines, skipped = collect(args.log, args.beacon)
    print(f"read {lines} lines; {skipped} beacon readings skipped (radar saw 0 or 2+ people, or no recent radar)")
    pairs = {k: v for k, v in pairs.items() if len(v) >= MIN_POINTS}
    if not pairs:
        print("no beacon had enough readings paired with exactly one radar target.")
        print("Check: the log has both R and F lines, one person walked in view, and they kept moving.")
        sys.exit(1)

    results = {name: report(name, pts) for name, pts in sorted(pairs.items())}
    results = {k: v for k, v in results.items() if v}

    if len(pairs) > 1:
        everything = [p for pts in pairs.values() for p in pts]
        combined = report("ALL BEACONS TOGETHER", everything)
        if combined:
            results["ALL"] = combined
            print("\n  per-board difference from the combined RSSI_AT_1M (big gaps = that board reads weaker/stronger):")
            for name, (a, _, _) in results.items():
                if name != "ALL":
                    print(f"    {name}: {a - combined[0]:+.1f} dB")

    if not results:
        sys.exit(1)
    a, n, tol = results.get("ALL") or next(iter(results.values()))
    print("\nPut these at the top of heartbeat_display.py:")
    print(f"RSSI_AT_1M = {a:.0f}")
    print(f"PATH_LOSS_N = {n:.1f}")
    print(f"MATCH_TOL_M = {max(0.5, math.ceil(tol * 10) / 10):.1f}   # covers 80% of readings after calibration")


if __name__ == "__main__":
    main()
