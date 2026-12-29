#!/usr/bin/env python3
"""Recalculate GIANT field-run agreement from the public SQLite database.

Usage: python3 data/reproduce_field_statistics.py data/giant_field_2026_public.sqlite3
No third-party Python packages are required.
"""

import argparse
import bisect
import math
import sqlite3
import statistics
from pathlib import Path


def load_bms(connection, device):
    rows = list(connection.execute(
        "SELECT sampled_at_unix_ms, pack_voltage_v, current_a "
        "FROM bms_samples WHERE device = ? ORDER BY sampled_at_unix_ms",
        (device,),
    ))
    return rows, [row[0] for row in rows]


def nearest(series, instant):
    rows, times = series
    index = bisect.bisect_left(times, instant)
    candidates = (rows[i] for i in (index - 1, index) if 0 <= i < len(rows))
    return min(candidates, key=lambda row: (abs(row[0] - instant), row[0]))


def interpolated(series, instant):
    rows, times = series
    index = bisect.bisect_left(times, instant)
    if index < len(rows) and rows[index][0] == instant:
        return rows[index][1:]
    if index == 0 or index == len(rows):
        return None
    before, after = rows[index - 1], rows[index]
    fraction = (instant - before[0]) / (after[0] - before[0])
    return tuple(before[i] + fraction * (after[i] - before[i]) for i in (1, 2))


def percentile(values, proportion):
    ordered = sorted(values)
    position = (len(ordered) - 1) * proportion
    lower = int(position)
    upper = min(lower + 1, len(ordered) - 1)
    return ordered[lower] + (ordered[upper] - ordered[lower]) * (position - lower)


def metrics(inverter, combined):
    errors = [a - b for a, b in zip(inverter, combined)]
    return (
        statistics.mean(errors),
        statistics.mean(abs(error) for error in errors),
        math.sqrt(statistics.mean(error * error for error in errors)),
        percentile([abs(error) for error in errors], 0.95),
        statistics.correlation(inverter, combined),
    )


def matched_rows(easun, jk, daly, window_seconds=None, use_interpolation=False):
    voltage_inverter, voltage_bms, current_inverter, current_bms = [], [], [], []
    for instant, voltage, current in easun:
        if use_interpolation:
            jk_value, daly_value = interpolated(jk, instant), interpolated(daly, instant)
            if jk_value is None or daly_value is None:
                continue
            jk_voltage, jk_current = jk_value
            daly_voltage, daly_current = daly_value
        else:
            jk_row, daly_row = nearest(jk, instant), nearest(daly, instant)
            if max(abs(jk_row[0] - instant), abs(daly_row[0] - instant)) > window_seconds * 1000:
                continue
            jk_voltage, jk_current = jk_row[1:]
            daly_voltage, daly_current = daly_row[1:]
        if None in (voltage, current, jk_voltage, jk_current, daly_voltage, daly_current):
            continue
        voltage_inverter.append(voltage)
        voltage_bms.append((jk_voltage + daly_voltage) / 2)
        current_inverter.append(current)
        current_bms.append(jk_current + daly_current)
    count = len(voltage_inverter)
    if not count:
        return 0, None, None
    return count, metrics(voltage_inverter, voltage_bms), metrics(current_inverter, current_bms)


def main(path):
    connection = sqlite3.connect(f"file:{path.resolve()}?mode=ro", uri=True)
    try:
        jk = load_bms(connection, "jk")
        daly = load_bms(connection, "daly")
        easun = list(connection.execute(
            "SELECT sampled_at_unix_ms, battery_voltage_v, battery_current_a "
            "FROM inverter_samples WHERE device = 'easun' ORDER BY sampled_at_unix_ms"
        ))
        print("mode,n,voltage_bias,voltage_MAE,voltage_RMSE,voltage_P95,voltage_r,"
              "current_bias,current_MAE,current_RMSE,current_P95,current_r")
        for window in (2, 3, 4, 5, 10, 15, 30, 60):
            count, voltage, current = matched_rows(easun, jk, daly, window_seconds=window)
            if count:
                values = [f"window_{window}s", str(count)] + [f"{v:.6f}" for v in (*voltage, *current)]
            else:
                values = [f"window_{window}s", "0"] + [""] * 10
            print(",".join(values))
        count, voltage, current = matched_rows(easun, jk, daly, use_interpolation=True)
        print(",".join(["linear_interpolation", str(count)] +
                       [f"{v:.6f}" for v in (*voltage, *current)]))
        charging, discharging = connection.execute(
            "SELECT SUM(battery_current_a > 1), SUM(battery_current_a < -1) "
            "FROM inverter_samples WHERE device = 'anenji'"
        ).fetchone()
        print(f"anenji_charging_samples,{charging}")
        print(f"anenji_discharging_samples,{discharging}")
    finally:
        connection.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("database", type=Path)
    main(parser.parse_args().database)
