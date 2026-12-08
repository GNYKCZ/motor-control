"""Offline current-loop identification and local cogging-current calibration."""

import argparse
import collections
import hashlib
import json
import math
from pathlib import Path
import statistics

from dq_report import check_ref_update, parse
from joint_report import U32_MASK, cogging_reference, read_log
from sensor_capture import parse_line

ANGLE_COUNTS = 16384
COGGING_STEP = 16
FRF_FREQUENCIES = (20, 40, 100)


def record_frf(path):
    raw = path.read_bytes()
    boot_seen = False
    headers, points = [], []
    for line in raw.splitlines(keepends=True):
        if line.startswith(b"FW1,"):
            if boot_seen or parse_line(line)["mode"] != "DQ_REF_FRF":
                raise ValueError("Expected one FRF boot before the action")
            boot_seen = True
        elif line.startswith((b"P1E1,", b"P1K1,")):
            raise ValueError("FRF action has a fault record")
        elif line.startswith(b"P1D0,"):
            if not boot_seen or points or len(headers) == 2:
                raise ValueError("Unexpected or misplaced FRF header")
            headers.append(parse(line))
        elif line.startswith(b"P1D1,"):
            if not headers or headers[-1]["reason"] != 4:
                raise ValueError("Expected a completed FRF header before trace data")
            points.append(parse(line))
    if not headers:
        raise ValueError("Expected one FRF boot and action")
    header = headers[-1]
    if len(headers) == 2:
        preview = headers[0]
        if (preview["cfg"] != header["cfg"] or preview["ref"] != header["ref"]
                or any(preview[key] for key in ("reason", "fault", "count"))):
            raise ValueError("Invalid FRF startup preview")
    hz = header["ref"]
    if (hz not in FRF_FREQUENCIES or header["cfg"] != 0x40400 + hz
            or header["fault"] or header["failed"] or header["bench"] or header["reason"] != 4
            or header["count"] != 250 or len(points) != 250):
        raise ValueError("FRF action did not complete correctly")
    times = []
    for i, point in enumerate(points):
        elapsed = (point["t"] - header["start"]) & U32_MASK
        check_ref_update(elapsed, point["latency"])
        if (point.get("refmode") != "feedback_assumed_10nF" or "speed_centi_rad_s" in point
                or any(not 848 <= point[key] <= 952 for key in ("ccr_u", "ccr_v", "ccr_w"))):
            raise ValueError("Expected the FRF current feedback layout and valid applied PWM")
        if (point["index"] != i or ((point["sequence"] - points[0]["sequence"]) & U32_MASK) != i
                or abs(elapsed - 1000 * i) >= 1000 or (i and not 990 <= elapsed - times[-1] <= 1010)
                or abs(point["reference"]) > 8 or point["limited"] not in (0, 1)
                or point["latency"] > header["latency"]
                or point["compute"] > header["compute"] or point["angle"] >= ANGLE_COUNTS):
            raise ValueError("FRF trace has a sample outside its contract")
        ramp = min(1.0, elapsed / 25000, (250000 - elapsed) / 25000)
        expected = 8.0 * ramp * math.sin(math.tau * hz * i / 1000)
        if abs(expected - point["reference"]) > 0.51:
            raise ValueError("FRF reference waveform does not match its frequency")
        times.append(elapsed)
    return hz, times, points, hashlib.sha256(raw).hexdigest()


def sine_fit(phases, samples):
    rows = [(1.0, math.cos(t), math.sin(t)) for t in phases]
    matrix = [
        [sum(a[i] * a[j] for a in rows) for j in range(3)]
        + [sum(a[i] * sample for a, sample in zip(rows, samples))]
        for i in range(3)
    ]
    for column in range(3):
        pivot = max(range(column, 3), key=lambda row: abs(matrix[row][column]))
        matrix[pivot], matrix[column] = matrix[column], matrix[pivot]
        scale = matrix[column][column]
        if abs(scale) < 1e-9:
            raise ValueError("Degenerate frequency fit")
        matrix[column] = [entry / scale for entry in matrix[column]]
        for row in range(3):
            if row != column:
                factor = matrix[row][column]
                matrix[row] = [a - factor * b for a, b in zip(matrix[row], matrix[column])]
    coefficients = [row[-1] for row in matrix]
    residual = math.sqrt(statistics.mean(
        (sample - sum(a * b for a, b in zip(row, coefficients)))**2
        for row, sample in zip(rows, samples)
    ))
    return complex(coefficients[1], -coefficients[2]), residual


def frf_report(path):
    hz, times, points, raw_hash = record_frf(path)
    window = [(time, p) for time, p in zip(times, points) if 50000 <= time < 200000]
    phases = [math.tau * hz * time / 1e6 for time, _ in window]
    command, ref_residual = sine_fit(phases, [p["reference"] for _, p in window])
    current, iq_residual = sine_fit(phases, [p["iq"] for _, p in window])
    if abs(command) < 6 or ref_residual > 0.7:
        raise ValueError("Measured reference lacks the intended sinusoid")
    ratio = current / command
    limited = sum(p["limited"] for _, p in window)
    signal_ok = abs(current) >= 1.0 and iq_residual <= 0.5 * abs(current) and limited == 0
    angles = [(p["angle"] - points[0]["angle"] + 8192) % ANGLE_COUNTS - 8192 for p in points]
    return {
        "file": str(path), "sha256": raw_hash, "frequency_hz": hz, "fit_samples": len(window),
        "command_amplitude_mA": abs(command), "current_amplitude_mA": abs(current),
        "gain": abs(ratio) if signal_ok else None,
        "phase_deg": math.degrees(math.atan2(ratio.imag, ratio.real)) if signal_ok else None,
        "iq_residual_mA_rms": iq_residual, "voltage_limited_samples": limited, "fit_usable": signal_ok,
        "angle_excursion_counts": max(angles) - min(angles),
    }


def cogging_scan(path, mode):
    result, points = read_log(path)
    if result["status"] != "PASS" or result["mode"] != mode:
        raise ValueError(f"{path}: expected {mode} ({result.get('error', result.get('mode'))})")
    return result, points


def cogging_bins(points, anchor):
    captures = collections.defaultdict(lambda: ([], []))
    for i, point in enumerate(points):
        _, speed = cogging_reference(i)
        if abs(speed) < 0.079:
            continue
        direction = 1 if speed > 0 else -1
        if point["limited"] or not 40 <= direction * point["speed_mrad_s"] <= 120:
            continue
        offset = (point["raw_angle"] - anchor + 8192) % ANGLE_COUNTS - 8192
        node = (offset + COGGING_STEP // 2) // COGGING_STEP
        captures[node][direction > 0].append((point["iq_mA"], abs(point["speed_mrad_s"])))
    # Both directions at similar speeds help cancel direction-odd friction.
    bins = {}
    for node, (reverse, forward) in captures.items():
        if len(reverse) >= 2 and len(forward) >= 2:
            reverse_iq, reverse_speed = map(statistics.mean, zip(*reverse))
            forward_iq, forward_speed = map(statistics.mean, zip(*forward))
            if abs(reverse_speed - forward_speed) <= 25:
                bins[node] = (reverse_iq + forward_iq) / 2
    return bins


def learn_cogging(train, holdout):
    sources = [cogging_scan(path, "JOINT_COGGING_SCAN") for path in [*train, holdout]]
    if len(train) < 2 or len({report["sample_sha256"] for report, _ in sources}) != len(sources):
        raise ValueError("Use at least two distinct training scans and a separate holdout")
    if len({report["version"] for report, _ in sources}) != 1:
        raise ValueError("Fit scans from the same firmware version")
    anchor = sources[0][1][0]["raw_angle"]
    by_run = [cogging_bins(points, anchor) for _, points in sources]
    common = set.intersection(*(set(series) for series in by_run[:-1]))
    groups = []
    for node in sorted(common):
        if not groups or node != groups[-1][-1] + 1:
            groups.append([])
        groups[-1].append(node)
    nodes = max(groups, key=len, default=[])[:33]
    if len(nodes) < 5:
        raise ValueError("Fewer than five contiguous bins with repeatable bidirectional coverage")
    if not all(node in by_run[-1] for node in nodes):
        raise ValueError("Holdout does not cover the full angle range selected from training")
    centered = []
    for series in by_run:
        mean_current = statistics.mean(series[node] for node in nodes)
        centered.append([series[node] - mean_current for node in nodes])
    estimates = [round(1000 * statistics.mean(values)) for values in zip(*centered[:-1])]
    table = [max(-3000, min(3000, value)) for value in estimates]
    raw_rms = math.sqrt(statistics.mean(v**2 for v in centered[-1]))
    fitted_rms = math.sqrt(statistics.mean((v - u / 1000)**2 for v, u in zip(centered[-1], table)))
    return {
        "source_sha256": [report["sha256"] for report, _ in sources],
        "start_raw_count": (anchor + nodes[0] * COGGING_STEP) % ANGLE_COUNTS,
        "step_counts": COGGING_STEP, "table_uA": table,
        "holdout_rms_before_mA": raw_rms, "holdout_rms_after_mA": fitted_rms,
        "usable": raw_rms >= 0.25 and fitted_rms < raw_rms,
    }


def write_table(result, path):
    if not result["usable"]:
        raise ValueError("Holdout does not support enabling the table")
    values = ", ".join(map(str, result["table_uA"]))
    with path.open("x", encoding="ascii", newline="\n") as handle:
        handle.write(
            "#ifndef GENERATED_JOINT_COGGING_TABLE_H\n#define GENERATED_JOINT_COGGING_TABLE_H\n"
            f"#define JOINT_COGGING_START {result['start_raw_count']}u\n"
            f"#define JOINT_COGGING_STEP {result['step_counts']}u\n"
            f"#define JOINT_COGGING_POINTS {len(result['table_uA'])}u\n"
            f"#define JOINT_COGGING_TABLE_UA {{{values}}}\n#endif\n"
        )


def compare_cogging(baseline, enabled):
    base, x = cogging_scan(baseline, "JOINT_COGGING_SCAN")
    active, y = cogging_scan(enabled, "JOINT_COGGING_FF")
    if base["version"] != active["version"]:
        raise ValueError("A/B trials use different firmware versions")
    difference = (x[0]["raw_angle"] - y[0]["raw_angle"] + 8192) % ANGLE_COUNTS - 8192
    if abs(difference) > 4 or not any(p["cogging_uA"] for p in y):
        raise ValueError("Start angle differs or the active trial has no correction")
    result = {}
    for label, points in (("off", x), ("on", y)):
        speed_errors = []
        for i, point in enumerate(points):
            _, speed = cogging_reference(i)
            if abs(speed) >= 0.079:
                speed_errors.append((point["speed_mrad_s"] - speed * 1000)**2)
        result[label] = {
            "speed_tracking_rms_mrad_s": math.sqrt(statistics.mean(speed_errors)),
            "position_rms_mrad": (base if label == "off" else active)["metrics"]["rms_error_mrad"],
            "peak_iq_mA": max(abs(p["iq_mA"]) for p in points),
        }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    frf = commands.add_parser("frf")
    frf.add_argument("logs", type=Path, nargs="+")
    fit = commands.add_parser("cogging-fit")
    fit.add_argument("--train", type=Path, nargs="+", required=True)
    fit.add_argument("--holdout", type=Path, required=True)
    fit.add_argument("--header", type=Path)
    compare = commands.add_parser("cogging-compare")
    compare.add_argument("baseline", type=Path)
    compare.add_argument("enabled", type=Path)
    args = parser.parse_args()
    try:
        if args.command == "frf":
            result = [frf_report(path) for path in args.logs]
        elif args.command == "cogging-fit":
            result = learn_cogging(args.train, args.holdout)
            if args.header:
                write_table(result, args.header)
        else:
            result = compare_cogging(args.baseline, args.enabled)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
