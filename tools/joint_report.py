"""离线核验 P1J 轨迹实验日志，输出各次试验、同组统计和对照差值。"""

import argparse
import binascii
import csv
import hashlib
import json
import math
import re
import statistics
from pathlib import Path

from dq_report import check_ref_update
from sensor_capture import parse_line

LEGACY_MODES = {0x40101: "JOINT_PI", 0x40102: "JOINT_PI_ESO", 0x40103: "JOINT_MPC_ESO"}
BLIND_MODES = {0x40201: "JOINT_PI", 0x40202: "JOINT_PI_ESO", 0x40203: "JOINT_MPC_ESO"}
BOUNDARY_CONFIG = 0x40213
COGGING_MODES = {0x40301: "JOINT_COGGING_SCAN", 0x40302: "JOINT_COGGING_FF"}
PI_CURRENT_CONFIG = 0x40501
PI_LOAD_CONFIG = 0x40502
PI_FULL_CURRENT_LEGACY_CONFIG = 0x40503
PI_FULL_CURRENT_CONFIG = 0x40504
PI_FAST_UNLOAD_LEGACY_CONFIG = 0x40505
PI_CURRENT_LIMITS = {
    PI_CURRENT_CONFIG: (40000, 2000),
    PI_LOAD_CONFIG: (250000, 15000),
    PI_FULL_CURRENT_LEGACY_CONFIG: (800000, 15000),
    PI_FULL_CURRENT_CONFIG: (800000, 15000),
    PI_FAST_UNLOAD_LEGACY_CONFIG: (800000, 15000),
}
MODES = {**LEGACY_MODES, **BLIND_MODES, BOUNDARY_CONFIG: "JOINT_MPC_ESO",
         **COGGING_MODES, **dict.fromkeys(PI_CURRENT_LIMITS, "JOINT_PI")}
ANGLE_LIMITED = 2
LAYOUT = {
    b"P1J0": "cfg eso pulse count start period duration compute_max latency_max fault reason".split(),
    b"P1J1": "index seq time target_urad position_count iq_ref_uA pulse_uA iq_mA speed_mrad_s disturbance_uA solve_us compute_us latency_us limited".split(),
}
SIGNED = {"target_urad", "position_count", "iq_ref_uA", "pulse_uA", "iq_mA", "speed_mrad_s", "disturbance_uA", "cogging_uA"}
COUNT_RAD = math.tau / 16384
U32_MASK = (1 << 32) - 1


def parse_frame(line):
    fields = line[:-2].split(b",")
    keys = LAYOUT.get(fields[0])
    if fields[0] == b"P1J1" and len(fields) == len(keys) + 4:
        keys = keys + ["raw_angle", "cogging_uA"]
    if (keys is None or len(fields) != len(keys) + 2
            or not re.fullmatch(rb"P1J[01],(?:[0-9A-F]{8},)+[0-9A-F]{4}\r\n", line)):
        raise ValueError("轨迹帧格式错误")
    if binascii.crc_hqx(line[:-6], 0xFFFF) != int(fields[-1], 16):
        raise ValueError("轨迹帧 CRC 错误")
    result = dict(zip(keys, (int(field, 16) for field in fields[1:-1])))
    for key in SIGNED & result.keys():
        if result[key] >= 1 << 31:
            result[key] -= 1 << 32
    return result


def expected_waveforms(index, pulse):
    # 独立按 100 Hz 时间索引核对目标和扰动。参考端点和脉冲边缘是整数样点。
    if index < 50:
        s = index / 50
        goal = 0.048 * (3 * s**2 - 2 * s**3)
    elif index < 90:
        goal = 0.048
    elif index < 150:
        s = (index - 90) / 60
        goal = 0.048 - 0.108 * (3 * s**2 - 2 * s**3)
    else:
        goal = -0.060
    kick = max(0, min(6000, (index - 56) * 2000, (70 - index) * 2000)) if pulse else 0
    return round(goal * 1e6), -kick if pulse == 2 else kick


def cogging_reference(index):
    if index < 50:
        tick, start, direction, duration = index, 0.0, 1, 50
    elif index < 150:
        tick, start, direction, duration = index - 50, 0.036, -1, 100
    else:
        tick, start, direction, duration = index - 150, -0.036, 1, 50
    ramp = duration / 10
    active = min(tick, duration - tick, ramp)
    speed = direction * 0.08 * active / ramp
    if tick < ramp:
        distance = tick**2 / (2 * ramp)
    elif tick > duration - ramp:
        distance = duration - ramp - (duration - tick)**2 / (2 * ramp)
    else:
        distance = tick - ramp / 2
    return round((start + direction * 0.08 * distance / 100) * 1e6), speed


def recovery_time(points, errors):
    # 脉冲结束后首次连续 50 ms 处于 6 mrad 误差带，90 号样点开始换向。
    return next((points[i]["elapsed_ms"] - points[70]["elapsed_ms"]
                 for i in range(70, 85) if max(map(abs, errors[i:i + 6])) <= 0.006), None)


def metrics(header, points):
    if len(points) != header["count"] or len(points) != 200:
        raise ValueError("有效轨迹应恰好有 200 个样点")
    cfg = header["cfg"]
    is_mpc = MODES[cfg] == "JOINT_MPC_ESO"
    blind = cfg not in LEGACY_MODES
    cogging = cfg in COGGING_MODES
    iq_limit, iq_step = PI_CURRENT_LIMITS.get(cfg, (20000, 4000))
    control_limit, control_step = PI_CURRENT_LIMITS.get(cfg, (14000, 2000))
    fast_unload = cfg == PI_FAST_UNLOAD_LEGACY_CONFIG
    travel_limit_count = 683 if cfg in (PI_FULL_CURRENT_CONFIG, PI_FAST_UNLOAD_LEGACY_CONFIG) else 256
    previous_iq = previous_control = previous_compensation = 0
    clamped_count = 0
    origin = (points[0].get("raw_angle", 0) - points[0]["position_count"]) % 16384
    for i, point in enumerate(points):
        if point["index"] != i or ((point["seq"] - points[0]["seq"]) & U32_MASK) != i * 10:
            raise ValueError("轨迹帧编号或 ADC 序号不连续")
        time_us = (point["time"] - header["start"]) & U32_MASK
        delta_us = (point["time"] - points[i - 1]["time"]) & U32_MASK if i else 10000
        if abs(time_us - i * 10000) >= 1000 or not 9900 <= delta_us <= 10100:
            raise ValueError("轨迹时间戳偏离外环周期")
        goal, kick = expected_waveforms(i, header["pulse"])
        if ("raw_angle" in point) != cogging:
            raise ValueError("编码器绝对角与补偿字段不符合工况")
        compensation = 0
        if cogging:
            goal, _ = cogging_reference(i)
            raw = point["raw_angle"]
            compensation = point["cogging_uA"]
            if (not 0 <= raw < 16384 or (raw - point["position_count"]) % 16384 != origin
                    or abs(compensation) > 3000 or abs(compensation - previous_compensation) > 1000
                    or (cfg == 0x40301 and compensation)):
                raise ValueError("绝对角、补偿限幅或变化率不符")
            previous_compensation = compensation
        iq_ref = point["iq_ref_uA"]
        # 加速撤流不越过零点。25 µA 量化的门限本身可精确表示。
        unloading = fast_unload and abs(previous_iq) <= 80000 and previous_iq * iq_ref >= 0 and abs(iq_ref) < abs(previous_iq)
        step = 30000 if unloading else iq_step
        if (abs(point["target_urad"] - goal) > 2 or point["pulse_uA"] != kick
                or abs(iq_ref) > iq_limit or abs(iq_ref - previous_iq) > step):
            raise ValueError("参考、扰动幅值、电流上限或变化率不符")
        control = iq_ref - point["pulse_uA"] - compensation
        if blind and (abs(control) > control_limit
                      or abs(control - previous_control) > (step if fast_unload else control_step)):
            raise ValueError("控制指令超出固定扰动余量")
        clamped_count += abs(control) == control_limit
        check_ref_update(time_us, point["latency_us"])
        if (abs(point["position_count"]) >= travel_limit_count or point["latency_us"] > header["latency_max"]
                or not point["solve_us"] <= point["compute_us"] <= header["compute_max"]
                or (not is_mpc and point["solve_us"] != 0)
                or point["limited"] > (3 if is_mpc and blind else 1)):
            raise ValueError("位移或计时记录不符")
        point["elapsed_ms"] = time_us / 1000
        previous_iq = iq_ref
        previous_control = control
    errors = [p["position_count"] * COUNT_RAD - p["target_urad"] * 1e-6 for p in points]
    recovery = recovery_time(points, errors)
    limited_samples = [p for p in points if p["limited"] & ANGLE_LIMITED]
    max_angle = max(abs(p["position_count"]) for p in points) * COUNT_RAD
    final_d = [p["disturbance_uA"] / 1000 for p in points[170:]]
    solve = [p["solve_us"] for p in points]
    return {
        "peak_error_mrad": max(map(abs, errors)) * 1000,
        "rms_error_mrad": math.sqrt(statistics.mean(e**2 for e in errors)) * 1000,
        "recovery_ms": recovery if header["pulse"] else None,
        "recovered_before_reversal": recovery is not None if header["pulse"] else None,
        "endpoint_overshoot_mrad": (max(0.0, max(-0.060 - p["position_count"] * COUNT_RAD for p in points[150:])) * 1000
                                    if not cogging else None),
        "final_position_error_mrad": errors[-1] * 1000,
        "disturbance_step_rms_mA": (math.sqrt(statistics.mean((b - a)**2 for a, b in zip(final_d, final_d[1:])))
                                    if header["eso"] else None),
        "solve_p95_us": sorted(solve)[math.ceil(0.95 * len(solve)) - 1] if is_mpc else None,
        "solve_max_us": max(solve) if is_mpc else None,
        "adc_to_uev_max_us": header["latency_max"],
        "compute_max_us": header["compute_max"],
        "peak_iq_ref_mA": max(abs(p["iq_ref_uA"]) for p in points) / 1000,
        "peak_iq_feedback_mA": max(abs(p["iq_mA"]) for p in points),
        "control_limit_samples": clamped_count if blind else None,
        "voltage_limited_samples": sum(bool(p["limited"] & 1) for p in points),
        "angle_limited_samples": len(limited_samples) if is_mpc and blind else None,
        "angle_limit_first_ms": limited_samples[0]["elapsed_ms"] if limited_samples else None,
        "angle_margin_mrad": ((0.065 if cfg == BOUNDARY_CONFIG else 0.082) - max_angle) * 1000
                             if is_mpc and blind else None,
    }


def read_log(path):
    result = {"file": str(path.resolve()), "status": "FAIL"}
    points, headers, diagnostics = [], [], []
    sample_digest = hashlib.sha256()
    try:
        raw = path.read_bytes()
        result["sha256"] = hashlib.sha256(raw).hexdigest()
        for line in raw.splitlines(keepends=True):
            if line.startswith(b"FW1,"):
                if "version" in result:
                    raise ValueError("每个文件只允许一次复位版本")
                banner = parse_line(line)
                result.update(version=banner["version"], mode=banner["mode"])
            elif line.startswith(b"P1J"):
                if "version" not in result:
                    raise ValueError("轨迹帧出现在复位版本之前")
                frame = parse_frame(line)
                if line.startswith(b"P1J0"):
                    if points or len(headers) == 2:
                        raise ValueError("轨迹结果头重复或顺序错误")
                    headers.append(frame)
                else:
                    if not headers or headers[-1]["reason"] < 4:
                        raise ValueError("轨迹样点缺少动作结果头")
                    sample_digest.update(line)
                    points.append(frame)
            elif line.startswith((b"P1E1,", b"P1K1,")):
                diagnostics.append(line.decode("ascii", errors="replace").strip())
        result["diagnostics"] = diagnostics
        if not headers or headers[-1]["reason"] < 4:
            raise ValueError("每个文件须包含一次复位版本和一个完整动作结果头")
        header = headers[-1]
        mode = result["mode"]
        result.update(header=header, captured_samples=len(points))
        if len(headers) == 2:
            preview = headers[0]
            if (any(preview[k] for k in ("count", "fault", "reason"))
                    or any(preview[k] != header[k] for k in ("cfg", "eso", "pulse", "period", "duration"))):
                raise ValueError("启动预览与动作配置不一致")
        if (MODES.get(header["cfg"]) != mode or header["period"] != 10000 or header["duration"] != 2000000
                or header["pulse"] not in ((0, 1, 2) if header["cfg"] in BLIND_MODES else
                                           (0,) if header["cfg"] in (BOUNDARY_CONFIG, *PI_CURRENT_LIMITS, *COGGING_MODES) else (0, 1))
                or header["eso"] not in ((0,) if mode in ("JOINT_PI", *COGGING_MODES.values()) else (1, 2, 3))):
            raise ValueError("动作配置与版本标识不一致")
        if header["fault"] or header["reason"] != 4 or diagnostics:
            raise ValueError("动作被停止或发生故障，保留记录但不纳入对照")
        result["metrics"] = metrics(header, points)
        result["sample_sha256"] = sample_digest.hexdigest()
        result["status"] = "PASS"
    except (OSError, ValueError) as error:
        result["error"] = str(error)
    return result, points


def summarize(runs):
    groups = {}
    for run in runs:
        if run["status"] != "PASS":
            continue
        header = run["header"]
        key = (run["version"], header["cfg"], header["pulse"], header["eso"])
        groups.setdefault(key, []).append(run["metrics"])
    summaries, means = [], {}
    for key, samples in sorted(groups.items()):
        mean = {}
        for metric in samples[0]:
            values = [sample[metric] for sample in samples if sample[metric] is not None]
            mean[metric] = statistics.mean(values) if values else None
        means[key] = mean
        version, cfg, pulse, eso = key
        summaries.append(dict(version=version, cfg=cfg, pulse=pulse, mode=MODES[cfg], eso=eso, runs=len(samples),
                              recovered_runs=sum(s["recovered_before_reversal"] is True for s in samples), mean=mean))
    contrasts = []
    for (version, cfg, pulse, eso), mean in means.items():
        mode = MODES[cfg]
        if mode == "JOINT_PI" or cfg in (BOUNDARY_CONFIG, *COGGING_MODES):
            continue
        baseline = (version, cfg - 1, pulse, 0 if mode == "JOINT_PI_ESO" else eso)
        if baseline in means:
            delta = {metric: mean[metric] - means[baseline][metric]
                     for metric in ("peak_error_mrad", "rms_error_mrad", "endpoint_overshoot_mrad")}
            if mean["recovered_before_reversal"] == means[baseline]["recovered_before_reversal"] == 1:
                delta["recovery_ms"] = mean["recovery_ms"] - means[baseline]["recovery_ms"]
            contrasts.append(dict(version=version, pulse=pulse, mode=mode, baseline=MODES[baseline[1]], eso=eso,
                                  delta=delta, runs=len(groups[(version, cfg, pulse, eso)]), baseline_runs=len(groups[baseline])))
    return summaries, contrasts


def compare_disturbances(captures):
    baselines = {}
    for run, points in captures:
        if run["status"] == "PASS" and run["header"]["cfg"] in BLIND_MODES and run["header"]["pulse"] == 0:
            key = (run["version"], run["header"]["cfg"], run["header"]["eso"])
            baselines.setdefault(key, []).append(points)
    means = {key: [statistics.mean(p["position_count"] for p in row) for row in zip(*traces)]
             for key, traces in baselines.items()}
    for run, points in captures:
        if run["status"] != "PASS" or run["header"]["cfg"] not in BLIND_MODES or run["header"]["pulse"] == 0:
            continue
        header = run["header"]
        key = (run["version"], header["cfg"], header["eso"])
        comparison = {"baseline_runs": len(baselines.get(key, []))}
        run["disturbance_comparison"] = comparison
        if key not in means:
            continue
        deviation = [(p["position_count"] - base) * COUNT_RAD for p, base in zip(points, means[key])]
        for p, value in zip(points, deviation):
            p["baseline_delta_mrad"] = value * 1000
        window = deviation[56:90]
        comparison.update(peak_deviation_mrad=max(map(abs, window)) * 1000,
                          rms_deviation_mrad=math.sqrt(statistics.mean(e**2 for e in window)) * 1000,
                          recovery_to_baseline_ms=recovery_time(points, deviation))

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", nargs="+", type=Path)
    parser.add_argument("--csv-dir", type=Path, help="可选的新输出目录，每个输入日志导出一个 CSV")
    args = parser.parse_args()
    if args.csv_dir:
        args.csv_dir.mkdir(parents=True, exist_ok=False)
    captures = [read_log(log) for log in args.logs]
    seen = {}
    for run, _ in captures:
        if run["status"] == "PASS":
            header = run["header"]
            key = (run["version"], header["cfg"], header["pulse"], header["eso"], run["sample_sha256"])
            if key in seen:
                run.update(status="FAIL", error=f"动作样点与 {seen[key]} 重复")
                del run["metrics"]
            else:
                seen[key] = run["file"]
    compare_disturbances(captures)
    runs = [run for run, _ in captures]
    for number, (log, (_, points)) in enumerate(zip(args.logs, captures), 1):
        if args.csv_dir and points:
            path = args.csv_dir / f"{number:03d}_{log.stem}.csv"
            with path.open("w", newline="", encoding="utf-8") as output:
                writer = csv.DictWriter(output, fieldnames=list(points[0]), extrasaction="ignore")
                writer.writeheader()
                writer.writerows(points)
    groups, deltas = summarize(runs)
    print(json.dumps(dict(runs=runs, groups=groups, deltas=deltas), ensure_ascii=False, indent=2))
    return 1 if any(run["status"] != "PASS" for run in runs) else 0


if __name__ == "__main__":
    raise SystemExit(main())
