#!/usr/bin/env python3
"""Independent Python/NumPy/SciPy verification oracle & plot generator for the
double-encoder flexible joint MBD upgrade (Issue #2).

Matches simulation/flex_joint/flex_joint_parameters.m and run_flex_joint_upgrade.m
bit-for-bit in model equations, DARE Kalman gains, pre-warped Tustin Notch,
and causal 1-tick Unit Delay pipeline. Optionally loads compiled C99 control_core
shared library (--c-lib) to assert float32 and Q20 fixed-point parity.
"""
from __future__ import annotations

import argparse
import csv
import ctypes
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
from scipy.linalg import expm


@dataclass(frozen=True)
class FlexParams:
    ratio: float = 8.0
    motor_inertia: float = 1.6e-5
    load_inertia: float = 3.2e-3
    stiffness: float = 6.0
    shaft_damping: float = 0.006
    motor_friction: float = 8.0e-6
    load_friction: float = 0.008
    torque_bw_hz: float = 40.0
    motor_torque_limit: float = 0.18
    kp: float = 5.0
    kd: float = 0.17
    ad_baseline: float = 0.175
    sample_time: float = 0.001
    solver_step: float = 0.00025
    stop_time: float = 2.0
    step_time: float = 0.1
    step_rad: float = math.radians(8.0)
    load_time: float = 0.8
    load_torque: float = 0.12
    enc_bits_14: int = 14
    enc_noise_lsb: float = 0.5
    coulomb_load_nm: float = 0.04
    coulomb_vel_scale: float = 0.02
    large_step_rad: float = math.radians(45.0)
    notch_freq_hz: float = 6.14
    notch_zeta_z: float = 0.08
    notch_zeta_p: float = 0.30
    kalman_motor_acc: float = 300.0
    kalman_load_acc: float = 120.0
    ad_obs: float = 0.180
    dob_cutoff_hz: float = 1.2
    dob_inertia_scale: float = 1.20

    @property
    def dob_limit_nm(self) -> float:
        return 0.75 * self.ratio * self.motor_torque_limit


def solve_ab_kalman(r_var: float, q_acc_std: float, ts: float) -> Tuple[float, float]:
    F = np.array([[1.0, ts], [0.0, 1.0]])
    G = np.array([[0.5 * ts * ts], [ts]])
    Q = (q_acc_std ** 2) * (G @ G.T)
    H = np.array([[1.0, 0.0]])
    P = np.eye(2)
    I2 = np.eye(2)
    for _ in range(2000):
        S = float((H @ P @ H.T)[0, 0]) + r_var
        K = (P @ H.T) / S
        IKH = I2 - K @ H
        P_upd = IKH @ P @ IKH.T + (K @ K.T) * r_var
        P_next = F @ P_upd @ F.T + Q
        if np.max(np.abs(P_next - P)) < 1e-15:
            P = P_next
            break
        P = P_next
    S = float((H @ P @ H.T)[0, 0]) + r_var
    K = (P @ H.T) / S
    return float(K[0, 0]), float(K[1, 0])


def build_vars(p: FlexParams, jl: Optional[float] = None, ks: Optional[float] = None) -> Dict:
    Jl = p.load_inertia if jl is None else jl
    Ks = p.stiffness if ks is None else ks
    Ds = p.shaft_damping
    N = p.ratio
    Jm = p.motor_inertia
    fm = p.motor_friction
    fl = p.load_friction
    w = 2.0 * math.pi * p.torque_bw_hz
    Ts = p.sample_time

    A = np.array([
        [0.0, 1.0, 0.0, 0.0, 0.0],
        [-Ks / (N * N * Jm), -(fm + Ds / (N * N)) / Jm, Ks / (N * Jm), Ds / (N * Jm), 1.0 / Jm],
        [0.0, 0.0, 0.0, 1.0, 0.0],
        [Ks / (N * Jl), Ds / (N * Jl), -Ks / Jl, -(fl + Ds) / Jl, 0.0],
        [0.0, 0.0, 0.0, 0.0, -w],
    ], dtype=float)
    B = np.array([
        [0.0, 0.0],
        [0.0, 0.0],
        [0.0, 0.0],
        [0.0, -1.0 / Jl],
        [w, 0.0],
    ], dtype=float)
    M = np.zeros((7, 7))
    M[:5, :5] = A
    M[:5, 5:] = B
    E = expm(M * Ts)

    wa = (2.0 / Ts) * math.tan(math.pi * p.notch_freq_hz * Ts)
    Kt = 2.0 / Ts
    zz, zp = p.notch_zeta_z, p.notch_zeta_p
    nb = np.array([Kt**2 + 2*zz*wa*Kt + wa**2, 2*(wa**2 - Kt**2), Kt**2 - 2*zz*wa*Kt + wa**2])
    na = np.array([Kt**2 + 2*zp*wa*Kt + wa**2, 2*(wa**2 - Kt**2), Kt**2 - 2*zp*wa*Kt + wa**2])
    nb = nb / na[0]
    na = na / na[0]

    q14 = 2.0 * math.pi / (2 ** p.enc_bits_14)
    r14 = (q14 ** 2) / 12.0 + (0.25 * q14) ** 2
    km_p, km_v = solve_ab_kalman(r14, p.kalman_motor_acc, Ts)
    kq_p, kq_v = solve_ab_kalman(r14, p.kalman_load_acc, Ts)

    return {
        "A": A, "B": B, "Phi": E[:5, :5], "Gu": E[:5, 5], "Gd": E[:5, 6],
        "f_ar": math.sqrt(Ks / Jl) / (2.0 * math.pi),
        "f_r": math.sqrt(Ks * (1.0 / (N * N * Jm) + 1.0 / Jl)) / (2.0 * math.pi),
        "nb": nb, "na": na,
        "km_p": km_p, "km_v": km_v, "kq_p": kq_p, "kq_v": kq_v,
        "a_tau": math.exp(-w * Ts),
        "a_dob": math.exp(-2.0 * math.pi * p.dob_cutoff_hz * Ts),
        "jl_dob": p.dob_inertia_scale * p.load_inertia,
    }


def make_scurve_trajectory(t: np.ndarray, t0: float, duration: float, amp_rad: float) -> Tuple[np.ndarray, np.ndarray]:
    """Smooth C^2 quintic (jerk-bounded S-curve) transition from 0 to amp_rad."""
    s = np.clip((t - t0) / duration, 0.0, 1.0)
    pos = amp_rad * (10.0 * s**3 - 15.0 * s**4 + 6.0 * s**5)
    vel = (amp_rad / duration) * (30.0 * s**2 - 60.0 * s**3 + 30.0 * s**4)
    vel = np.where((t >= t0) & (t <= t0 + duration), vel, 0.0)
    return pos, vel


def simulate_case(
    p: FlexParams,
    v: Dict,
    mode_id: int,
    scenario: str,
    quant_bits: int = 0,
    noise_std: float = 0.0,
    coulomb_load: float = 0.0,
    seed: int = 0,
) -> Dict[str, np.ndarray]:
    Ts = p.sample_time
    N = p.ratio
    Tlim = p.motor_torque_limit
    n_ticks = int(round(p.stop_time / Ts)) + 1
    t = np.arange(n_ticks, dtype=float) * Ts

    if scenario == "nominal_step":
        ref = np.where(t >= p.step_time - 1e-9, p.step_rad, 0.0)
        ref_vel = np.zeros_like(t)
        load_dist = np.where(t >= p.load_time - 1e-9, p.load_torque, 0.0)
    elif scenario == "sine_2hz":
        amp = math.radians(4.0)
        w = 2.0 * math.pi * 2.0
        ref = amp * np.sin(w * t)
        ref_vel = amp * w * np.cos(w * t)
        load_dist = np.zeros_like(t)
    elif scenario == "scurve_20deg":
        ref, ref_vel = make_scurve_trajectory(t, 0.1, 0.45, math.radians(20.0))
        load_dist = np.where(t >= 1.0 - 1e-9, p.load_torque, 0.0)
    elif scenario == "large_step_fric":
        ref = np.where(t >= p.step_time - 1e-9, p.large_step_rad, 0.0)
        ref_vel = np.zeros_like(t)
        load_dist = np.where(t >= 1.0 - 1e-9, p.load_torque, 0.0)
    else:
        raise ValueError(f"Unknown scenario: {scenario}")

    rng = np.random.default_rng(seed)
    q_step = (2.0 * math.pi / (2 ** quant_bits)) if quant_bits > 0 else 0.0
    use_diff_motor = (quant_bits > 0) or (noise_std > 0.0)

    x = np.zeros(5)
    u_acting = 0.0
    u_held = 0.0
    thm_h = omm_h = q_h = qd_h = taum_h = r_dob = 0.0
    q_prev = tm_prev = nz1 = nz2 = 0.0

    theta_m = np.zeros(n_ticks)
    q_out = np.zeros(n_ticks)
    cmd_out = np.zeros(n_ticks)
    cmd_req_out = np.zeros(n_ticks)
    dob_out = np.zeros(n_ticks)
    ym_log = np.zeros(n_ticks)
    yq_log = np.zeros(n_ticks)
    om_log = np.zeros(n_ticks)

    dt = p.solver_step
    A, B = v["A"], v["B"]
    Phi, Gu, Gd = v["Phi"], v["Gu"], v["Gd"]

    for k in range(n_ticks):
        ym, yq = float(x[0]), float(x[2])
        if noise_std > 0.0:
            ym += float(rng.normal(0.0, noise_std))
            yq += float(rng.normal(0.0, noise_std))
        if q_step > 0.0:
            ym = round(ym / q_step) * q_step
            yq = round(yq / q_step) * q_step
        ym_log[k] = ym
        yq_log[k] = yq
        om_log[k] = float(x[1])

        if k == 0:
            thm_h, omm_h, q_h, qd_h, taum_h, r_dob = ym, 0.0, yq, 0.0, 0.0, 0.0
            om_meas = 0.0 if use_diff_motor else float(x[1]) / N
            qd_diff = 0.0
        else:
            p_prev = N * p.motor_inertia * omm_h + v["jl_dob"] * qd_h
            taum_prev = taum_h
            taum_h = v["a_tau"] * taum_h + (1.0 - v["a_tau"]) * u_acting

            thm_p = thm_h + Ts * omm_h
            im = ym - thm_p
            thm_h = thm_p + v["km_p"] * im
            omm_h = omm_h + v["km_v"] * im

            q_p = q_h + Ts * qd_h
            iq = yq - q_p
            q_h = q_p + v["kq_p"] * iq
            qd_h = qd_h + v["kq_v"] * iq

            p_curr = N * p.motor_inertia * omm_h + v["jl_dob"] * qd_h
            d_raw = (
                N * 0.5 * (taum_prev + taum_h)
                - N * p.motor_friction * omm_h
                - p.load_friction * qd_h
                - (p_curr - p_prev) / Ts
            )
            r_dob = v["a_dob"] * r_dob + (1.0 - v["a_dob"]) * d_raw
            om_meas = (ym - tm_prev) / (N * Ts) if use_diff_motor else float(x[1]) / N
            qd_diff = (yq - q_prev) / Ts

        q_prev, tm_prev = yq, ym

        if mode_id == 0:
            u_req = (p.kp * (ref[k] - ym / N) - p.kd * om_meas) / N
        elif mode_id == 1:
            u_req = (p.kp * (ref[k] - yq) - p.kd * om_meas) / N
        elif mode_id == 2:
            u_req = (p.kp * (ref[k] - yq) - p.kd * om_meas - p.ad_baseline * qd_diff) / N
        elif mode_id == 3:
            ep = ref[k] - yq
            ep_f = v["nb"][0] * ep + nz1
            nz1 = v["nb"][1] * ep - v["na"][1] * ep_f + nz2
            nz2 = v["nb"][2] * ep - v["na"][2] * ep_f
            u_req = (p.kp * ep_f - p.kd * om_meas) / N
        else:
            d_comp = max(-p.dob_limit_nm, min(p.dob_limit_nm, r_dob))
            u_req = (
                p.kp * (ref[k] - q_h)
                - p.kd * (omm_h / N - ref_vel[k])
                - p.ad_obs * (qd_h - ref_vel[k])
                + d_comp
            ) / N

        u_sat = max(-Tlim, min(Tlim, u_req))
        theta_m[k] = x[0]
        q_out[k] = x[2]
        cmd_out[k] = u_held
        cmd_req_out[k] = u_sat
        dob_out[k] = r_dob

        if k < n_ticks - 1:
            if coulomb_load == 0.0:
                x = Phi @ x + Gu * u_held + Gd * load_dist[k]
            else:
                for _ in range(4):
                    def rhs(xv: np.ndarray) -> np.ndarray:
                        fl_c = coulomb_load * math.tanh(xv[3] / p.coulomb_vel_scale)
                        return A @ xv + B @ np.array([u_held, load_dist[k] + fl_c])
                    k1 = rhs(x)
                    k2 = rhs(x + 0.5 * dt * k1)
                    k3 = rhs(x + 0.5 * dt * k2)
                    k4 = rhs(x + dt * k3)
                    x = x + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
        u_acting = u_held
        u_held = u_sat

    return {
        "t": t, "ref": ref, "ref_vel": ref_vel, "load_dist": load_dist,
        "theta_m": theta_m, "q": q_out, "cmd": cmd_out, "cmd_sat": cmd_req_out,
        "dob_est": dob_out, "ym": ym_log, "yq": yq_log, "om": om_log,
    }


def compute_loop_margins(p: FlexParams, v: Dict, mode_id: int) -> Tuple[float, float, float, float, np.ndarray, np.ndarray]:
    Ts = p.sample_time
    N = p.ratio

    def lin_step(state: np.ndarray, u_ext: Optional[float]) -> Tuple[np.ndarray, float]:
        xp = state[:5]
        uh = state[5]
        xp_n = v["Phi"] @ xp + v["Gu"] * uh
        if mode_id <= 2:
            q_prev = state[6]
            if mode_id == 0:
                u_req = (-p.kp * (xp_n[0] / N) - p.kd * (xp_n[1] / N)) / N
            elif mode_id == 1:
                u_req = (-p.kp * xp_n[2] - p.kd * (xp_n[1] / N)) / N
            else:
                u_req = (-p.kp * xp_n[2] - p.kd * (xp_n[1] / N) - p.ad_baseline * (xp_n[2] - q_prev) / Ts) / N
            uh_n = u_req if u_ext is None else u_ext
            return np.concatenate([xp_n, [uh_n, xp_n[2]]]), -u_req
        if mode_id == 3:
            nz1, nz2 = state[6], state[7]
            ep = -xp_n[2]
            ep_f = v["nb"][0] * ep + nz1
            nz1_n = v["nb"][1] * ep - v["na"][1] * ep_f + nz2
            nz2_n = v["nb"][2] * ep - v["na"][2] * ep_f
            u_req = (p.kp * ep_f - p.kd * (xp_n[1] / N)) / N
            uh_n = u_req if u_ext is None else u_ext
            return np.concatenate([xp_n, [uh_n, nz1_n, nz2_n]]), -u_req
        thm_h, omm_h, q_h, qd_h, taum_h, r_dob = state[6:12]
        taum_n = v["a_tau"] * taum_h + (1.0 - v["a_tau"]) * uh
        thm_p = thm_h + Ts * omm_h
        im = xp_n[0] - thm_p
        thm_n = thm_p + v["km_p"] * im
        omm_n = omm_h + v["km_v"] * im
        q_p = q_h + Ts * qd_h
        iq = xp_n[2] - q_p
        q_n = q_p + v["kq_p"] * iq
        qd_n = qd_h + v["kq_v"] * iq
        p_prev = N * p.motor_inertia * omm_h + v["jl_dob"] * qd_h
        p_curr = N * p.motor_inertia * omm_n + v["jl_dob"] * qd_n
        d_raw = N * 0.5 * (taum_h + taum_n) - N * p.motor_friction * omm_n - p.load_friction * qd_n - (p_curr - p_prev) / Ts
        r_n = v["a_dob"] * r_dob + (1.0 - v["a_dob"]) * d_raw
        u_req = (-p.kp * q_n - p.kd * (omm_n / N) - p.ad_obs * qd_n + r_n) / N
        uh_n = u_req if u_ext is None else u_ext
        return np.concatenate([xp_n, [uh_n, thm_n, omm_n, q_n, qd_n, taum_n, r_n]]), -u_req

    n_s = 7 if mode_id <= 2 else (8 if mode_id == 3 else 12)
    Acl = np.zeros((n_s, n_s))
    Aol = np.zeros((n_s, n_s))
    Col = np.zeros((1, n_s))
    for i in range(n_s):
        e = np.zeros(n_s)
        e[i] = 1.0
        Acl[:, i], _ = lin_step(e, None)
        Aol[:, i], Col[0, i] = lin_step(e, 0.0)
    Bol = np.zeros((n_s, 1))
    Bol[5, 0] = 1.0
    rho = float(np.max(np.abs(np.linalg.eigvals(Acl))))

    freqs = np.logspace(math.log10(0.05), math.log10(250.0), 800)
    In = np.eye(n_s)
    Lz = np.array([(Col @ np.linalg.solve(np.exp(2j * math.pi * f * Ts) * In - Aol, Bol))[0, 0] for f in freqs])
    Ms = float(np.max(np.abs(1.0 / (1.0 + Lz))))
    mag = np.abs(Lz)
    gc = np.where(np.diff(np.sign(mag - 1.0)) != 0)[0]
    pms = []
    for i in gc:
        d = (np.angle(Lz[i], deg=True) + 180.0) % 360.0
        pms.append(360.0 - d if d > 180.0 else d)
    pm = float(min(pms)) if pms else float("nan")
    pc = np.where(np.diff(np.sign(np.imag(Lz))) != 0)[0]
    gms = [-20.0 * math.log10(abs(np.real(Lz[i]))) for i in pc if np.real(Lz[i]) < 0]
    gm = float(min(gms)) if gms else float("inf")
    return rho, Ms, pm, gm, freqs, Lz


def score_run(r: Dict[str, np.ndarray], p: FlexParams) -> Dict[str, float]:
    e = r["q"] - r["ref"]
    t = r["t"]
    is_step = float(np.max(np.abs(r["ref_vel"]))) < 1e-9
    if is_step:
        win = (t >= p.step_time) & (t < p.load_time)
        os_deg = float(math.degrees(max(0.0, float(np.max(e[win])))))
        ld_pk = float(math.degrees(float(np.max(np.abs(e[(t >= p.load_time) & (t < 1.4)])))))
        ld_ss = float(math.degrees(float(-np.mean(e[t >= p.stop_time - 0.2]))))
        rms_deg = float(math.degrees(float(np.sqrt(np.mean(e[win] ** 2)))))
    else:
        win = t >= 0.5
        os_deg = float("nan")
        ld_pk = float("nan")
        ld_ss = float("nan")
        rms_deg = float(math.degrees(float(np.sqrt(np.mean(e[win] ** 2)))))
    hold_du = float(np.sqrt(np.mean(np.diff(r["cmd"][1400:]) ** 2)) * 1000.0)
    sat_pct = float(100.0 * np.mean(np.abs(r["cmd"]) >= p.motor_torque_limit - 1e-12))
    return {
        "rms_deg": rms_deg, "overshoot_deg": os_deg,
        "load_peak_deg": ld_pk, "loaded_err_deg": ld_ss,
        "hold_du_mNm": hold_du, "sat_pct": sat_pct,
    }


def verify_c_library(c_lib_path: Path, golden_run: Dict[str, np.ndarray], p: FlexParams) -> Dict[str, float]:
    """Cross-check compiled C99 control_core (both float32 and Q20 fixed-point) against Python oracle."""
    lib = ctypes.CDLL(str(c_lib_path))
    lib.flex_joint_sil_eval_f32.argtypes = [
        ctypes.c_int, ctypes.c_int,
        ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
    ]
    lib.flex_joint_sil_eval_f32.restype = ctypes.c_int
    lib.flex_joint_sil_eval_q20.argtypes = lib.flex_joint_sil_eval_f32.argtypes
    lib.flex_joint_sil_eval_q20.restype = ctypes.c_int

    n = len(golden_run["t"])
    arr_t = ctypes.c_double * n
    ref = arr_t(*golden_run["ref"])
    ref_v = arr_t(*golden_run["ref_vel"])
    ym = arr_t(*golden_run["ym"])
    om = arr_t(*golden_run["om"])
    yq = arr_t(*golden_run["yq"])
    out_f32 = arr_t()
    out_dob_f32 = arr_t()
    out_q20 = arr_t()
    out_dob_q20 = arr_t()

    rc1 = lib.flex_joint_sil_eval_f32(4, n, ref, ref_v, ym, om, yq, out_f32, out_dob_f32)
    rc2 = lib.flex_joint_sil_eval_q20(4, n, ref, ref_v, ym, om, yq, out_q20, out_dob_q20)
    assert rc1 == 0 and rc2 == 0, f"C SIL eval failed: rc1={rc1}, rc2={rc2}"

    f32_cmd = np.frombuffer(out_f32, dtype=np.float64)
    q20_cmd = np.frombuffer(out_q20, dtype=np.float64)
    f32_dob = np.frombuffer(out_dob_f32, dtype=np.float64)
    q20_dob = np.frombuffer(out_dob_q20, dtype=np.float64)

    err_f32_cmd = float(np.max(np.abs(f32_cmd - golden_run["cmd_sat"])))
    err_q20_cmd = float(np.max(np.abs(q20_cmd - golden_run["cmd_sat"])))
    err_f32_dob = float(np.max(np.abs(f32_dob - golden_run["dob_est"])))
    err_q20_dob = float(np.max(np.abs(q20_dob - golden_run["dob_est"])))

    assert err_f32_cmd < 1e-5, f"f32 cmd parity exceeded: {err_f32_cmd}"
    assert err_q20_cmd < 5e-4, f"q20 cmd parity exceeded: {err_q20_cmd}"
    return {
        "max_cmd_err_f32_Nm": err_f32_cmd,
        "max_cmd_err_q20_Nm": err_q20_cmd,
        "max_dob_err_f32_Nm": err_f32_dob,
        "max_dob_err_q20_Nm": err_q20_dob,
    }


def make_plots(out_dir: Path, p: FlexParams, traces: Dict, freq_data: Dict, grid_data: Dict) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    # 1. Time-domain ablation
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), dpi=130)
    names = ["MOTOR_PD", "DUAL_PD", "DUAL_AD", "DUAL_NOTCH", "DUAL_OBS_AD_DOB"]
    for name in names:
        r = traces["nom"][name]
        axes[0, 0].plot(r["t"], np.degrees(r["q"]), label=name, lw=1.4)
    axes[0, 0].plot(r["t"], np.degrees(r["ref"]), "k:", lw=1.1, label="Ref")
    axes[0, 0].axvline(p.load_time, color="gray", ls="--", lw=0.9)
    axes[0, 0].set_title("Nominal 8 deg Step + 0.12 Nm Load @ 0.8 s")
    axes[0, 0].set_ylabel("Output angle q (deg)")
    axes[0, 0].grid(True); axes[0, 0].legend(fontsize=8)

    for name in names:
        r = traces["sine"][name]
        axes[0, 1].plot(r["t"], np.degrees(r["q"] - r["ref"]), label=name, lw=1.3)
    axes[0, 1].set_title("2 Hz / 4 deg Sine Tracking Error (q - ref)")
    axes[0, 1].set_ylabel("Tracking error (deg)")
    axes[0, 1].grid(True); axes[0, 1].legend(fontsize=8)

    for name in ["DUAL_PD", "DUAL_AD", "DUAL_OBS_AD_DOB"]:
        r = traces["step45"][name]
        axes[1, 0].plot(r["t"], np.degrees(r["q"]), label=name, lw=1.4)
    axes[1, 0].plot(r["t"], np.degrees(r["ref"]), "k:", lw=1.1, label="Ref")
    axes[1, 0].set_title("45 deg Torque-Saturated Step + 0.04 Nm Coulomb Friction")
    axes[1, 0].set_xlabel("Time (s)"); axes[1, 0].set_ylabel("Output angle q (deg)")
    axes[1, 0].grid(True); axes[1, 0].legend(fontsize=8)

    for name in ["DUAL_AD", "DUAL_OBS_AD_DOB"]:
        r = traces["q14"][name]
        axes[1, 1].plot(r["t"][1300:1800], r["cmd"][1300:1800] * 1000.0, label=name, lw=1.0, alpha=0.85)
    axes[1, 1].set_title("14-bit Quantized + Noise Hold Torque Command (Chattering)")
    axes[1, 1].set_xlabel("Time (s)"); axes[1, 1].set_ylabel("Motor command (mNm)")
    axes[1, 1].grid(True); axes[1, 1].legend(fontsize=8)

    fig.tight_layout()
    fig.savefig(out_dir / "flex_joint_ablation.png")
    plt.close(fig)

    # 2. Sensitivity |S(jw)| & Open-loop Bode
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.5), dpi=130)
    for name in ["DUAL_PD", "DUAL_AD", "DUAL_NOTCH", "DUAL_OBS_AD_DOB"]:
        f, Lz = freq_data[name]["freqs"], freq_data[name]["Lz"]
        axes[0].semilogx(f, 20.0 * np.log10(np.maximum(np.abs(Lz), 1e-6)), label=name, lw=1.4)
        axes[1].semilogx(f, np.abs(1.0 / (1.0 + Lz)), label=f"{name} (Ms={freq_data[name]['Ms']:.2f})", lw=1.4)
    axes[0].axhline(0.0, color="k", ls=":", lw=0.9)
    axes[0].set_title("Open-Loop Magnitude |L(jw)|"); axes[0].set_xlabel("Frequency (Hz)"); axes[0].set_ylabel("dB")
    axes[0].grid(True, which="both"); axes[0].legend(fontsize=8)
    axes[1].axhline(2.0, color="r", ls="--", lw=0.9, label="Ms = 2.0 ref")
    axes[1].set_title("Sensitivity Function |S(jw)|"); axes[1].set_xlabel("Frequency (Hz)"); axes[1].set_ylabel("|S|")
    axes[1].grid(True, which="both"); axes[1].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(out_dir / "flex_joint_bode_ms.png")
    plt.close(fig)

    # 3. 49-point 2D Mismatch Grid heatmaps
    fig, axes = plt.subplots(1, 3, figsize=(13, 4.2), dpi=130)
    for ax, name in zip(axes, ["DUAL_NOTCH", "DUAL_AD", "DUAL_OBS_AD_DOB"]):
        mat = grid_data[name]["os_mat"]
        im = ax.imshow(mat, origin="lower", aspect="auto", vmin=0.0, vmax=8.0, cmap="viridis")
        ax.set_title(f"{name}\n({grid_data[name]['stable']}/49 stable)")
        ax.set_xlabel("Ks scale [0.6 -> 1.4]")
        ax.set_ylabel("Jl scale [0.5 -> 2.5]")
        fig.colorbar(im, ax=ax, label="Overshoot (deg)")
    fig.tight_layout()
    fig.savefig(out_dir / "flex_joint_grid49.png")
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", type=Path, default=Path("build/flex-joint-upgrade"))
    parser.add_argument("--c-lib", type=Path, default=None, help="Optional compiled C99 control_core shared lib")
    parser.add_argument("--no-plots", action="store_true")
    args = parser.parse_args()

    out_dir = args.out_dir
    out_dir.mkdir(parents=True, exist_ok=True)
    p = FlexParams()
    v_nom = build_vars(p)
    q14 = 2.0 * math.pi / (2 ** p.enc_bits_14)

    modes = [
        (0, "MOTOR_PD"),
        (1, "DUAL_PD"),
        (2, "DUAL_AD"),
        (3, "DUAL_NOTCH"),
        (4, "DUAL_OBS_AD_DOB"),
    ]

    freq_summary = {}
    freq_plot_data = {}
    for mid, name in modes:
        rho, Ms, pm, gm, freqs, Lz = compute_loop_margins(p, v_nom, mid)
        freq_summary[name] = {"rho": rho, "Ms": Ms, "PM_deg": pm, "GM_dB": gm}
        freq_plot_data[name] = {"freqs": freqs, "Lz": Lz, "Ms": Ms}

    traces: Dict[str, Dict[str, Dict[str, np.ndarray]]] = {"nom": {}, "sine": {}, "step45": {}, "q14": {}, "scurve": {}}
    ablation = {}
    for mid, name in modes:
        r_nom = simulate_case(p, v_nom, mid, "nominal_step")
        v15 = build_vars(p, jl=1.5 * p.load_inertia)
        r_15 = simulate_case(p, v15, mid, "nominal_step")
        r_sin = simulate_case(p, v_nom, mid, "sine_2hz")
        r_sc = simulate_case(p, v_nom, mid, "scurve_20deg")
        r_45 = simulate_case(p, v_nom, mid, "large_step_fric", coulomb_load=p.coulomb_load_nm)
        r_q14 = simulate_case(p, v_nom, mid, "nominal_step", quant_bits=14, noise_std=p.enc_noise_lsb * q14, seed=42)

        du_mc = []
        for seed in range(1, 21):
            rm = simulate_case(p, v_nom, mid, "nominal_step", quant_bits=14, noise_std=p.enc_noise_lsb * q14, seed=seed)
            du_mc.append(float(np.sqrt(np.mean(np.diff(rm["cmd"][1400:]) ** 2)) * 1000.0))

        traces["nom"][name] = r_nom
        traces["sine"][name] = r_sin
        traces["step45"][name] = r_45
        traces["q14"][name] = r_q14
        traces["scurve"][name] = r_sc
        ablation[name] = {
            "nominal_step": score_run(r_nom, p),
            "inertia_1p5x": score_run(r_15, p),
            "sine_2hz": score_run(r_sin, p),
            "scurve_20deg": score_run(r_sc, p),
            "step45_sat_fric": score_run(r_45, p),
            "q14_noise_20seed_du_mNm": float(np.mean(du_mc)),
        }

    # Assertions matching original S2 baseline + upgrade acceptance criteria
    assert abs(ablation["DUAL_PD"]["nominal_step"]["overshoot_deg"] - 4.42) < 0.05
    assert abs(ablation["DUAL_AD"]["nominal_step"]["overshoot_deg"] - 0.27) < 0.05
    assert abs(ablation["DUAL_AD"]["inertia_1p5x"]["overshoot_deg"] - 0.39) < 0.05
    assert ablation["DUAL_OBS_AD_DOB"]["nominal_step"]["overshoot_deg"] < 0.45
    assert abs(ablation["DUAL_OBS_AD_DOB"]["nominal_step"]["loaded_err_deg"]) < 0.02
    assert ablation["DUAL_OBS_AD_DOB"]["sine_2hz"]["rms_deg"] < 0.40
    assert ablation["DUAL_OBS_AD_DOB"]["q14_noise_20seed_du_mNm"] < 0.45 * ablation["DUAL_AD"]["q14_noise_20seed_du_mNm"]

    # 49-point 2D (Jl x Ks) grid
    jl_scales = np.linspace(0.5, 2.5, 7)
    ks_scales = np.linspace(0.6, 1.4, 7)
    grid_summary = {}
    for mid, name in [(2, "DUAL_AD"), (3, "DUAL_NOTCH"), (4, "DUAL_OBS_AD_DOB")]:
        os_mat = np.zeros((7, 7))
        stable = 0
        worst_rho = 0.0
        worst_ss = 0.0
        for i, js in enumerate(jl_scales):
            for j, ks in enumerate(ks_scales):
                vg = build_vars(p, jl=float(js * p.load_inertia), ks=float(ks * p.stiffness))
                rho_g, _, _, _, _, _ = compute_loop_margins(p, vg, mid)
                rg = simulate_case(p, vg, mid, "nominal_step", quant_bits=14, noise_std=0.25 * q14, seed=7)
                eg = rg["q"] - rg["ref"]
                osg = float(math.degrees(max(0.0, float(np.max(eg[100:800])))))
                ssg = float(math.degrees(abs(float(np.mean(eg[1800:])))))
                tail_pp = float(math.degrees(float(np.max(eg[1800:]) - np.min(eg[1800:]))))
                os_mat[i, j] = osg
                worst_rho = max(worst_rho, rho_g)
                worst_ss = max(worst_ss, ssg)
                if rho_g < 1.0 and osg < 6.0 and tail_pp < 0.8:
                    stable += 1
        grid_summary[name] = {
            "stable": stable, "total": 49, "worst_rho": worst_rho,
            "worst_os_deg": float(np.max(os_mat)), "worst_ss_deg": worst_ss,
            "os_mat": os_mat,
        }
    assert grid_summary["DUAL_OBS_AD_DOB"]["stable"] == 49, "OBS+AD+GMDOB must achieve 49/49 stability"

    # Export golden CSV for C99 SIL and STM32 PIL verification
    gold = traces["nom"]["DUAL_OBS_AD_DOB"]
    with (out_dir / "golden_obs_ad_dob.csv").open("w", newline="", encoding="ascii") as f:
        w = csv.writer(f)
        w.writerow(["tick", "time_s", "ref_rad", "ref_vel_rad_s", "ym_rad", "om_rad_s", "yq_rad", "cmd_sat_Nm", "cmd_held_Nm", "dob_est_Nm", "q_true_rad"])
        for k in range(len(gold["t"])):
            w.writerow([
                k, f"{gold['t'][k]:.6f}", f"{gold['ref'][k]:.10f}", f"{gold['ref_vel'][k]:.10f}",
                f"{gold['ym'][k]:.10f}", f"{gold['om'][k]:.10f}", f"{gold['yq'][k]:.10f}",
                f"{gold['cmd_sat'][k]:.10f}", f"{gold['cmd'][k]:.10f}", f"{gold['dob_est'][k]:.10f}",
                f"{gold['q'][k]:.10f}",
            ])

    c_parity = None
    if args.c_lib is not None:
        c_parity = verify_c_library(args.c_lib, gold, p)

    if not args.no_plots:
        make_plots(out_dir, p, traces, freq_plot_data, grid_summary)

    summary = {
        "nominal_modes_Hz": {"anti_resonance": v_nom["f_ar"], "resonance": v_nom["f_r"]},
        "kalman_gains": {"km_p": v_nom["km_p"], "km_v": v_nom["km_v"], "kq_p": v_nom["kq_p"], "kq_v": v_nom["kq_v"]},
        "frequency_margins": freq_summary,
        "ablation": ablation,
        "grid49": {k: {kk: vv for kk, vv in d.items() if kk != "os_mat"} for k, d in grid_summary.items()},
        "c_parity": c_parity,
    }
    (out_dir / "metrics_summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))
    print(f"PASS: Python oracle verified all assertions. Outputs saved to {out_dir}")


if __name__ == "__main__":
    main()
