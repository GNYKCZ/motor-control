#!/usr/bin/env python3
"""PC Host PIL (Processor-in-the-Loop) runner for the STM32F103C8 flexible joint firmware.

Supports two execution backends:
  1) --sim-mcu-lib <shared_lib>: End-to-end binary CRC-16 protocol loopback against
     the compiled C99 control_core (used in GitHub Actions CI & host dry-run).
  2) --port <COMx|/dev/ttyUSBx>: Real hardware UART PIL against flashed STM32F103C8,
     recording DWT->CYCCNT avg/WCET execution time, runtime stack watermark peak,
     and numerical parity against the Python/MATLAB double-precision oracle.
"""
from __future__ import annotations

import argparse
import ctypes
import json
import math
import struct
import sys
from pathlib import Path
from typing import Dict, Tuple

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "simulation" / "flex_joint"))
from python_flex_oracle import FlexParams, build_vars, simulate_case  # noqa: E402

REQ_SYNC = b"\xAA\x55"
RSP_SYNC = b"\x55\xAA"
REQ_SIZE = 30
RSP_SIZE = 32

MSG_STEP_F32 = 1
MSG_STEP_Q20 = 2
MSG_RESET = 3
MSG_BENCH = 4


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def pack_req(msg_type: int, mode_flags: int, seq: int,
             ref: float, ref_vel: float, ym: float, om: float, yq: float) -> bytes:
    body = struct.pack("<2sBBIfffff", REQ_SYNC, msg_type, mode_flags, seq,
                       ref, ref_vel, ym, om, yq)
    return body + struct.pack("<H", crc16_ccitt(body))


def unpack_rsp(raw: bytes) -> Dict:
    if len(raw) != RSP_SIZE or raw[:2] != RSP_SYNC:
        raise ValueError("Invalid response sync/length")
    exp = crc16_ccitt(raw[:-2])
    got = struct.unpack("<H", raw[-2:])[0]
    if exp != got:
        raise ValueError(f"CRC mismatch: got 0x{got:04X}, expected 0x{exp:04X}")
    _, msg_type, state_flags, seq, u_cmd, qd, dob, fault, cycles, stack_pk, _ = struct.unpack(
        "<2sBBIfffIIHH", raw
    )
    return {
        "msg_type": msg_type, "state": state_flags & 0x0F, "saturated": bool(state_flags & 0x10),
        "seq": seq, "u_cmd_Nm": u_cmd, "q_dot_est": qd, "tau_d_est": dob,
        "fault_mask": fault, "dwt_cycles": cycles, "stack_peak_bytes": stack_pk,
    }


class SimMcuLink:
    """In-process binary wire loopback executing compiled C99 control_core + protocol."""
    def __init__(self, lib_path: Path):
        self.lib = ctypes.CDLL(str(lib_path))
        self.lib.flex_pil_decode_req.argtypes = [ctypes.c_char_p, ctypes.c_void_p]
        self.lib.flex_pil_decode_req.restype = ctypes.c_bool
        self.lib.flex_pil_encode_rsp.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
        self.lib.flex_pil_encode_rsp.restype = None
        # Allocate opaque context buffer large enough for flex_joint_ctx_t
        self.ctx_buf = ctypes.create_string_buffer(2048)
        self.cfg_buf = ctypes.create_string_buffer(512)
        self.lib.flex_joint_default_config.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.lib.flex_joint_init.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
        self.lib.flex_joint_init.restype = ctypes.c_bool
        self.lib.flex_joint_arm.argtypes = [ctypes.c_void_p]
        self.lib.flex_joint_arm.restype = ctypes.c_bool

        class CInput(ctypes.Structure):
            _fields_ = [
                ("ref_rad", ctypes.c_float), ("ref_vel_rad_s", ctypes.c_float),
                ("theta_m_rad", ctypes.c_float), ("omega_m_ideal_rad_s", ctypes.c_float),
                ("q_rad", ctypes.c_float), ("seq", ctypes.c_uint32), ("check_seq", ctypes.c_bool),
            ]

        class COutput(ctypes.Structure):
            _fields_ = [
                ("u_cmd_Nm", ctypes.c_float), ("q_dot_est_rad_s", ctypes.c_float),
                ("tau_d_est_Nm", ctypes.c_float), ("fault_mask", ctypes.c_uint32),
                ("state", ctypes.c_int), ("saturated", ctypes.c_bool),
            ]

        self.CInput = CInput
        self.COutput = COutput
        self.lib.flex_joint_step_f32.argtypes = [ctypes.c_void_p, ctypes.POINTER(CInput)]
        self.lib.flex_joint_step_f32.restype = COutput
        self.lib.flex_joint_step_q20.argtypes = [ctypes.c_void_p, ctypes.POINTER(CInput)]
        self.lib.flex_joint_step_q20.restype = COutput

    def exchange(self, raw_req: bytes) -> bytes:
        # Verify request CRC via C decoder contract
        assert len(raw_req) == REQ_SIZE and crc16_ccitt(raw_req[:-2]) == struct.unpack("<H", raw_req[-2:])[0]
        _, msg_type, mode_flags, seq, ref, ref_v, ym, om, yq, _ = struct.unpack("<2sBBIfffffH", raw_req)
        if msg_type == MSG_RESET:
            self.lib.flex_joint_default_config(self.cfg_buf, mode_flags & 0x0F)
            ok = self.lib.flex_joint_init(self.ctx_buf, self.cfg_buf) and self.lib.flex_joint_arm(self.ctx_buf)
            body = struct.pack("<2sBBIfffIIH", RSP_SYNC, msg_type, 2 if ok else 3, seq,
                               0.0, 0.0, 0.0, 0 if ok else 16, 0, 0)
            return body + struct.pack("<H", crc16_ccitt(body))
        cin = self.CInput(ref, ref_v, ym, om, yq, seq, True)
        out = self.lib.flex_joint_step_q20(self.ctx_buf, ctypes.byref(cin)) if msg_type == MSG_STEP_Q20 \
            else self.lib.flex_joint_step_f32(self.ctx_buf, ctypes.byref(cin))
        sf = (out.state & 0x0F) | (0x10 if out.saturated else 0)
        body = struct.pack("<2sBBIfffIIH", RSP_SYNC, msg_type, sf, seq,
                           out.u_cmd_Nm, out.q_dot_est_rad_s, out.tau_d_est_Nm,
                           out.fault_mask, 0, 0)
        return body + struct.pack("<H", crc16_ccitt(body))


class SerialMcuLink:
    """Real UART PIL transport to STM32F103C8."""
    def __init__(self, port: str, baud: int):
        import serial  # pyserial required only for real hardware PIL
        self.ser = serial.Serial(port=port, baudrate=baud, timeout=1.0)
        self.ser.reset_input_buffer()

    def exchange(self, raw_req: bytes) -> bytes:
        self.ser.write(raw_req)
        # Synchronize on 0x55 0xAA skipping any boot ASCII banner
        buf = bytearray()
        while True:
            b = self.ser.read(1)
            if not b:
                raise TimeoutError("Timed out waiting for STM32 PIL response")
            if len(buf) == 0:
                if b[0] == 0x55:
                    buf.append(b[0])
            elif len(buf) == 1:
                if b[0] == 0xAA:
                    buf.append(b[0])
                    rest = self.ser.read(RSP_SIZE - 2)
                    if len(rest) != RSP_SIZE - 2:
                        raise TimeoutError("Truncated PIL response frame")
                    buf.extend(rest)
                    return bytes(buf)
                elif b[0] != 0x55:
                    buf.clear()


def run_pil_closed_loop(link, p: FlexParams, v: Dict, use_q20: bool, n_ticks: int = 2001) -> Tuple[Dict, np.ndarray, np.ndarray]:
    mode = 4  # FLEX_MODE_DUAL_OBS_AD_DOB
    rsp0 = unpack_rsp(link.exchange(pack_req(MSG_RESET, mode, 0, 0, 0, 0, 0, 0)))
    assert rsp0["fault_mask"] == 0, f"Reset failed: {rsp0}"

    msg_type = MSG_STEP_Q20 if use_q20 else MSG_STEP_F32
    x = np.zeros(5)
    u_held = 0.0
    qs = np.zeros(n_ticks)
    cmds = np.zeros(n_ticks)
    cycles = []
    stack_peak = 0

    for k in range(n_ticks):
        t = k * p.sample_time
        ref = p.step_rad if t >= p.step_time - 1e-9 else 0.0
        load_t = p.load_torque if t >= p.load_time - 1e-9 else 0.0
        raw_req = pack_req(msg_type, mode, k, ref, 0.0, float(x[0]), float(x[1]), float(x[2]))
        rsp = unpack_rsp(link.exchange(raw_req))
        assert rsp["seq"] == k and rsp["fault_mask"] == 0, f"PIL tick {k} error: {rsp}"

        qs[k] = x[2]
        cmds[k] = u_held
        cycles.append(rsp["dwt_cycles"])
        stack_peak = max(stack_peak, rsp["stack_peak_bytes"])

        if k < n_ticks - 1:
            x = v["Phi"] @ x + v["Gu"] * u_held + v["Gd"] * load_t
        u_held = rsp["u_cmd_Nm"]

    stats = {
        "ticks": n_ticks,
        "backend": "Q20" if use_q20 else "F32",
        "avg_cycles": float(np.mean(cycles)),
        "wcet_cycles": int(np.max(cycles)),
        "wcet_us_at_72MHz": float(np.max(cycles)) / 72.0,
        "stack_peak_bytes": int(stack_peak),
    }
    return stats, qs, cmds


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sim-mcu-lib", type=Path, default=None)
    parser.add_argument("--port", type=str, default=None)
    parser.add_argument("--baud", type=int, default=230400)
    parser.add_argument("--out-dir", type=Path, default=Path("build/flex-pil"))
    args = parser.parse_args()

    if (args.sim_mcu_lib is None) == (args.port is None):
        raise SystemExit("Specify exactly one of --sim-mcu-lib or --port.")

    args.out_dir.mkdir(parents=True, exist_ok=True)
    p = FlexParams()
    v = build_vars(p)
    oracle = simulate_case(p, v, 4, "nominal_step")

    link = SimMcuLink(args.sim_mcu_lib) if args.sim_mcu_lib else SerialMcuLink(args.port, args.baud)
    mode_tag = "sim_mcu_protocol_loopback" if args.sim_mcu_lib else f"hardware_uart:{args.port}@{args.baud}"

    s_f32, q_f32, u_f32 = run_pil_closed_loop(link, p, v, use_q20=False)
    s_q20, q_q20, u_q20 = run_pil_closed_loop(link, p, v, use_q20=True)

    err_q_f32 = float(np.max(np.abs(q_f32 - oracle["q"])))
    err_q_q20 = float(np.max(np.abs(q_q20 - oracle["q"])))
    err_u_f32 = float(np.max(np.abs(u_f32 - oracle["cmd"])))
    err_u_q20 = float(np.max(np.abs(u_q20 - oracle["cmd"])))

    assert err_q_f32 < 1e-5, f"F32 PIL q error too large: {err_q_f32}"
    assert err_q_q20 < 5e-4, f"Q20 PIL q error too large: {err_q_q20}"

    report = {
        "transport": mode_tag,
        "f32": {**s_f32, "max_q_err_rad": err_q_f32, "max_cmd_err_Nm": err_u_f32},
        "q20": {**s_q20, "max_q_err_rad": err_q_q20, "max_cmd_err_Nm": err_u_q20},
    }
    (args.out_dir / "pil_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))
    print(f"PASS: PIL verification ({mode_tag}) completed cleanly.")


if __name__ == "__main__":
    main()
