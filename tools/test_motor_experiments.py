"""Independent synthetic fixtures for the offline motor experiment tools."""

from binascii import crc_hqx
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
from unittest import TestCase

from joint_report import COUNT_RAD, cogging_reference, read_log
from motor_experiments import compare_cogging, learn_cogging, sine_fit, write_table


def frame(tag, fields):
    body = tag + "".join(f",{value & 0xFFFFFFFF:08X}" for value in fields) + ","
    return body + f"{crc_hqx(body.encode(), 0xFFFF):04X}\r\n"


def scan(path, sequence, *, compensation=False, ripple=True, limited_above=None):
    # Exercise wraparound: these scans move to either side of encoder native zero.
    start, origin = 500000, 16377
    mode = "FF" if compensation else "SCAN"
    data = [f"FW1,01-00-00,JOINT_COGGING_{mode}\r\n",
            frame("P1J0", [0x40302 if compensation else 0x40301, 0, 0, 200, start, 10000,
                           2000000, 25, 750, 0, 4])]
    for i in range(200):
        target, speed = cogging_reference(i)
        count = round(target / 1e6 / COUNT_RAD)
        # Smooth periodic angle term plus direction-dependent friction and DC.
        term = round(2.5 * math.sin(count / 17)) if ripple else 0
        sign = int(speed > 0) - int(speed < 0)
        iq = 2 + term + 3 * sign
        correction = 1000 if compensation else 0
        data.append(frame("P1J1", [i, sequence + i*10, start + i*10000 + 250, target, count,
                                   correction, 0, iq, round(speed*1000), 0, 0, 25, 750,
                                   int(limited_above is not None and count > limited_above),
                                   (origin + count) % 16384, correction]))
    path.write_bytes("".join(data).encode("ascii"))
    return path


def test_sine_fit():
    phases = [math.tau * 40 * (i * 0.001 + (i % 3) * 0.000002) for i in range(150)]
    reference, residual = sine_fit(phases, [8 * math.cos(t) + 2 for t in phases])
    measured, _ = sine_fit(phases, [4 * math.cos(t - math.pi / 3) - 1 for t in phases])
    ratio = measured / reference
    assert residual < 1e-10
    assert math.isclose(abs(ratio), 0.5, abs_tol=1e-10)
    assert math.isclose(math.atan2(ratio.imag, ratio.real), -math.pi / 3, abs_tol=1e-10)


def main():
    test_sine_fit()
    with tempfile.TemporaryDirectory() as folder:
        parent = Path(folder)
        first = scan(parent / "first.log", 100)
        second = scan(parent / "second.log", 200)
        holdout = scan(parent / "holdout.log", 300)
        results = learn_cogging([first, second], holdout)
        assert results["usable"] and len(results["table_uA"]) >= 5
        assert results["holdout_rms_after_mA"] < 0.001
        header = parent / "joint_cogging_table.h"
        write_table(results, header)
        assert "#define JOINT_COGGING_TABLE_UA {" in header.read_text(encoding="ascii")

        repackaged = parent / "repackaged.log"
        repackaged.write_bytes(first.read_bytes() + b"P1F1,ACTION_DONE\r\n")
        with TestCase().assertRaisesRegex(ValueError, "distinct"):
            learn_cogging([first, second], repackaged)
        report = subprocess.run(
            [sys.executable, "-X", "utf8", str(Path(__file__).with_name("joint_report.py")),
             str(first), str(repackaged), str(parent / "missing.log")], capture_output=True)
        batch = json.loads(report.stdout)
        assert report.returncode == 1 and [r["status"] for r in batch["runs"]] == ["PASS", "FAIL", "FAIL"]
        assert len(batch["groups"]) == 1 and batch["groups"][0]["runs"] == 1
        partial = scan(parent / "partial.log", 600, limited_above=48)
        with TestCase().assertRaisesRegex(ValueError, "full angle range"):
            learn_cogging([first, second], partial)

        lines = first.read_bytes().splitlines(keepends=True)
        invalid = parent / "invalid.log"
        for malformed in (lines[1:] + lines[:1], lines + lines[1:2], lines[:1] + lines[1:2] + lines[1:]):
            invalid.write_bytes(b"".join(malformed))
            assert read_log(invalid)[0]["status"] == "FAIL"
        # 合法 CRC、连续序号，但 250 µs 采样后仅 400 µs 就声称 PWM 已生效。
        fields = [int(field, 16) for field in lines[2].split(b",")[1:-1]]
        fields[12] = 400
        invalid.write_bytes(b"".join(lines[:2] + [frame("P1J1", fields).encode()] + lines[3:]))
        assert "UEV" in read_log(invalid)[0]["error"]

        flat_holdout = scan(parent / "flat.log", 400, ripple=False)
        unsupported = learn_cogging([first, second], flat_holdout)
        assert not unsupported["usable"]
        with TestCase().assertRaisesRegex(ValueError, "Holdout"):
            write_table(unsupported, parent / "should_not_exist.h")
        assert not (parent / "should_not_exist.h").exists()

        active = scan(parent / "active.log", 500, compensation=True)
        assert set(compare_cogging(first, active)) == {"off", "on"}
    print("PASS: known frequency ratio/phase, absolute angle wrap, holdout and table export")


if __name__ == "__main__":
    main()
