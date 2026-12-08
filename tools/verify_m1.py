"""只读核对 M1 的源清单、厂商文件完整性、MDK 配置和 Markdown 相对链接。

该脚本不证明硬件行为，不代替实际目标构建/主机测试/独立 Review。
输入为本仓库已存在文件，输出为明确检查结果；失败立即非零退出，不修改项目。
"""
import argparse
import hashlib
import json
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from urllib.parse import unquote
from regenerate_m1 import GENERATED, USER


def require(condition, message):
    """检查独立文件约束；失败给出原因，避免 Python -O 关闭 assert 后跳过验证。"""
    if not condition:
        raise SystemExit(message)


def main():
    """检查实际存在、路径闭合、原字节哈希和文档链接，不读取参考目录/工具安装资料。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-only", action="store_true", help="只检查源码、Keil 清单和链接，适用于独立 Keil 构建")
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    firmware = root / "firmware/stm32f103"
    config=(firmware / "board/board_config.h").read_text(encoding="utf-8")
    version=re.search(r'#define BOARD_FIRMWARE_VERSION "([0-9]{2}-[0-9]{2}-[0-9]{2})"',config)
    require(version is not None,"missing firmware version")
    require("Firmware version: "+version[1]+" |" in (firmware / "Core/Src/main.c").read_text(encoding="utf-8"),"main.c firmware version differs from serial version")
    project = json.loads((firmware / "project_sources.json").read_text(encoding="utf-8"))
    shared_files = {root / "control_core" / (name + suffix)
                    for name in ("sensor_input", "feedback", "foc_math", "current_control", "joint_control") for suffix in (".c", ".h")}
    shared_files.add(root / "control_core/ref_shadow.h")
    for relative in project["sources"] + project["includes"] + [project["startup"], project["scatter"]]:
        path = (firmware / relative).resolve()
        require((path.is_relative_to(firmware) or path in shared_files or path == root / "control_core")
                and path.exists(), "missing/outside source: " + relative)
    source_names = [Path(name).stem for name in project["sources"]]
    require(len(source_names) == len(set(source_names)), "object filename collision")
    document = ET.parse(firmware / "MDK-ARM/m1_sampling.uvprojx")
    mdk_paths = [node.text for node in document.findall(".//FilePath")]
    expected_paths = ["../" + name for name in [project["startup"], *project["sources"]]]
    require(sorted(mdk_paths) == sorted(expected_paths), "MDK source list mismatch")
    require(document.findtext(".//OutputName") == "m1_sampling", "MDK output name mismatch")
    require(document.findtext(".//LDads/ScatterFile") == "m1_sampling.sct", "MDK scatter mismatch")
    subprocess.run([sys.executable, str(root / "tools/generate_m1_mdk.py"), "--check"], check=True)
    print(f"PASS source closure: {len(source_names)} C files + startup, firmware plus shared control core")
    dependency_files = list((root / "build/m1").glob("*.d"))
    if dependency_files and not args.source_only:
        require(len(dependency_files) == len(source_names), "incomplete dependency evidence; rebuild target")
        build_evidence = json.loads((root / "build/m1/build_evidence.json").read_text(encoding="utf-8"))
        for name, expected_hash in build_evidence["inputs"].items():
            require(hashlib.sha256((root / name).read_bytes()).hexdigest() == expected_hash,
                    "target input changed after build: " + name)
        compiler_headers = Path(build_evidence["commands"][0][0]).parent.parent / "include"
        header_paths = set()
        for dependency_file in dependency_files:
            for line in dependency_file.read_text(encoding="utf-8").splitlines()[1:]:
                name = line.strip().removesuffix("\\").strip()
                if not name:
                    continue
                path = Path(name).resolve()
                require(path.exists() and (path.is_relative_to(firmware) or path in shared_files or path.is_relative_to(compiler_headers)),
                        "external/missing dependency: " + name)
                header_paths.add(path)
        print(f"PASS actual compiler dependency records: {len(header_paths)} source/header paths")
        linked_map = (root / "build/m1/m1_sampling.map").read_text(encoding="utf-8")
        # 使用已记录目标编译命令的预处理结果判断实际配置，不猜测host宏默认值。
        main_command = next(command for command in build_evidence["commands"]
                            if "-c" in command and Path(command[command.index("-c")+1]).name == "main.c")
        preprocess = []
        skip = False
        for index, argument in enumerate(main_command):
            if skip:
                skip = False
                continue
            if argument in ("-MF", "-o"):
                skip = True
                continue
            if argument in ("-MMD", "-c"):
                continue
            preprocess.append(argument)
        macros = subprocess.check_output(preprocess + ["-dM", "-E"], cwd=firmware, text=True)
        diagnostic = re.search(r"^#define BOARD_DQ_VECTOR_DIAGNOSTIC 1$", macros, re.M) is not None
        ref_feedback = re.search(r"^#define BOARD_REF_CURRENT_LOOP \(BOARD_DQ_CURRENT_LOOP && !BOARD_DQ_VECTOR_DIAGNOSTIC\)$", macros, re.M) is not None and not diagnostic and re.search(r"^#define BOARD_DQ_CURRENT_LOOP 1$", macros, re.M) is not None
        ref_feedback = ref_feedback or re.search(r"^#define BOARD_REF_CURRENT_LOOP 1$", macros, re.M) is not None
        log_entries = (["current_loop_report_poll", "diag_trace_report_poll"] if diagnostic else
                       (["current_loop_report_poll", "board_ref_current_ticks", "PendSV_Handler", "board_request_current_irq"] if ref_feedback else ["motor_runtime_read_log", "telemetry_poll_status"]))
        for name in log_entries + ["SystemClock_Config", "MX_GPIO_Init", "MX_DMA_Init", "MX_ADC1_Init", "MX_ADC2_Init",
                     "MX_SPI1_Init", "MX_TIM1_Init", "MX_TIM2_Init", "MX_TIM3_Init", "MX_TIM4_Init", "MX_USART2_UART_Init",
                     "sensor_offset_add", "feedback_step", "feedback_init_spaced",
                     "command_init", "command_poll", "command_receive_byte", "motor_runtime_stop",
                     "board_start_serial_receive", "USART2_IRQHandler", "board_disable_output",
                     "TIM1_BRK_IRQHandler", "TIM1_UP_IRQHandler", "TIM1_CC_IRQHandler", "TIM3_IRQHandler"]:
            require(re.search(r"^\s*" + name + r"\s+0x080[0-9a-fA-F]+\s+Thumb Code", linked_map, re.M),
                    "generated entry missing from linked image: " + name)
        print("PASS generated clock/peripheral entries, canonical sensor/feedback and PWM deadline/fault IRQs linked")
    host_evidence_file = root / "build/host_m1/test_evidence.json"
    if not args.source_only and host_evidence_file.exists():
        host_evidence = json.loads(host_evidence_file.read_text(encoding="utf-8"))
        require(host_evidence["exit_code"] == 0, "latest host software test did not pass")
        for name, expected_hash in host_evidence["source_sha256"].items():
            require(hashlib.sha256((root / name).read_bytes()).hexdigest() == expected_hash,
                    "host test input changed: " + name)
        require(host_evidence.get("test_script_sha256") == hashlib.sha256((root / "tools/test_m1.py").read_bytes()).hexdigest(),
                "host test script changed after test")
        print("PASS current host-test source/header/script hashes match the saved PASS")
    sensor_evidence_file = root / "build/host_sensor_input/test_evidence.json"
    if not args.source_only and sensor_evidence_file.exists():
        sensor_evidence = json.loads(sensor_evidence_file.read_text(encoding="utf-8"))
        require(sensor_evidence["result"] == "PASS", "latest sensor/capture software test did not pass")
        for name, expected_hash in sensor_evidence["input_sha256"].items():
            require(hashlib.sha256((root / name).read_bytes()).hexdigest() == expected_hash,
                    "sensor/capture test input changed: " + name)
        print("PASS current sensor/capture test source, script, fixture and document hashes")

    command_evidence_file = root / "build/host_command/test_evidence.json"
    if not args.source_only and command_evidence_file.exists():
        command_evidence = json.loads(command_evidence_file.read_text(encoding="utf-8"))
        require(command_evidence["result"] == "PASS", "latest command/UART test did not pass")
        for name, expected_hash in command_evidence["input_sha256"].items():
            require(hashlib.sha256((root / name).read_bytes()).hexdigest() == expected_hash,
                    "command/UART test input changed: " + name)
        print("PASS current command/UART integration and capture input hashes")

    provenance = json.loads((firmware / "vendor_sources.json").read_text(encoding="utf-8"))
    for record in provenance["files"]:
        path = (firmware / record["destination"]).resolve()
        require(path.is_relative_to(firmware), "vendor path escapes firmware")
        require(hashlib.sha256(path.read_bytes()).hexdigest() == record["sha256"],
                "vendor hash mismatch: " + record["destination"])
    print(f"PASS vendor provenance: {len(provenance['files'])} exact file hashes")

    own_paths = [root / ".gitattributes", root / ".gitignore", root / "README.md", root / "docs/m1_sampling_contract.md",
                 root / "docs/m1_validation.md", *list((root / "tools").glob("*_m1*.py")),
                 root / "tools/generate_m1_mdk.py", root / "tests/m1/test_sampling.c"]
    own_paths += [path for path in firmware.rglob("*") if path.is_file()
                  and "Drivers" not in path.relative_to(firmware).parts
                  and "build" not in path.relative_to(firmware).parts
                  and "DebugConfig" not in path.relative_to(firmware).parts
                  and path.name not in {"system_stm32f1xx.c", "startup_stm32f103xb.s"}]
    vendor_paths = {(firmware / item["destination"]).resolve() for item in provenance["files"]}
    own_paths = [path for path in own_paths if path.resolve() not in vendor_paths]
    own_paths += list(shared_files) + [root / "docs/m2c_sensor_contract.md", root / "docs/m2c_sampling_check.md"]
    own_paths += [root / name for name in ("tools/test_sensor_input.py", "tools/sensor_capture.py",
                  "tests/control_core/test_sensor_input.c", "tests/m1/test_sensor_capture.py", "tests/m1/synthetic_m2c.txt", "docs/m3b_feedback_integration.md", "docs/m3b_timing_check.md", "docs/m3b3_compact_log.md", "tests/m1/test_telemetry_compact.c")]
    own_paths += [root / name for name in ("docs/first_local_output_test20.md", "docs/first_local_output.md", "docs/p1a2a_pwm_preparation.md", "tools/test_pwm_gate.py",
                  "tests/m1/test_pwm_gate.cpp", "tests/m1/pwm_model/main.h", "tests/m1/pwm_model/linkage.h", "tests/m1/runtime_gate_stub.c")]
    own_paths += [root / name for name in ("tools/command_link.py", "tools/test_command.py",
                  "tests/m1/test_command.c", "tests/m1/uart_stub/usart.h", "docs/p1a1_command_link.md",
                  "tests/m1/test_uart_tc_race.cpp", "tests/m1/uart_model/usart.h", "tests/m1/uart_model/linkage.h")]
    own_paths += [root / name for name in ("docs/current_angle_calibration.md", "tools/zero_offset_report.py",
                  "tools/session_probe.py", "tests/m1/test_session_probe.py",
                  "tests/m1/test_zero_offset_report.py", "tests/m1/test_calibration_timing.py")]
    own_paths += [root / name for name in ("docs/commutation_scan_design.md", "tools/commutation_report.py", "tests/m1/test_commutation_report.py")]
    own_paths += [root / name for name in ("docs/electrical_zero_alignment_design.md", "tools/alignment_report.py", "tests/m1/test_alignment_report.py", "tests/m1/test_single_u_phase.py")]
    own_paths.append(root / "tests/control_core/test_ref_shadow.c")
    for path in set(own_paths):
        content = path.read_bytes().decode("utf-8", errors="strict")
        require(content.endswith("\n"), "missing newline: " + str(path.relative_to(root)))
        # 厂家生成区保留原空白；只对 main 中自编 USER CODE 及其余自编文件检查空白。
        generated_paths = {firmware / "Core" / name for name in GENERATED}
        checked_content = content
        if path in generated_paths:
            # main/tim的具名USER块单独检查，其余生成区保留CubeMX原字节与空白。
            checked_content = "\n".join(line for m in USER.finditer(content) if m[2] != "Header"
                                        for line in m[3].splitlines() if line.strip()) if path.name in {"main.c", "tim.c"} else ""
        for number, line in enumerate(checked_content.splitlines(), start=1):
            require(line == line.rstrip(), f"trailing whitespace: {path.relative_to(root)}:{number}")
    print(f"PASS UTF-8/newlines/whitespace: {len(set(own_paths))} authored files")

    documents = [root / "README.md", root / "docs/m1_sampling_contract.md", root / "docs/m1_validation.md",
                 root / "docs/cubemx_validation.md", root / "docs/m2c_sensor_contract.md",
                 root / "docs/m2c_sampling_check.md", root / "docs/m3b_feedback_integration.md", root / "docs/m3b_timing_check.md", root / "docs/m3b3_compact_log.md", firmware / "README.md", firmware / "SOURCES.md"]
    documents += [root / "docs/p1a1_command_link.md"]
    documents += [root / "docs/p1a2a_pwm_preparation.md", root / "docs/first_local_output.md", root / "docs/first_local_output_test20.md"]
    documents += [root / "docs/current_angle_calibration.md"]
    documents += [root / "docs/commutation_scan_design.md"]
    documents += [root / "docs/electrical_zero_alignment_design.md", root / "docs/dq_current_loop.md", root / "docs/joint_tracking.md"]
    checked_links = 0
    for path in documents:
        content = path.read_text(encoding="utf-8")
        require(content.count("```") % 2 == 0, "unclosed code fence: " + str(path))
        for destination in re.findall(r"\]\(([^)]+)\)", content):
            if "://" in destination or destination.startswith("#"):
                continue
            target = (path.parent / unquote(destination.split("#")[0])).resolve()
            require(target.is_relative_to(root) and target.exists(),
                    f"bad relative link: {path.relative_to(root)} -> {destination}")
            checked_links += 1
    print(f"PASS Markdown fences and {checked_links} relative links")


if __name__ == "__main__":
    main()
