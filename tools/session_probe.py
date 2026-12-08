"""一次连接的开口诊断：默认不打开端口；先被动接收，再显式发送一次状态/STOP/零偏命令。"""
import argparse
import json
import math
from pathlib import Path
import re
import time
from command_link import make_command
from sensor_capture import save_chunks


def capture_session(connection, output, metadata, before=2.0, after=2.0, status_seq=None, clock=time.monotonic,
                    stop_seq=None, zero_status_seq=None, zero_restart_seq=None):
    """connection已打开；不flush/reset，不重发。clock可替换以离线核对时间与字节。"""
    if (not all(math.isfinite(v) and 0.1 <= v <= 60 for v in (before, after))
            or (status_seq is not None and not 0 <= status_seq <= 0xFFFFFFFF)):
        raise ValueError("before/after需要0.1..60秒，序号需要uint32")
    requested = [(name, seq) for name, seq in (("status", status_seq), ("stop", stop_seq),
                 ("zero-status", zero_status_seq), ("zero-restart", zero_restart_seq)) if seq is not None]
    if len(requested) > 1 or any(not 0 <= seq <= 0xFFFFFFFF for _, seq in requested):
        raise ValueError("命令互斥，序号需要uint32")
    output = Path(output)
    if output.exists():
        raise FileExistsError("output already exists")
    request_command, request_sequence = requested[0] if requested else (None, None)
    frame = make_command(request_sequence, request_command) if request_command else None
    result = {"status_requested": status_seq is not None, "stop_requested": stop_seq is not None,
              "requested_command": request_command, "requested_sequence": request_sequence, "write_attempted": False,
              "write_completed": False, "write_report": "not_attempted", "received_bytes": 0, "error": None}
    start = clock()
    events = []
    owned_output = False

    def chunks():
        nonlocal owned_output
        owned_output = True  # save_chunks已成功创建本次目录后才开始迭代。
        end = start + before + after
        # RV-001：预接收延迟不能让显式STATUS/STOP被总期限静默跳过。
        # 只允许一次写入；写完后重新建立after窗口，异常仍退出且不重发。
        while (frame is not None and not result["write_attempted"]) or clock() < end:
            if frame is not None and not result["write_attempted"] and clock() - start >= before:
                result["write_attempted"] = True  # 写入异常/部分写入也不重试。
                result["write_report"] = "unknown"
                event = {"operation": "write", "rx_offset": result["received_bytes"],
                         "tx_offset": 0, "requested_command": request_command, "requested_sequence": request_sequence,
                         "requested_length": len(frame), "requested_hex": frame.hex(),
                         "length": None, "reported_written_hex": None, "write_report": "unknown",
                         "started_monotonic": clock()}
                events.append(event)
                try:
                    count = connection.write(frame)
                    if type(count) is not int or not 0 <= count <= len(frame):
                        raise RuntimeError("invalid write count; actual prefix unknown; no retry")
                    event["length"] = count
                    # RV-002：只记录接口报告的前缀；不是电线上已实际送达的字节证明。
                    event["reported_written_hex"] = frame[:count].hex()
                    event["write_report"] = "complete" if count == len(frame) else "partial"
                    result["write_report"] = event["write_report"]
                    result["write_completed"] = count == len(frame)
                    if count != len(frame):
                        raise RuntimeError(f"partial {request_command.upper()} write; no retry")
                except Exception as error:
                    event["error"] = str(error)
                    raise
                finally:
                    event["finished_monotonic"] = clock()
                end = clock() + after
            event = {"operation": "read", "rx_offset": result["received_bytes"],
                     "requested_length": 256, "started_monotonic": clock()}
            events.append(event)
            try:
                data = connection.read(256)
                event["length"] = len(data)
                result["received_bytes"] += len(data)
            except Exception as error:
                event["error"] = str(error)
                raise
            finally:
                event["finished_monotonic"] = clock()
            if data:
                yield data

    try:
        info = save_chunks(chunks(), output, {**metadata, "diagnostic": "session_probe_v1",
                           "before_seconds": before, "after_seconds": after,
                           "status_seq": status_seq, "stop_seq": stop_seq,
                           "zero_status_seq": zero_status_seq, "zero_restart_seq": zero_restart_seq,
                           "requested_command": request_command, "requested_sequence": request_sequence, "start_monotonic": start,
                           "timing_note": "host read/write calls; not USB packet or MCU timestamps"})
        result["valid_lines"] = info["valid_lines"]
        result["invalid_lines"] = info["invalid_lines"]
    except Exception as error:
        result["error"] = str(error)
        raise
    finally:
        # 只写本次成功创建的目录；现有采集目录绝不能被覆盖。
        if owned_output:
            (output / "events.jsonl").write_text("".join(json.dumps(e, ensure_ascii=False) + "\n" for e in events), encoding="utf-8")
            (output / "session_result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port")
    parser.add_argument("--baud", type=int, choices=(115200, 230400), default=115200)
    parser.add_argument("--output", type=Path)
    choice = parser.add_mutually_exclusive_group()
    choice.add_argument("--stop-seq", type=lambda value: int(value, 0), help="显式发送一次新序号STOP；不代表独立急停")
    choice.add_argument("--status-seq", type=lambda value: int(value, 0), help="显式发送一次新序号STATUS；全部命令省略则全程只读")
    choice.add_argument("--zero-status-seq", type=lambda value: int(value, 0), help="只查询完整零偏候选，不应用参数")
    choice.add_argument("--zero-restart-seq", type=lambda value: int(value, 0), help="只重开统计批次，不请求输出")
    parser.add_argument("--before", type=float, default=2.0)
    parser.add_argument("--after", type=float, default=2.0)
    parser.add_argument("--firmware-sha")
    parser.add_argument("--board")
    parser.add_argument("--motor")
    parser.add_argument("--supply")
    args = parser.parse_args()
    if not all(math.isfinite(v) and 0.1 <= v <= 60 for v in (args.before, args.after)):
        parser.error("before/after需要0.1..60秒")
    for seq in (args.status_seq, args.stop_seq, args.zero_status_seq, args.zero_restart_seq):
        if seq is not None and not 0 <= seq <= 0xFFFFFFFF:
            parser.error("命令序号需要uint32新序号")
    request_label = f"一次STOP seq={args.stop_seq}；" if args.stop_seq is not None else "不发送命令；" if args.status_seq is None else f"一次STATUS seq={args.status_seq}；"
    if args.zero_status_seq is not None:
        request_label = f"一次ZERO-STATUS seq={args.zero_status_seq}；"
    if args.zero_restart_seq is not None:
        request_label = f"一次ZERO-RESTART seq={args.zero_restart_seq}；"
    if not args.port:
        print(f"预览：先只读{args.before}秒；" + request_label + f"继续接收{args.after}秒。未打开串口。")
        return
    if (not args.output or args.output.exists() or not args.firmware_sha
            or not re.fullmatch(r"[0-9a-fA-F]{40}", args.firmware_sha) or int(args.firmware_sha, 16) == 0
            or not all(v and v.strip() for v in (args.board, args.motor, args.supply))):
        parser.error("现场需要全新output、完整非零firmware-sha与真实board/motor/supply")
    try:
        import serial
    except ImportError:
        parser.error("现场串口需要pyserial3.5；无--port的预览不需要该依赖")
    if serial.__version__ != "3.5":
        parser.error("需要pyserial3.5")
    connection = serial.Serial(port=None, baudrate=args.baud, timeout=0.05, write_timeout=0.25)
    connection.dtr = False
    connection.rts = False
    connection.port = args.port
    connection.open()
    try:
        result = capture_session(connection, args.output,
                                 {"source_kind": "unverified_capture", "source": args.port,
                                  "firmware_sha": args.firmware_sha, "board": args.board,
                                  "motor": args.motor, "supply": args.supply, "baud": args.baud},
                                 args.before, args.after, args.status_seq, stop_seq=args.stop_seq,
                                 zero_status_seq=args.zero_status_seq, zero_restart_seq=args.zero_restart_seq)
        print(json.dumps(result, ensure_ascii=False))
    finally:
        connection.close()


if __name__ == "__main__":
    main()
