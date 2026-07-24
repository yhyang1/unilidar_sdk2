#!/usr/bin/env python3
"""Analyze Unitree LiDAR time-probe CSV and optional classic PCAP evidence."""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
import struct
from collections import defaultdict
from pathlib import Path
from typing import Iterable, Iterator

MAGIC = b"\x55\xaa\x05\x0a"
DLT_EN10MB = 1
DLT_USB_LINUX_MMAPPED = 220


def percentile(values: list[float], q: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    position = (len(ordered) - 1) * q
    low = math.floor(position)
    high = math.ceil(position)
    if low == high:
        return ordered[low]
    return ordered[low] * (high - position) + ordered[high] * (position - low)


def summary(values: list[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "min": None, "p01": None, "p50": None,
                "p95": None, "p99": None, "mad": None}
    median = statistics.median(values)
    return {
        "count": len(values),
        "min": min(values),
        "p01": percentile(values, 0.01),
        "p50": median,
        "p95": percentile(values, 0.95),
        "p99": percentile(values, 0.99),
        "mad": statistics.median(abs(value - median) for value in values),
    }


def robust_drift_ppm(samples: list[tuple[int, float]]) -> float | None:
    """Theil-Sen slope on at most 600 per-second lower-envelope samples."""
    if len(samples) < 10:
        return None
    stride = max(1, len(samples) // 600)
    selected = samples[::stride]
    slopes: list[float] = []
    for index, (time_a, gap_a) in enumerate(selected):
        for time_b, gap_b in selected[index + 1:]:
            elapsed = time_b - time_a
            if elapsed:
                slopes.append((gap_b - gap_a) / elapsed)
    return statistics.median(slopes) * 1e6 if slopes else None


def affine_clock_model(items: list[dict[str, str]]) -> dict[str, object]:
    samples = [
        (int(item.get("kernel_rx_monotonic_raw_ns", "0")),
         int(item["device_time_ns"]))
        for item in items
        if int(item.get("kernel_rx_monotonic_raw_ns", "0")) and
        int(item["device_time_ns"])
    ]
    if len(samples) < 10:
        return {
            "samples": len(samples), "device_per_host": None,
            "host_scale": None, "frequency_error_ppm": None,
            "classification": "INSUFFICIENT_DATA",
            "residual_ns": summary([]),
        }
    host0, device0 = samples[0]
    x = [(host - host0) / 1e9 for host, _ in samples]
    y = [(device - device0) / 1e9 for _, device in samples]
    mean_x = statistics.fmean(x)
    mean_y = statistics.fmean(y)
    denominator = sum((value - mean_x) ** 2 for value in x)
    slope = (
        sum((host - mean_x) * (device - mean_y)
            for host, device in zip(x, y)) / denominator
        if denominator else math.nan
    )
    intercept = mean_y - slope * mean_x
    residuals = [
        (device - (slope * host + intercept)) * 1e9
        for host, device in zip(x, y)
    ]
    error_ppm = (slope - 1.0) * 1e6
    if abs(slope - 1.0) < 100e-6:
        classification = "NORMAL_CLOCK"
    elif abs(slope - 0.5) < 1000e-6:
        classification = "HALF_RATE_CLOCK"
    else:
        classification = "NON_UNIT_RATE_CLOCK"
    return {
        "samples": len(samples),
        "host_span_seconds": (samples[-1][0] - samples[0][0]) / 1e9,
        "device_span_seconds": (samples[-1][1] - samples[0][1]) / 1e9,
        "device_per_host": slope,
        "host_scale": 1.0 / slope,
        "frequency_error_ppm": error_ppm,
        "classification": classification,
        "residual_ns": summary(residuals),
    }


def read_rows(session: Path) -> list[dict[str, str]]:
    rows: list[dict[str, str]] = []
    for path in sorted(session.rglob("packets.csv")):
        with path.open(newline="") as stream:
            rows.extend(csv.DictReader(stream))
    return rows


def crc32_ieee(data: bytes) -> int:
    crc = 0xFFFFFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xEDB88320 if crc & 1 else crc >> 1
    return (~crc) & 0xFFFFFFFF


class FrameStream:
    def __init__(self) -> None:
        self.buffer = bytearray()
        self.discarded = 0

    def append(self, chunk: bytes) -> Iterator[bytes]:
        self.buffer.extend(chunk)
        while True:
            offset = self.buffer.find(MAGIC)
            if offset < 0:
                keep = min(3, len(self.buffer))
                self.discarded += len(self.buffer) - keep
                self.buffer = self.buffer[-keep:]
                return
            if offset:
                self.discarded += offset
                del self.buffer[:offset]
            if len(self.buffer) < 12:
                return
            size = struct.unpack_from("<I", self.buffer, 8)[0]
            if size < 24 or size > 1 << 20:
                del self.buffer[0]
                self.discarded += 1
                continue
            if len(self.buffer) < size:
                return
            frame = bytes(self.buffer[:size])
            del self.buffer[:size]
            yield frame


def pcap_records(path: Path) -> tuple[int, Iterator[tuple[int, bytes]]]:
    stream = path.open("rb")
    header = stream.read(24)
    if len(header) != 24:
        stream.close()
        raise ValueError(f"{path}: short PCAP header")
    magic = header[:4]
    formats = {
        b"\xd4\xc3\xb2\xa1": ("<", 1_000),
        b"\xa1\xb2\xc3\xd4": (">", 1_000),
        b"\x4d\x3c\xb2\xa1": ("<", 1),
        b"\xa1\xb2\x3c\x4d": (">", 1),
    }
    if magic not in formats:
        stream.close()
        raise ValueError(f"{path}: only classic PCAP is supported")
    endian, fraction_scale = formats[magic]
    linktype = struct.unpack_from(endian + "I", header, 20)[0]

    def records() -> Iterator[tuple[int, bytes]]:
        try:
            while True:
                record = stream.read(16)
                if not record:
                    return
                if len(record) != 16:
                    raise ValueError(f"{path}: truncated record header")
                sec, fraction, captured, _ = struct.unpack(endian + "IIII", record)
                packet = stream.read(captured)
                if len(packet) != captured:
                    raise ValueError(f"{path}: truncated record")
                yield sec * 1_000_000_000 + fraction * fraction_scale, packet
        finally:
            stream.close()

    return linktype, records()


def ethernet_udp_payload(packet: bytes) -> bytes | None:
    if len(packet) < 42:
        return None
    ethernet_type = struct.unpack_from("!H", packet, 12)[0]
    offset = 14
    if ethernet_type == 0x8100 and len(packet) >= 46:
        ethernet_type = struct.unpack_from("!H", packet, 16)[0]
        offset = 18
    if ethernet_type != 0x0800:
        return None
    version_ihl = packet[offset]
    if version_ihl >> 4 != 4:
        return None
    ihl = (version_ihl & 0x0F) * 4
    if len(packet) < offset + ihl + 8 or packet[offset + 9] != 17:
        return None
    fragment = struct.unpack_from("!H", packet, offset + 6)[0]
    if fragment & 0x3FFF:
        return None
    udp = offset + ihl
    udp_length = struct.unpack_from("!H", packet, udp + 4)[0]
    return packet[udp + 8:udp + udp_length]


def inspect_pcaps(session: Path) -> dict[str, object]:
    result: dict[str, object] = {}
    for path in sorted(session.rglob("*.pcap")):
        try:
            linktype, records = pcap_records(path)
            decoders: dict[int, FrameStream] = defaultdict(FrameStream)
            frames = 0
            crc_ok = 0
            device_gaps: list[float] = []
            control_counts: dict[int, int] = defaultdict(int)
            sync_encoded_times: list[int] = []
            sync_capture_events: list[dict[str, int]] = []
            pending_sync: dict[str, int] | None = None
            first_ns = None
            last_ns = None
            for timestamp_ns, packet in records:
                first_ns = timestamp_ns if first_ns is None else first_ns
                last_ns = timestamp_ns
                if linktype == DLT_EN10MB:
                    payload = ethernet_udp_payload(packet)
                    decoder_key = 0
                elif linktype == DLT_USB_LINUX_MMAPPED:
                    # Keep endpoints separate: bulk IN stream data and bulk
                    # OUT control frames can be interleaved in one capture.
                    # data_flag != 0 means no captured URB data.
                    decoder_key = packet[10] if len(packet) >= 64 else 0
                    data_length = (
                        struct.unpack_from("<I", packet, 36)[0]
                        if len(packet) >= 64 and packet[15] == 0 else 0
                    )
                    payload = packet[64:64 + data_length] if data_length else None
                else:
                    payload = None
                    decoder_key = 0
                if not payload:
                    continue
                for frame in decoders[decoder_key].append(payload):
                    frames += 1
                    tail = len(frame) - 12
                    recorded = struct.unpack_from("<I", frame, tail)[0]
                    crc_ok += recorded == crc32_ieee(frame[12:tail])
                    packet_type = struct.unpack_from("<I", frame, 4)[0]
                    control_counts[packet_type] += 1
                    if packet_type in (102, 103, 104) and len(frame) >= 28:
                        sec, nsec = struct.unpack_from("<II", frame, 20)
                        if nsec < 1_000_000_000:
                            device_time = sec * 1_000_000_000 + nsec
                            device_gaps.append(timestamp_ns - device_time)
                            if pending_sync is not None:
                                pending_sync.update({
                                    "first_data_packet_type": packet_type,
                                    "first_device_time_ns": device_time,
                                    "first_receive_time_ns": timestamp_ns,
                                    "first_post_sync_residual_ns":
                                        timestamp_ns - device_time,
                                })
                                sync_capture_events.append(pending_sync)
                                pending_sync = None
                    elif packet_type == 106 and len(frame) >= 20:
                        sec, nsec = struct.unpack_from("<II", frame, 12)
                        if nsec < 1_000_000_000:
                            encoded = sec * 1_000_000_000 + nsec
                            sync_encoded_times.append(encoded)
                            pending_sync = {
                                "encoded_time_ns": encoded,
                                "capture_tx_time_ns": timestamp_ns,
                                "command_staleness_at_capture_ns":
                                    timestamp_ns - encoded,
                            }
            result[str(path.relative_to(session))] = {
                "linktype": linktype,
                "records_first_ns": first_ns,
                "records_last_ns": last_ns,
                "frames": frames,
                "crc_ok": crc_ok,
                "discarded_bytes": sum(decoder.discarded
                                       for decoder in decoders.values()),
                "packet_type_counts": dict(sorted(control_counts.items())),
                "capture_apparent_gap_ns": summary(device_gaps),
                "sync_encoded_times_ns": sync_encoded_times,
                "sync_capture_events": sync_capture_events,
            }
        except (OSError, ValueError, struct.error) as error:
            result[str(path.relative_to(session))] = {"error": str(error)}
    return result


def analyze(session: Path) -> dict[str, object]:
    rows = read_rows(session)
    groups: dict[tuple[str, str], list[dict[str, str]]] = defaultdict(list)
    for row in rows:
        if row["packet_name"] in ("imu", "point3d", "point2d"):
            groups[(row["transport"], row["packet_name"])].append(row)

    group_results: dict[str, object] = {}
    for (transport, packet_name), items in sorted(groups.items()):
        gaps = [
            float(item["apparent_gap_ns"])
            for item in items
            if int(item["device_time_ns"]) and int(item["apparent_gap_ns"])
        ]
        app = [
            float(item["kernel_to_app_ns"])
            for item in items
            if int(item["kernel_rx_realtime_ns"])
        ]
        last_point_gaps = [
            float(item["receive_reference_realtime_ns"]) -
            float(item["last_point_time_ns"])
            for item in items
            if int(item.get("receive_reference_realtime_ns", "0")) and
            int(item["last_point_time_ns"])
        ]
        scan_end_gaps = [
            float(item["receive_reference_realtime_ns"]) -
            float(item["scan_end_time_ns"])
            for item in items
            if int(item.get("receive_reference_realtime_ns", "0")) and
            int(item["scan_end_time_ns"])
        ]
        crc_failures = sum(item["crc_ok"] not in ("1", "true", "True") for item in items)
        seq = [int(item["sequence"]) for item in items]
        sequence_gaps = sum(
            1 for before, after in zip(seq, seq[1:])
            if (after - before) % 1024 != 1
        )
        per_second: dict[int, list[float]] = defaultdict(list)
        for item in items:
            device = int(item["device_time_ns"])
            host = int(item.get("receive_reference_realtime_ns", "0"))
            if device and host:
                per_second[host // 1_000_000_000].append(float(host - device))
        envelope = [(second * 1_000_000_000, min(values))
                    for second, values in sorted(per_second.items())]
        by_generation: dict[int, list[dict[str, str]]] = defaultdict(list)
        for item in items:
            by_generation[int(item.get("sync_generation", "0"))].append(item)
        clock_models = {
            str(generation): affine_clock_model(generation_items)
            for generation, generation_items in sorted(by_generation.items())
        }
        primary_generation = max(
            clock_models,
            key=lambda generation: int(clock_models[generation]["samples"]),
        )
        group_results[f"{transport}/{packet_name}"] = {
            "frames": len(items),
            "crc_failures": crc_failures,
            "sequence_discontinuities": sequence_gaps,
            "apparent_gap_ns": summary(gaps),
            "last_point_gap_ns": summary(last_point_gaps),
            "scan_end_gap_ns": summary(scan_end_gaps),
            "kernel_to_app_ns": summary(app),
            "lower_envelope_drift_ppm": robust_drift_ppm(envelope),
            "clock_model": clock_models[primary_generation],
            "clock_models_by_sync_generation": clock_models,
        }

    clock_steps: list[dict[str, object]] = []
    for path in sorted(session.rglob("clock_map.csv")):
        previous = None
        with path.open(newline="") as stream:
            for row in csv.DictReader(stream):
                mono = int(row["monotonic_raw_ns"])
                real = int(row["realtime_mid_ns"])
                delta = real - mono
                if previous is not None:
                    change = delta - previous
                    if abs(change) > 1_000_000:
                        clock_steps.append({"file": str(path.relative_to(session)),
                                            "monotonic_raw_ns": mono,
                                            "step_ns": change})
                previous = delta

    udp_app_p99 = None
    for key, value in group_results.items():
        if key.startswith("udp/"):
            candidate = value["kernel_to_app_ns"]["p99"]
            if candidate is not None:
                udp_app_p99 = max(udp_app_p99 or candidate, candidate)

    control_events: list[dict[str, object]] = []
    for path in sorted(session.rglob("control_events.csv")):
        with path.open(newline="") as stream:
            control_events.extend(csv.DictReader(stream))
    for path in sorted(session.rglob("control_events.jsonl")):
        for line in path.read_text(encoding="utf-8").splitlines():
            if line.strip():
                control_events.append(json.loads(line))
    control_summary: dict[str, object] = {}
    for action in ("latency", "sync"):
        events = [event for event in control_events if event.get("action") == action]
        durations = [
            float(event.get("syscall_after_realtime_ns",
                            event.get("after_ns", 0))) -
            float(event.get("syscall_before_realtime_ns",
                            event.get("before_ns", 0)))
            for event in events
            if (event.get("phase", "tx") == "tx" and
                (event.get("syscall_after_realtime_ns") or
                 event.get("after_ns")))
        ]
        tx_events = [event for event in events if event.get("phase", "tx") == "tx"]
        first_rx = [event for event in events if event.get("phase") == "first_rx"]
        entry: dict[str, object] = {
            "count": len(tx_events),
            "send_syscall_duration_ns": summary(durations),
            "kernel_tx_timestamp_count": sum(
                int(event.get("kernel_tx_realtime_ns", "0")) != 0
                for event in tx_events
            ),
            "command_staleness_ns": summary([
                float(event["command_staleness_ns"])
                for event in tx_events
                if float(event.get("command_staleness_ns", "0"))
            ]),
            "first_post_command_apparent_gap_ns": summary([
                float(event["first_apparent_gap_ns"])
                for event in first_rx
                if float(event.get("first_apparent_gap_ns", "0"))
            ]),
        }
        control_summary[action] = entry

    return {
        "schema_version": 2,
        "session": str(session),
        "packet_rows": len(rows),
        "groups": group_results,
        "host_clock_steps": clock_steps,
        "pcap": inspect_pcaps(session),
        "control_events": control_summary,
        "acceptance": {
            "udp_kernel_to_app_p99_under_1ms":
                udp_app_p99 is not None and udp_app_p99 < 1_000_000,
            "no_host_clock_step_over_1ms": not clock_steps,
            "all_decoded_frames_crc_valid":
                all(value["crc_failures"] == 0 for value in group_results.values()),
        },
    }


def format_ms(value: float | int | None) -> str:
    return "n/a" if value is None else f"{float(value) / 1e6:.6f}"


def write_report(result: dict[str, object], output: Path) -> None:
    lines = [
        "# Unitree L2 时间测量报告",
        "",
        "## 结论摘要",
        "",
        f"- 逐帧记录数：{result['packet_rows']}",
        f"- 检测到超过 1 ms 的主机时钟跳变：{len(result['host_clock_steps'])}",
        f"- UDP kernel→app P99 < 1 ms："
        f"{result['acceptance']['udp_kernel_to_app_p99_under_1ms']}",
        f"- 所有已解码帧 CRC 正确："
        f"{result['acceptance']['all_decoded_frames_crc_valid']}",
        "",
        "> `apparent gap = host kernel receive time - lidar event time`，"
        "其中仍包含设备处理和单程传输时间，不等同于纯时钟偏移。",
        "",
        "## 分组统计",
        "",
        "| 链路/帧型 | 帧数 | CRC失败 | 序号不连续 | 时钟分类 | "
        "device/host | host scale | kernel→app P99 ms |",
        "|---|---:|---:|---:|---|---:|---:|---:|",
    ]
    for key, value in result["groups"].items():
        model = value["clock_model"]
        slope = model["device_per_host"]
        scale = model["host_scale"]
        lines.append(
            f"| {key} | {value['frames']} | {value['crc_failures']} | "
            f"{value['sequence_discontinuities']} | {model['classification']} | "
            f"{'n/a' if slope is None else f'{slope:.9f}'} | "
            f"{'n/a' if scale is None else f'{scale:.9f}'} | "
            f"{format_ms(value['kernel_to_app_ns']['p99'])} |"
        )
    latency = result["control_events"]["latency"]
    sync = result["control_events"]["sync"]
    sync_stale = sync["command_staleness_ns"]["p50"]
    sync_first_gap = sync["first_post_command_apparent_gap_ns"]["p50"]
    lines.extend([
        "",
        "## 主动测量",
        "",
        f"- 延迟请求次数：{latency['count']}",
        f"- 时间同步次数：{sync['count']}",
        f"- 同步报文 kernel TX 相对编码时间 P50："
        f"{format_ms(sync_stale)} ms",
        f"- 同步后首个数据帧 apparent gap P50："
        f"{format_ms(sync_first_gap)} ms",
        "- `vendor_reported_delay` 保持厂商原始语义；在请求/响应字段"
        "尚未由抓包证明前，不把它自动称为单程延迟。",
        "",
        "## 解释边界",
        "",
        "- 本报告仅测量 UDP；不切换串口模式，也不依赖 usbmon。",
        "- UDP 时间戳来自 Linux 网络栈的软件时间戳；当前网卡没有 PHC。",
        "- 绝对 gap 仍包含雷达组包和一程传输时间，无法仅靠 UDP 完全分离。",
        "- 若报告存在主机时钟跳变，跨越该时刻的漂移结果无效。",
        "",
    ])
    output.write_text("\n".join(lines), encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("session", type=Path)
    parser.add_argument("--json", type=Path)
    parser.add_argument("--report", type=Path)
    args = parser.parse_args()
    result = analyze(args.session)
    json_path = args.json or args.session / "summary.json"
    report_path = args.report or args.session / "report.md"
    json_path.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n",
                         encoding="utf-8")
    write_report(result, report_path)
    print(json.dumps({"summary": str(json_path), "report": str(report_path)}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
