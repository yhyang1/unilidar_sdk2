#!/usr/bin/env python3
"""Run the UDP-only Unitree L2 clock experiment."""

from __future__ import annotations

import argparse
import datetime as dt
import json
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path


def run(command: list[str], *, check: bool = True,
        output: Path | None = None) -> subprocess.CompletedProcess[str]:
    result = subprocess.run(command, text=True, capture_output=True)
    if output:
        with output.open("a", encoding="utf-8") as stream:
            stream.write("$ " + " ".join(command) + "\n")
            stream.write(result.stdout)
            stream.write(result.stderr)
    if check and result.returncode:
        raise RuntimeError(
            f"command failed ({result.returncode}): {' '.join(command)}\n"
            f"{result.stderr.strip()}"
        )
    return result


class UdpExperiment:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        stamp = dt.datetime.now().strftime("%Y%m%d-%H%M%S")
        self.session = args.output / f"{stamp}-lidar-udp-time"
        self.session.mkdir(parents=True)
        self.log = self.session / "experiment.log"

    def common(self) -> list[str]:
        return [
            str(self.args.probe),
            "--transport", "udp",
            "--lidar-ip", self.args.lidar_ip,
            "--local-ip", self.args.local_ip,
            "--lidar-port", str(self.args.lidar_port),
            "--local-port", str(self.args.local_port),
        ]

    def preflight(self) -> None:
        if not self.args.probe.is_file():
            raise RuntimeError(f"probe not found: {self.args.probe}")
        if shutil.disk_usage(self.session).free < self.args.minimum_free_gib * 2**30:
            raise RuntimeError("insufficient output disk space")
        sockets = run(["ss", "-H", "-u", "-l", "-n"], check=False)
        if f":{self.args.local_port} " in sockets.stdout:
            raise RuntimeError(f"UDP port {self.args.local_port} is already in use")
        sync_marker = Path("/run/systemd/timesync/synchronized")
        if not sync_marker.exists() and not self.args.allow_unsynchronized_host_clock:
            raise RuntimeError(
                "host UTC synchronization is not confirmed; use "
                "--allow-unsynchronized-host-clock for relative-rate testing"
            )
        if not self.args.skip_pcap and shutil.which("tcpdump") is None:
            raise RuntimeError("tcpdump is required unless --skip-pcap is set")

        evidence: dict[str, object] = {
            "schema_version": 2,
            "measurement_boundary": "udp_only",
            "systemd_timesync_marker": sync_marker.exists(),
            "disk_free_bytes": shutil.disk_usage(self.session).free,
            "udp_sockets": sockets.stdout,
        }
        commands = {
            "kernel": ["uname", "-a"],
            "network_timestamping": ["ethtool", "-T", self.args.interface],
            "network_link": ["ethtool", self.args.interface],
            "addresses": ["ip", "-brief", "addr"],
            "ping": [
                "ping", "-I", self.args.interface, "-c", "100", "-i", "0.02",
                "-W", "1", self.args.lidar_ip,
            ],
            "git_revision": ["git", "rev-parse", "HEAD"],
        }
        for name, command in commands.items():
            result = run(command, check=False)
            evidence[name] = {
                "returncode": result.returncode,
                "stdout": result.stdout,
                "stderr": result.stderr,
            }
        (self.session / "preflight.json").write_text(
            json.dumps(evidence, indent=2) + "\n", encoding="utf-8"
        )
        inspect = run(
            [str(self.args.probe), "inspect", *self.common()[1:],
             "--duration", "5"],
            output=self.log,
        )
        if '"frames":0' in inspect.stdout:
            raise RuntimeError("no valid UDP frames from LiDAR")

    def start_pcap(self, name: str) -> subprocess.Popen[str] | None:
        if self.args.skip_pcap:
            return None
        process = subprocess.Popen(
            [
                "tcpdump", "-i", self.args.interface, "-s", "0", "-U", "-n",
                "--time-stamp-precision", "nano",
                "-w", str(self.session / f"{name}.pcap"),
                "host", self.args.lidar_ip, "and", "udp",
            ],
            stdout=subprocess.DEVNULL,
            stderr=(self.session / "tcpdump.log").open("a", encoding="utf-8"),
            text=True,
        )
        time.sleep(1)
        if process.poll() is not None:
            raise RuntimeError("tcpdump failed to start")
        return process

    @staticmethod
    def stop_pcap(process: subprocess.Popen[str] | None) -> None:
        if process is None or process.poll() is not None:
            return
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.terminate()
            process.wait(timeout=5)

    def capture(self, name: str, duration: int,
                extra: list[str] | None = None) -> None:
        pcap = self.start_pcap(name)
        try:
            run(
                [
                    str(self.args.probe), "capture", *self.common()[1:],
                    "--duration", str(duration),
                    "--output", str(self.session / name),
                    *(extra or []),
                ],
                output=self.log,
            )
        finally:
            self.stop_pcap(pcap)

    def execute(self) -> None:
        self.preflight()
        self.capture("baseline", self.args.baseline_seconds)

        sync_times = [
            2 + index * self.args.sync_interval
            for index in range(self.args.sync_trials)
        ]
        self.capture(
            "sync_repeatability",
            sync_times[-1] + self.args.sync_observation_seconds,
            [
                "--sync-at", ",".join(str(value) for value in sync_times),
                "--allow-device-time-change",
            ],
        )

        latency_times = [
            2 + index * self.args.latency_interval
            for index in range(self.args.latency_trials)
        ]
        self.capture(
            "latency",
            latency_times[-1] + 2,
            ["--latency-at", ",".join(str(value) for value in latency_times)],
        )

        self.capture(
            "drift",
            self.args.drift_seconds + 2,
            ["--sync-at", "2", "--allow-device-time-change"],
        )
        run(
            [sys.executable, str(self.args.analyzer), str(self.session)],
            output=self.log,
        )
        print(self.session)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--probe", type=Path, required=True)
    parser.add_argument(
        "--analyzer", type=Path,
        default=Path(__file__).with_name("analyze.py"),
    )
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--interface", default="enP8p1s0")
    parser.add_argument("--lidar-ip", default="192.168.1.62")
    parser.add_argument("--local-ip", default="192.168.1.2")
    parser.add_argument("--lidar-port", type=int, default=6101)
    parser.add_argument("--local-port", type=int, default=6201)
    parser.add_argument("--baseline-seconds", type=int, default=60)
    parser.add_argument("--sync-trials", type=int, default=5)
    parser.add_argument("--sync-interval", type=int, default=12)
    parser.add_argument("--sync-observation-seconds", type=int, default=10)
    parser.add_argument("--latency-trials", type=int, default=20)
    parser.add_argument("--latency-interval", type=int, default=1)
    parser.add_argument("--drift-seconds", type=int, default=1800)
    parser.add_argument("--minimum-free-gib", type=float, default=1.0)
    parser.add_argument("--skip-pcap", action="store_true")
    parser.add_argument("--allow-unsynchronized-host-clock", action="store_true")
    parser.add_argument("--execute", action="store_true")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if not args.execute:
        print(json.dumps({
            "measurement_boundary": "udp_only",
            "device_time_will_change": True,
            "device_mode_will_change": False,
            "baseline_seconds": args.baseline_seconds,
            "sync_trials": args.sync_trials,
            "latency_trials": args.latency_trials,
            "drift_seconds": args.drift_seconds,
        }, indent=2))
        return 0
    UdpExperiment(args).execute()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
