#!/usr/bin/env python3

import importlib.util
import csv
import struct
import tempfile
import unittest
from pathlib import Path


MODULE_PATH = Path(__file__).parents[1] / "analyze.py"
SPEC = importlib.util.spec_from_file_location("lidar_analyze", MODULE_PATH)
ANALYZE = importlib.util.module_from_spec(SPEC)
assert SPEC.loader
SPEC.loader.exec_module(ANALYZE)


class AnalyzeTests(unittest.TestCase):
    @staticmethod
    def time_sync_frame():
        frame = bytearray(32)
        frame[:4] = ANALYZE.MAGIC
        frame[4:8] = (106).to_bytes(4, "little")
        frame[8:12] = (32).to_bytes(4, "little")
        frame[20:24] = ANALYZE.crc32_ieee(frame[12:20]).to_bytes(4, "little")
        frame[-2:] = b"\x00\xff"
        return bytes(frame)

    @staticmethod
    def write_pcap(path, linktype, packets):
        with path.open("wb") as stream:
            stream.write(struct.pack("<IHHIIII", 0xA1B2C3D4, 2, 4, 0, 0,
                                     65535, linktype))
            for packet in packets:
                stream.write(struct.pack("<IIII", 1, 2, len(packet), len(packet)))
                stream.write(packet)

    def test_percentiles_and_summary(self):
        values = [1.0, 2.0, 3.0, 4.0, 5.0]
        self.assertEqual(ANALYZE.percentile(values, 0.5), 3.0)
        result = ANALYZE.summary(values)
        self.assertEqual(result["count"], 5)
        self.assertEqual(result["min"], 1.0)
        self.assertEqual(result["mad"], 1.0)

    def test_frame_stream_fragmentation(self):
        frame = self.time_sync_frame()
        decoder = ANALYZE.FrameStream()
        self.assertEqual(list(decoder.append(b"noise" + frame[:10])), [])
        decoded = list(decoder.append(frame[10:]))
        self.assertEqual(decoded, [frame])
        self.assertEqual(decoder.discarded, 5)

    def test_udp_and_usb_pcaps(self):
        frame = self.time_sync_frame()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            ip_length = 20 + 8 + len(frame)
            ethernet = b"\x00" * 12 + b"\x08\x00"
            ipv4 = bytearray(20)
            ipv4[0] = 0x45
            ipv4[2:4] = ip_length.to_bytes(2, "big")
            ipv4[9] = 17
            udp = struct.pack("!HHHH", 6101, 6201, 8 + len(frame), 0)
            self.write_pcap(root / "udp.pcap", ANALYZE.DLT_EN10MB,
                            [ethernet + ipv4 + udp + frame])

            usb_header = bytearray(64)
            usb_header[8] = ord("C")
            usb_header[10] = 0x81
            usb_header[11] = 6
            usb_header[15] = 0
            usb_header[36:40] = len(frame).to_bytes(4, "little")
            self.write_pcap(root / "usb.pcap",
                            ANALYZE.DLT_USB_LINUX_MMAPPED,
                            [usb_header + frame])

            result = ANALYZE.inspect_pcaps(root)
            self.assertEqual(result["udp.pcap"]["frames"], 1)
            self.assertEqual(result["usb.pcap"]["frames"], 1)
            self.assertEqual(result["udp.pcap"]["crc_ok"], 1)
            self.assertEqual(result["usb.pcap"]["crc_ok"], 1)

    def test_empty_session(self):
        with tempfile.TemporaryDirectory() as directory:
            result = ANALYZE.analyze(Path(directory))
            self.assertEqual(result["packet_rows"], 0)
            self.assertTrue(result["acceptance"]["no_host_clock_step_over_1ms"])

    def test_sequence_wrap_and_half_rate_clock(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            fieldnames = [
                "transport", "packet_name", "sequence", "device_time_ns",
                "kernel_rx_monotonic_raw_ns", "receive_reference_realtime_ns",
                "kernel_rx_realtime_ns", "kernel_to_app_ns",
                "apparent_gap_ns", "last_point_time_ns", "scan_end_time_ns",
                "crc_ok", "sync_generation",
            ]
            with (root / "packets.csv").open("w", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=fieldnames)
                writer.writeheader()
                for index in range(16):
                    sequence = (1022 + index) % 1024
                    host = 10_000_000_000 + index * 4_000_000
                    device = 2_000_000_000 + index * 2_000_000
                    writer.writerow({
                        "transport": "udp", "packet_name": "imu",
                        "sequence": sequence, "device_time_ns": device,
                        "kernel_rx_monotonic_raw_ns": host,
                        "receive_reference_realtime_ns": host,
                        "kernel_rx_realtime_ns": host,
                        "kernel_to_app_ns": 20_000,
                        "apparent_gap_ns": host - device,
                        "last_point_time_ns": 0, "scan_end_time_ns": device,
                        "crc_ok": 1, "sync_generation": 0,
                    })
            result = ANALYZE.analyze(root)
            group = result["groups"]["udp/imu"]
            self.assertEqual(group["sequence_discontinuities"], 0)
            self.assertEqual(group["clock_model"]["classification"],
                             "HALF_RATE_CLOCK")
            self.assertAlmostEqual(group["clock_model"]["device_per_host"],
                                   0.5, places=9)
            self.assertAlmostEqual(group["clock_model"]["host_scale"],
                                   2.0, places=9)


if __name__ == "__main__":
    unittest.main()
