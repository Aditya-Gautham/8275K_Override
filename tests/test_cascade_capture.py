"""Hardware-free protocol, reconnect/backfill, CSV and report checks."""
import csv
from contextlib import redirect_stdout
from functools import lru_cache
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest import mock
import zlib

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from cascade_characterization.capture import Collector, WireDecoder, decode_frame, derive
from collect_cascade_test import brain_ports, capture_status, cobs_decode, DeviceLock, live, live_port_finder, SerialReader


def frame(record, kind, data, session="boot1", run=1):
    body = f"CL1|{session}|{run}|{record}|{kind}|" + json.dumps(data, separators=(",", ":"))
    return f"{body}|{zlib.crc32(body.encode()):08x}"


META = dict(schema=1, upper_in=30, bottom_in=3.8, expected_motor_ms=10,
            rotation_poll_ms=20, scale_in_per_deg=.1, sign=1)


def sample(t):
    return dict(t_ms=t, time_ms=t + 1000, height_in=t / 100, relative_deg=t / 10,
                phase="RAISE", reference_valid=True, rotation_valid=True,
                rotation_read=t % 20 == 0, rotation_read_ms=t + 1000)


def cobs_encode(data):
    result, block = bytearray(), bytearray()
    for byte in data:
        if byte == 0 or len(block) == 254:
            result.append(len(block) + 1)
            result.extend(block)
            full = len(block) == 254
            block.clear()
            if full and byte == 0:
                result.append(1)
            elif byte:
                block.append(byte)
        else:
            block.append(byte)
    result.append(len(block) + 1)
    result.extend(block)
    return bytes(result)


class CaptureTests(unittest.TestCase):
    def test_breakaway_result_keeps_signed_voltages_after_idle(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            c = Collector(root)
            c.ingest(frame(0, "META", META))
            c.ingest(frame(1, "SAMPLE", dict(sample(0), phase="BREAKAWAY_COMPLETE",
                                            target_in=36.5, breakaway_up_mv=3250,
                                            breakaway_down_mv=-750, breakaway_up_shaft_mv=1250)))
            c.ingest(frame(2, "SAMPLE", dict(sample(10), phase="MANUAL_IDLE")))
            c.export()
            info = json.loads((root / "latest" / "run.json").read_text())
            self.assertEqual(info["breakaway"]["phase"], "BREAKAWAY_COMPLETE")
            self.assertEqual(info["breakaway"]["breakaway_down_mv"], -750)
            self.assertEqual(info["breakaway"]["breakaway_up_shaft_mv"], 1250)

    def test_crc_and_schema(self):
        good = frame(0, "META", META)
        self.assertEqual(decode_frame(good)[0], "boot1")
        for bad in (good.replace('"schema":1', '"schema":2'), good[:-1] + ("0" if good[-1] != "0" else "1"),
                    frame(1, "END", dict(samples=2)), frame(1, "SAMPLE", dict(t_ms=float("inf"))),
                    frame(0, "META", META, session="../bad"), frame(1, "SAMPLE", dict(t_ms=-1))):
            with self.subTest(bad=bad), self.assertRaises(ValueError): decode_frame(bad)

    def test_dedup_gap_backfill_restart_and_csv_blanks(self):
        with tempfile.TemporaryDirectory() as d:
            c = Collector(d)
            records = [frame(0, "META", META), frame(1, "SAMPLE", sample(0)), frame(2, "SAMPLE", sample(10)),
                       frame(3, "SAMPLE", sample(20)), frame(4, "END", dict(samples=3, dropped=0, reason="COMPLETE"))]
            for line in [records[3], records[0], records[1], records[4], records[1]]: c.ingest(line)
            c.export()
            path = Path(json.loads((Path(d) / "latest.json").read_text())["directory"])
            info = json.loads((path / "run.json").read_text())
            self.assertEqual(info["missing_ids"], [2])
            self.assertEqual(info["status"], "INCOMPLETE")
            c = Collector(d)
            c.ingest(records[2]); c.export()
            info = json.loads((path / "run.json").read_text())
            self.assertEqual(info["status"], "COMPLETE")
            self.assertEqual(info["latest_sample"]["record_id"], 3)
            self.assertEqual(info["latest_sample"]["time_ms"], 1020)
            self.assertEqual(info["latest_sample"]["relative_deg"], 2)
            with (path / "samples.csv").open() as stream: rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), 3)
            self.assertEqual(rows[0]["height_velocity_raw_ips"], "")
            self.assertAlmostEqual(float(rows[1]["height_velocity_raw_ips"]), 10)
            with (path / "motors.csv").open() as stream: motors = list(csv.DictReader(stream))
            self.assertEqual(len(motors), 9)
            self.assertTrue(all(r["rpm"] == "" for r in motors))
            c.ingest(frame(1, "SAMPLE", dict(sample(0), height_in=99))); c.export()
            self.assertEqual(json.loads((path / "run.json").read_text())["conflicting_ids"], [1])

    def test_actual_dt_gap_invalid_reference_and_rotation_polls(self):
        rows = derive([(i + 1, sample(t)) for i, t in enumerate(range(0, 131, 10))], META)
        self.assertAlmostEqual(rows[10]["height_velocity_100ms_ips"], 10)
        self.assertAlmostEqual(rows[11]["height_acceleration_100ms_ips2"], 0)
        self.assertIsNone(rows[1]["shaft_velocity_dps"])
        self.assertAlmostEqual(rows[2]["shaft_velocity_dps"], 100)
        signed = derive([(1, sample(0)), (2, sample(20))], dict(META, sign=-1))
        self.assertAlmostEqual(signed[1]["shaft_height_proxy_velocity_ips"], 10)
        gapped = derive([(1, sample(0)), (2, sample(12)), (4, sample(22)), (5, sample(200))], META)
        self.assertAlmostEqual(gapped[1]["height_velocity_raw_ips"], 10)
        self.assertTrue(gapped[2]["gap_before"])
        self.assertIsNone(gapped[2]["height_velocity_raw_ips"])
        self.assertIsNone(gapped[3]["height_velocity_raw_ips"])
        invalid = derive([(1, sample(0)), (2, dict(sample(10), reference_valid=False)), (3, sample(20))], META)
        self.assertIsNone(invalid[1]["height_velocity_raw_ips"])
        self.assertIsNone(invalid[2]["height_velocity_raw_ips"])

    def test_session_run_separation_and_bad_crc_does_not_invent_data(self):
        with tempfile.TemporaryDirectory() as d:
            c = Collector(d)
            for session, run in (("boot1", 1), ("boot1", 2), ("boot2", 1)):
                c.ingest(frame(0, "META", META, session, run))
                c.ingest(frame(1, "END", dict(samples=0, dropped=0), session, run))
            c.ingest(frame(0, "META", META, "boot1", 1))
            # Late old-session backfill must not move latest behind a reboot.
            c.ingest(frame(0, "META", META, "boot1", 3))
            c.ingest("CL1|corrupted")
            c.export()
            self.assertEqual(len(c.runs), 4)
            self.assertEqual(c.latest, ("boot2", 1))
            self.assertEqual(c.bad, 1)
            self.assertTrue((Path(d) / "latest/report.html").is_file())

    def test_program_session_catalog_keeps_chunks_and_samples_separate(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            c = Collector(root)
            c.export()
            self.assertEqual(json.loads((root / "sessions.json").read_text()),
                             dict(latest_session=None, sessions=[]))
            for session, run, height in (("boot1", 1, 5), ("boot1", 2, 10), ("boot2", 1, 20)):
                c.ingest(frame(0, "META", dict(META, start_ms=(run - 1) * 30000), session, run))
                c.ingest(frame(1, "SAMPLE", dict(sample(0), height_in=height), session, run))
                c.ingest(frame(2, "END", dict(samples=1, dropped=0), session, run))
            c.export()
            catalog = json.loads((root / "sessions.json").read_text())
            self.assertEqual(catalog["latest_session"], "boot2")
            self.assertEqual([(s["id"], s["number"], s["source"]) for s in catalog["sessions"]],
                             [("boot1", 1, "robot"), ("boot2", 2, "robot")])
            first, second = catalog["sessions"]
            self.assertEqual([chunk["run"] for chunk in first["chunks"]], [1, 2])
            self.assertEqual([chunk["start_ms"] for chunk in first["chunks"]], [0, 30000])
            self.assertEqual([chunk["run"] for chunk in second["chunks"]], [1])
            for session in catalog["sessions"]:
                for chunk in session["chunks"]:
                    self.assertEqual(chunk["status"], "COMPLETE")
                    self.assertEqual(chunk["captured_samples"], 1)
                    self.assertEqual(chunk["expected_samples"], 1)
                    self.assertTrue(Path(chunk["report"]).is_file())
                    self.assertTrue(Path(chunk["directory"]).is_absolute())
            with (Path(second["chunks"][0]["directory"]) / "samples.csv").open() as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual([float(row["height_in"]) for row in rows], [20])

    def test_session_numbers_survive_replay_export_times_and_collector_restart(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            c = Collector(root)
            for session in ("boot1", "boot2"):
                c.ingest(frame(0, "META", META, session))
            c.export()
            # An older program's late chunk must remain under its old program
            # number and must not replace the current boot in the live view.
            c.ingest(frame(0, "META", META, "boot1", 3))
            c.export()
            old = root / "boot1--run-000001/records.json"
            os.utime(old, (2_000_000_000, 2_000_000_000))
            c = Collector(root)
            self.assertEqual(c.session_order, ["boot1", "boot2"])
            self.assertEqual(c.latest, ("boot2", 1))
            c.ingest(frame(0, "META", META, "boot1", 4))
            self.assertEqual(c.latest, ("boot2", 1))
            c.ingest(frame(0, "META", META, "boot3"))
            c.export()
            catalog = json.loads((root / "sessions.json").read_text())
            self.assertEqual(catalog["latest_session"], "boot3")
            self.assertEqual([(s["id"], s["number"]) for s in catalog["sessions"]],
                             [("boot1", 1), ("boot2", 2), ("boot3", 3)])
            self.assertEqual([chunk["run"] for chunk in catalog["sessions"][0]["chunks"]], [1, 3, 4])

    def test_wire_chunking_topics_and_recovery(self):
        wire = WireDecoder(cobs_decode)
        packet = cobs_encode(b"southello\nsecond") + b"\0"
        self.assertEqual(wire.feed(packet[:3]), [])
        self.assertEqual(wire.feed(packet[3:]), ["hello"])
        self.assertEqual(wire.feed(cobs_encode(b"serrerror\n") + b"\0"), ["error"])
        self.assertEqual(wire.feed(b"\x08bad\0" + cobs_encode(b"sout line\n") + b"\0"), [" line"])
        self.assertEqual(wire.errors, 1)

    def test_fragmented_long_packets_and_missing_newline_recovery(self):
        first = frame(1, "SAMPLE", dict(sample(0), extra="x" * 700))
        good = frame(2, "SAMPLE", sample(10))
        packet = cobs_encode(b"sout" + (first + "\n").encode()) + b"\0"
        wire, lines = WireDecoder(cobs_decode), []
        for i in range(0, len(packet), 7): lines += wire.feed(packet[i:i + 7])
        self.assertEqual(lines, [first])
        self.assertEqual(decode_frame(lines[0])[2], 1)
        # Preserve only the following intact record, never accept the damaged
        # prefix just because it contained a protocol marker.
        damaged = first[:100] + good + "\n"
        self.assertEqual(wire.feed(cobs_encode(b"sout" + damaged.encode()) + b"\0"), [good])
        self.assertEqual(wire.errors, 1)
        with tempfile.TemporaryDirectory() as d:
            c = Collector(d)
            for line in wire.feed(cobs_encode(b"sout" + (good[:-5] + "\n").encode()) + b"\0"):
                c.ingest(line)
            self.assertEqual(c.bad, 1)
            self.assertFalse(c.runs)

    def test_freshness_ignores_duplicates_old_backfill_and_saved_files(self):
        with tempfile.TemporaryDirectory() as d:
            c = Collector(d)
            c.ingest(frame(2, "SAMPLE", sample(10)), received_unix_s=100)
            c.ingest(frame(2, "SAMPLE", sample(10)), received_unix_s=101)
            c.ingest(frame(1, "SAMPLE", sample(0)), received_unix_s=102)
            self.assertEqual(c.last_new_sample_unix_s, 100)
            self.assertEqual(c.last_valid_record_unix_s, 102)
            c.ingest(frame(1, "SAMPLE", sample(0), "boot2"), received_unix_s=103)
            c.ingest(frame(3, "SAMPLE", sample(20)), received_unix_s=104)
            self.assertEqual(c.last_new_sample_unix_s, 103)
            with mock.patch("collect_cascade_test.time.time", return_value=106):
                state = capture_status(c, "connected", "Connected", transport={"last_receive_unix_s": 106})
            self.assertEqual(state["health"], "stale")
            self.assertEqual(state["receive_age_s"], 0)
            self.assertEqual(state["sample_age_s"], 3)
            c.transport_loss(2, 100)
            c.export()
            restored = Collector(d)
            self.assertIsNone(restored.last_new_sample_unix_s)
            self.assertEqual(restored.queue_overflows, 2)
            self.assertEqual(restored.transport_dropped_bytes, 100)

    def test_corrupt_record_does_not_dirty_every_saved_run(self):
        with tempfile.TemporaryDirectory() as d:
            c = Collector(d)
            for session in ("boot1", "boot2"):
                c.ingest(frame(0, "META", META, session))
            c.export()
            c.ingest("CL1|bad")
            self.assertFalse(c.runs[("boot1", 1)]["dirty"])
            self.assertTrue(c.runs[("boot2", 1)]["dirty"])

    def test_live_sample_progress_does_not_spam_console_announcements(self):
        with tempfile.TemporaryDirectory() as d:
            c = Collector(d)
            c.ingest(frame(0, "META", META))
            c.ingest(frame(1, "SAMPLE", sample(0)))
            self.assertEqual(len(c.export()), 1)
            for i in range(2, 6):
                c.ingest(frame(i, "SAMPLE", sample((i - 1) * 10)))
                self.assertEqual(c.export(), [])
            c.ingest(frame(6, "END", dict(samples=5, dropped=0, reason="COMPLETE")))
            self.assertEqual(len(c.export()), 1)
            self.assertEqual(c.export(), [])

    def test_reader_drains_while_exporter_sleeps(self):
        # The consumer/exporter deliberately does no work for 80 ms; producer
        # reads must continue independently and preserve the byte order.
        class Port:
            def __init__(self): self.index, self.destroyed = 0, False
            def read(self, count):
                if self.index >= 30: return b""
                time.sleep(.001)
                self.index += 1
                return bytes([self.index]) * 5
            def destroy(self): self.destroyed = True
        port = Port()
        reader = SerialReader(port, capacity=64).start()
        try:
            time.sleep(.08)
            self.assertEqual(port.index, 30)
            self.assertEqual(reader.snapshot()["received_bytes"], 150)
            self.assertEqual(reader.snapshot()["overflows"], 0)
            items = [reader.get_nowait() for _ in range(30)]
            self.assertEqual([item[0] for item in items], list(range(30)))
            self.assertEqual(b"".join(item[2] for item in items), b"".join(bytes([i]) * 5 for i in range(1, 31)))
        finally: reader.stop()
        self.assertTrue(port.destroyed)

    def test_reader_overflow_is_bounded_and_explicit(self):
        class Port:
            count = 0
            def read(self, count):
                self.count += 1
                return b"abc" if self.count <= 20 else b""
            def destroy(self): pass
        reader = SerialReader(Port(), capacity=2).start()
        try:
            time.sleep(.03)
            stats = reader.snapshot()
            self.assertEqual(stats["received_bytes"], 60)
            self.assertEqual(stats["queued_bytes"], 6)
            self.assertEqual(stats["dropped_bytes"], 54)
            self.assertEqual(stats["overflows"], 18)
        finally: reader.stop()

    def test_reader_byte_budget_and_error_reporting(self):
        class Port:
            count = 0
            def read(self, count):
                self.count += 1
                if self.count <= 2: return b"abc"
                raise OSError("unplugged")
            def destroy(self): pass
        reader = SerialReader(Port(), capacity=100, max_buffer_bytes=4).start()
        try:
            time.sleep(.02)
            stats = reader.snapshot()
            self.assertEqual(stats["queued_bytes"], 3)
            self.assertEqual(stats["dropped_bytes"], 3)
            self.assertEqual(stats["error"], "unplugged")
        finally: reader.stop()

    def test_live_loop_preserves_fragments_during_slow_publish(self):
        with tempfile.TemporaryDirectory() as d:
            c = Collector(d)
            lines = [frame(0, "META", META)] + [frame(i + 1, "SAMPLE", sample(i * 10)) for i in range(20)]
            lines += [frame(21, "END", dict(samples=20, dropped=0))]
            wire = b"".join(cobs_encode(b"sout" + (line + "\n").encode()) + b"\0" for line in lines)
            publishing = threading.Event()
            class Port:
                offset = 0
                destroyed = False
                def read(self, count):
                    if not publishing.is_set(): return b""
                    if self.offset < len(wire):
                        data = wire[self.offset:self.offset + 31]
                        self.offset += len(data)
                        return data
                    (Path(d) / "PAUSE").touch()
                    return b""
                def destroy(self): self.destroyed = True
            port = Port()
            info = SimpleNamespace(description="Brain", pid=0x501, device="fake-slow-export")
            args = SimpleNamespace(port=None, no_browser=True, replay=None)
            original_sleep = time.sleep
            def publish(collector, args, opened):
                publishing.set()
                original_sleep(.06)  # USB must drain while exporter is blocked.
                collector.export()
                return opened
            def sleep(seconds):
                if seconds == .5: raise KeyboardInterrupt()
                original_sleep(seconds)
            with mock.patch("collect_cascade_test.pros_transport", return_value=(lambda _: [info], lambda *a, **k: port)), \
                    mock.patch("collect_cascade_test.publish", side_effect=publish), \
                    mock.patch("collect_cascade_test.time.sleep", side_effect=sleep), redirect_stdout(io.StringIO()):
                live(args, c)
            self.assertTrue(port.destroyed)
            self.assertEqual(len(c.runs[("boot1", 1)]["records"]), 22)
            self.assertEqual(c.bad + c.framing_bad + c.queue_overflows, 0)
            self.assertEqual((Path(d) / "received.cobs").read_bytes(), wire)
            state = json.loads((Path(d) / "status.json").read_text())
            self.assertEqual(state["state"], "stopped")
            self.assertIsNotNone(state["last_new_sample_unix_s"])

    def test_exclusive_device_lock_handles_cu_tty_aliases(self):
        with tempfile.TemporaryDirectory() as d:
            first = DeviceLock(SimpleNamespace(device="/dev/cu.fake"), d)
            try:
                with self.assertRaisesRegex(RuntimeError, "another Cascade collector"):
                    DeviceLock(SimpleNamespace(device="/dev/tty.fake"), d)
            finally: first.close()
            another = DeviceLock(SimpleNamespace(device="/dev/tty.fake"), d)
            another.close()

    def test_direct_brain_filter_excludes_controller_fallback(self):
        brain = SimpleNamespace(description="V5 Brain User", pid=0x501, device="brain")
        controller = SimpleNamespace(description="V5 Controller", pid=0x503, device="controller")
        self.assertEqual(brain_ports(lambda _: [brain, controller]), [brain])
        self.assertEqual(brain_ports(lambda _: [controller]), [])
        self.assertEqual(brain_ports(lambda _: [brain], "controller"), [])

    def test_hotplug_invalidates_pros_port_cache(self):
        inventory = []

        @lru_cache()
        def list_all_comports():
            return tuple(inventory)

        def pros_find(kind):
            self.assertEqual(kind, "user")
            return list_all_comports()

        find = live_port_finder(pros_find, list_all_comports)
        brain = SimpleNamespace(description="V5 Brain", pid=0x501, device="/dev/cu.usbmodem103")
        self.assertEqual(brain_ports(find), [])
        inventory.append(brain)
        self.assertEqual(pros_find("user"), ()) # Reproduce starting Scope before plugging in.
        self.assertEqual(brain_ports(find), [brain])
        inventory.clear()
        self.assertEqual(brain_ports(find), [])
        brain.device = "/dev/cu.usbmodem113"
        inventory.append(brain)
        self.assertEqual(brain_ports(find, "/dev/cu.usbmodem113"), [brain])

    def test_pause_closes_port_without_a_write_api(self):
        with tempfile.TemporaryDirectory() as d:
            collector = Collector(d)
            class ReadOnlyPort:
                destroyed = False
                def read(self, count):
                    self.count = count
                    (Path(d) / "PAUSE").touch()
                    return b""
                def destroy(self): self.destroyed = True
            port = ReadOnlyPort()
            info = SimpleNamespace(description="Brain", pid=0x501, device="fake")
            args = SimpleNamespace(port=None, no_browser=True, replay=None)
            def sleep(seconds):
                if seconds == .5: raise KeyboardInterrupt()
            with mock.patch("collect_cascade_test.pros_transport", return_value=(lambda _: [info], lambda *a, **k: port)), mock.patch("collect_cascade_test.time.sleep", side_effect=sleep), redirect_stdout(io.StringIO()) as stdout:
                live(args, collector)
            self.assertTrue(port.destroyed)
            self.assertEqual(port.count, -1)
            self.assertIn("PAUSED", stdout.getvalue())
            self.assertIn("Capture stopped", json.loads((Path(d) / "status.json").read_text())["message"])

    def test_motor_timestamps_and_drop_status(self):
        with tempfile.TemporaryDirectory() as d:
            c = Collector(d)
            c.ingest(frame(0, "META", META))
            c.ingest(frame(1, "SAMPLE", dict(sample(0), command_write_us=[10, 11, 12],
                                           motor_read_start_us=[13, 14, 15], motor_stamp_ms=[100, 101, 102])))
            c.ingest(frame(2, "END", dict(samples=1, dropped=1)))
            c.export()
            with (Path(d) / "latest/motors.csv").open() as stream: motors = list(csv.DictReader(stream))
            self.assertEqual([m["stamp_ms"] for m in motors], ["100", "101", "102"])
            self.assertEqual(motors[1]["command_write_us"], "11")
            self.assertEqual(motors[2]["motor_read_start_us"], "15")
            self.assertEqual(json.loads((Path(d) / "latest/run.json").read_text())["status"], "INCOMPLETE")

    def test_offline_cli_and_safe_report(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            source = d / "input.log"
            source.write_text("\n".join([frame(0, "META", dict(META, firmware="</script><bad>", simulation=True)),
                                         frame(1, "SAMPLE", sample(0)), frame(2, "END", dict(samples=1, dropped=0))]))
            result = subprocess.run([sys.executable, str(ROOT / "tools/collect_cascade_test.py"), "--replay", str(source),
                                     "--output", str(d / "out"), "--no-browser"], capture_output=True, text=True, timeout=10, check=True)
            self.assertIn("COMPLETE", result.stdout)
            report = (d / "out/latest/report.html").read_text()
            self.assertNotIn("</script><bad>", report)
            self.assertIn("Not synchronized", report)
            self.assertEqual(json.loads((d / "out/latest/run.json").read_text())["source"], "simulated")
            self.assertNotIn("https://", report)
            self.assertIn("old calibration", report)
            self.assertIn("logged command timestamp", report)
            self.assertIn("<details><summary>Phase markers and capture metadata</summary>", report)


if __name__ == "__main__": unittest.main()
