#!/usr/bin/env python3
"""Read-only direct-Brain USB cascade capture, or hardware-free CL1 replay.

Use normal controller lift buttons. Compatible firmware records automatically;
no autonomous routine or Brain-screen input is required. This program cannot
start motion, change configuration, or send serial commands. Firmware retains
only bounded recent chunks; keep USB connected to preserve a complete session.
"""
import argparse
import csv
import hashlib
import os
from pathlib import Path
import shutil
import sys
import queue
import tempfile
import threading
import time
import webbrowser

from cascade_characterization.capture import Collector, WireDecoder, write_text
import json

ROOT = Path(__file__).resolve().parents[1]


class DeviceLock:
    """Advisory ownership shared by collectors, including /dev/cu/tty aliases.

    The lock does not send commands or kill another process. pyserial's own
    exclusive option additionally detects other cooperating serial programs.
    """
    def __init__(self, info, directory=None):
        import fcntl
        serial_number = getattr(info, "serial_number", None)
        identity = (f"{getattr(info, 'vid', '')}:{getattr(info, 'pid', '')}:{serial_number}"
                    if serial_number else os.path.realpath(info.device).replace("/dev/cu.", "/dev/tty."))
        digest = hashlib.sha256(identity.encode()).hexdigest()[:24]
        path = Path(directory or tempfile.gettempdir()) / f"cascade-usb-{os.getuid()}-{digest}.lock"
        self.file = path.open("a+")
        try:
            fcntl.flock(self.file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            self.file.close()
            raise RuntimeError("another Cascade collector owns this Brain USB port")

    def close(self):
        # Keep the inode: unlinking lock files races with waiting processes.
        self.file.close()


class SerialReader:
    """Only drain USB and enqueue bounded byte chunks; no parsing or disk I/O.

    Bound storage to 8 MiB / 4096 chunks. If exhausted, keep draining the OS,
    count loss explicitly, and leave sequence gaps for decoder resynchronizing.
    """
    CHUNK_BYTES = 32768

    def __init__(self, port, capacity=4096, max_buffer_bytes=8 * 1024 * 1024):
        self.port, self.queue = port, queue.Queue(maxsize=capacity)
        self.max_buffer_bytes = max_buffer_bytes
        self.stop_event, self.lock = threading.Event(), threading.Lock()
        self.error, self.last_receive_unix_s = None, None
        self.received_bytes = self.dropped_bytes = self.overflows = self.queued_bytes = 0
        self.thread = threading.Thread(target=self._run, name="cascade-usb-reader", daemon=True)

    def start(self):
        self.thread.start()
        return self

    def _run(self):
        sequence = 0
        try:
            while not self.stop_event.is_set():
                data = self.port.read(-1)
                if not data:
                    self.stop_event.wait(.002)
                    continue
                received = time.time()
                with self.lock:
                    self.received_bytes += len(data)
                    self.last_receive_unix_s = received
                for offset in range(0, len(data), self.CHUNK_BYTES):
                    chunk = data[offset:offset + self.CHUNK_BYTES]
                    with self.lock:
                        try:
                            if self.queued_bytes + len(chunk) > self.max_buffer_bytes:
                                raise queue.Full
                            self.queue.put_nowait((sequence, received, chunk))
                            self.queued_bytes += len(chunk)
                        except queue.Full:
                            self.overflows += 1
                            self.dropped_bytes += len(chunk)
                    sequence += 1
        except Exception as error:
            with self.lock: self.error = str(error)

    def get_nowait(self):
        with self.lock:
            item = self.queue.get_nowait()
            self.queued_bytes -= len(item[2])
            return item

    def snapshot(self):
        with self.lock:
            return {key: getattr(self, key) for key in (
                "error", "last_receive_unix_s", "received_bytes", "dropped_bytes", "overflows", "queued_bytes")}

    def stop(self):
        self.stop_event.set()
        self.thread.join(timeout=.5)
        try: self.port.destroy()
        finally: self.thread.join(timeout=.5)
        if self.thread.is_alive():
            raise RuntimeError("USB reader did not stop; restart collector before reconnecting")


def capture_status(collector, state, message, port=None, transport=None):
    """Freshness is wall-clock receive time, not report regeneration time."""
    now, transport = time.time(), transport or {}
    last_receive = transport.get("last_receive_unix_s")
    last_sample = collector.last_new_sample_unix_s
    recent_error = collector.last_error_unix_s is not None and now - collector.last_error_unix_s < 5
    health = ("paused" if state == "paused" else "error" if state == "error" or recent_error
              else "waiting" if state != "connected" or last_sample is None
              else "stale" if now - last_sample > 2 else "ok")
    return dict(state=state, message=message, updated_unix_s=now, connected=state == "connected", port=port,
                health=health, last_receive_unix_s=last_receive,
                last_valid_record_unix_s=collector.last_valid_record_unix_s,
                last_new_sample_unix_s=last_sample,
                receive_age_s=None if last_receive is None else max(0, now - last_receive),
                sample_age_s=None if last_sample is None else max(0, now - last_sample),
                received_bytes=transport.get("received_bytes", 0), queued_bytes=transport.get("queued_bytes", 0),
                queue_overflows=collector.queue_overflows, dropped_bytes=collector.transport_dropped_bytes,
                invalid_frames=collector.bad, framing_errors=collector.framing_bad,
                recent_error=collector.last_error if recent_error else None,
                recent_error_unix_s=collector.last_error_unix_s)


def cobs_decode(encoded):
    """Minimal strict COBS decoder; replay needs only the Python standard library."""
    if not encoded or 0 in encoded:
        raise ValueError("invalid COBS packet")
    result, index = bytearray(), 0
    while index < len(encoded):
        code = encoded[index]
        index += 1
        if index + code - 1 > len(encoded): raise ValueError("truncated COBS packet")
        result.extend(encoded[index:index + code - 1])
        index += code - 1
        if code < 255 and index < len(encoded): result.append(0)
    return bytes(result)


def brain_ports(find_v5_ports, selected=None):
    # Installed PROS may return a Controller as its user-port fallback. Exclude
    # that explicitly: no system/FIFO/radio transport is used by this recorder.
    return [p for p in find_v5_ports("user")
            if "controller" not in (p.description or "").lower()
            and getattr(p, "pid", None) != 0x503
            and (selected is None or p.device == selected)]


def live_port_finder(find_ports, enumerate_ports):
    """PROS caches its port list for short CLI commands; a recorder must rescan."""
    def discover(kind):
        clear_cache = getattr(enumerate_ports, "cache_clear", None)
        if clear_cache is not None:
            clear_cache()
        return find_ports(kind)
    return discover


def pros_transport():
    try:
        from pros.serial.devices.vex import find_v5_ports
        from pros.serial.ports import DirectPort, list_all_comports
        return live_port_finder(find_v5_ports, list_all_comports), DirectPort
    except ImportError:
        executable = shutil.which("pros")
        if executable and not os.environ.get("CASCADE_COLLECTOR_REEXEC"):
            interpreter = Path(executable).read_text().splitlines()[0].removeprefix("#!").strip()
            if Path(interpreter).is_file():
                os.environ["CASCADE_COLLECTOR_REEXEC"] = "1"
                os.execv(interpreter, [interpreter, str(Path(__file__).resolve()), *sys.argv[1:]])
        raise SystemExit("Live capture needs the Python environment containing the installed PROS CLI. --replay works with standard Python and never opens serial hardware.")


def publish(collector, args, opened):
    for message in collector.export(): print(message, flush=True)
    if (collector.latest and collector.latest != opened and not args.no_browser
            and (args.replay or collector.runs[collector.latest].get("status") == "COMPLETE")):
        session, run = collector.latest
        webbrowser.open((collector.output / f"{session}--run-{run:06d}" / "report.html").as_uri())
        return collector.latest
    return opened


def live(args, collector):
    find_ports, DirectPort = pros_transport()
    port = reader = device_lock = None
    opened, next_export, next_status, state_message = False, 0, 0, None
    current_state, device = "waiting", None
    transport = {}
    next_sequence = 0
    counted_overflows = counted_dropped = 0
    print(f"READ-ONLY direct Brain USB capture: {collector.output}", flush=True)
    print("No motion/serial commands are sent. Create PAUSE here (or use --pause) to release USB for downloads; --resume resumes capture.", flush=True)
    def status(message=None, state=None):
        nonlocal state_message, current_state, next_status
        if state is not None: current_state = state
        if message is None: message = state_message or "Waiting for direct Brain USB."
        if message != state_message:
            print(message, flush=True)
            state_message = message
        write_text(collector.output / "status.json", json.dumps(
            capture_status(collector, current_state, message, device, transport)))
        next_status = time.monotonic() + .5

    def drain(limit=128):
        nonlocal next_sequence, transport, counted_overflows, counted_dropped
        if reader is None: return
        transport = reader.snapshot()
        if transport["overflows"] != counted_overflows:
            collector.transport_loss(transport["overflows"] - counted_overflows,
                                     transport["dropped_bytes"] - counted_dropped)
            counted_overflows, counted_dropped = transport["overflows"], transport["dropped_bytes"]
        # Append in batches, not one file open per serial packet. The reader
        # continues draining while this worker parses/writes/exports.
        with (collector.output / "received.cobs").open("ab") as stream:
            for _ in range(limit):
                try: sequence, received, data = reader.get_nowait()
                except queue.Empty: break
                if sequence != next_sequence: decoder.discard_partial()
                next_sequence = sequence + 1
                stream.write(data)
                before = decoder.errors
                for line in decoder.feed(data):
                    collector.ingest(line, received_unix_s=received)
                if decoder.errors != before: collector.framing_error(decoder.errors - before, received)

    def close():
        nonlocal port, reader, device_lock, transport
        if reader:
            reader.stop()
            drain(reader.queue.maxsize)
            transport = reader.snapshot()
            reader = None
        if port:
            try: port.destroy()
            except Exception: pass
            port = None
        if device_lock:
            device_lock.close()
            device_lock = None
    try:
        while True:
            if (collector.output / "PAUSE").exists():
                close()
                opened = publish(collector, args, opened)
                status("PAUSED: Brain USB released. Remove PAUSE or run --resume after downloading.", "paused")
                time.sleep(0.5)
                continue
            if port is None:
                try:
                    ports = brain_ports(find_ports, args.port)
                    if len(ports) != 1:
                        message = ("Connect the Brain directly by USB." if not ports else
                                   "Multiple Brain user ports found. Connect one Brain or select one with --port.")
                        status(message, "waiting")
                        time.sleep(1)
                        continue
                    device = ports[0].device
                    device_lock = DeviceLock(ports[0])
                    port = DirectPort(ports[0].device, timeout=0.1)
                    # PROS owns the serial instance. Supported pyserial POSIX
                    # backends use flock; failure means do not share this port.
                    serial = getattr(port, "serial", None)
                    if serial is not None and hasattr(serial, "exclusive"):
                        serial.exclusive = True
                    decoder = WireDecoder(cobs_decode)
                    next_sequence = counted_overflows = counted_dropped = 0
                    reader = SerialReader(port).start()
                    transport = reader.snapshot()
                    status(f"Connected read-only: {ports[0].device}. Awaiting CL1 records / cyclic backfill.", "connected")
                except Exception as error:
                    close()
                    status(f"USB unavailable/busy: {error}. Close other terminals or pause capture for download.", "error")
                    time.sleep(1)
                    continue
            try:
                drain()
                if transport.get("error"): raise OSError(transport["error"])
            except Exception as error:
                close()
                status(f"Link lost: {error}. Saved runs retained; reconnecting for cyclic backfill.", "disconnected")
            now = time.monotonic()
            if now >= next_export:
                opened = publish(collector, args, opened)
                next_export = now + 2
            if now >= next_status:
                if reader: transport = reader.snapshot()
                status()
            time.sleep(0.01)
    except KeyboardInterrupt:
        status("Capture stopped. Missing/unfinished chunks remain INCOMPLETE; saved files are retained.", "stopped")
    finally:
        close()
        publish(collector, args, opened)
        status()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / "logs/cascade-tests")
    parser.add_argument("--port", help="Select a discovered direct Brain USB user port")
    parser.add_argument("--replay", type=Path, help="Replay received.log or received.cobs without hardware")
    parser.add_argument("--no-browser", action="store_true", help="Do not automatically open reports (live opens after complete capture)")
    parser.add_argument("--source", choices=("robot", "simulated"), default="robot")
    parser.add_argument("--truth", type=Path, help="Synthetic truth CSV overlay (only with --source simulated --replay)")
    pause = parser.add_mutually_exclusive_group()
    pause.add_argument("--pause", action="store_true", help="Release a running collector's USB port for downloads")
    pause.add_argument("--resume", action="store_true", help="Resume a paused collector")
    args = parser.parse_args(argv)
    if args.truth and (args.source != "simulated" or not args.replay):
        parser.error("--truth requires --source simulated --replay")
    args.output.mkdir(parents=True, exist_ok=True)
    if args.pause:
        (args.output / "PAUSE").touch()
        print("Pause requested; wait for the live collector's PAUSED acknowledgement before downloading.")
        return
    if args.resume:
        (args.output / "PAUSE").unlink(missing_ok=True)
        print("Resume requested.")
        return
    truth = None
    if args.truth:
        with args.truth.open(newline="") as stream: truth = list(csv.DictReader(stream))
    collector = Collector(args.output, source=args.source, truth=truth)
    if args.replay:
        same_file = args.replay.resolve() == (collector.output / "received.log").resolve()
        if args.replay.suffix == ".cobs":
            decoder = WireDecoder(cobs_decode)
            with args.replay.open("rb") as stream:
                for chunk in iter(lambda: stream.read(65536), b""):
                    for line in decoder.feed(chunk): collector.ingest(line)
            collector.framing_bad += decoder.errors + int(bool(decoder.buffer) or any(decoder.pending.values()))
        else:
            with args.replay.open(encoding="utf-8", errors="replace") as stream:
                for line in stream: collector.ingest(line, preserve=not same_file)
        publish(collector, args, False)
        if collector.latest:
            session, run = collector.latest
            result = f"Latest report: {collector.output / f'{session}--run-{run:06d}' / 'report.html'}"
        else:
            result = "No validated CL1 run records were received; no run report created."
        print(f"Replay finished: {len(collector.runs)} run(s), {collector.bad} invalid frames. {result}")
        return
    live(args, collector)


if __name__ == "__main__":
    main()
