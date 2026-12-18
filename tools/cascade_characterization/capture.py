"""Validated CL1 capture and exports. No hardware or third-party imports here."""
import csv
import json
import math
from pathlib import Path
import re
import time
import zlib


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def decode_frame(line):
    if len(line) > 65536:
        raise ValueError("oversized record")
    body, crc = line.rstrip("\r\n").rsplit("|", 1)
    if not re.fullmatch(r"[0-9a-fA-F]{8}", crc) or zlib.crc32(body.encode()) != int(crc, 16):
        raise ValueError("CRC32 mismatch")
    marker, session, run, record, kind, payload = body.split("|", 5)
    if marker != "CL1" or not re.fullmatch(r"[A-Za-z0-9_-]{1,64}", session):
        raise ValueError("bad protocol/session")
    run, record = int(run), int(record)
    if run < 1 or not 0 <= record <= 100001 or kind not in {"META", "SAMPLE", "END"}:
        raise ValueError("bad record identity")
    def reject(value):
        raise ValueError("nonfinite JSON")
    data = json.loads(payload, parse_constant=reject)
    def check(value):
        if isinstance(value, float) and not math.isfinite(value):
            raise ValueError("nonfinite JSON")
        if isinstance(value, dict):
            for item in value.values(): check(item)
        if isinstance(value, list):
            for item in value: check(item)
    check(data)
    if not isinstance(data, dict):
        raise ValueError("payload must be an object")
    if kind == "META" and (record != 0 or data.get("schema") != 1):
        raise ValueError("bad metadata")
    if kind != "META" and record == 0:
        raise ValueError("zero data record")
    if kind == "SAMPLE" and (not finite(data.get("t_ms")) or data["t_ms"] < 0):
        raise ValueError("bad elapsed time")
    if kind == "END" and (type(data.get("samples")) is not int or not 0 <= data["samples"] <= 100000 or record != data["samples"] + 1):
        raise ValueError("bad end count/id")
    return session, run, record, kind, data


def write_text(path, value):
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(value, encoding="utf-8")
    temporary.replace(path)


def write_csv(path, rows, fields):
    fields = list(dict.fromkeys(fields + [key for row in rows for key in row]))
    temporary = path.with_suffix(".csv.tmp")
    with temporary.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fields)
        writer.writeheader()
        writer.writerows(rows)
    temporary.replace(path)


def derive(samples, metadata):
    """Use actual dt; reset all derivative windows across missing IDs/time gaps."""
    output, history = [], []
    previous = None
    expected = metadata.get("expected_motor_ms", 10)
    gap_ms = max(1, expected) * 2.5 if finite(expected) else 25
    scalar_keys = ("t_ms time_ms phase target_in height_in speed_ips raw_deg relative_deg "
                   "command_mv rotation_valid rotation_read rotation_read_ms diag_ms "
                   "reference_valid controller_stage controller_phase").split()
    derivative_keys = ("dt_ms height_velocity_raw_ips height_velocity_100ms_ips "
                       "height_acceleration_raw_ips2 height_acceleration_100ms_ips2 "
                       "shaft_velocity_dps shaft_height_proxy_velocity_ips").split()
    shaft_previous = None
    for record, sample in sorted(samples):
        row = dict.fromkeys(scalar_keys + derivative_keys)
        row.update({key: value for key, value in sample.items() if not isinstance(value, (list, dict))})
        row.update(record_id=record, elapsed_s=sample["t_ms"] / 1000, gap_before=True)
        dt = sample["t_ms"] - previous["t_ms"] if previous else None
        continuous = previous is not None and record == previous["record_id"] + 1 and 0 < dt <= gap_ms
        row["gap_before"] = not continuous
        if not continuous:
            history, shaft_previous = [], None
        valid = finite(row["height_in"]) and row["reference_valid"] in (True, 1)
        if not valid:
            history = []
        if continuous:
            row["dt_ms"] = dt
            if valid and history and finite(previous["height_in"]):
                row["height_velocity_raw_ips"] = (row["height_in"] - previous["height_in"]) * 1000 / dt
                if finite(previous["height_velocity_raw_ips"]):
                    row["height_acceleration_raw_ips2"] = (row["height_velocity_raw_ips"] - previous["height_velocity_raw_ips"]) * 1000 / dt
        if valid:
            history.append(row)
            while len(history) > 1 and row["t_ms"] - history[1]["t_ms"] >= 100:
                history.pop(0)
            old = history[0]
            if row["t_ms"] - old["t_ms"] >= 100:
                row["height_velocity_100ms_ips"] = (row["height_in"] - old["height_in"]) * 1000 / (row["t_ms"] - old["t_ms"])
                if continuous and finite(previous["height_velocity_100ms_ips"]):
                    row["height_acceleration_100ms_ips2"] = (row["height_velocity_100ms_ips"] - previous["height_velocity_100ms_ips"]) * 1000 / dt
        # rotation_read is a software poll flag, NOT proof of a fresh native sensor packet.
        if row["rotation_valid"] not in (True, 1):
            shaft_previous = None
        elif row["rotation_read"] in (True, 1) and finite(row["relative_deg"]) and finite(row["rotation_read_ms"]):
            if shaft_previous:
                shaft_dt = row["rotation_read_ms"] - shaft_previous["rotation_read_ms"]
                poll_ms = metadata.get("rotation_poll_ms", 20)
                if 0 < shaft_dt <= (poll_ms if finite(poll_ms) else 20) * 2.5:
                    row["shaft_velocity_dps"] = (row["relative_deg"] - shaft_previous["relative_deg"]) * 1000 / shaft_dt
                    # relative_deg is already sign-corrected by firmware.
                    scale = metadata.get("scale_in_per_deg")
                    if finite(scale):
                        row["shaft_height_proxy_velocity_ips"] = row["shaft_velocity_dps"] * scale
            shaft_previous = row
        previous = row
        output.append(row)
    return output


class Collector:
    def __init__(self, output, source="robot", truth=None):
        self.output = Path(output).resolve()
        self.output.mkdir(parents=True, exist_ok=True)
        self.source, self.truth = source, truth or []
        self.runs, self.latest, self.bad, self.framing_bad = {}, None, 0, 0
        # Runtime freshness must never be restored from files or advanced by
        # duplicate cyclic backfill. A loaded recording is not a live sensor.
        self.last_valid_record_unix_s = self.last_new_sample_unix_s = None
        self.last_error_unix_s, self.last_error = None, None
        self.queue_overflows = self.transport_dropped_bytes = 0
        self.session_order = [] # First-observed program boots, not chunk export times.
        for path in sorted(self.output.glob("*/records.json"), key=lambda p: p.stat().st_mtime):
            if path.parent.name == "latest": continue
            try:
                value = json.loads(path.read_text())
                key = (value["session"], value["run"])
                self.runs[key] = {"records": {int(k): v for k, v in value["records"].items()}, "conflicts": value.get("conflicts", []), "source": value.get("source", source), "dirty": True}
                if key[0] not in self.session_order: self.session_order.append(key[0])
                self.latest = key
            except (OSError, ValueError, KeyError): pass
        try:
            stats = json.loads((self.output / "capture.json").read_text())
            self.bad, self.framing_bad = stats["invalid_frames"], stats["framing_errors"]
            self.queue_overflows = stats.get("queue_overflows", 0)
            self.transport_dropped_bytes = stats.get("transport_dropped_bytes", 0)
            saved_latest = tuple(stats["latest"]) if stats.get("latest") else None
            if saved_latest in self.runs: self.latest = saved_latest
            saved_order = stats.get("session_order", [])
            if isinstance(saved_order, list):
                # Backfill rewrites older chunk files. Persist ordering separately
                # so those writes cannot rename/reorder program runs on restart.
                ordered = []
                for session in saved_order + self.session_order:
                    if isinstance(session, str) and session in self.session_order and session not in ordered:
                        ordered.append(session)
                self.session_order = ordered
        except (OSError, ValueError, KeyError): pass

    def note_error(self, message, when=None):
        self.last_error, self.last_error_unix_s = message, time.time() if when is None else when
        # Historical runs need not be regenerated for an unrelated current
        # receive error. Capture totals are persisted separately below.
        if self.latest in self.runs: self.runs[self.latest]["dirty"] = True

    def framing_error(self, count=1, when=None):
        self.framing_bad += count
        self.note_error("Corrupted framing discarded; awaiting intact records/backfill", when)

    def transport_loss(self, chunks, byte_count):
        self.queue_overflows += chunks
        self.transport_dropped_bytes += byte_count
        self.note_error("Receive queue overflow; missing bytes require firmware backfill")

    def ingest(self, line, preserve=True, received_unix_s=None):
        if preserve:
            with (self.output / "received.log").open("a", encoding="utf-8") as stream:
                stream.write(line.rstrip("\r\n") + "\n")
        start = line.find("CL1|")
        if start < 0: return
        try:
            session, run, record, kind, data = decode_frame(line[start:])
        except (ValueError, TypeError, KeyError):
            self.bad += 1
            self.note_error("CRC/schema-invalid record discarded; awaiting intact backfill", received_unix_s)
            return
        received_unix_s = time.time() if received_unix_s is None else received_unix_s
        self.last_valid_record_unix_s = received_unix_s
        key = (session, run)
        new_session = session not in self.session_order
        if new_session: self.session_order.append(session)
        state = self.runs.setdefault(key, {"records": {}, "conflicts": [], "source": self.source, "dirty": True})
        if kind == "META" and (data.get("simulation") is True or data.get("source") == "simulated"):
            state["source"] = "simulated"
        old = state["records"].get(record)
        previous_sample_id = state.get("latest_sample_id")
        if previous_sample_id is None:
            previous_sample_id = max((i for i, (k, _) in state["records"].items() if k == "SAMPLE"), default=-1)
        if old and old != [kind, data]:
            if record not in state["conflicts"]: state["conflicts"].append(record)
            state["dirty"] = True
        elif old is None:
            state["records"][record] = [kind, data]
            state["dirty"] = True
        if self.latest is None or new_session or session == self.latest[0] and run > self.latest[1]:
            self.latest = key
        if kind == "SAMPLE" and old is None and record > previous_sample_id:
            state["latest_sample_id"] = record
            if key == self.latest:
                self.last_new_sample_unix_s = received_unix_s

    def export(self):
        from .report import render_report
        announcements = []
        for (session, run), state in self.runs.items():
            if not state["dirty"]: continue
            records = state["records"]
            metadata = records.get(0, ["META", {}])[1]
            endings = [(i, v) for i, (kind, v) in records.items() if kind == "END"]
            end = endings[0][1] if len(endings) == 1 else None
            samples = [(i, v) for i, (kind, v) in records.items() if kind == "SAMPLE"]
            count = end["samples"] if end else max([i for i, _ in samples], default=0)
            missing = [i for i in range(count + 1) if i not in records]
            unexpected = [i for i in records if end and i > count + 1]
            rows = derive(samples, metadata)
            reasons = []
            if not metadata: reasons.append("META not received")
            if not end: reasons.append("END not received; recording may still be running or disconnected")
            if missing: reasons.append("missing record IDs")
            if unexpected or len(endings) > 1 or (end and len(samples) != count): reasons.append("record/count mismatch")
            if state["conflicts"]: reasons.append("conflicting duplicate IDs")
            if end and end.get("dropped", 0): reasons.append("firmware reported dropped samples")
            gaps = [r["record_id"] for r in rows[1:] if r["gap_before"]]
            if gaps: reasons.append("sample timestamp/ID gaps")
            directory = self.output / f"{session}--run-{run:06d}"
            directory.mkdir(exist_ok=True)
            report = dict(session=session, run=run, metadata=metadata, end=end,
                          source=state["source"],
                          status="INCOMPLETE" if reasons else "COMPLETE", provisional=True,
                          reasons=reasons, missing_ids=missing, unexpected_ids=unexpected,
                          conflicting_ids=state["conflicts"], gap_before_ids=gaps,
                          captured_samples=len(samples), expected_samples=end["samples"] if end else None,
                          invalid_frames_seen=self.bad, framing_errors_seen=self.framing_bad,
                          notes=["Completeness describes capture, not successful or safe robot behavior.",
                                 "Physical slack cannot be inferred from encoder measurements alone.",
                                 "rotation_read marks a software poll, not a fresh native sensor packet."])
            # Header-only live view, independent of the report replay slider.
            # Keep the timestamp/validity beside the values: this can be stale
            # after a disconnect and the height scale is not yet calibrated.
            latest = max(samples, key=lambda item: item[0], default=None)
            report["latest_sample"] = ({
                "record_id": latest[0],
                **{key: latest[1].get(key) for key in (
                    "time_ms", "t_ms", "raw_deg", "relative_deg", "height_in",
                    "rotation_valid", "reference_valid")},
            } if latest else None)
            # Keep the result visible after disable, even if the newest sample
            # is idle/driver. Report the current section only; no cross-run mixing.
            breakaway = max(((i, s) for i, s in samples
                             if str(s.get("phase", "")).startswith("BREAKAWAY_")),
                            key=lambda item: item[0], default=None)
            if breakaway:
                report["breakaway"] = {k: breakaway[1].get(k) for k in
                    ("phase", "target_in", "breakaway_up_mv", "breakaway_down_mv",
                     "breakaway_up_shaft_mv", "breakaway_down_shaft_mv")}
            motors = []
            for record, sample in sorted(samples):
                for index in range(3):
                    motor = dict(record_id=record, t_ms=sample["t_ms"], motor_index=index + 1)
                    for field in ("command_mv", "deg", "ticks", "stamp_ms", "rpm", "mv", "current_ma", "temp_c", "connected"):
                        vector = sample.get("motor_" + field)
                        motor[field] = vector[index] if isinstance(vector, list) and len(vector) > index else None
                    for field in ("command_write_us", "command_write_ok", "motor_read_start_us", "motor_read_end_us"):
                        vector = sample.get(field)
                        motor[field] = vector[index] if isinstance(vector, list) and len(vector) > index else None
                    motors.append(motor)
            write_csv(directory / "samples.csv", rows, ["record_id", "t_ms", "height_in"])
            write_csv(directory / "motors.csv", motors, ["record_id", "t_ms", "motor_index"])
            write_text(directory / "records.json", json.dumps(dict(session=session, run=run, records=records, conflicts=state["conflicts"], source=state["source"])))
            write_text(directory / "run.json", json.dumps(report, indent=2))
            if self.truth:
                write_csv(directory / "truth.csv", self.truth, ["t_ms", "true_height_in"])
            write_text(directory / "report.html", render_report(report, rows, motors, self.truth))
            # Keep the terminal quiet while live sample counts advance. The
            # browser/files carry counts; announce new runs, changed capture
            # states, and an END outcome rather than every two-second export.
            fingerprint = (report["status"], tuple(reasons), end.get("reason", "ended") if end else None)
            if state.get("announced") != fingerprint:
                announcements.append(f"Capture {report['status']}: {session}/{run}: {len(samples)}/{end['samples'] if end else '?'} samples; robot END={end.get('reason', 'unknown') if end else 'not received'}; {', '.join(reasons) or 'all expected records received'}; {directory / 'report.html'}")
                state["announced"] = fingerprint
            state["dirty"] = False
            state["status"] = report["status"]
            state["summary"] = dict(run=run, directory=str(directory), report=str(directory / "report.html"),
                                    status=report["status"], captured_samples=len(samples),
                                    expected_samples=report["expected_samples"], start_ms=metadata.get("start_ms"))
        if self.latest:
            session, run = self.latest
            directory = self.output / f"{session}--run-{run:06d}"
            write_text(self.output / "latest.json", json.dumps(dict(directory=str(directory), report=str(directory / "report.html"))))
            link = self.output / "latest"
            if link.is_symlink(): link.unlink()
            if not link.exists():
                try: link.symlink_to(directory.name, target_is_directory=True)
                except OSError: pass
        groups = {session: [] for session in self.session_order}
        sources = {session: set() for session in self.session_order}
        for (session, _), state in self.runs.items():
            groups[session].append(state["summary"])
            sources[session].add(state["source"])
        catalog = dict(latest_session=self.latest[0] if self.latest else None, sessions=[
            dict(id=session, number=number, source=next(iter(sources[session])) if len(sources[session]) == 1 else "mixed",
                 chunks=sorted(groups[session], key=lambda chunk: chunk["run"]))
            for number, session in enumerate(self.session_order, 1)])
        write_text(self.output / "sessions.json", json.dumps(catalog, indent=2))
        write_text(self.output / "capture.json", json.dumps(dict(invalid_frames=self.bad, framing_errors=self.framing_bad,
                                                                  queue_overflows=self.queue_overflows,
                                                                  transport_dropped_bytes=self.transport_dropped_bytes,
                                                                  latest=self.latest, session_order=self.session_order)))
        return announcements


class WireDecoder:
    """PROS V5UserDevice framing: COBS + NUL, then four-byte topic + payload."""
    def __init__(self, decode):
        self.decode, self.buffer, self.pending, self.errors = decode, b"", {b"sout": b"", b"serr": b""}, 0

    def discard_partial(self):
        """A known receive gap must not join fragments from different records."""
        self.buffer = b""
        for topic in self.pending: self.pending[topic] = b""

    def feed(self, data):
        self.buffer += data
        lines = []
        while b"\0" in self.buffer:
            encoded, self.buffer = self.buffer.split(b"\0", 1)
            try:
                packet = self.decode(encoded)
                if len(packet) < 4: raise ValueError("short topic")
            except Exception:
                self.errors += 1
                for topic in self.pending: self.pending[topic] = b""
                continue
            topic, payload = packet[:4], packet[4:]
            if topic not in self.pending: continue
            self.pending[topic] += payload
            while b"\n" in self.pending[topic]:
                line, self.pending[topic] = self.pending[topic].split(b"\n", 1)
                # A dropped newline can put an intact CL1 record after a
                # broken one. Recover only its start; CRC validation remains
                # mandatory in Collector and rejects any corrupted payload.
                first, last = line.find(b"CL1|"), line.rfind(b"CL1|")
                if first >= 0 and last != first:
                    line = line[last:]
                    self.errors += 1
                lines.append(line.decode("utf-8", errors="replace"))
            if len(self.pending[topic]) > 65536:
                self.pending[topic] = b""
                self.errors += 1
        if len(self.buffer) > 131072:
            self.discard_partial()
            self.errors += 1
        return lines
