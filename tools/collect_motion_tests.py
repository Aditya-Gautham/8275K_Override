#!/usr/bin/env python3
"""Read-only V5 motion evidence collector. No commands can actuate the robot.

Standard-library CSV/report/replay; live capture uses the installed PROS Python
transport (including controller wireless FIFO and COBS stream decoding).
"""
import argparse
import csv
import html
import inspect
import json
import math
import os
from pathlib import Path
import re
import shutil
import sys
import time
import zlib

ROOT = Path(__file__).resolve().parents[1]
TERMINAL = {"SMALL_SETTLE", "LARGE_SETTLE", "EARLY_EXIT", "TIMEOUT", "CANCELLED",
            "SENSOR_FAULT", "EXECUTION_FAULT", "SKIPPED"}
GREEN = {"SMALL_SETTLE", "LARGE_SETTLE", "EARLY_EXIT"}


def decode_frame(line):
    """CRC covers the exact UTF-8 frame body, including run/session identity."""
    if len(line) > 8192:
        raise ValueError("oversized record")
    body, checksum = line.rstrip("\r\n").rsplit("|", 1)
    if not re.fullmatch(r"[0-9a-fA-F]{8}", checksum):
        raise ValueError("bad checksum field")
    if zlib.crc32(body.encode("utf-8")) != int(checksum, 16):
        raise ValueError("checksum mismatch")
    marker, session, run, record, kind, payload = body.split("|", 5)
    if marker != "MT1" or not re.fullmatch(r"[a-zA-Z0-9_-]{1,64}", session):
        raise ValueError("bad identity")
    run, record = int(run), int(record)
    if run <= 0 or not 0 <= record <= 16064 or kind not in {"META", "MOTION", "SAMPLE", "MOTOR", "LOST"}:
        raise ValueError("bad record identity")
    def reject_constant(value): raise ValueError("nonfinite JSON literal")
    value = json.loads(payload,parse_constant=reject_constant)
    if not isinstance(value, dict):
        raise ValueError("payload must be an object")
    if kind == "META":
        minimum_steps = 0 if value.get("dynamic") is True else 1
        if record != 0 or value.get("schema") != 1 or not minimum_steps <= value.get("steps", -1) <= 64:
            raise ValueError("bad manifest")
        if not value["steps"] + 1 <= value.get("records", 0) <= 16065:
            raise ValueError("bad record count")
        if "drive_ports" in value:
            ports=value["drive_ports"]
            if not isinstance(ports,list) or len(ports)!=6 or any(not isinstance(p,int) or not 1<=abs(p)<=21 for p in ports):
                raise ValueError("bad drive ports")
    elif kind == "SAMPLE":
        for key in ("ms", "seq", "step", "valid", "pose", "target"):
            if key not in value:
                raise ValueError("missing sample field")
        if len(value["pose"]) != 3 or len(value["target"]) != 3:
            raise ValueError("bad pose")
    elif kind == "MOTION":
        if value.get("exit") not in TERMINAL | {"RUNNING", "PENDING"} or not 1 <= value.get("id", 0) <= 64:
            raise ValueError("bad motion")
        if record!=value["id"] or value.get("kind") not in {"POINT","TURN","POSE","SWING","PATH"} or not isinstance(value.get("label"),str):
            raise ValueError("bad motion identity")
    required={"META":("seed",),"MOTION":("start","end","target"),"SAMPLE":("pose","target"),
              "MOTOR":("velocity_rpm","voltage_v","current_a","temperature_c")}.get(kind,())
    if kind == "MOTION":
        required += tuple(k for k in ("claw_target", "claw_end") if k in value)
    for key in required:
        values=value.get(key)
        if not isinstance(values,list) or len(values)!=(6 if kind=="MOTOR" else 3) or any(x is not None and not finite(x) for x in values):
            raise ValueError("bad vector")
    times={"META":("start_ms",),"MOTION":("start_ms","elapsed_ms"),"SAMPLE":("ms","seq","step","valid"),"MOTOR":("ms","valid")}.get(kind,())
    if any(not isinstance(value.get(k),int) or value[k]<0 for k in times): raise ValueError("bad timestamp/index")
    return session, run, record, kind, value


def finite(*values):
    return all(isinstance(x, (float, int)) and math.isfinite(x) for x in values)


def derive(samples, motions, start_ms):
    """Use actual sample timestamps, never pretend missing samples are zeros."""
    output, history = [], []
    previous = None
    for record, s in sorted(samples, key=lambda item: (item[1]["ms"], item[0])):
        p, target = s["pose"], s["target"]
        row = {"record_id": record, "sample_seq": s["seq"], "timestamp_ms": s["ms"],
               "elapsed_s": (s["ms"] - start_ms) / 1000, "step_id": s["step"],
               "competition": s.get("competition"), "valid": s["valid"], "dt_ms": s.get("dt_ms"),
               "x_in": p[0], "y_in": p[1], "heading_deg": p[2],
               "target_x_in": target[0], "target_y_in": target[1], "target_heading_deg": target[2],
               "imu_rotation_deg": s.get("imu"), "vertical_deg": s.get("vertical"),
               "horizontal_deg": s.get("horizontal"), "controller_position_error": s.get("position_error"),
               "controller_heading_error_deg": s.get("heading_error"),
               "left_command_127": s.get("left"), "right_command_127": s.get("right"),
               "pid_selector": s.get("selector"), "timeout_ms": s.get("timeout_ms")}
        fields = ("progress_in", "sideways_drift_in", "displacement_in", "heading_change_deg",
                  "position_error_in", "vx_raw_ips", "vy_raw_ips", "omega_raw_dps",
                  "vx_100ms_ips", "vy_100ms_ips", "speed_100ms_ips", "along_100ms_ips",
                  "omega_100ms_dps", "ax_ips2", "ay_ips2", "along_accel_ips2", "alpha_dps2")
        row.update(dict.fromkeys(fields))
        valid = s["valid"] & 1 and finite(*p)
        motion = motions.get(s["step"])
        if not motion or motion["kind"] in {"POINT","PATH"}: row["target_heading_deg"]=None
        origin = motion.get("start") if motion else None
        if valid and origin and finite(*origin):
            dx, dy = p[0] - origin[0], p[1] - origin[1]
            angle = math.radians(origin[2])
            row.update(progress_in=dx*math.sin(angle)+dy*math.cos(angle),
                       sideways_drift_in=dx*math.cos(angle)-dy*math.sin(angle),
                       displacement_in=math.hypot(dx,dy), heading_change_deg=p[2]-origin[2])
            if motion["kind"] in {"POINT","POSE","PATH"} and finite(*target[:2]):
                row["position_error_in"] = math.hypot(target[0]-p[0], target[1]-p[1])
        continuous = (valid and previous is not None and previous["valid"] & 1 and
                      s["seq"] == previous["sample_seq"]+1 and
                      0 < s["ms"]-previous["timestamp_ms"] <= 25 and finite(previous["x_in"],previous["y_in"],previous["heading_deg"]))
        if not continuous:
            history = []
        if continuous:
            dt = (s["ms"]-previous["timestamp_ms"])/1000
            row.update(vx_raw_ips=(p[0]-previous["x_in"])/dt,
                       vy_raw_ips=(p[1]-previous["y_in"])/dt,
                       omega_raw_dps=(p[2]-previous["heading_deg"])/dt)
        if valid:
            history.append(row)
            while len(history)>1 and s["ms"]-history[1]["timestamp_ms"] >= 100:
                history.pop(0)
            old = history[0]
            if s["ms"]-old["timestamp_ms"] >= 100:
                dt = (s["ms"]-old["timestamp_ms"])/1000
                vx, vy = (p[0]-old["x_in"])/dt, (p[1]-old["y_in"])/dt
                omega = (p[2]-old["heading_deg"])/dt
                row.update(vx_100ms_ips=vx,vy_100ms_ips=vy,speed_100ms_ips=math.hypot(vx,vy),omega_100ms_dps=omega)
                if origin and finite(*origin):
                    angle=math.radians(origin[2]); row["along_100ms_ips"]=vx*math.sin(angle)+vy*math.cos(angle)
                if continuous and finite(previous.get("vx_100ms_ips"),previous.get("vy_100ms_ips"),previous.get("omega_100ms_dps")):
                    dt=(s["ms"]-previous["timestamp_ms"])/1000
                    row.update(ax_ips2=(vx-previous["vx_100ms_ips"])/dt,
                               ay_ips2=(vy-previous["vy_100ms_ips"])/dt,
                               alpha_dps2=(omega-previous["omega_100ms_dps"])/dt)
                    if finite(row["along_100ms_ips"],previous.get("along_100ms_ips")) and row["step_id"]==previous["step_id"]:
                        row["along_accel_ips2"]=(row["along_100ms_ips"]-previous["along_100ms_ips"])/dt
        previous=row; output.append(row)
    return output


def write_csv(path, rows, default_fields):
    fields=list(dict.fromkeys(default_fields+[key for row in rows for key in row]))
    temporary=path.with_suffix(path.suffix+".tmp")
    with temporary.open("w",newline="") as stream:
        writer=csv.DictWriter(stream,fields); writer.writeheader(); writer.writerows(rows)
    temporary.replace(path)


def save_text(path, text):
    temporary=path.with_suffix(path.suffix+".tmp"); temporary.write_text(text); temporary.replace(path)


def plot_svg(rows, series, xkey="elapsed_s", title="", square=False):
    """Editable native SVG, with broken polylines wherever measurements are missing."""
    colors=["#1570ef","#d92d20","#039855","#9333ea"]
    pose_keys={"x_in","y_in","heading_deg","position_error_in","sideways_drift_in"}
    points=[(r.get(xkey),r.get(key)) for r in rows for key in series
            if finite(r.get(xkey),r.get(key)) and (key not in pose_keys or r.get("valid",0)&1)]
    if not points:
        return '<svg viewBox="0 0 700 280"><text x="30" y="80">No valid measurements</text></svg>'
    xmin,xmax=min(x for x,y in points),max(x for x,y in points)
    ymin,ymax=min(y for x,y in points),max(y for x,y in points)
    if square:
        span=max(xmax-xmin,ymax-ymin,1); width=height=220
        xmax=xmin+span; ymax=ymin+span
    else:
        width,height=590,205
    xmax=max(xmax,xmin+0.001); ymax=max(ymax,ymin+0.001)
    def point(x,y): return f'{65+(x-xmin)/(xmax-xmin)*width:.2f},{240-(y-ymin)/(ymax-ymin)*height:.2f}'
    svg=[f'<svg viewBox="0 0 700 295" role="img"><title>{html.escape(title)}</title>',
         f'<path d="M65,30 V240 H{65+width}" fill="none" stroke="#777"/>',
         f'<text x="65" y="275">{html.escape(xkey)}: {xmin:.3g} to {xmax:.3g}</text>',
         f'<text x="65" y="20">Y: {ymin:.3g} to {ymax:.3g}</text>']
    for color,key in zip(colors,series):
        chunks,chunk=[],[]
        previous=None
        previous_ms=None
        for r in rows:
            x,y=r.get(xkey),r.get(key)
            gap=previous is not None and (r.get("sample_seq",0)!=previous+1 or r["timestamp_ms"]-previous_ms>25)
            pose_series=key in pose_keys
            if pose_series and not r.get("valid",0)&1: y=None
            if not finite(x,y) or gap:
                if chunk: chunks.append(chunk); chunk=[]
            if finite(x,y): chunk.append(point(x,y))
            previous=r.get("sample_seq",0)
            previous_ms=r["timestamp_ms"]
        if chunk: chunks.append(chunk)
        for chunk in chunks:
            svg.append(f'<polyline points="{" ".join(chunk)}" fill="none" stroke="{color}" stroke-width="1.5"/>')
        svg.append(f'<text x="{330+series.index(key)*0}" y="{35+series.index(key)*18}" fill="{color}">{html.escape(key)}</text>')
    return "".join(svg)+"</svg>"


class Collector:
    def __init__(self, output):
        self.output=Path(output); self.output.mkdir(parents=True,exist_ok=True)
        self.runs={}; self.bad=0; self.framing_bad=0
        self.latest_key=None
        self.session_order=[]
        # Resume already captured records after restarting only the laptop tool.
        for path in self.output.glob("*/records.json"):
            try:
                saved=json.loads(path.read_text()); key=(saved["session"],saved["run"])
                self.runs[key]={"records":{int(k):v for k,v in saved["records"].items()},"dirty":False,"lost":saved.get("lost",False)}
                report=path.with_name("run.json")
                if report.exists(): self.framing_bad=max(self.framing_bad,json.loads(report.read_text()).get("framing_errors_seen",0))
                if key[0] not in self.session_order:self.session_order.append(key[0])
            except (OSError,ValueError,KeyError):
                continue
        latest=self.output/"latest.json"
        if latest.exists():
            try:
                value=json.loads((Path(json.loads(latest.read_text())["directory"])/"run.json").read_text())
                self.latest_key=(value["session"],value["run"])
                if value["session"] in self.session_order:self.session_order.remove(value["session"])
                self.session_order.append(value["session"])
            except (OSError,ValueError,KeyError): pass
        raw=self.output/"received.log"
        if raw.exists():
            with raw.open(errors="replace") as stream:
                for line in stream:
                    if "MT1|" not in line: continue
                    try: decode_frame(line)
                    except (ValueError,KeyError,TypeError): self.bad+=1
            for state in self.runs.values(): state["dirty"]=True

    def framing_errors(self,count):
        self.framing_bad+=count
        for state in self.runs.values(): state["dirty"]=True

    def ingest(self,line):
        with (self.output/"received.log").open("a") as stream: stream.write(line.rstrip("\r\n")+"\n")
        starts=[m.start() for m in re.finditer(r"MT1\|",line)]
        if not starts: return
        decoded=None
        for start in starts:
            try: decoded=decode_frame(line[start:]); break
            except (ValueError,KeyError,TypeError): continue
        if decoded is None or start!=0:
            self.bad+=1
            for state in self.runs.values(): state["dirty"]=True
        if decoded is None: return
        session,run,record,kind,value=decoded
        if session not in self.session_order:self.session_order.append(session)
        state=self.runs.setdefault((session,run),{"records":{},"dirty":True,"lost":False})
        if kind=="META" and (self.latest_key is None or self.session_order.index(session)>self.session_order.index(self.latest_key[0]) or self.latest_key[0]==session and run>self.latest_key[1]):
            self.latest_key=(session,run)
        if kind=="LOST": state["lost"]=True
        else:
            old=state["records"].get(record)
            # Out-of-order provisional retransmissions cannot undo terminal outcomes.
            if old and kind=="MOTION" and old[1].get("exit") in TERMINAL and value["exit"] not in TERMINAL: return
            if old and kind=="META" and (old[1].get("ended") and not value.get("ended") or old[1].get("records",0)>value.get("records",0)): return
            if old==[kind,value]: return
            state["records"][record]=[kind,value]
        state["dirty"]=True

    def replay_request(self, session):
        for (sid,run),state in self.runs.items():
            if sid!=session or state["lost"] or 0 not in state["records"]: continue
            meta=state["records"][0][1]; total=meta["records"]
            missing=[i for i in range(1,total) if i not in state["records"]]
            if not missing and meta.get("ended"):
                missing=[i for i in range(1,meta["steps"]+1) if state["records"][i][1].get("exit") not in TERMINAL]
            if missing:
                first=missing[0]; count=1
                while count<8 and first+count in missing: count+=1
                return f"MTGET {run} {first} {count}\n"
        return None

    def export(self):
        for (session,run),state in self.runs.items():
            if not state["dirty"] or 0 not in state["records"]: continue
            records=state["records"]; meta=dict(records[0][1]); directory=self.output/f"{session}-run-{run:04d}"
            directory.mkdir(exist_ok=True)
            motions={v["id"]:v for kind,v in records.values() if kind=="MOTION"}
            samples=derive([(i,v) for i,(kind,v) in records.items() if kind=="SAMPLE"],motions,meta["start_ms"])
            motor_rows=[]
            for i,(kind,v) in sorted(records.items()):
                if kind!="MOTOR": continue
                for j,port in enumerate(meta.get("drive_ports",[None]*6)):
                    motor_rows.append({"record_id":i,"timestamp_ms":v["ms"],"motor_index":j,
                        "port":abs(port) if port is not None else None,
                        "valid":bool(v["valid"]&(1<<j)),"battery_pct":v.get("battery"),
                        **{key:v[key][j] for key in ("velocity_rpm","voltage_v","current_a","temperature_c")}})
            summary=[]
            for step,m in sorted(motions.items()):
                trace=[r for r in samples if r["step_id"]==step]
                def values(key): return [r[key] for r in trace if finite(r.get(key))]
                error=values("position_error_in"); drift=values("sideways_drift_in"); speed=values("speed_100ms_ips")
                row={k:v for k,v in m.items() if not isinstance(v,(list,dict))}
                for key in ("start","end","target","claw_target","claw_end"):
                    for axis,value in zip(("x_in","y_in","heading_deg"),m.get(key,[None]*3)): row[f"{key}_{axis}"]=value
                row["max_position_error_in"]=max(error,default=None)
                row["max_abs_sideways_drift_in"]=max(map(abs,drift),default=None)
                row["peak_speed_ips"]=max(speed,default=None)
                heading_error=[abs(math.remainder(m["target"][2]-r["heading_deg"],360)) for r in trace if m["kind"] in {"TURN","POSE","SWING"} and finite(r["heading_deg"],m["target"][2]) and r["valid"]&1]
                row["max_heading_error_deg"]=max(heading_error,default=None)
                row["heading_metric"]="TARGET_ERROR" if m["kind"] in {"TURN","POSE","SWING"} else "START_HEADING_MINUS_END"
                if m["kind"]=="PATH":
                    row["heading_metric"]="NO_FINAL_HEADING_TARGET"
                    row["target_heading_deg"]=None
                if m["kind"] in {"TURN","SWING"} and finite(*m.get("start",[]),*m.get("target",[])):
                    delta=math.remainder(m["target"][2]-m["start"][2],360)
                    if m.get("direction")==1 and delta<0: delta+=360
                    if m.get("direction")==2 and delta>0: delta-=360
                    sign=1 if delta>=0 else -1
                    changes=[sign*r["heading_change_deg"] for r in trace if finite(r.get("heading_change_deg"))]
                    row["overshoot_deg"]=max(0,max(changes,default=abs(delta))-abs(delta))
                if m.get("kind")=="POINT" and finite(*m.get("start",[]),*m.get("target",[])):
                    dx=m["target"][0]-m["start"][0]; dy=m["target"][1]-m["start"][1]; length=math.hypot(dx,dy)
                    projection=[((r["x_in"]-m["start"][0])*dx+(r["y_in"]-m["start"][1])*dy)/length for r in trace if length>0 and finite(r["x_in"],r["y_in"]) and r["valid"]&1]
                    row["overshoot_in"]=max(0,max(projection,default=length)-length)
                ended_at=m.get("start_ms",0)+m.get("elapsed_ms",0)
                coast=[r for r in trace if r["timestamp_ms"]>=ended_at and r["valid"]&1 and finite(r["x_in"],r["y_in"])]
                end=m.get("end",[None]*3)
                row["post_motion_displacement_in"]=math.hypot(coast[-1]["x_in"]-end[0],coast[-1]["y_in"]-end[1]) if coast and finite(*end) else None
                row["gains_json"]=json.dumps(m.get("gains")); row["steering_json"]=json.dumps(m.get("steering"))
                summary.append(row)
            missing=[i for i in range(meta["records"]) if i not in records]
            complete=(meta.get("ended",False) and not missing and not meta.get("dropped",0) and
                      len(motions)==meta["steps"] and all(m["exit"] in TERMINAL for m in motions.values()))
            meta.update(session=session,run=run,complete=bool(complete),missing_records=missing,
                        overwritten=state["lost"],corrupt_records_seen=self.bad,
                        framing_errors_seen=self.framing_bad,
                        measurement_basis="Odometry estimates, not physical ground truth")
            write_csv(directory/"samples.csv",samples,["timestamp_ms","step_id","x_in","y_in"])
            write_csv(directory/"motors.csv",motor_rows,["timestamp_ms","port"])
            write_csv(directory/"motions.csv",summary,["id","label","exit"])
            save_text(directory/"run.json",json.dumps(meta,indent=2,allow_nan=False))
            save_text(directory/"records.json",json.dumps({"session":session,"run":run,"records":records,"lost":state["lost"]}))
            charts=[("Trajectory",["y_in"],"x_in",True), ("Position error",["position_error_in"],"elapsed_s",False),
                    ("Sideways drift",["sideways_drift_in"],"elapsed_s",False),
                    ("Heading",["heading_deg","target_heading_deg"],"elapsed_s",False),
                    ("Velocity",["speed_100ms_ips","along_100ms_ips"],"elapsed_s",False),
                    ("Angular velocity",["omega_100ms_dps"],"elapsed_s",False),
                    ("Acceleration",["along_accel_ips2"],"elapsed_s",False),
                    ("Angular acceleration",["alpha_dps2"],"elapsed_s",False),
                    ("Motor commands",["left_command_127","right_command_127"],"elapsed_s",False)]
            content=[]
            for title,keys,xkey,square in charts:
                svg=plot_svg(samples,keys,xkey,title,square); filename=title.lower().replace(" ","_")+".svg"
                save_text(directory/filename,svg); content.append(f"<h2>{title}</h2>{svg}")
            rows=[]
            for m in summary:
                color="#d1fadf" if m["exit"] in GREEN else "#fef0c7" if m["exit"]=="TIMEOUT" else "#fee4e2" if "FAULT" in m["exit"] else "#d1e9ff" if m["exit"]=="RUNNING" else "#eee"
                cells=[m.get(key,"") for key in ("id","label","exit","elapsed_ms","position_error_in","heading_error_deg")]
                rows.append(f'<tr style="background:{color}">'+"".join(f"<td>{html.escape(str(c))}</td>" for c in cells)+"</tr>")
            status="COMPLETE" if complete else "INCOMPLETE / PROVISIONAL — keep program running for backfill"
            page=f'<!doctype html><meta charset="utf-8"><meta http-equiv="refresh" content="5"><title>8275K Motion Results</title><style>body{{font:16px system-ui;max-width:1000px;margin:25px auto}}td,th{{padding:8px;border:1px solid #aaa}}table{{border-collapse:collapse}}svg{{width:100%;border:1px solid #ccc}}</style><h1>{html.escape(meta.get("name","Motion test"))}</h1><p>{status}</p><p>Odometry-derived estimates, not ground truth. Green means configured exit condition.</p><table><tr><th>#</th><th>Motion</th><th>Exit</th><th>ms</th><th>Position error (in)</th><th>Heading error (deg)</th></tr>{"".join(rows)}</table>{"".join(content)}'
            save_text(directory/"report.html",page)
            status_key=(bool(meta.get("ended")),bool(complete))
            if state.get("reported")!=status_key:
                print(f"{session} run {run}: {status}; {len(missing)} missing record(s).",flush=True)
                state["reported"]=status_key
            if (session,run)==self.latest_key:
                save_text(self.output/"latest.json",json.dumps({"directory":str(directory.resolve()),"complete":bool(complete)},indent=2))
                latest=self.output/"latest"
                if latest.is_symlink(): latest.unlink()
                if not latest.exists(): latest.symlink_to(directory.name,target_is_directory=True)
            state["dirty"]=False


class ControllerTransport:
    """One transaction owner; never mix FIFO RX/TX on independent threads.

    The installed older PROS TX API is a no-op. Detect it rather than pretending
    replay requests were sent. Firmware cyclic replay provides RX-only recovery.
    """
    def __init__(self, port, port_factory, device_factory, decode):
        self.port=port_factory(port); self.device=device_factory(self.port); self.decode=decode
        self.channel=self.device.DownloadChannel(self.device); self.buffer=bytearray()
        self.last_wire=b""; self.cobs_errors=0
        try: self.channel.__enter__()
        except Exception:
            self.port.destroy(); raise
        try: self.can_write="Not currently implemented" not in inspect.getsource(self.device.user_fifo_write)
        except (OSError,TypeError): self.can_write=False

    def poll(self):
        self.last_wire=bytes(self.device.user_fifo_read())
        self.buffer.extend(self.last_wire)
        messages=[]
        while b"\0" in self.buffer:
            encoded,rest=self.buffer.split(b"\0",1); self.buffer=bytearray(rest)
            try:
                decoded=self.decode(encoded)
                if len(decoded)>=4: messages.append((decoded[:4],decoded[4:]))
            except Exception: self.cobs_errors+=1
        if len(self.buffer)>16384:
            self.buffer.clear(); self.cobs_errors+=1
        return messages

    def write(self, command):
        if not re.fullmatch(r"MTLIST\n|MTGET [0-9]+ [0-9]+ [1-8]\n",command):
            raise ValueError("Only read-only telemetry requests are permitted")
        if not self.can_write: return False
        self.device.user_fifo_write(command.encode("ascii")); return True

    def destroy(self):
        # Restore the radio channel while the system port is still open.
        try: self.channel.__exit__(None,None,None)
        finally: self.port.destroy()


def live(args):
    try:
        from pros.serial.devices.vex import find_v5_ports, V5Device
        from pros.serial.ports import DirectPort
        from cobs import cobs
    except ImportError:
        # PROS may be installed for a different Python than `python3`.
        executable=shutil.which("pros")
        if executable and not os.environ.get("MOTION_COLLECTOR_REEXEC"):
            interpreter=Path(executable).read_text().splitlines()[0].removeprefix("#!").strip()
            if Path(interpreter).is_file():
                os.environ["MOTION_COLLECTOR_REEXEC"]="1"; os.execv(interpreter,[interpreter,str(Path(__file__).resolve()),*sys.argv[1:]])
        raise SystemExit("Live capture requires the Python environment containing the installed PROS CLI. Replay/report generation needs only Python.")
    collector=Collector(args.output); collector.export(); next_export=0
    print(f"Read-only capture. Reports: {Path(args.output).resolve()}/latest/report.html")
    print("Create PAUSE in the log directory to release USB for downloads; remove it to resume.")
    transport=None
    try:
        while True:
            if (Path(args.output)/"PAUSE").exists():
                if transport:
                    try: transport.destroy()
                    except Exception: pass
                    transport=None
                time.sleep(0.5); continue
            if transport is None:
                try:
                    found={p.device:p for p in find_v5_ports("user")+find_v5_ports("system")}
                    ports=[p for p in found.values() if "Controller" in (p.description or "") or p.pid==0x503]
                    if args.port: ports=[p for p in ports if p.device==args.port]
                    if len(ports)!=1:
                        print("Waiting for one V5 controller USB port; use --port if multiple are connected."); time.sleep(2); continue
                    transport=ControllerTransport(ports[0].device,DirectPort,V5Device,cobs.decode)
                    pending={b"sout":b"",b"serr":b""}; session=None; last_request=last_list=0
                    print(f"Connected: {ports[0].device}. Collector cannot launch motion.")
                    if not transport.can_write: print("Installed PROS wireless TX is unavailable; using automatic robot cyclic replay/backfill (no requests needed).")
                except Exception as error:
                    if transport:
                        try: transport.destroy()
                        except Exception: pass
                    transport=None
                    print(f"USB unavailable/busy: {error}. Close another terminal or pause capture before downloading.")
                    time.sleep(2); continue
            try:
                before_errors=transport.cobs_errors
                messages=transport.poll()
                if transport.cobs_errors>before_errors: collector.framing_errors(transport.cobs_errors-before_errors)
                if transport.last_wire:
                    with (Path(args.output)/"received.cobs").open("ab") as wire: wire.write(transport.last_wire)
                for topic,data in messages:
                    if topic not in pending: continue
                    pending[topic]+=data
                    while b"\n" in pending[topic]:
                        raw,pending[topic]=pending[topic].split(b"\n",1)
                        line=raw.decode("utf-8",errors="replace"); collector.ingest(line)
                        if "MT1|" in line:
                            try: session=decode_frame(line[line.rfind("MT1|"):])[0]
                            except (ValueError,KeyError,TypeError): pass
                    if len(pending[topic])>8192: pending[topic]=b""; collector.framing_errors(1)
            except Exception as error:
                print(f"Link lost: {error}; retaining files and reconnecting.")
                try: transport.destroy()
                except Exception: pass
                transport=None; collector.export(); continue
            now=time.monotonic()
            try:
                if now-last_list>2: transport.write("MTLIST\n"); last_list=now
                if session and now-last_request>0.4:
                    command=collector.replay_request(session)
                    if command: transport.write(command)
                    last_request=now
            except Exception as error:
                print(f"Transfer failed: {error}")
                try: transport.destroy()
                except Exception: pass
                transport=None
            if now-next_export>2:
                collector.export(); next_export=now
            time.sleep(0.005)
    except KeyboardInterrupt:
        print("Capture stopped; incomplete runs remain labeled incomplete.")
    finally:
        if transport:
            try: transport.destroy()
            except Exception: pass
        collector.export()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,default=ROOT/"logs/motion-tests")
    parser.add_argument("--port",help="Select one discovered controller when multiple are connected")
    parser.add_argument("--replay",type=Path,help="Rebuild reports from received.log without hardware")
    parser.add_argument("--pause",action="store_true",help="Ask a running collector to release USB")
    parser.add_argument("--resume",action="store_true",help="Resume a paused session collector")
    args=parser.parse_args(); args.output.mkdir(parents=True,exist_ok=True)
    if args.pause: (args.output/"PAUSE").touch(); return
    if args.resume: (args.output/"PAUSE").unlink(missing_ok=True); return
    if args.replay:
        collector=Collector(args.output)
        for line in args.replay.read_text().splitlines(): collector.ingest(line)
        collector.export(); return
    live(args)


if __name__=="__main__": main()
