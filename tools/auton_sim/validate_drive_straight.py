#!/usr/bin/env python3
"""Reproducible host-only straight-motion evidence; no USB or firmware writes.

Uses the real C++ controller through the existing ideal-motion simulator.
Straightness gates are explicit, not physical clearance/accuracy certification.
"""
import json
import math
from pathlib import Path

from runner import HERE, ROOT, execute

FIXTURES = HERE / "examples/drive_straight.cpp"
CASES = {
    "forwardZero": 4, "reverseZero": -4,
    "forwardEast": 4, "reverseEast": -4,
    "forwardDiagonal": 4, "reverseDiagonal": -4,
    "forwardWrap": 4, "reverseWrap": -4,
    "reverseAfterTurn": -4,
}
GATES = {"max_heading_excursion_deg": 2.0, "max_cross_track_in": 0.25}


def measure(trace, motion, requested_inches):
    samples = [f for f in trace["frames"] if motion["start"] <= f["t"] <= motion["end"]]
    start, end = samples[0], samples[-1]
    heading = math.radians(start["heading"])
    forward = (math.sin(heading), math.cos(heading))
    right = (math.cos(heading), -math.sin(heading))

    def components(frame):
        dx, dy = frame["x"] - start["x"], frame["y"] - start["y"]
        return dx * forward[0] + dy * forward[1], dx * right[0] + dy * right[1]

    progress = components(end)[0]
    yaw = max(abs(f["heading"] - start["heading"]) for f in samples)
    cross = max(abs(components(f)[1]) for f in samples)
    next_start = min((m["start"] for m in trace["motions"] if m["start"] > motion["start"]),
                     default=trace["frames"][-1]["t"])
    coast = [f for f in trace["frames"] if motion["end"] <= f["t"] <= next_start]
    settled = components(coast[-1])[0] if coast else progress
    direction_ok = progress * requested_inches > 0
    passed = (motion["exit"] in ("SMALL_SETTLE", "LARGE_SETTLE", "EARLY_EXIT")
              and direction_ok and yaw <= GATES["max_heading_excursion_deg"]
              and cross <= GATES["max_cross_track_in"])
    return {
        "motion_id": motion["id"], "source_line": motion["line"],
        "requested_in": requested_inches, "start_heading_deg": start["heading"],
        "elapsed_ms": motion["end"] - motion["start"], "exit": motion["exit"],
        "progress_at_exit_in": progress, "error_at_exit_in": requested_inches - progress,
        "progress_after_coast_in": settled, "error_after_coast_in": requested_inches - settled,
        "max_heading_excursion_deg": yaw, "max_cross_track_in": cross,
        "max_command_difference": max(abs(f["left"] - f["right"]) for f in samples),
        "correct_direction": direction_ok, "straightness_pass": passed,
    }


def straight_motions(trace):
    lines = trace["source"].splitlines()
    return [m for m in trace["motions"] if "chassis.driveStraight(" in lines[m["line"] - 1]]


def main():
    folder = HERE / "runs/drive-straight-validation"
    folder.mkdir(parents=True, exist_ok=True)

    def trial(name):
        trace = execute(FIXTURES, name, {"preset": "sandbox", "matchloaderDock": False,
                                        "routeOffsetY": 0}, trace_only=True)
        motions = straight_motions(trace)
        if not trace["complete"] or len(motions) != 1:
            raise RuntimeError(f"{name}: incomplete or unexpected straight-motion count")
        (folder / f"{name}.json").write_text(json.dumps(trace, indent=2))
        return name, measure(trace, motions[0], CASES[name]), trace["buildHash"]

    # Build serially: each fixture compiles the same real controller sources,
    # and concurrent Apple toolchain launches are costly on a busy lab laptop.
    trials = [trial(name) for name in CASES]
    # Full current Skills source, with guided contact disabled so it cannot hide drift.
    # Chassis ground truth comes from this real-controller host trace. The
    # separate Rapier object pass cannot change its motion and is not required
    # for a straightness check (nor is object clearance claimed here).
    route = execute(ROOT / "src/autons.cpp", "progSkills",
                    {"preset": "skills", "matchloaderDock": False}, trace_only=True)
    warnings = [e for e in route["events"] if e["type"] in ("warning", "error", "unsupported")]
    (folder / "progSkills.json").write_text(json.dumps(route, separators=(",", ":")))
    route_motions = straight_motions(route)
    summary = {
        "schema": 1,
        "description": "Simulation comparison using assumed motor response and ideal sensors.",
        "limits": "Motion trace only: no object-physics acceptance, slip, noise, collision response, asymmetric drive, or hardware validation.",
        "gates": GATES,
        "settings": {"driveResponseMs": 80, "driveScale": 1, "matchloaderDock": False},
        "fixtures": {name: {**metrics, "build_hash": build} for name, metrics, build in trials},
        "route": {"source_sha256": route["sourceSha256"], "build_hash": route["buildHash"],
                  "complete": route["complete"], "motion_count": len(route["motions"]),
                  "elapsed_ms": route["frames"][-1]["t"],
                  "straight_moves": [measure(route, motion, -4) for motion in route_motions],
                  "motion_timeouts": [m for m in route["motions"] if m["exit"] == "TIMEOUT"],
                  "warnings": warnings},
    }
    summary["straightness_pass"] = (all(m["straightness_pass"] for _, m, _ in trials)
        and route["complete"] and bool(route_motions)
        and all(m["straightness_pass"] for m in summary["route"]["straight_moves"]))
    (folder / "summary.json").write_text(json.dumps(summary, indent=2))
    for name, metrics, _ in trials:
        print(f"{name}: {metrics['exit']} {metrics['elapsed_ms']}ms; "
              f"progress={metrics['progress_at_exit_in']:.3f}in; "
              f"cross={metrics['max_cross_track_in']:.5f}in; "
              f"yaw={metrics['max_heading_excursion_deg']:.4f}deg", flush=True)
    print(json.dumps(summary["route"]["straight_moves"], indent=2), flush=True)
    print(f"Route complete={route['complete']}, {len(warnings)} source warnings; "
          f"straightness pass={summary['straightness_pass']}\n{folder / 'summary.json'}", flush=True)


if __name__ == "__main__":
    main()
