#!/usr/bin/env python3
"""Author the profiled legs for Skills Pursuit (robot-center inches).

This is an offline generator, not a different controller. The generated
LemLib x,y,output tables are used verbatim in firmware and the host sim.
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path

STATIC = Path(__file__).resolve().parents[2] / "static"
LOAD = (58.765, -10.95)
GOAL = (47.095, 24.455)  # R-S in the rotated Skills field, route y = field y + 48
RADIUS = 3.0
TURN_CUT_DEG = 12.0
ARC_Y = LOAD[1]+5.2
cx = LOAD[0]-RADIUS
# Find the terminal tangent that points the rear claw along the ray to R-S.
lo, hi = math.pi, math.pi+.5
for _ in range(32):
    a = (lo+hi)/2
    if (GOAL[0]-cx)*math.cos(a)+(GOAL[1]-ARC_Y)*math.sin(a) > RADIUS:
        lo = a
    else:
        hi = a
# Hand off before the tangent is fully aligned. Remove the former forward
# tangent tail: the scoring path handles the remaining heading correction.
a = (lo+hi)/2 - math.radians(TURN_CUT_DEG)
EXCHANGE = (cx+RADIUS*math.cos(a), ARC_Y+RADIUS*math.sin(a))
# Keep the proven final scoring axis even though the earlier handoff now
# enters it from farther east. The short curve transitions onto that axis.
NOSE = 173.126
heading = math.radians(NOSE)
nose = (math.sin(heading), math.cos(heading))
SCORE = tuple(x+10.18*d for x,d in zip(GOAL,nose))
entry_y = 2.6
entry_x = SCORE[0]+(entry_y-SCORE[1])*nose[0]/nose[1]
return_radius = (LOAD[0]-entry_x)/(1-nose[1])
return_y = entry_y+return_radius*nose[0]
RETURN = (LOAD[0], return_y+2.25)
FREE_IPS = math.pi * 2.75 * 450 / 60
STEP = 0.45


def line(a, b):
    return (a, tuple((2*x+y)/3 for x, y in zip(a, b)),
            tuple((x+2*y)/3 for x, y in zip(a, b)), b)


def arc(x, y, start, end, radius):
    """Circular-arc Bezier, with a tangent continuous at both ends."""
    a, b = map(math.radians, (start, end))
    k = 4/3*math.tan((b-a)/4)*radius
    ax, ay = x+radius*math.cos(a), y+radius*math.sin(a)
    bx, by = x+radius*math.cos(b), y+radius*math.sin(b)
    return ((ax, ay), (ax-k*math.sin(a), ay+k*math.cos(a)),
            (bx+k*math.sin(b), by-k*math.cos(b)), (bx, by))


arc_deg = math.degrees(a)
score_length = math.dist(EXCHANGE, SCORE)
score_start = line(EXCHANGE, SCORE)[1]
score_aim = tuple(p+d*score_length/3 for p,d in zip(SCORE, nose))
PATHS = {
    # The straight part is a chained point move; the curve begins at clearance.
    "depart": ((arc(cx, ARC_Y, 0, arc_deg/2, RADIUS),
                arc(cx, ARC_Y, arc_deg/2, arc_deg, RADIUS)), 127, 14, 1, 130),
    # Blend into the established scoring axis. Brake before the goal to
    # reduce coast at the end; not a minimum-speed exit.
    "score": (((EXCHANGE, score_start, score_aim, SCORE),), 127, 7.6, 4.15, 105, 540, 145),
    # From the goal, use the south/east quadrant for the opposite trip.
    "return": ((line(SCORE, (entry_x, entry_y)),
                arc(LOAD[0]-return_radius, return_y, 360-NOSE, 270, return_radius),
                arc(LOAD[0]-return_radius, return_y, 270, 360, return_radius),
                line((LOAD[0], return_y), RETURN)), 127, 14, 2.6),
}


def bezier(controls, t):
    u = 1-t
    p = tuple(sum(w*v for w, v in zip((u**3, 3*u*u*t, 3*u*t*t, t**3), axis))
              for axis in zip(*controls))
    v = tuple(3*(u*u*(b-a) + 2*u*t*(c-b) + t*t*(d-c)) for a,b,c,d in zip(*controls))
    a = tuple(6*(u*(c-2*b+a) + t*(d-2*c+b)) for a,b,c,d in zip(*controls))
    k = abs(v[0]*a[1]-v[1]*a[0]) / math.hypot(*v)**3
    return p, k


def path_rows(segments, maximum, approach, slow_zone=None, lateral_accel=105, drive_accel=760, brake_accel=280):
    # Arc-length spacing matters because LemLib stops at the first zero
    # point's nearest-sample boundary; sparse ends stop meters too early.
    table = []
    length = 0.0
    previous = segments[0][0]
    for seg in segments:
        for i in range(401):
            p, k = bezier(seg, i/400)
            length += math.dist(previous, p)
            table.append((length, p, k))
            previous = p
    rows = []
    # A scoring approach gets a longer low-output zone to settle tire speed.
    slow_zone = (2.4 if approach < 16 else 1.7) if slow_zone is None else slow_zone
    count = math.ceil(length / STEP)
    i = 1
    for j in range(count):
        at = j * length / count
        while table[i][0] < at:
            i += 1
        sa, a, ka = table[i-1]
        sb, b, kb = table[i]
        t = (at-sa)/(sb-sa) if sb > sa else 0
        x, y = (x+(y-x)*t for x,y in zip(a,b))
        remaining = length-at
        k = max(ka,kb,1e-9)
        # Enough room to accelerate, slow for curvature, then brake to a low
        # approach speed. Caps are drive commands on the 0–127 scale.
        speed = min(maximum, math.sqrt(lateral_accel/k)*127/FREE_IPS,
                    math.sqrt(29**2+2*drive_accel*at),
                    math.sqrt(approach**2+2*brake_accel*max(0, remaining-slow_zone)))
        rows.append((x,y,speed))
    x,y = segments[-1][-1]
    rows.append((x,y,0))
    # Lookahead gets a straight, tangent-aligned extension; this is not extra
    # travel. The firmware treats the first zero-speed point as the endpoint.
    bx,by = segments[-1][-2]
    extent = math.dist((x,y), (bx,by))
    rows.append((x+16*(x-bx)/extent, y+16*(y-by)/extent, 0))
    return rows


def text_for(spec):
    return "\n".join(f"{x:.3f}, {y:.3f}, {speed:.3f}"
                     for x,y,speed in path_rows(*spec)) + "\nendData\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true", help="Regenerate the named assets")
    args = parser.parse_args()
    for name,spec in PATHS.items():
        path = STATIC / f"skills_pursuit_{name}.txt"
        content = text_for(spec)
        if args.write:
            path.write_text(content, encoding="ascii")
        elif not path.is_file() or path.read_text(encoding="ascii") != content:
            parser.exit(1, f"{path.name} is stale; regenerate with --write\n")
    print(f"Load {LOAD}; exchange {EXCHANGE}; score {SCORE}; nose {NOSE:.3f}°")


if __name__ == "__main__":
    main()
