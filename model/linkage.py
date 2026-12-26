"""Where the wheels go when the rack slides or the body moves up and down.

    python3 model/linkage.py

Each upright is held by five rods of fixed length (the upper control arm counts as two), which leaves it one freedom: up and down.
For every rack travel and every wheel height this looks for the position in which all five rods keep their length. The page reads the
table and places arms, dampers, shafts and wheels from it. Left side only; the right one is the mirror image.

Writes web/motion.json."""

import json

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

import deep_up as UP
import steer_shaft as SS
from paths import WEB

AX, HZ = 1.4375, 0.345
PIN = 8 * 0.00215 * np.pi  # the rack moves this far per turn of its 8-tooth pinion: 54 mm
TURNS = 2.14  # of the steering wheel, from full left to full right
TRAVEL = PIN * TURNS / 2
F, R = UP.F, UP.R
FRONT = [("P1", "UBJ"), ("P2", "UBJ"), ("LI", "LO"), ("TI", "TO"), ("RA", "TB")]
REAR = [("UFI", "UFO"), ("URI", "URO"), ("LFI", "LFO"), ("TOI", "TOO"), ("SLI", "SLO")]


def pose(q, p, hub):
    """point p of the upright after a turn (rotation vector q[:3]) about the hub and a shift q[3:]"""
    return Rotation.from_rotvec(q[:3]).apply(p - hub) + hub + q[3:]


def solve(P, rods, hub, rack, height, guess):
    inner = {i: P[i] + ([0, rack, 0] if i == "RA" else [0, 0, 0]) for i, _ in rods}
    length = [np.linalg.norm(P[o] - P[i]) for i, o in rods]

    def miss(q):
        r = [np.linalg.norm(pose(q, P[o], hub) - inner[i]) - L for (i, o), L in zip(rods, length)]
        return np.array([*r, q[5] - height]) * 1e3

    s = least_squares(miss, guess, xtol=1e-14, ftol=1e-14, gtol=1e-14, x_scale=[0.3, 0.3, 0.3, 0.03, 0.03, 0.03])
    assert abs(s.fun).max() < 1e-4, (rack, height, s.fun)
    return s.x


def sweep(P, rods, hub, racks, heights):
    """a table over both, walking outwards from the drawn position so that every solution starts near its neighbour"""
    out = np.zeros((len(racks), len(heights), 6))
    i0, j0 = np.argmin(abs(racks)), np.argmin(abs(heights))
    for i in [*range(i0, len(racks)), *range(i0 - 1, -1, -1)]:
        for j in [*range(j0, len(heights)), *range(j0 - 1, -1, -1)]:
            if i == i0 and j == j0:
                near = np.zeros(6)
            elif j != j0:
                near = out[i, j - np.sign(j - j0)]
            else:
                near = out[i - np.sign(i - i0), j]
            out[i, j] = solve(P, rods, hub, racks[i], heights[j], near)
    return out


def angles(q):
    """steer (positive to the left) and camber of a left wheel, degrees"""
    a = Rotation.from_rotvec(q[:3]).apply([0, 1.0, 0])
    return np.degrees(np.arctan2(-a[0], a[1])), np.degrees(np.arcsin(a[2]))


def main():
    hf, hr = np.array([AX, 0.798, HZ]), np.array([-AX, 0.807, HZ])
    racks, heights = np.linspace(-TRAVEL, TRAVEL, 65), np.linspace(-0.06, 0.06, 13)
    front = sweep(F, FRONT, hf, racks, heights)
    rear = sweep(R, REAR, hr, np.array([0.0]), heights)[0]
    mid = len(heights) // 2
    l = np.array([angles(front[i, mid])[0] for i in range(len(racks))])
    r = -l[::-1]
    print(" rack mm  left  right deg   camber l   turning circle between curbs m")
    base, half = 2 * AX, hf[1]
    for i in range(0, len(racks), 8):
        c = angles(front[i, mid])[1]
        k = (np.tan(np.radians(l[i])) + np.tan(np.radians(r[i]))) / 2 / base  # curvature of the middle of the rear axle
        R0 = 1 / abs(k) if abs(k) > 1e-6 else np.inf
        print(f"{racks[i] * 1e3:8.1f} {l[i]:6.2f} {r[i]:6.2f} {c:9.2f} {2 * np.hypot(R0 + half + 0.12, base):12.2f}")
    for j, h in enumerate(heights):
        s, c = angles(front[len(racks) // 2, j])
        s2, c2 = angles(rear[j])
        print(f"wheel {h * 1e3:+4.0f} mm  front steer {s:+.2f} camber {c:+.2f}   rear steer {s2:+.2f} camber {c2:+.2f}")
    r6 = lambda x: np.round(x, 6).tolist()
    data = dict(
        travel=round(TRAVEL, 6), pin=round(PIN, 6), hub=[r6(hf), r6(hr)], racks=r6(racks), heights=r6(heights), front=r6(front), rear=r6(rear),
        F={k: r6(v) for k, v in F.items()}, R={k: r6(v) for k, v in R.items()}, joint=[round(UP.JOINT[k], 6) for k in "fr"], shaft={k: r6(v) for k, v in SS.FRAME.items()},
    )  # fmt: skip
    (WEB / "motion.json").write_text(json.dumps(data, separators=(",", ":")))
    print("web/motion.json", (WEB / "motion.json").stat().st_size // 1000, "kB")


if __name__ == "__main__":
    main()
