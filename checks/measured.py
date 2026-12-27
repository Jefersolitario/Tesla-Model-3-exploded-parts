"""Does the solved rear motor make the voltage and the torque of the real one?

    python3 checks/measured.py          about a minute

MotorXP spun a Model 3 rear motor and measured 42 V (peak, between two phases) per 1000 rpm at 20 C. The torque they give for full
current, 429.8 Nm at 953 A, is their own calculation, not a measurement."""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "model"))
import motor_solver as MS
from motor_field import D0, ends
from motor_geom import SKEW

STEPS = np.arange(0, 81, 3)
E = ends()


def run(br, d, q, side):
    """flux of the three phases and torque over 20 degrees of rotor travel, for one kind of rotor block"""
    MS.BR = br
    M, A, lam, tq = MS.Motor(0.0008), None, [], []
    turn = side * SKEW / 2
    for step in STEPS:
        # the block's own position is on the grid; the currents belong to the mean position of the rotor
        th = 3 * (step * MS.DM * MS.DEG - turn) + D0
        A = M.solve(int(step), M.currents(th, d, q), A)
        lam.append(M.linkage(A))
        tq.append(M.torque(A))
    return np.array(lam), np.array(tq)


def whole(lam):
    """a full electrical turn from a sixth of it: every 60 degrees the phases swap names"""
    out = [lam]
    for _ in range(5):
        out.append(-out[-1][:, [1, 2, 0]])
    return np.concatenate(out)


# ---- voltage without current, magnets at 20 C
X = whole(run(MS.BR20, 0, 0, 1)[0])
c = np.fft.rfft(X[:, 0] - X[:, 1]) / len(X) * 2
w = 1000 * 2 * np.pi / 60 * 3
t = np.linspace(0, 2 * np.pi, 4000)
wave = lambda skew: sum(np.real(1j * h * w * c[h] * np.cos(h * 3 * skew / 2) * np.exp(1j * h * t)) for h in range(1, 60, 2))
end = (E["L3"] / E["LF"])[0, 0].real.mean()
flat, stepped = wave(0).max(), wave(SKEW).max() * end
print(f"voltage between two phases at 1000 rpm, 20 C: {stepped:.1f} V peak here, 42 V measured ({(stepped / 42 - 1) * 100:+.1f} %)")
print(f"   with a straight rotor it would peak at {flat * end:.1f} V; the ends of the steel take {(1 - end) * 100:.1f} % of the flux")

# ---- torque at full current: 953 A rms, 53.5 degrees ahead
I, a = 953 * np.sqrt(2), np.radians(53.5)
T = [run(MS.BR20, -I * np.sin(a), I * np.cos(a), s)[1] for s in (1, -1)]
third = len(STEPS) // 3
# the two kinds of blocks pass the same tooth half a slot apart
mean = (T[0] + T[1]) / 2
ratio = (E["T3"].mean(2) / E["TF"].mean(2))[-1, -1]
print(f"torque at 953 A rms: {mean.mean():.0f} Nm on the flat slice, {mean.mean() * ratio:.0f} Nm with the ends; MotorXP calculates 430 Nm ({(mean.mean() * ratio / 429.8 - 1) * 100:+.1f} %)")
