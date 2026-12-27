"""Cross-section of the front motor, an induction motor. Drawing, field calculation and the picture on the page all use these numbers.

Published: three phases, four poles (Argonne National Laboratory), 137 kW, 219 Nm (owner's manual), round wire. A cage of
cast aluminium was found in the front motor of a Model Y.
Not published: the number of slots and bars, and every size. Slots and bars here are those of Tesla's earlier four-pole motor (60 and 74),
its proportions are scaled to this housing, and the turns are chosen so that the motor reaches its published torque and power at the
battery's voltage. So this is a typical design, not a measured one. Metres and radians."""

import numpy as np

NS, NB, NP, STACK = 60, 74, 4, 0.090
RSO, RSI, RRO, RRI = 0.1125, 0.0695, 0.0690, 0.0350  # stator outside and bore, rotor outside, shaft
RM = (RSI + RRO) / 2
SHAFT_IN = 0.0100  # the shaft is solid steel; the field is held at zero this deep
# stator slot: a narrow mouth, then wider towards the outside, so that the teeth keep their width
SLOT_OPEN, SLOT_TIP, SLOT_IN, SLOT_OUT, SLOT_W0, SLOT_W1 = 0.0022, 0.0008, 0.0716, 0.0925, 0.0035, 0.0057
SLOT_MID = 0.0831  # between the two layers of wire
PITCH = 12  # slots from one side of a coil to the other; a pole is 15, so the coils are a little short, which smooths the field
WIRES, PATHS = 10, 4  # wires per slot, parallel paths: 25 turns in series per phase
FILL = 0.45  # share of the slot that is copper
# rotor bar: closed slot, a thin bridge of steel over it, narrower towards the shaft
BRIDGE, BAR_OUT, BAR_IN, BAR_W1, BAR_W0 = 0.0005, 0.0685, 0.0505, 0.0029, 0.0019
RING = (0.0130, 0.0505, 0.0685)  # end rings: how long, and from which radius to which


def slot():
    """outline of one stator slot, x along its middle, from inside the bore to the back iron"""
    o, a, b = SLOT_OPEN / 2, SLOT_W0 / 2, SLOT_W1 / 2
    half = [(RSI - 0.0004, -o), (RSI + SLOT_TIP, -o), (SLOT_IN, -a), (SLOT_OUT - 0.0016, -b), (SLOT_OUT - 0.0005, -b + 0.0005), (SLOT_OUT, -b + 0.0018)]
    return np.array(half + [(x, -y) for x, y in half[::-1]])


def wires(layer):
    """the part of the slot that one layer of wire fills: 0 inside, 1 outside"""
    half = lambda x: SLOT_W0 / 2 + (SLOT_W1 - SLOT_W0) / 2 * (x - SLOT_IN) / (SLOT_OUT - 0.0016 - SLOT_IN) - 0.0003
    if layer == 0:
        a, b = SLOT_IN + 0.0010, SLOT_MID - 0.0002
        return np.array([(a, -half(a)), (b, -half(b)), (b, half(b)), (a, half(a))])
    a, b = SLOT_MID + 0.0002, SLOT_OUT - 0.0016
    end = [(SLOT_OUT - 0.0004, -half(b) + 0.0015), (SLOT_OUT - 0.0004, half(b) - 0.0015)]
    return np.array([(a, -half(a)), (b, -half(b)), *end, (b, half(b)), (a, half(a))])


def bar(n=7):
    """outline of one rotor bar, x along its middle: round at both ends"""
    r1, r0 = BAR_W1 / 2, BAR_W0 / 2
    c1, c0 = BAR_OUT - r1, BAR_IN + r0
    t = np.linspace(-np.pi / 2, np.pi / 2, n)
    top = [(c1 + r1 * np.cos(q), r1 * np.sin(q)) for q in t]
    low = [(c0 - r0 * np.cos(q), -r0 * np.sin(q)) for q in t]
    return np.array(top + low)


def phase_of(slot, layer):
    """(phase 0..2, sign) of the wires in one slot. Coils go from the inner layer of one slot to the outer layer PITCH slots further on"""
    k = slot - (PITCH - 15 if layer else 0)
    belt = k % 15 // 5
    return (0, 2, 1)[belt], (1, -1, 1)[belt] * (-1) ** (k // 15)
