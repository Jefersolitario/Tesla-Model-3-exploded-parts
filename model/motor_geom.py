"""Cross-section of the rear motor. The 3D parts, the field calculation and the picture on the page all use these numbers.

From the MotorXP teardown of the Model 3 rear motor: 54 slots, 6 poles, lamination 225 / 151.3 mm, rotor 149.9 / 70 mm, stack 134 mm,
magnets 21.5 x 6.5 mm, 2 turns per coil, 3 parallel paths, 4.75 mOhm. From a published comparison of this motor: back iron 18 mm, slot
opening 2.5 mm, tooth about 4.35 mm. The angle of the V and the shape of the air pockets are read off pictures, so they are approximate.
Metres and radians."""

import numpy as np

NS, NP, STACK = 54, 6, 0.134
RSO, RSI, RRO, RRI = 0.1125, 0.07565, 0.07495, 0.0350  # stator outside and bore, rotor outside and bore
RM = (RSI + RRO) / 2  # middle of the air gap
# slot: opening, then a straight body for four flat bars
SLOT_OPEN, SLOT_TIP, SLOT_IN, SLOT_OUT, SLOT_W = 0.0025, 0.0012, 0.0775, 0.0945, 0.0049
BAR_R = np.array([0.0800, 0.0839, 0.0878, 0.0917])  # middle of each bar
BAR_H, BAR_W = 0.0035, 0.0041
# rotor, in the frame of one pole: x along its middle
MAG_W, MAG_T, BETA = 0.0215, 0.0065, np.radians(16.0)  # each magnet leans by this angle, so the V opens to 148 degrees
MAG_C = np.array([0.06177, 0.01257])  # centre of the magnet on the +y side
BRIDGE, POST = 0.0010, 0.00064  # steel left at the surface, and half of the web in the middle (1.27 mm published)
HOLE_R, HOLE = 0.0438, 0.0046  # relief holes near the shaft
SKEW = np.radians(360 / 54 / 2)  # the rotor is stacked in four blocks, and the two in the middle sit further round. Half a slot, judged by a photo in the MotorXP teardown

E = np.array([np.sin(BETA), np.cos(BETA)])  # along the magnet, towards the surface
N = np.array([np.cos(BETA), -np.sin(BETA)])  # across it, towards the air gap: the way it is magnetised


def magnet():
    c, a, b = MAG_C, E * MAG_W / 2, N * MAG_T / 2
    return np.array([c + a + b, c - a + b, c - a - b, c + a - b])


def pockets():
    """the air on both ends of the magnet"""
    m = magnet()
    r = RRO - BRIDGE
    arc = [(r * np.cos(t), r * np.sin(t)) for t in np.radians(np.linspace(19.8, 27.0, 11))]
    outer = np.array([m[0], *arc, m[3]])
    x = m[1][0]
    inner = np.array([m[1], (x - 0.0004, POST), (m[2][0] + 0.0004, POST), m[2]])
    return outer, inner


def phase_of(slot):
    """(phase 0..2, sign) of the bars in one slot: q = 3, full pitch"""
    belt = slot % 9 // 3
    return (0, 2, 1)[belt], (1, -1, 1)[belt] * (-1) ** (slot // 9)


def slot():
    """outline of one slot, x along its middle, from inside the bore to the back iron"""
    o, w = SLOT_OPEN / 2, SLOT_W / 2
    a, b = RSI + SLOT_TIP, SLOT_OUT
    half = [(RSI - 0.0005, -o), (a, -o), (SLOT_IN, -w), (b - 0.0010, -w), (b - 0.0003, -w + 0.0006), (b, -w + 0.0013)]
    return np.array(half + [(x, -y) for x, y in half[::-1]])
