"""What the inverter and the steel turn into heat, for both motors.

Fitted to the efficiency map that the Technical University of Munich measured on the rear motor and inverter of a Model 3 (World Electric
Vehicle Journal 15, 268, 2024). checks/measured.mjs compares the two point by point."""

import numpy as np

VOLTS = 0.60  # highest phase voltage (peak) as a share of the battery's: a little beyond clean sine waves
STEEL = 1.6  # the steel in a finished motor loses this many times more than the maker's strip: cutting, pressing, harmonics


def inverter(amps, volts):
    """W for a peak current and a peak voltage per phase: electronics, switching and stray losses, and the resistance of the switches"""
    return 250.0 + (0.4 + 2.0 * np.minimum(volts / 150.0, 1)) * amps + 0.0045 * amps**2


def steel_loss(f, b, kg):
    """W for kg of steel at f hertz and b tesla: one part grows with f, the other, from eddy currents, with f squared"""
    return STEEL * kg * (0.016 * f * b**1.8 + 3.0e-5 * (f * b) ** 2)
