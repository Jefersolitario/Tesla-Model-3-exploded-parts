"""The heat pump as a machine: how much heat moves, at what temperatures, for how much electricity.

    python3 model/heat_cycle.py

The refrigerant is real R1234yf (CoolProp's equations of state). Tesla doesn't publish the sizes of the compressor and the heat exchangers.
Here they are chosen so that heating matches what a laboratory measured on a 2022 Model 3 Long Range (World Electric Vehicle Journal 17,
168, 2026): the heat the cabin needs, and how much electricity that takes once the car is warm, at -10, -7 and 0 C. Cooling uses the same
compressor and has no such measurement behind it.

Steady state only. Two unknowns, the evaporating and the condensing temperature, follow from two balances: what the refrigerant picks up
in the cold heat exchanger must equal what that exchanger can pass at that temperature, and the same on the hot side.

Writes web/heat.json: tables over outside temperature and compressor speed for three jobs, plus the saturation curve for the chart."""

import json

import numpy as np
from CoolProp.CoolProp import PropsSI
from scipy.optimize import brentq, fsolve

import climate as CL
from paths import WEB

F = "R1234yf"
K = 273.15
SWEPT = 34e-6  # m3 per turn of the scroll
MOTOR = 0.87  # compressor motor and its inverter
AIR = dict(heat=0.070 * 1006, cabin=0.135 * 1006)  # W/K of the air through the climate unit: 0.07 kg/s to heat, 0.135 to cool
CABIN = 22.0
E_COND, E_EVAP, WET = 0.88, 0.80, 0.75  # effectiveness of the two cores; share of the cooling that lowers the temperature rather than drying the air
COOL = dict(chiller=(560, 0.80), lcc=(700, 0.865), battery=(850, 0.75))  # W/K of the coolant stream, effectiveness
RADIATOR = dict(heat=300.0, cabin=600.0, battery=600.0)  # W per K between the coolant that enters it and the outside air: half as much in winter, with cold thick coolant and frost
DRIVE_HEAT = 500.0  # W from motors and inverters at a steady cruise
BATTERY_UA = 1500.0
PACK_R = 0.031  # ohms, warm


def props(out, a, x, b, y):
    return PropsSI(out, a, x, b, y, F)


def cycle(te, tc, rpm, sub=5.0, sup=2.0):
    """states 1 suction, 2 discharge, 3 after the condenser, 4 after the valve; temperatures in C"""
    lo, hi = props("P", "T", te + K, "Q", 1), props("P", "T", tc + K, "Q", 0)
    r = hi / lo
    h1, s1, d1 = (props(q, "P", lo, "T", te + sup + K) for q in "HSD")
    ideal = props("H", "P", hi, "S", s1)
    fill = np.clip(0.97 - 0.035 * (r - 1), 0.55, 0.97)
    # share of the work that ideal compression would need: best near a pressure ratio of 3, and falling as the ratio grows in the cold
    good = np.clip(0.66 - 0.03 * max(r - 3, 0) - 0.04 * max(2.4 - r, 0) - 0.08 * np.exp(-rpm / 1200), 0.35, 0.66)
    h2 = h1 + (ideal - h1) / good
    h3 = props("H", "P", hi, "T", tc - sub + K)
    m = SWEPT * rpm / 60 * d1 * fill
    return dict(lo=lo, hi=hi, h1=h1, h2=h2, h3=h3, m=m, d1=d1, w=m * (h2 - h1) / MOTOR, ratio=r)


HOT = 72.0  # the control unit slows the compressor before the refrigerant condenses hotter than this


def job(kind, out, rpm):
    """one working point; the compressor slows down where the pressure would get too high"""
    r = steady(kind, out, rpm)
    if r is None or r["tc"] > HOT:
        a, b = 300.0, float(rpm)
        for _ in range(22):
            c = (a + b) / 2
            r = steady(kind, out, c)
            a, b = (c, b) if r is not None and r["tc"] <= HOT else (a, c)
        rpm = a
        r = steady(kind, out, a)
    return dict(r, n=float(rpm))


LIFT = 10.0  # least difference between condensing and evaporating temperature


def steady(kind, out, rpm):
    c_ch, e_ch = COOL["chiller"]
    c_l, e_l = COOL["lcc"]
    c_b, e_b = COOL["battery"]
    air, rad = AIR.get(kind), RADIATOR[kind]
    air_in = (0.4 * out + 0.6 * CABIN) if kind == "heat" else (0.3 * out + 0.7 * (CABIN + 1))

    def cold(te):
        """heat the cold side can deliver at te, and the stream temperatures around it"""
        if kind == "heat":  # chiller, fed by coolant that comes from the radiator and the motors
            # q = e C (ti - te), q = R (out - to) + drive, to = ti - q/C
            a = np.array([[1, -e_ch * c_ch], [1 - rad / c_ch, rad]])
            q, ti = np.linalg.solve(a, [-e_ch * c_ch * te, rad * out + DRIVE_HEAT])
            return q, ti, ti - q / c_ch
        if kind == "cabin":
            dry = E_EVAP * air * (air_in - te)
            return dry / WET, air_in, air_in - dry / air
        # battery at 35 C: q = e C (ti - te) = eb C (35 - to), to = ti - q/C
        eb = 1 - np.exp(-BATTERY_UA / c_b)
        a = np.array([[1, -e_b * c_b], [1 - eb, eb * c_b]])
        q, ti = np.linalg.solve(a, [-e_b * c_b * te, eb * c_b * 35.0])
        return q, ti, ti - q / c_b

    def hot(tc):
        if kind == "heat":
            q = E_COND * air * (tc - air_in)
            return q, air_in, air_in + q / air
        # liquid-cooled condenser, its coolant cooled by the radiator: q = e C (tc - ti), q + drive = R (to - out), to = ti + q/C
        d = DRIVE_HEAT if kind == "cabin" else 0
        a = np.array([[1, e_l * c_l], [1 - rad / c_l, -rad]])
        q, ti = np.linalg.solve(a, [e_l * c_l * tc, -rad * out - d])
        return q, ti, ti + q / c_l

    def miss(x):
        te, tc = np.clip(x[0], -39, 40), np.clip(x[1], -20, 88)
        c = cycle(te, max(tc, te + 3), rpm)
        return [(cold(te)[0] - c["m"] * (c["h1"] - c["h3"])) / 1e3, (hot(tc)[0] - c["m"] * (c["h2"] - c["h3"])) / 1e3]

    start = dict(heat=(out - 8, 40), cabin=(8, out + 18), battery=(12, out + 18))[kind]
    for d in (0, -6, 6, -12, 12):
        x, _, ok, _ = fsolve(miss, (start[0] + d, start[1] + d), full_output=True)
        if ok == 1 and max(abs(np.array(miss(x)))) < 1e-3 and x[1] < 88:
            break
    else:
        return None
    te, tc = x
    if tc < te + LIFT:  # the fan slows down to keep enough pressure for the expansion valve
        te = brentq(lambda t: cold(t)[0] - (lambda c: c["m"] * (c["h1"] - c["h3"]))(cycle(t, t + LIFT, rpm)), -39, 45)
        tc = te + LIFT
    c = cycle(te, tc, rpm)
    qc, ci, co = cold(te)
    qh, hi_, ho = hot(tc)
    if tc == te + LIFT:
        qh = c["m"] * (c["h2"] - c["h3"])
        hi_ = air_in if kind == "heat" else tc - qh / (e_l * c_l)
        ho = hi_ + qh / (air if kind == "heat" else c_l)
    t2 = props("T", "P", c["hi"], "H", c["h2"]) - K
    return dict(te=te, tc=tc, t1=te + 2, t2=t2, t3=tc - 5, lo=c["lo"] / 1e5, hi=c["hi"] / 1e5, h1=c["h1"] / 1e3, h2=c["h2"] / 1e3, h3=c["h3"] / 1e3,
                m=c["m"] * 1e3, d1=c["d1"], d2=props("D", "P", c["hi"], "H", c["h2"]), d3=props("D", "P", c["hi"], "H", c["h3"]),
                qh=qh, qc=qc, w=c["w"], ci=ci, co=co, hi_=hi_, ho=ho)  # fmt: skip


def need(kind, out):
    """W the cabin asks for: through walls and glass and with fresh air; for the battery, what 170 kW of charging makes.
    Heating: the same laboratory's car with a plain electric heater settled at about 2.7 kW at -10 C and 2.1 kW at 0 C"""
    if kind == "heat":
        return 75 * (CABIN - out) + 350
    if kind == "cabin":
        return max(500, (95 * (out - CABIN) + 900) / WET)
    return PACK_R * (170e3 / 355) ** 2


JOBS = dict(heat=np.arange(-20, 16, 5.0), cabin=np.arange(20, 46, 5.0), battery=np.arange(20, 46, 5.0))
RPM = np.array([800, 1600, 2600, 3600, 4800, 6000, 7200, 8600.0])
KEYS = "te tc t1 t2 t3 lo hi h1 h2 h3 m d1 d2 d3 qh qc w ci co hi_ ho n".split()


def main():
    data = dict(keys=KEYS, rpm=RPM.tolist(), jobs={}, fluid=F)
    for kind, outs in JOBS.items():
        rows = [[job(kind, t, n) for n in RPM] for t in outs]
        auto = []
        print(f"\n{kind}: outside, speed, evaporating/condensing C, heat in/out kW, electric kW, performance")
        for t, r in zip(outs, rows):
            cap = np.array([q["qh" if kind == "heat" else "qc"] for q in r])
            auto.append(float(np.interp(need(kind, t), cap, RPM)))
            a = job(kind, t, auto[-1])
            good = a["qh" if kind == "heat" else "qc"] / a["w"]
            print(
                f"{t:6.0f} {auto[-1]:6.0f}   {a['te']:6.1f} {a['tc']:6.1f}   {a['qc'] / 1e3:5.2f} {a['qh'] / 1e3:5.2f}   {a['w'] / 1e3:5.2f}  {good:4.1f}   air/coolant out {a['ho'] if kind == 'heat' else a['co']:.0f} C, discharge {a['t2']:.0f} C, {a['lo']:.1f} to {a['hi']:.1f} bar, full speed {cap[-1] / 1e3:.1f} kW"
            )
            assert abs(a["qh"] - a["qc"] - a["w"] * MOTOR) < 2, "energy does not balance"
        data["jobs"][kind] = dict(
            out=outs.tolist(),
            auto=[round(x) for x in auto],
            rows=[[[round(q[k], 2 if k in ("lo", "hi") else 0 if k in ("qh", "qc", "w", "n") else 1) for k in KEYS] for q in r] for r in rows],
        )
    T = np.r_[np.arange(-40, 90, 5.0), 90, 92, 93.5, 94.4]
    data["dome"] = [
        [
            round(props("P", "T", t + K, "Q", 0) / 1e5, 3),
            round(props("H", "T", t + K, "Q", 0) / 1e3, 1),
            round(props("H", "T", t + K, "Q", 1) / 1e3, 1),
        ]
        for t in T
    ]
    data["paths"] = CL.flows()
    data["place"] = dict(
        evap=CL.EVAP,
        cond=CL.COND,
        fan=CL.FAN,
        acc=CL.ACC,
        lcc=CL.LCC,
        pumps=CL.PUMPS,
        rad=[CL.pk((2.026, y, z)) for y, z in ((0.300, 0.535), (-0.300, 0.535), (0.300, 0.235), (-0.300, 0.235))],
    )
    data["motor"] = MOTOR
    data["pack"] = PACK_R
    (WEB / "heat.json").write_text(json.dumps(data, separators=(",", ":"), default=float))
    print(f"\nweb/heat.json {(WEB / 'heat.json').stat().st_size // 1000} kB")


if __name__ == "__main__":
    main()
