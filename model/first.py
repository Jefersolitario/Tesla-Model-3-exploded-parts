"""Pieces kept from the first version of this project, which was a sedan of its own design: body castings, arch liners, door and seat
frames, the climate unit, the computer boards. They are built once, in a process of their own, and kept in .cache."""

import pickle, subprocess, sys
from paths import CACHE

FILE = CACHE / 'first.pkl'
KEEP = 'biw_front_l biw_rear biw_floor biw_fire biw_beam_f biw_beam_r biw_shelf lin_fl lin_rl dfl_spk dfl_beam dfl_reg seat_l_frame seat_l_bfr st_air hvac ccb comp lv'.split()

if __name__ == '__main__':
    import exterior, structure, trim, cabin, systems
    from tree import Node

    P = exterior.build()
    G = trim.groups(P)
    found = {}
    for top in [
        structure.body_group(P),
        cabin.cabin_group(P),
        systems.lv_group(),
        Node('lv', 'Low-voltage battery', systems.lv_battery(), info='lv_battery'),
    ] + [g for g in G.values() if isinstance(g, Node)]:
        for n, _ in top.walk():
            found[n.id] = n
    pickle.dump([found[k] for k in KEEP], open(FILE, 'wb'))
else:
    if not FILE.exists():
        subprocess.run([sys.executable, __file__], check=True)
    OLD = {n.id: n for top in pickle.load(open(FILE, 'rb')) for n, _ in top.walk()}
