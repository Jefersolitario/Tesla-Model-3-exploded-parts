"""Where things live, and how a finished build gets into web/."""

import base64, os, pickle, re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
WEB = ROOT / 'web'
CACHE = ROOT / '.cache'
CACHE.mkdir(exist_ok=True)  # not in git: the scene read from Blender and the last build


def scene():
    f = CACHE / 'scene.pkl'
    if not f.exists():
        raise SystemExit('No scene yet. Run first:  python3 model/read_blend.py path/to/Model-3-Studio.blend')
    return pickle.load(open(f, 'rb'))


def pack():
    """the page fetches its shapes as text, because not every host serves binary files"""
    data = base64.b64encode((CACHE / 'car.bin.gz').read_bytes()).decode()
    (WEB / 'car.bin.txt').write_text(data)
    (WEB / 'car.json').write_bytes((CACHE / 'car.json').read_bytes())
    app = WEB / 'app.js'
    s = app.read_text()
    app.write_text(re.sub(r'const BYTES = \d+;', 'const BYTES = %d;' % len(data), s))
    print('web/car.bin.txt: %.1f MB' % (len(data) / 1e6))
