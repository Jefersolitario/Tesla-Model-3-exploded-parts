# Tesla-Model-3-exploded-parts
Watch Tesla Model 3 explodes click and see componentes piece by piece 

![The car pulled apart, with labels on its main groups](docs/apart.jpg)

A 3D study model of a dual-motor Model 3 that runs in the browser, phones included. Slide to pull the car apart, then tap any section to open it further: the rear motor, its rotor, one bearing, the balls inside it. There are 653 parts in 115 groups, up to four levels deep. Tap the small i beside any name to read what that part does.

![The rear drive unit, opened](docs/drive-unit.jpg)

## Open it

**[Open the 3D car](https://jefersolitario.github.io/Tesla-Model-3-exploded-parts/)**. The shapes are about 10 MB, so the first load takes a moment.

To run it on your own computer instead, it has to come from a web server; opening `index.html` as a file doesn't work. Python has a small server built in:

```
git clone https://github.com/Jefersolitario/Tesla-Model-3-exploded-parts.git
cd Tesla-Model-3-exploded-parts/web
python3 -m http.server
```

Then open http://localhost:8000. The first visit needs internet, for three.js and the fonts.

## How far to trust it

- **Outside, cabin and rims** come from a 3D model of the car (see Credits).
- **Everything inside** is drawn in Python to fit that body. Tooth counts, cell counts, disc and pad sizes and power ratings are published figures, and the About panel on the page links to each source. All other dimensions are approximate, so don't measure from them.
- **"Typical design"** on a part means that no source confirms its layout for this car, so it is drawn the way such parts are usually built. The belt and ball nut in the steering rack are one example.
- **Known flaw:** with the car closed, the inner body castings still overlap some suspension links, the rear springs, the rear oil cooler and the rear seat, by up to 5 cm. You can't see it from outside.
- **Still in one piece:** seat motors, window lifts and the climate unit.

## What is where

| Folder | Contents |
| --- | --- |
| `web/` | The page. `app.js` handles touch and levels, `engine.js` draws the light and materials, `assembly.js` moves the parts, `what.js` says what each part does, `parts.js` holds the line shown when a part is open. `car.json` and `car.bin.txt` are the shapes, written by the build. |
| `model/` | The Python that makes the shapes. `car.py` puts the car together, `driveunit.py` and `battery.py` draw the big units, and the `deep_*.py` files draw what is inside brakes, joints, dampers, pumps and valves. |
| `checks/` | Tests for the page and the geometry. |

## Rebuild the shapes

This needs the Blender file of the body, which is not in this repository. Without it you can still run the page and change everything in `web/`.

```
pip install -r requirements.txt bpy
python3 model/read_blend.py path/to/Model-3-Studio.blend
python3 model/car.py
```

`bpy` is Blender as a Python package, and each release needs one exact Python version (3.13 for Blender 5.3). If it won't install, run the second step inside Blender instead: `blender -b path/to/Model-3-Studio.blend -P model/read_blend.py`. The build takes about a minute.

## Checks

These need a finished build:

```
python3 checks/gears.py                 # runs the gears, oil pumps and compressor: do they ever cut into each other?
python3 checks/overlap.py sub_r+dur     # do two neighboring groups run into each other?
python3 checks/visible.py               # what can you see from outside while the car is closed?
```

These only need the page:

```
cd checks
npm install
npx playwright install chromium         # or set CHROME to the path of an installed Chrome
npm run touch                           # uses the page like a finger would: taps, slider, zoom, spin
npm run parts                           # counts parts, finds missing texts
npm run cover                           # finds parts that stay hidden behind others
```

## Credits

- The body, glass, lights, seats, dashboard and rims are adapted from [2024 Tesla Model 3](https://sketchfab.com/3d-models/2024-tesla-model-3-fd22be415215453693d67e33aa7812d0) by RBLXSupercars, licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Changes: split into parts, given thickness, new materials, one gap closed in each front wheel arch.
- Drawn with [three.js](https://threejs.org) (MIT license). The typeface is [Barlow](https://github.com/jpt/barlow) (SIL Open Font License).
- The sources for the figures are listed in the About panel of the page.

This is an independent study model. It is not made by or for Tesla.
