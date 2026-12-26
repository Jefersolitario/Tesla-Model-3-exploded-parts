# Tesla-Model-3-exploded-parts
Watch Tesla Model 3 explodes click and see componentes piece by piece 

![The car pulled apart, with labels on its main groups](docs/apart.jpg)

A 3D study model of a dual-motor Model 3 that runs in the browser, phones included. Slide to pull the car apart, then tap any section to open it further: the rear motor, its rotor, one bearing, the balls inside it. There are 693 parts in 117 groups, up to four levels deep. Tap the small i beside any name to read what that part does.

Press **Play** and the parts go back together and run:

| Open | Play shows |
| --- | --- |
| The whole car | A demo drive with the body turned to glass, or take over speed and steering yourself. |
| Rear drive unit | The motor cut open with its magnetic field, its electric field, or the gears. Set speed and torque; below zero it is a generator. |
| Final drive and differential | How the small gears let one wheel turn faster in a bend, and what happens when one wheel stands on ice. |
| Heat pump | Refrigerant and coolant moving through the pipes, colored by temperature, with the pressure and heat content of the cycle. Heat the cabin, cool it, or cool the battery. |
| Steering rack or steering wheel | Steering wheel, shaft, rack, tie rods and front wheels as one linkage. |
| Suspension, half shaft, wheel, compressor | Links over bumps, joints that bend while they turn, the circling scroll. |

![The rear motor cut open, with its magnetic field](docs/motor-field.jpg)

![The differential in a bend: the left side turns faster than the ring gear, the right side slower](docs/differential.jpg)

![The heat pump warming the cabin at minus ten degrees outside](docs/heat-pump.jpg)

![The car driving, with its body turned to glass](docs/drive.jpg)

## Open it

**[Open the 3D car](https://jefersolitario.github.io/Tesla-Model-3-exploded-parts/)**. The shapes are about 10 MB, so the first load takes a moment. The motor's field adds 1.3 MB the first time you play it.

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
- **Motor field:** solved here from Maxwell's equations with finite elements, on the motor's cross-section and with steel that saturates. The voltage it makes when it is spun is 3% above what MotorXP measured on the real motor. The peak torque is 7% above MotorXP's own calculation; they could not measure it. It is a 2D calculation, so the ends of the windings are left out. Losses in the steel are estimates. The front motor's field is not calculated.
- **Heat pump:** the refrigerant is real R1234yf (CoolProp). Which parts connect to which follows a published study and Tesla's service manual. The sizes of the compressor and the heat exchangers are estimates, so trust the trends more than the exact kilowatts. It shows steady states, no defrosting and no humidity beyond a fixed share.
- **Driving:** weight, air drag, power and gear ratio are published figures; tire drag, gear losses, grip and the split between the motors are typical values. The car moves on flat ground without rolling or pitching.
- **Steering and suspension:** every link keeps its length, and the wheels go where the links let them. The joint positions are drawn to fit this body. At full lock the turning circle comes out at 11.7 m, Tesla's figure.
- **Not moving yet:** the belt inside the steering rack, and the inside of the Octovalve when you switch the heat pump from one job to another.
- **"Typical design"** on a part means that no source confirms its layout for this car, so it is drawn the way such parts are usually built. The belt and ball nut in the steering rack are one example.
- **Known flaw:** with the car closed, the inner body castings still overlap some suspension links, the rear springs, the rear oil cooler and the rear seat, by up to 5 cm. You can't see it from outside.
- **Still in one piece:** seat motors and window lifts.

## What is where

| Folder | Contents |
| --- | --- |
| `web/` | The page. `app.js` handles touch and levels, `engine.js` draws the light and materials, `assembly.js` moves the parts, `what.js` says what each part does, `parts.js` holds the line shown when a part is open. `play.js` runs Play: `drive.js` has the forces, `motion.js` the linkages and joints, `motor.js` the field, `heat.js` the heat pump. The `.json` and `.bin.txt` files are written by the build. |
| `model/` | The Python that makes the shapes. `car.py` puts the car together, `driveunit.py` and `battery.py` draw the big units, and the `deep_*.py` files draw what is inside brakes, joints, dampers, pumps and valves. `climate.py` holds the climate unit and all pipes. The physics is in `motor_solver.py` and `motor_field.py` (Maxwell's equations), `linkage.py` (suspension and steering) and `heat_cycle.py` (refrigerant). |
| `checks/` | Tests for the page and the geometry. |

## Rebuild the shapes

This needs the Blender file of the body, which is not in this repository. Without it you can still run the page and change everything in `web/`.

```
pip install -r requirements.txt bpy
python3 model/read_blend.py path/to/Model-3-Studio.blend
python3 model/car.py
```

`bpy` is Blender as a Python package, and each release needs one exact Python version (3.13 for Blender 5.3). If it won't install, run the second step inside Blender instead: `blender -b path/to/Model-3-Studio.blend -P model/read_blend.py`. The build takes about a minute.

The motor's field needs no Blender file. Change the currents, the magnets or the steel, and solve it again in about 10 minutes on two cores:

```
rm -f .cache/motor_fields.npz
python3 model/motor_field.py
```

When you change a file in `web/`, raise every `?v=` in `web/index.html`, or returning visitors can get old and new files mixed.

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
npm run touch                           # uses the page like a finger would: taps, slider, zoom, Play
npm run physics                         # do the pictures in Play agree with the numbers beside them?
npm run parts                           # counts parts, finds missing texts
npm run cover                           # finds parts that stay hidden behind others
npm run version                         # do all files on the page carry the same version number?
```

## Credits

- The body, glass, lights, seats, dashboard and rims are adapted from [2024 Tesla Model 3](https://sketchfab.com/3d-models/2024-tesla-model-3-fd22be415215453693d67e33aa7812d0) by RBLXSupercars, licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Changes: split into parts, given thickness, new materials, one gap closed in each front wheel arch.
- Drawn with [three.js](https://threejs.org) (MIT license). The typeface is [Barlow](https://github.com/jpt/barlow) (SIL Open Font License).
- Motor dimensions, windings and measurements: [MotorXP's analysis of the Model 3 rear motor](https://motorxp.com/wp-content/uploads/mxp_analysis_TeslaModel3.pdf). Steel: the M-19 curve published with [FEMM](https://www.femm.info).
- Heat pump layout: [Energies 2022, 15(17), 6118](https://www.mdpi.com/1996-1073/15/17/6118). Refrigerant data: [CoolProp](https://github.com/CoolProp/CoolProp) (MIT license). Mesh for the field: [Triangle](https://www.cs.cmu.edu/~quake/triangle.html).
- The other sources for the figures are listed in the About panel of the page.

This is an independent study model. It is not made by or for Tesla.
