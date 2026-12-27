# Tesla-Model-3-exploded-parts
Watch Tesla Model 3 explodes click and see componentes piece by piece 

![The car pulled apart, with labels on its main groups](docs/apart.jpg)

A 3D study model of a dual-motor Model 3 that runs in the browser, phones included. Slide to pull the car apart, then tap any section to open it further: the rear motor, its rotor, one bearing, the balls inside it. There are 693 parts in 117 groups, up to four levels deep. Tap the small i beside any name to read what that part does.

Press **Play** and the parts go back together and run:

| Open | Play shows |
| --- | --- |
| The whole car | A demo drive with the body turned to glass, or take over speed and steering yourself. |
| Rear drive unit | The motor cut open with its magnetic field, the same field in three dimensions, its electric field, or the gears. Set speed and torque; below zero it is a generator. |
| Front drive unit | An induction motor: the turning field, the same field in three dimensions, the currents it drives through the rotor's bars, how they loop back through the rings at both ends, and the slip. |
| Final drive and differential | How the small gears let one wheel turn faster in a bend, and what happens when one wheel stands on ice. |
| Heat pump | Refrigerant and coolant moving through the pipes, colored by temperature, with the pressure and heat content of the cycle. Heat the cabin, cool it, or cool the battery. |
| Steering rack or steering wheel | Steering wheel, shaft, rack, tie rods and front wheels as one linkage. |
| Suspension, half shaft, wheel, compressor | Links over bumps, joints that bend while they turn, the circling scroll. |

Each row is one entry of [`KINDS`](web/play.js#L21): which parts are on stage, which turn to glass, the camera, the sliders and the numbers shown. [`Play.step`](web/play.js#L146) runs once per picture.

![The rear motor cut lengthwise. The near half is gone and only its field is left: flat lines along the steel, swirling lines past both ends](docs/motor-3d.jpg)

![The rear motor cut open, with its magnetic field](docs/motor-field.jpg)

![The cage of the front motor's rotor, colored by how dense the current is. Arrows run along the bars and turn around in the ring at each end](docs/front-cage.jpg)

![The differential in a bend: the left side turns faster than the ring gear, the right side slower](docs/differential.jpg)

![The heat pump warming the cabin at minus ten degrees outside](docs/heat-pump.jpg)

![The car driving, with its body turned to glass](docs/drive.jpg)

## Open it

**[Open the 3D car](https://jefersolitario.github.io/Tesla-Model-3-exploded-parts/)**. The shapes are about 10 MB, so the first load takes a moment. The fields of the motors add 0.3 to 1.6 MB the first time you play them.

To run it on your own computer instead, it has to come from a web server; opening `index.html` as a file doesn't work. Python has a small server built in:

```
git clone https://github.com/Jefersolitario/Tesla-Model-3-exploded-parts.git
cd Tesla-Model-3-exploded-parts/web
python3 -m http.server
```

Then open http://localhost:8000. The first visit needs internet, for three.js and the fonts.

**In the code:** [`index.html`](web/index.html) is the page and its About text. [`app.js`](web/app.js) loads the shapes and handles touch, levels and labels. [`assembly.js`](web/assembly.js) pulls the parts apart.

## How the model was built

**Body, glass, lights, cabin and rims** come from a Blender model (see Credits). [`read_blend.py`](model/read_blend.py) opens it inside Blender's own Python and writes the surfaces out as plain arrays. [`body.py`](model/body.py) then sorts them into parts: doors, hood, seats, lamps. The shape is not touched. Panels only get a back side and a 1 to 2 mm edge, so that they look solid when you pull them off.

**Everything inside is written as Python code.** No drawing program was used. Each part is a function that returns triangles, and there are four ways to make them:

| Method | Used for |
| --- | --- |
| Spin an outline around an axis | Shafts, bearings, seals, pistons, discs |
| Push a flat outline through space | Gears (real involute teeth, twisted for the helix), steel sheets of the motor, magnets, brackets |
| Pull a circle or a rectangle along a path | Hoses, pipes, cables, coil springs, the copper bars of the windings |
| Describe the shape as a formula | Castings such as the motor housing, knuckles and calipers |

The last one is the interesting one. A *signed distance function* tells for any point how far it is from the surface of the part, negative inside. Boxes, cylinders and tubes written this way can be added and subtracted, and a smooth minimum melts them together with the round corners of cast metal. A marching cubes pass then finds the surface and turns it into triangles.

All parts hang in one tree: 693 parts in 117 groups. Each one knows its parent and the direction in which it comes off, and that is all the page needs to pull the car apart at any level. [`car.py`](model/car.py) builds the tree and packs it. Things that repeat, such as battery cells, bolts and bearing balls, are stored once, and the right side of the car is the left side mirrored. That way 1.4 million stored triangles fit into 10 MB.

**Where the dimensions come from:** published figures and teardowns first, and the space inside this body second. Tooth counts, slots, magnets, cells, discs and pads are sourced; most other sizes are not (see "How far to trust it").

**In the code:**

| Step | Where |
| --- | --- |
| Read the Blender file | [`read_blend.py`](model/read_blend.py) |
| Sort the body into parts, give panels a back and an edge | [`body.py`](model/body.py): [`exterior`](model/body.py#L238), [`cabin`](model/body.py#L482), [`rim`](model/body.py#L603), [`solid`](model/body.py#L22) |
| Spin an outline | [`geom.py`](model/geom.py): [`lathe`](model/geom.py#L415) |
| Push an outline through space | [`extrude`](model/geom.py#L310), [`gear_outline`](model/geom.py#L688), [`helical_gear`](model/geom.py#L711) |
| Pull along a path | [`sweep`](model/geom.py#L546), [`tube`](model/geom.py#L620), [`pipe`](model/geom.py#L658), [`coil_spring`](model/geom.py#L783) |
| Shapes as formulas | [`SDF`](model/geom.py#L803), with [`_smin`](model/geom.py#L796) for the round corners and [`SDF.mesh`](model/geom.py#L859) for the marching cubes |
| Motors, gearbox, inverter | [`driveunit.py`](model/driveunit.py): [`stator_core`](model/driveunit.py#L102), [`windings`](model/driveunit.py#L119), [`rotor_pm`](model/driveunit.py#L247), [`rotor_im`](model/driveunit.py#L319), [`differential`](model/driveunit.py#L454), [`housings`](model/driveunit.py#L532), [`inverter`](model/driveunit.py#L658) |
| Battery | [`battery.py`](model/battery.py): [`cell_parts`](model/battery.py#L50), [`module`](model/battery.py#L212), [`penthouse`](model/battery.py#L381) |
| Tires, brakes, wheel bearings | [`deep_wheel.py`](model/deep_wheel.py): [`tire`](model/deep_wheel.py#L136), [`caliper_front`](model/deep_wheel.py#L249), [`caliper_rear`](model/deep_wheel.py#L351), [`wheel_bearing`](model/deep_wheel.py#L615) |
| Suspension and steering rack | [`deep_up.py`](model/deep_up.py): [`front_upright`](model/deep_up.py#L158), [`rear_upright`](model/deep_up.py#L219), [`lateral_link`](model/deep_up.py#L503); [`deep_sus.py`](model/deep_sus.py): [`damper`](model/deep_sus.py#L43), [`rack`](model/deep_sus.py#L399) |
| Drive shafts, bearings, oil pump | [`deep_drive.py`](model/deep_drive.py): [`half_shaft`](model/deep_drive.py#L16), [`bearing_parts`](model/deep_drive.py#L252), [`oil_pump`](model/deep_drive.py#L305) |
| Compressor, Octovalve, pumps | [`deep_cool.py`](model/deep_cool.py): [`compressor`](model/deep_cool.py#L26), [`octovalve`](model/deep_cool.py#L130), [`coolant_pump`](model/deep_cool.py#L237) |
| Climate unit and all pipes | [`climate.py`](model/climate.py): [`unit`](model/climate.py#L89), [`exchangers`](model/climate.py#L197), [`flows`](model/climate.py#L252) |
| Steering shaft with its joints | [`steer_shaft.py`](model/steer_shaft.py): [`fork`](model/steer_shaft.py#L45), [`cross`](model/steer_shaft.py#L58), [`parts`](model/steer_shaft.py#L70) |
| The tree, mirrored sides, fewer triangles, packing | [`tree.py`](model/tree.py): [`Node`](model/tree.py#L9), [`Node.mirrored`](model/tree.py#L50), [`simp`](model/tree.py#L122), [`export`](model/tree.py#L299) |
| The whole car | [`car.py`](model/car.py) |

## Why it looks real

Three.js talks to the graphics chip, but the picture itself is made by a renderer written for this page ([`engine.js`](web/engine.js)). It copies what a car photographer does.

1. **A studio instead of a lamp.** Six large softboxes stand around the car. Every glossy pixel works out where its reflected ray hits those boxes, so the highlights run along the body lines with crisp edges, as in a studio photo. Rough metal uses the same studio, blurred.
2. **Shadows from the whole studio.** A big light throws a soft shadow. To get it, each step picks one direction in the studio, bright areas more often, renders a hard shadow from there and adds it to the light stored at every vertex and on the floor. About a hundred hard shadows add up to a soft one, dark where parts nearly touch. When the picture stands still, it keeps refining and shifts by a fraction of a pixel each time, which smooths all edges.
3. **Paint in three layers.** A red metallic base, tiny flakes that each tilt a little differently, and clear lacquer on top. The lacquer reflects 4% when you look straight at it and almost everything at a flat angle (the Fresnel effect). That change is what makes paint look like paint.
4. **52 materials** described by color, roughness, how metallic they are and whether they carry a clear coat.
5. **Fine grain without photos.** Cast metal, brushed metal, leather, fabric and the thin sheets of the motor get their texture from formulas, projected from three sides.
6. **A camera's finish.** A little glow around very bright spots, slightly darker corners, and a tone curve that keeps the red red instead of washing it out.

To keep this fast on a phone, the whole car is drawn as two objects: everything solid, and the glass. A small table holds the position of each part. Pulling the car apart, or pressing Play, only changes numbers in that table.

**In the code**, all in [`engine.js`](web/engine.js):

| Step | Where |
| --- | --- |
| 1. Softboxes and their reflections | [`LIGHTS`](web/engine.js#L68), [`STUDIO`](web/engine.js#L152); blurred for rough metal: [`buildDome`](web/engine.js#L100) |
| 2. Soft shadows | [`Engine.sample`](web/engine.js#L693) takes one direction, [`FS_VLIGHT`](web/engine.js#L387) adds it to the vertices, [`FS_FLIGHT`](web/engine.js#L392) to the floor |
| 3. Paint, metal, plastic | [`FS_OPAQUE`](web/engine.js#L249); glass: [`FS_GLASS`](web/engine.js#L340), [`FS_GHOST`](web/engine.js#L359) |
| 4. Materials | [`MAT`](web/engine.js#L11) |
| 5. Fine grain | [`detailTextures`](web/engine.js#L440) |
| 6. Glow and tone curve | [`Engine.bloom`](web/engine.js#L733), [`FS_OUT`](web/engine.js#L430) |
| The table with the position of each part | written by [`Engine.setPart`](web/engine.js#L672), read by [`XFORM`](web/engine.js#L134), filled by [`Assembly.update`](web/assembly.js#L29) |

## How the simulations work

The rule is the same everywhere: solve the hard physics ahead of time in Python, store the result in a compact form, and let the phone put it together again 60 times a second for whatever speed, torque or temperature you choose.

**Rear motor: magnetic and electric field on a slice**

The flux density comes from a potential $A$ that obeys Maxwell's equations for slow fields:

$$\nabla\cdot(\nu\,\nabla A) = -J - J_{magnets}, \qquad B = \nabla\times A, \qquad E = -\frac{\partial A}{\partial t}$$

$\nu$ is one over the permeability. In steel it depends on the field itself, because steel saturates, so the equations are not linear. The cross-section is cut into small triangles (the finite element method) and Newton's method finds the answer. This is done for 91 pairs of currents at 27 rotor positions, 2,457 solutions in total. They resemble each other, so they can be written as sums of 32 patterns in the stator and 24 in the rotor. The phone adds up those patterns, draws the lines of constant $A$, which are the flux lines, and gets the electric field from how fast $A$ changes.

The rotor is stacked in four blocks, and the two in the middle sit half a slot further round. That smooths the torque. So there are always two pictures, one for each kind of block, and torque and voltage are their mean.

*In the code:* the cross-section is in [`motor_geom.py`](model/motor_geom.py). [`motor_solver.py`](model/motor_solver.py) has the mesh ([`mesh_stator`](model/motor_solver.py#L106), [`mesh_rotor`](model/motor_solver.py#L139)), the steel curve ([`steel`](model/motor_solver.py#L47)), Newton's method ([`Motor.solve`](model/motor_solver.py#L242)), torque and flux ([`Motor.torque`](model/motor_solver.py#L287), [`Motor.linkage`](model/motor_solver.py#L298)). [`motor_field.py`](model/motor_field.py) runs all currents and positions ([`one`](model/motor_field.py#L74)) and finds the patterns ([`patterns`](model/motor_field.py#L117)). On the page, [`motor.js`](web/motor.js) adds the patterns up ([`MotorField.solve`](web/motor.js#L31)) and draws them ([`MotorField.mesh`](web/motor.js#L91)). The colors and the smooth lookup are in [`paint.js`](web/paint.js).

**Rear motor: the same field in three dimensions**

A slice is right in the middle of the motor and wrong at its ends, where flux leaks into the air and the currents run around the motor instead of along it. So the slice is pulled along the shaft into 272,000 prisms, with the space past the steel and the leaning copper bars in it. Here the field strength is split in two:

$$H = T_0 - \nabla W, \qquad \nabla\times T_0 = J, \qquad \nabla\cdot B(H) = 0$$

$T_0$ is easy to write down: any field whose curl is the current. $W$ is one unknown number per node, 142,000 of them. One solution takes about 20 seconds, and there are 84, for 12 pairs of currents at 7 rotor positions. On a flat slice this method and the one above agree within about 1%, although they have little in common.

The ends change little: 0.6% less voltage without current, and about 2% less torque at full current. But they look very different. A few millimeters past the steel, and seen from the turning rotor, the field stands almost still. That is what lets the phone follow its lines through space whenever you move a slider, and then only turn them.

*In the code:* [`field3d.py`](model/field3d.py) sets up the prisms and the currents ([`Motor3D._currents`](model/field3d.py#L243)), solves ([`Motor3D.solve`](model/field3d.py#L295)) and samples the space past the steel ([`beyond`](model/field3d.py#L344)). The slow inner part is C ([`assemble`](model/field3d.c#L44)). On the page, [`field3d.js`](web/field3d.js) mixes the stored fields ([`Space.blend`](web/field3d.js#L21)), follows the lines ([`Space.trace`](web/field3d.js#L39)) and draws them ([`Space.mesh`](web/field3d.js#L51)).

**Front motor: an induction motor**

Nobody feeds its rotor. The field turns a little faster than the rotor, so the flux through each bar keeps changing, and that drives a current through it. In steady driving the picture stands still when you turn with the field. So one solution with Newton's method is enough for one load, with one extra unknown, the size of the wave of bar currents. The extra equation says that this wave must leave the rotor's flux pointing along the field. The slip follows from Faraday's law:

$$\omega_{slip} = \frac{I_{bar}\,R_{bar}}{L\,A_{rotor}}$$

This is solved for 55 loads. Every bar sees the same field as its neighbor, only a little later, and so does every group of five slots. So the file holds one bar and five slots, as waves in time, and the page puts the whole motor together from them.

![The front motor cut open: currents in the copper, and the opposite currents they cause in the rotor's bars](docs/front-currents.jpg)

*In the code:* [`front_geom.py`](model/front_geom.py) has the shape, [`front_solver.py`](model/front_solver.py) the solver ([`Induction.solve`](model/front_solver.py#L177)) and [`front_field.py`](model/front_field.py) the loads ([`one`](model/front_field.py#L107)), the waves ([`waves`](model/front_field.py#L99)) and the slip and best currents ([`operating`](model/front_field.py#L202)). On the page, [`front.js`](web/front.js) puts it together ([`FrontField.solve`](web/front.js#L23)) and draws it ([`FrontField.mesh`](web/front.js#L72)).

**Front motor: in three dimensions, with the rings that close the loops**

An induction motor depends on its ends more than one with magnets. Every ampere in a bar has to come back, and it does so through an aluminum ring at each end of the rotor. A flat slice knows nothing of that.

First comes the current itself. The bars under one pole all feed the ring, and those under the next pole take the current back. How it spreads in the metal follows from two laws, that no current gets lost and that it flows where the electric field pushes it:

$$\nabla\cdot J = 0, \qquad \rho J = -\nabla\varphi + E_{bar}$$

The unknowns are the currents through every face of every little prism of aluminum. That way the first law holds exactly. The result: a ring carries 5.9 times the current of one bar, and the two rings make 42% of the rotor's heat. The usual textbook formula gets the resistance of the whole cage right within 3%.

Then comes the field, with the same split as for the rear motor. The current in the cage is unknown too, because nobody feeds it. Its shape is the wave from the first step, and only its size $I$ is missing. Both follow from one rule, that the energy is as small as it can be:

$$H = T_{coils} + I\,T_{cage} - \nabla W, \qquad \min_{W,\,I} \int\!\!\int_0^H B\,dH\,dV$$

The smallest energy over $W$ means that no flux gets lost. The smallest over $I$ means that the rotor's flux points along the field, as it does whenever the motor runs steadily. Here 74 bars and four poles leave no smaller piece than half the motor: 335,000 prisms and 185,000 unknowns. It is solved for 30 loads at 4 moments each, 120 solutions in half an hour.

![The front motor cut lengthwise, with its field. Past both ends the lines curl around the copper and the rotor's rings](docs/front-3d.jpg)

What it changes: for its full torque at 6,000 rpm the motor needs 421 A instead of 407 A. Half of that is a slightly weaker field near the ends, the other half is current spent on the flux around the rings. At light load it is the other way round, and the field in the air at the ends adds about 1% of torque. The coil ends add 34 µH per phase, a little more than the 31 of the estimate used before. On the flat slice, this method and the first one agree within about 1% at ordinary loads. With very little magnetizing current they differ more, up to 12% in torque, because this mesh is coarser. So only the difference between 3D and flat, both on the same mesh, goes into the motor's map.

*In the code:* [`cage.py`](model/cage.py) spreads the current ([`spread`](model/cage.py#L20)). [`front_3d.py`](model/front_3d.py) has the coils and their ends ([`Front3D._coils`](model/front_3d.py#L144)), finds field and bar current together ([`Front3D.solve`](model/front_3d.py#L201)) and runs all loads ([`main`](model/front_3d.py#L280)). Both motors share the prisms ([`Prisms`](model/field3d.py#L69)), and in C, [`couple`](model/field3d.c#L165) adds the current as an unknown. [`beyond_flat`](model/front_field.py#L191) carries the result over into the motor's map. On the page, [`field3d.js`](web/field3d.js) draws the field, and [`cage.js`](web/cage.js) paints the cage ([`Cage.mesh`](web/cage.js#L44)) and lays the arrows along the loops ([`Cage.loops`](web/cage.js#L26)).

**Currents and losses**

For every torque and speed, a search finds the currents that give it with the least loss, inside the voltage the battery can provide. The losses are the resistance of copper and bars, the steel (one part grows with the frequency, one with its square) and the inverter.

*In the code:* [`Whole`](model/motor_field.py#L150) puts slices, blocks and ends together, [`operating`](model/motor_field.py#L190) searches, and [`losses.py`](model/losses.py) has the losses ([`inverter`](model/losses.py#L12), [`steel_loss`](model/losses.py#L17)).

**Driving**

Newton's second law with the forces on a car:

$$F = m\,a + (c_0 + c_1 v)\,m\,g + \tfrac{1}{2}\,\rho\,c_d A\,v^2$$

The force gives the torque at the wheels, divided by 9.04 at the motors. The tables of both motors turn that into current, losses and battery power. In a bend, all wheels roll around one center, so each one turns at its own speed.

*In the code:* [`drive.js`](web/drive.js), with the numbers of the car in [`CAR`](web/drive.js#L22), drag in [`Drive.resist`](web/drive.js#L43), the split between the motors in [`Drive.share`](web/drive.js#L74), one step in time in [`Drive.step`](web/drive.js#L46), battery power in [`Drive.draw`](web/drive.js#L79), [`Drive.torque`](web/drive.js#L81), and the wheels in a bend in [`Drive.path`](web/drive.js#L61), [`Drive.pace`](web/drive.js#L66).

**Steering and suspension**

Each wheel carrier is held by five rods of fixed length. That leaves it exactly one freedom, up and down. For 65 positions of the rack and 13 heights, a solver looks for the place where all five rods keep their length. The page reads that table and hangs arms, dampers, shafts and boots on it. The steering shaft has three universal joints, and their uneven turning is calculated exactly.

*In the code:* [`linkage.py`](model/linkage.py) moves the rods ([`pose`](model/linkage.py#L30), [`solve`](model/linkage.py#L35), [`sweep`](model/linkage.py#L48)). [`motion.js`](web/motion.js) reads its table ([`Motion.upright`](web/motion.js#L57)) and hangs the rest on it ([`Motion.column`](web/motion.js#L105), [`Motion.damper`](web/motion.js#L114), [`Motion.shaft`](web/motion.js#L119)).

**Gears and differential**

All gears turn in the ratio of their teeth: 31:81 and 24:83, together 9.04. In the differential, each side gear turns with its wheel, the case at the mean of both, and the small gears make up the difference by rolling. [`gears.py`](checks/gears.py) cuts through each pair at many angles to prove that no tooth runs into another.

*In the code:* [`Motion.solve`](web/motion.js#L66) turns everything. The teeth are drawn by [`helical_gear`](model/geom.py#L711), [`bevel`](model/driveunit.py#L417) and [`differential`](model/driveunit.py#L454).

**Heat pump**

The refrigerant goes through four states: compressed, condensed, expanded, evaporated. Its properties are those of real R1234yf from CoolProp. Two temperatures are unknown, where it evaporates and where it condenses. They follow from two balances: the heat the refrigerant picks up must be the heat the cold exchanger can pass, and the same on the hot side. The page reads a table over outside temperature and compressor speed, moves the refrigerant and the coolant through the pipes, and colors them by temperature.

*In the code:* [`heat_cycle.py`](model/heat_cycle.py) has the four states ([`cycle`](model/heat_cycle.py#L42)), the two balances ([`steady`](model/heat_cycle.py#L77)) and the heat the cabin needs ([`need`](model/heat_cycle.py#L139)). [`heat.js`](web/heat.js) reads the table ([`HeatPump.at`](web/heat.js#L47)), moves the flow ([`HeatPump.flow`](web/heat.js#L93)), colors the parts ([`HeatPump.tints`](web/heat.js#L102)) and draws the chart ([`HeatPump.chart`](web/heat.js#L108)). The pipes it runs through come from [`flows`](model/climate.py#L252).

**Checked by itself.** `npm run physics` opens the page and compares picture and numbers: does the torque of the drawn field match the number beside it, do the rods keep their length, does the slip of the drawn field drive the bar current shown, does any flux get lost past the ends, does the ring carry what the bars feed into it, does the energy of a lap add up? That test is [`physics.mjs`](checks/physics.mjs).

## How far to trust it

The page's own code, run for the cars that were tested:

| | Here | Real | Source |
| --- | --- | --- | --- |
| Rear motor spun at 1,000 rpm, voltage between two phases | 41.8 V | 42 V | measured by MotorXP |
| Rear motor, torque at 953 A | 454 Nm | 430 Nm | calculated by MotorXP |
| Rear motor and inverter, efficiency at 14 points | off by 0.7 points on average | | measured by the Technical University of Munich |
| Steady 50 / 100 / 150 km/h, 2020 rear-wheel drive | 88 / 139 / 229 Wh/km | 92 / 144 / 227 Wh/km | the same tests |
| City, highway and fast test cycle, 2022 all-wheel drive | 111 / 120 / 154 Wh/km | 109 / 116 / 152 Wh/km | World Electric Vehicle Journal 17, 168 |
| Heating at −10 / 0 °C once the car is warm, electricity | 1.4 / 0.7 kW | 1.4 to 1.6 / 0.6 to 0.75 kW | the same tests |
| 0 to 100 km/h | 4.1 s | 4.4 s | Tesla |
| Front motor, torque at 6,000 rpm | 217 Nm, 136 kW | 219 Nm, 137 kW | Tesla's rating |
| Steering wheel from lock to lock, turning circle | 2.14 turns, 11.7 m | 2.14 turns, 11.7 m | Tesla |

**Tuned to these tests:** the drag of tires and bearings, the losses in inverter and steel, the sizes in the heat pump, the turns of the front motor's winding and the joints of the steering. So these rows show that one model can fit many tests at once, not that it predicted them. **Not tuned:** the rear motor's voltage and torque, and the acceleration. The grade of the magnets is not published. A common one for such motors is assumed (N42SH, 1.30 T at 20 °C), and it gives the measured voltage. Values from the two papers are read from their figures, so they carry a few percent of reading error.

- **Outside, cabin and rims** come from a 3D model of the car (see Credits).
- **Everything inside** is drawn in Python to fit that body. Tooth counts, cell counts, disc and pad sizes and power ratings are published figures, and the About panel on the page links to each source. All other dimensions are approximate, so don't measure from them.
- **Rear motor:** sizes, number of turns and resistance are those of the motor MotorXP took apart, which is some years older than this car. The angle of the magnets and the air pockets are read off pictures. Left out: currents in the magnets and in the housing, and the uneven current in thick bars at high speed.
- **Front motor:** its type, four poles and rating are published. The number of slots and bars, and all its sizes, are not. This is a typical design that reaches the published figures, so its field is right for this design, not necessarily for Tesla's. That goes for its ends too: the size of the rings and the reach of the coil ends decide how much they matter. Left out: currents in the shaft and the housing, and the ripple of the slots in the bars.
- **Heat pump:** the refrigerant is real R1234yf (CoolProp). Which parts connect to which follows a published study and Tesla's service manual. It shows steady states, no defrosting and no humidity beyond a fixed share. Cooling has not been compared with a test.
- **Driving:** grip and the split between the motors are typical values. The car moves on flat ground without rolling or pitching.
- **Steering and suspension:** every link keeps its length, and the wheels go where the links let them. The joint positions are drawn to fit this body.
- **Not moving yet:** the belt inside the steering rack, and the inside of the Octovalve when you switch the heat pump from one job to another.
- **"Typical design"** on a part means that no source confirms its layout for this car, so it is drawn the way such parts are usually built. The belt and ball nut in the steering rack are one example.
- **Known flaw:** with the car closed, the inner body castings still overlap some suspension links, the rear springs, the rear oil cooler and the rear seat, by up to 5 cm. You can't see it from outside.
- **Still in one piece:** seat motors and window lifts.

**In the code:** the comparison is made by [`measured.mjs`](checks/measured.mjs) and [`measured.py`](checks/measured.py). The line under each open part is in [`INFO`](web/parts.js#L6), the text behind the small i in [`DOES`](web/what.js#L2), and the list of parts with a typical design in [`TYPICAL`](web/parts.js#L389).

## What is where

| Folder | Contents |
| --- | --- |
| [`web/`](web) | The page. [`app.js`](web/app.js) handles touch and levels, [`engine.js`](web/engine.js) draws the light and materials, [`assembly.js`](web/assembly.js) moves the parts, [`what.js`](web/what.js) says what each part does, [`parts.js`](web/parts.js) holds the line shown when a part is open. [`play.js`](web/play.js) runs Play: [`drive.js`](web/drive.js) has the forces, [`motion.js`](web/motion.js) the linkages and joints, [`motor.js`](web/motor.js) the rear motor's field, [`field3d.js`](web/field3d.js) both motors in three dimensions, [`front.js`](web/front.js) the front motor's, [`cage.js`](web/cage.js) the currents in its rotor, [`heat.js`](web/heat.js) the heat pump. The `.json` and `.bin.txt` files are written by the build. |
| [`model/`](model) | The Python that makes the shapes. [`car.py`](model/car.py) puts the car together, [`driveunit.py`](model/driveunit.py) and [`battery.py`](model/battery.py) draw the big units, and the `deep_*.py` files draw what is inside brakes, joints, dampers, pumps and valves. [`climate.py`](model/climate.py) holds the climate unit and all pipes. The physics is in [`motor_solver.py`](model/motor_solver.py), [`motor_field.py`](model/motor_field.py) and [`field3d.py`](model/field3d.py) (rear motor), [`front_solver.py`](model/front_solver.py), [`front_field.py`](model/front_field.py), [`cage.py`](model/cage.py) and [`front_3d.py`](model/front_3d.py) (front motor), [`losses.py`](model/losses.py), [`linkage.py`](model/linkage.py) (suspension and steering) and [`heat_cycle.py`](model/heat_cycle.py) (refrigerant). |
| [`checks/`](checks) | Tests for the page and the geometry. |

## Rebuild the shapes

This needs the Blender file of the body, which is not in this repository. Without it you can still run the page and change everything in `web/`.

```
pip install -r requirements.txt bpy
python3 model/read_blend.py path/to/Model-3-Studio.blend
python3 model/car.py
```

`bpy` is Blender as a Python package, and each release needs one exact Python version (3.13 for Blender 5.3). If it won't install, run the second step inside Blender instead: `blender -b path/to/Model-3-Studio.blend -P model/read_blend.py`. The build takes about a minute.

The motors' fields need no Blender file. Change the currents, the magnets, the steel or the number of bars, and solve them again:

```
rm -f .cache/ends.npz .cache/front_ends.npz .cache/motor_fields.npz .cache/front_fields.npz
python3 model/field3d.py                # rear motor in 3D: half an hour on two cores, needs a C compiler
python3 model/motor_field.py            # rear motor on slices: 7 minutes, uses the 3D ends
python3 model/front_3d.py               # front motor in 3D: half an hour
python3 model/front_field.py            # front motor on slices: 5 minutes, uses the 3D ends
```

When you change a file in `web/`, raise every `?v=` in `web/index.html`, or returning visitors can get old and new files mixed.

## Checks

These need a finished build:

```
python3 checks/gears.py                 # runs the gears, oil pumps and compressor: do they ever cut into each other?
python3 checks/overlap.py sub_r+dur     # do two neighboring groups run into each other?
python3 checks/visible.py               # what can you see from outside while the car is closed?
python3 checks/measured.py              # the solved motor's voltage and torque against the real one
```

These only need the page:

```
cd checks
npm install
npx playwright install chromium         # or set CHROME to the path of an installed Chrome
npm run touch                           # uses the page like a finger would: taps, slider, zoom, Play
npm run physics                         # do the pictures in Play agree with the numbers beside them?
npm run measured                        # do the numbers agree with measurements on real cars?
npm run parts                           # counts parts, finds missing texts
npm run cover                           # finds parts that stay hidden behind others
npm run version                         # do all files on the page carry the same version number?
python3 readme.py                       # do the links in this file still point at the right functions?
```

**In the code:** [`gears.py`](checks/gears.py), [`overlap.py`](checks/overlap.py), [`visible.py`](checks/visible.py), [`measured.py`](checks/measured.py), [`touch.mjs`](checks/touch.mjs), [`physics.mjs`](checks/physics.mjs), [`measured.mjs`](checks/measured.mjs), [`parts.mjs`](checks/parts.mjs), [`cover.mjs`](checks/cover.mjs), [`version.mjs`](checks/version.mjs), [`readme.py`](checks/readme.py).

## Credits

- The body, glass, lights, seats, dashboard and rims are adapted from [2024 Tesla Model 3](https://sketchfab.com/3d-models/2024-tesla-model-3-fd22be415215453693d67e33aa7812d0) by RBLXSupercars, licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Changes: split into parts, given thickness, new materials, one gap closed in each front wheel arch.
- Drawn with [three.js](https://threejs.org) (MIT license). The typeface is [Barlow](https://github.com/jpt/barlow) (SIL Open Font License).
- Motor dimensions, windings and measurements: [MotorXP's analysis of the Model 3 rear motor](https://motorxp.com/wp-content/uploads/mxp_analysis_TeslaModel3.pdf). Steel: the M-19 curve published with [FEMM](https://www.femm.info).
- Efficiency of the rear motor and energy use at steady speeds: [World Electric Vehicle Journal 2024, 15(6), 268](https://www.mdpi.com/2032-6653/15/6/268), Technical University of Munich. Test cycles and heating: [World Electric Vehicle Journal 2026, 17(4), 168](https://www.mdpi.com/2032-6653/17/4/168). Poles of the front motor: [Argonne National Laboratory](https://www.anl.gov/node/416771).
- The test cycles in `checks/cycles.json` are those of the U.S. Environmental Protection Agency, as distributed with [FASTSim](https://github.com/NREL/fastsim).
- Heat pump layout: [Energies 2022, 15(17), 6118](https://www.mdpi.com/1996-1073/15/17/6118). Refrigerant data: [CoolProp](https://github.com/CoolProp/CoolProp) (MIT license). Mesh for the fields: [Triangle](https://www.cs.cmu.edu/~quake/triangle.html). Equations of the 3D field: [PyPardiso](https://github.com/haasad/PyPardiso).
- The other sources for the figures are listed in the About panel of the page.

This is an independent study model. It is not made by or for Tesla.
