# JoyDrive
JoyDrive attempts to provide a physically faithful driving experience. 


Rust physics core (`core/`), Blender car (`assets/`), Godot 4 front end
(`godot/`). The core streams body poses over TCP; Godot only renders.

## Run

    cd core && cargo build --release
    ./target/release/serve 7878 0      # 0 car, 1 jenga, 2 balls, 3 dice
    # then open godot/ in Godot 4.4 and press F5

The car is the new bare one; add `old` after the scene number for the
earlier painted car. Most sections below describe that earlier car.

## The new car

A bare front engined car with a transaxle, designed by a second Claude
session ("Richy"). `core/src/naked.rs` puts it together from the files in
`godot/naked/`: the drawn model, which the front end also loads, the rig
(hardpoints, how each part moves, every part's mass and inertia, and the
spring, damper, anti-roll bar, brake and clutch line figures), the weight
table, and the clutch's and the gearbox's own specs.

- The driver and passenger are drawn, so they weigh. No fuel is carried.
- The ground meets the drawn frame, figures, wishbones, carriers, wheels
  and links.
- A link or damper has no body of its own: each end carries half its
  weight. The anti-roll bar's arms are worked out from the linkage, as
  light bodies they gave way in the solver's soft joints.
- Pedals, linkages, gear lever, gauges and the driver's limbs move as the
  rig's "motion" for each says, to the eye only: they weigh and meet the
  ground where they are drawn. Limbs are posed as the designer's
  `controls.py` does, from the figures in the rig. The right hand goes to
  the knob for a gear change and to the handbrake while it is pulled; when
  it goes is this front end's choice. The oil, water and fuel needles rest
  at zero, and nobody works the starters.
- The starting handle swings free on its shaft as a body of its own, damped
  as the rig says, with the air pushing its grip. It meets the ground where
  it hangs at rest.
- The brakes work through their parts (`core/src/brakes.rs`): your foot on
  the drawn pedal, the pushrod, the master cylinder, the caliper pistons
  and the pads' friction on the discs. Only the hydraulic line is magic: it
  carries the pressure to every caliper at once and keeps the fluid's
  volume. The handbrake is a lever, a cable that only pulls and the same
  rear pads; it is a fly-off lever with a return spring. The foot pushes
  with the design's 600 N at most and the hand pulls with 340 N. At full
  pedal the front wheels lock first, and it stops from 150 km/h in 92 m.
  Pad grip does not change with heat. The handbrake cable is the owner's
  other magic: in an ideal sleeve it has no free play, so its lever stops
  6 degrees on, where the pads are pressed. The dampings are assumed.
- The clutch works through its parts too (`core/src/clutch.rs`): the foot on
  the pedal, pushrod, master cylinder, the same magic for its line, the
  slave cylinder, fork, release bearing and levers, which pull the pressure
  plate off against nine coil springs. What the disc can carry is friction:
  the springs' clamp times the facings' grip, more while it holds than while
  it slips. The facings are drawn rigid, so the clamp falls with the foot's
  force and the pedal hardly moves until the plate lifts.
- The disc drives its hub through a torsion damper, and the two are bodies
  of their own. Six coil springs wind up 1255 N m for each radian the hub
  turns against the disc; friction washers hold 4.5 N m against that turn;
  stops meet it 8 degrees either way, where the springs carry 175 N m. A
  stop pushes and does not pull, and takes what arrives at it moving. The
  springs' torque is taken from the twist at each substep's start, which
  in this core keeps a swing's energy; a stop that carries is solved with
  the gear train, so the light hub does not give under it.
- Every shaft and gear of the drive line is a body with the mass and
  inertia it is drawn with: crank and flywheel, fan, the clutch's disc and
  its hub, propeller shaft, the gearbox's input and output shafts, five
  gears free on the output, the reverse idler, the differential's carrier
  and side gears.
  Gears in mesh, dogs in mesh and the open differential are solved all at
  once, as rigid as teeth are.
- Gears are changed by the driver's hand on the lever, through a dog-leg
  gate: R 2 4 over 1 3 5 (`core/src/gearbox.rs`). The hand's push moves a
  sleeve along its rail. The sleeve meets a brass ring, whose cone drags
  the gear to the shaft's speed and blocks the sleeve until then; the dogs'
  chamfers turn the gear to let the teeth in. So a change takes the time
  the cone needs: about 0.3 s from first to second at 7000 rpm with a 150 N
  shove. Pulling out of gear under load needs the dogs' friction beaten.
  Reverse has no synchromesh: it clashes unless the car and the input shaft
  stand still, and the hand stops the shaft on first's cone before going
  for it. The hand's shove, its speed across the gate and its time from
  the wheel to the knob are assumed.
- The clutch's and gearbox's parts are drawn where the mechanisms have
  them: pedal, bearing, fork, pressure plate, lever, rails, sleeves, idler,
  rocker and spiders. The gear lever's foot is a ball in the socket of a
  crank arm on the shift shaft: along the gate it slides the shaft, the rod
  and the gearbox's selector, and across the gate it turns them, the
  selector's finger to the next rail's jaw. The shift keys go with a sleeve
  as far as its ring. The lift of the clutch's levers and springs is not
  drawn.
- Hubs are plain hinges (the model draws no bearing balls).
- The engine's torque and the drag are the designer's stand ins. Figures
  that nobody has given are in the module `assumed`: among them the travel
  stops, the driver's shove on the gear knob and the autopilot's pace. The
  tyres' grip is a stand in too.
- The scripted driver (Auto and Assist) slips the clutch at a standing
  start to hold the engine near 5200 rpm, waits for each gear to go in, and
  knows where the clutch bites.
- The autopilot was made for the old car and goes for 93 % of the planned
  speeds. On an earlier drop of this car it left the road at 97 %.

`core/target/release/nakedcheck` compares the weights with the tables, the
stance, linkages and roll stiffness with the designer's figures, and tests
steering, stops, anti-roll bar, starting, braking and the handbrake. Add
`handling` to corner and brake it hard, and `lap` to drive a lap.
`core/target/release/drivecheck` tests the drive line: the turning parts'
inertias against the designer's sums, a friction face, the disc's damper
(springs, washers, stops, and that a swing keeps its energy), the clutch's
fluid and the foot's work, each gear's cone against the time its torque
gives, reverse, the open differential and the engine's reaction on the
frame.
`shiftlog` prints a standing start and its gear changes.
`godot/test_controls.gd` checks the moving controls; see its top.

In a steady corner on flat ground it holds 1.0 g. It rolls 4.3 degrees a
g on its springs, where the design's figure is 3.2; on an earlier drop most
of such a gap came from the wheels and carriers, which that figure seems to
leave out. At full pedal from 150 km/h only the front wheels lock.

## Keys

- 1 Auto (driver drives the lap), 2 Assist (driver shifts and works the
  clutch, you steer and use pedals), 3 Manual (E/Q gears, C clutch). On the
  new car E and Q ask the driver's hand for the next gear up or down, from
  reverse through neutral to fifth: without the clutch down it will not
  go in
- W/S throttle and brake, A/D steer, L racing line, H handbrake (new car)
- On the new car, N and B step the camera through its 136 parts, . and ,
  through the separate pieces of the one chosen (the front left brake
  caliper is the first piece of the first part), and a click picks the piece
  under the mouse. Drag and the wheel orbit and zoom; V goes back to the
  whole car
- Drag with the mouse to orbit the car, from above down to underneath it;
  ground between the camera and the car turns see-through. The wheel zooms,
  V or the middle button goes back to the chase view
- F1 car, F2 jenga, F3 balls, F4 dice, R reset, Space wrecking ball or
  shake the cup (toy scenes); arrows orbit the camera

## Rebuild the car mesh

    blender -b --factory-startup --python-exit-code 1 \
      -P assets/make_car.py -- godot/car.glb
    blender -b --factory-startup --python-exit-code 1 -P assets/check_car.py

The second command needs `godot` on the path, since it takes the driver's
arm poses from the game's own code, and takes several minutes (7 to 9 on a
busy machine). It fails if it crashes or finds one of these: a face without
a material; part of an upright (brake pads excepted) too close to the
spinning wheel, spinner or disc; the leaning torso or the steering rim at
the cockpit coaming; a front wishbone in the chassis tubing; the helmet band
below the helmet; the tail stripe off its surface; a visible tyre whose
outline differs from the tyre model; an upright, disc or spinner on the
outer envelope of the car; a rear outrigger that does not run into the body;
an opening in the skin of the cockpit that is not meant to be there; one
near the centre line made by anything but the pit and seat pocket; any cut
within 6 cm of the shell's outer half width; the torso or legs sunk in the
shell or the cockpit's lining; a stretch of the cockpit edge that the padded
rim leaves bare; a wall of no thickness in the shell; a lever gaiter that
does not stand on a floor; an arm, glove, shoulder or the lever too close to
the shell or into another part, in any pose the game can give them; a
forearm, or a hand that has left the rim, in the steering wheel; or a mesh
that nothing gives ground contact or accounts for. With `pip install bpy`
plain `python` works in place of the Blender command.

## The driver's arms and the cockpit

`godot/driver_arm.gd` poses the arms, and reads where the hip, steering
wheel and gear lever are from `car.glb`, so the car script is the one place
they are set. Upper arm and forearm never change length: the shoulder moves
forward at most 80 mm with the torso, and a hand that is out of reach stops
short and reports an error. Elbows bend 0 to 150 degrees and stay below and
outward of the line from shoulder to wrist. The cockpit is narrow and the
driver keeps the elbows in: each turns out only as far as brings it 22.5 cm
from the car's centre line, just clear of the ribs. The steering wheel
stands nearly upright, 75 degrees, which lets the driver steer like that.
The legs are a part of their own, which stays still while the torso leans on
the hips.

    godot --headless --path godot --script res://test_arms.gd

The test poses every hand place on the rim, every gear and every reach
between, with the torso leaning every way it can, and then moves the wheel
and gear lever through time: no fist may jump, no elbow's pose may have a
break in it, no elbow may be more than 24 cm from the centre line, and a
held wheel leaves the right hand on the rim or the lever. With the arm nearly
straight an elbow moves up to 10 cm in a frame, smoothly. The wrists bend
only sideways, further than a person's: the test prints how far.

The cockpit is fitted to the car first and the driver to the cockpit. Each
side has one shallow notch where the arms cross the skin, which keeps 6 cm
inside the shell's outer half width all along, so the line of the car's side
is whole, and adds about 40% to what the pit and seat pocket open. The rest
of the room the arms and the lever need is under the deck: hollows that never
break the outer skin, and a footwell for the legs. All leave at least 15 mm
round the arms, gloves, shoulders and lever.

## Export what is drawn

For review, the running game can be put into set poses (at rest, both full
locks, each gear, full bump and droop on a test bench in the server), each
saved as a `.glb` of everything drawn of the car:

    core/target/release/serve 7981 0 &
    JOYDRIVE_PORT=7981 EXPORT_DIR=<folder> godot --path godot \
      res://export_scenes.tscn

With `STILLS=<folder>` it also saves pictures of every pose.

## What you see is what you hit

The chassis meets the ground with the surface that is drawn: the core
reads `godot/car.glb`, the file Godot renders, and samples the meshes
carried by the chassis, plus the drive line cylinders at their drawn sizes.
Every mesh corner is a sample and no spot on the surface is further than
about 25 mm from one. The outline of each visible tyre is the torus of the
tyre model. Rebuild the model and the game uses the new shape on its next
start.

The front wishbones and the coil springs have contact of their own, since
the suspension travel can bring them out past the chassis and the tyres.
The wishbones use their drawn meshes, the springs the cylinders as drawn.

A tyre that gives way far enough meets the ground with the steel behind
it. The rim and brake disc of each wheel are a solid of revolution, met as
the circles that bound it with a stiff spring (30 MN/m); they stand at
most 0.12 mm outside the flat of a drawn side. The uprights and spinners
use their drawn meshes. On the road tyres give way about 30 mm; the ground
reaches a rim at about 154 mm at the front and 184 mm at the rear.

    cargo run --release --bin droptest    # lands on what can be seen
    cargo run --release --bin meshcheck   # search, gaps, the added contact
    cargo run --release --bin hullcheck   # what travel and lock bring out

Where drawn and simulated still differ:

- The steering wheel, head, torso and gear lever move on screen but touch
  the ground as if at rest. Seen from outside this matters only for the
  head: a few millimetres in normal driving, about 1 cm at the extremes.
- The driver has no mass of its own: the car's mass, centre of gravity and
  inertia do not follow where the driver figure sits or how it moves.
- No ground contact: the steering rack, rods, half shafts and strut tubes,
  and the driver's arms and gloves. Over the travel `hullcheck` pushes them
  through, and full steering lock, all but the arms stay at least 8 mm
  inside what does have contact, on flat ground and with round tyres. The
  arms can come 10.6 mm outside it; they are posed only by the front end.
- In the hardest crashes contact still gives way for a moment: in 960
  random drops the worst had a rim or spinner 10 mm and an upright 14 mm
  in the ground. A part the car comes to rest on can sit 1 or 2 mm in.
- A wishbone weighs about 2 kg and its contact gives way in proportion:
  about 17 mm under a 3 kN load. Resting loads like that have not been seen
  in driving or in dropped cars that came to rest.
- The suspension has no travel stops. In tumbling crashes the corners move
  further than `hullcheck` pushes them, and at the far end of that range
  rear parts pass through each other and an upright can leave the hull.
- The tyre model is the outline of the tyre, so the tread grooves (6.5 mm)
  are not felt. Flat ground rests on the tread between them.
- The tyre is drawn round while the model compresses it, so it shows about
  7 mm into the road.
- Drive line contact rides on the chassis: its friction does not slow the
  shafts.

## Bins

`lap <secs> hinge|balls`, `launch`, `cartest`, `bear`, `springs`, `toys`.

## Track

The car runs the Nordschleife: layout from OpenStreetMap, heights from
SRTM sampled along the road and smoothed. Data scripts are in `data/`
(`loop.py`, `heights.py`, `export.py`), the result is
`core/src/nordschleife.csv`. The points are unevenly spaced, some under a
metre apart, so the centre line is a centripetal Catmull-Rom spline, which
does not loop or cusp between them; `groundcheck` fails if the line ever
turns back. The server needs about 12 s to build the track when a client
connects.

The ground is one surface of flat triangles, on 4 m squares, divided into
1 m squares within about 23 m of the centre line. The server sends Godot
these same nodes (about 110 MB, over the local socket), with what is
painted on them: tarmac, shoulder, verge and damp patches. Grip is read
from the same paint. Road bumps fade out 15 to 20 m from the centre line. Farther
than 10.3 m from the centre line the heights are unfolded wherever the
extruded ground would have formed cliffs.

    # drawn ground = simulated, and the centre line never turns back
    cargo run --release --bin groundcheck

### The tarmac

The road is drawn with aerial photos of the real Nordschleife, with the two
white edge lines drawn sharp over them, and a fine made up grain, which
20 cm photos cannot hold. `data/tarmac.py` unrolls the photos along the
very centre line the physics drives, follows the edge lines to lay the
real road (7.2 to 11.6 m wide, up to 1.9 m off the map's line) across the
game's 9 m, takes out tree shadows and overhanging leaves (about 31 % of
the surface: there it is given the colour of the sunlit road nearby, and
what lies under is not known), and patches over two bridges, two gantries
and two parked or passing cars, found by eye. The ground sends each road
point's place along the lap, which `groundcheck` tests.

**Only the look changed.** Grip is as before: the photo's repairs,
concrete slabs (the two Karussells, drawn flat, not banked), graffiti and
darker driving line change nothing a tyre feels, and kerbs are not drawn.

To rebuild it (the photos, about 32 MB, are kept in `tmp/`, not in git):

    (cd core && cargo run --release --bin trackdump) > tmp/centre.csv
    python3 data/tarmac_photos.py tmp/centre.csv tmp/tarmac_photos
    python3 data/tarmac.py tmp/centre.csv tmp/tarmac_photos godot/tarmac

**Licence.** The picture in `godot/tarmac/` is not under the project's
Apache licence: it is made from the photos of the survey office of
Rhineland-Palatinate, under
[dl-de/by-2-0](https://www.govdata.de/dl-de/by-2-0). This source note
must go wherever the picture goes, builds, screenshots and videos
included:

> ©GeoBasis-DE / LVermGeoRP (2026), dl-de/by-2-0,
> http://www.lvermgeo.rlp.de [Daten bearbeitet]

with the licence's address (above) and the
[dataset's record](https://geo4.service24.rlp.de/wms/rp_dop20.fcgi?request=GetMetadata&layer=rp_dop20).
The game shows all three in the bottom right corner whenever the photo
tarmac is drawn, and will not use the picture without them; do not remove
them or crop them out. More in `godot/tarmac/ATTRIBUTION.txt`.
