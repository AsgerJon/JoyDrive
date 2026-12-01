# JoyDrive
JoyDrive attempts to provide a physically faithful driving experience. 


Rust physics core (`core/`), Blender car (`assets/`), Godot 4 front end
(`godot/`). The core streams body poses over TCP; Godot only renders.

## Run

    cd core && cargo build --release
    ./target/release/serve 7878 0      # 0 car, 1 jenga, 2 balls, 3 dice
    # then open godot/ in Godot 4.4 and press F5

## Keys

- 1 Auto (driver drives the lap), 2 Assist (driver shifts and works the
  clutch, you steer and use pedals), 3 Manual (E/Q gears, C clutch)
- W/S throttle and brake, A/D steer, L racing line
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
