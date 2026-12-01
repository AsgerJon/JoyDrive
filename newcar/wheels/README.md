# The wheels

Laced wire wheels with cross ply racing tyres and the Soufflé sidewall
paint. `make_wheel.py` needs only Blender.

    from make_wheel import make_wheel, FRONT, REAR
    wheel = make_wheel(REAR, side="left")                 # for stills
    light = make_wheel(REAR, side="left", detail="game")  # for the game

Build, check, export and picture both:

    blender -b --factory-startup --python-exit-code 1 \
      -P build_wheels.py -- OUTDIR --stills

**Placing one:** the origin is on the axle in the tyre's middle plane, +Y
along the axle toward the wheel's outer face, Z up, metres. For a right
hand wheel pass `side="right"`: it is turned half way round Z, never
mirrored, so the lettering reads true. The `.glb` files are Z up too.

## Figures

| | front | rear |
|---|---|---|
| tyre outer radius, as the package's | 330 mm | 355 mm |
| section width | 130.0 mm | 170.1 mm |
| marked | 5.00-16 | 6.50-16 |
| rim width between flanges | 101.6 mm | 127.0 mm |
| mounting face, outboard of the tyre's middle | 9 mm | 10 mm |
| centre bore radius | 30 mm | 34 mm |
| mass | 11.96 kg | 15.27 kg |
| inertia about the axle (spin) | 0.757 kg m² | 1.160 kg m² |
| inertia square to the axle (tilt) | 0.397 kg m² | 0.622 kg m² |
| centre of mass, outboard of the tyre's middle | 3.3 mm | 3.8 mm |
| mass: tyre / tube | 7.20 / 0.95 kg | 9.97 / 1.29 kg |
| mass: rim / spokes and nipples / hub shell | 1.71 / 1.11 / 0.99 kg | 1.88 / 1.13 / 1.01 kg |

**One box:** the tyre's outer radius is exactly the package's tyre radius.
The new car stands its hubs 8 mm lower (322 and 347 mm), the tyre's squash
under load; a real tyre's rolling radius lies between the two. The new
car has no tyre model yet.

- **Tyre:** round shouldered cross ply section, widest at 47 % of its
  height above the bead seat (the sidewall's bulge). Four circumferential
  grooves 7 mm deep and 6 mm wide, a rib on the middle line, and 96 sipes
  1.8 mm wide and 4.5 mm deep, raked in a chevron. Casing 7 mm at the
  sidewall, 17 mm under the crown. An inner tube, as a laced rim needs.
- **Rim:** 16 inch (bead seat radius 203.2 mm), 5 degree bead seats with
  humps, a 15 mm well, J flanges 17.5 mm high, 3 mm wall. Nothing of the
  rim comes within 185.2 mm of the axle; the nipples' tips reach 175 mm.
- **Spokes:** 60 of 4 mm, 30 to each hub flange, laced cross four, leading
  and trailing from opposite faces of their flange, in four rows of rim
  holes. Brass coloured nipples, weighed as steel.
- **Hub shell:** an 8 mm face with four 13 mm holes (drawn) on 108 mm at
  45 degrees, open in front so that a socket reaches the nuts.

## The game wheel

`wheel_front_game.glb` and `wheel_rear_game.glb`: **38,112 triangles** and
1.7 MB each, against about 526,000 and 31 MB.

- Same outline: the tyre's greatest radius and both its ends along the
  axle, and the rim's, are within 0.001 mm of the full wheel's at the
  corners. Round the tyre it has 180 flats, which lie at most 0.054 mm
  inside the circle. The contact radius stays 330 and 355 mm.
- The tyre is a smooth skin. The grooves and sipes are a **normal map**
  (with some darkening), cut by the same rules as the full mesh, so the
  crown's edge shows no notches. The paint is in the **colour texture**,
  laid down from the very triangles of the full wheel's lettering. Both
  are 4096 x 1024, held in the `.glb`, which carries tangents.
- No inner tube (nothing of it is seen). Spokes are six sided; spokes and
  nipples are each one object.
- Its mass and inertia figures, in the object's custom properties, are
  worked out from the full wheel, not from the light mesh.
- The `*_game_three_quarter.png` stills are of the exported `.glb`, read
  back in.

## Densities, kg/m³

Tyre 1150, tube 1100, rim and hub shell 2700 (aluminium alloy), spokes and
nipples 7850. Masses and inertias are worked out from the very meshes that
are drawn. The same code, tried on the rim and tube, agrees with exact
turned-shape integrals within 0.6 g. The paint is not weighed.

## What the checks show

Both wheels: 184 parts in one connected island; all 60 spokes end inside
both the hub shell and the rim's wall; no two spokes' axes closer than
their thickness plus 0.2 mm (nearest: front 0.62 mm, rear 0.24 mm clear);
the tyre's radius is the package's; no nipple head cuts the tube. Six
deliberate faults were each caught (spoke short at either end, spokes in
one plane, a groove along the crown, the tube on the nipple heads, a part
adrift).

**Against the stage 2 corners** (the strut version of the rear), as the
whole shape a spinning wheel sweeps, over 45 front poses (travel and lock)
and 9 rear:

| | front | rear |
|---|---|---|
| nearest spoke to the caliper's room | 17.0 mm | **8.6 mm** |
| nearest spoke or hub shell to the disc | 39.6 mm | 14.0 mm |
| tyre to anti roll bar arm (full droop, full lock) | 23.0 mm | |
| bore to the stub's nut | 6.0 mm | |

**Against the new rear double wishbones** (the geometry of message 127), 15
rises: caliper's room to a spoke **8.6 mm**, disc's room to the hub shell
14.0 mm; every placeholder arm, toe link, joint and frame tube 40 mm or
more away (nearest the lower ball joint to the rim, 40.5 mm). That corner
is only geometry: its arms are plain rods with guessed radii, and the disc
and caliper rooms are the old ones, carried on the upright. No caliper is
designed for it. The caliper rides with the wheel's hub, so that gap does
not depend on the suspension.

## Fitting notes

- The rear matches the stage 2 hub: four M12 studs on 108 mm, face at
  10 mm. The wheel nuts seat on the shell's 8 mm face.
- The rear's inner spoke flange stands 22 mm out from the mounting face
  (the front's 7 mm), for 8 mm and more past the rear caliper's room. It
  also evens out the two sides' bracing. The flange now stands further
  along the shell's cone from the bolted face, on a wall of a few
  millimetres: one more thing no strength check has looked at.
- **The front hub of stage 2 has no studs yet,** only a plain flange. It
  needs four M12 on 108 mm at 45 degrees, its face 9 mm outboard of the
  tyre's middle, and nothing outside a 30 mm radius beyond that face.
- Centre lock: period wire wheels were usually knocked on to a splined
  hub, and a bolted wire wheel is unusual. Kept bolted, as specified.

## Not modelled, or simplified

- No strength check of spokes, rim or hub shell, under drive torque or
  any other load. No spoke tension.
- The tyre is one rubber all through: no cords, no steel bead wires (these
  would add some mass at the rim's radius).
- Spokes are straight bars with no bent heads, and run into the metal of
  the hub and rim without drilled holes. No rim tape, valve or balance
  weights. The crossing spokes pass one another; they are not laced
  against each other.
- Where parts run into one another their mass is counted twice: 113 g
  front, 110 g rear (under 1 %).
- The full wheel is for stills (about 526,000 triangles, 31 MB); use the
  game wheel in the game.
- The sidewall paint is drawn 0.5 to 0.7 mm proud of the rubber.
