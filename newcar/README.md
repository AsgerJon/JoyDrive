# The new car

A car designed from nothing, built one stage at a time. The earlier car in
`core/`, `assets/` and `godot/` is not changed by this folder.

Stage 1: the frame, with the differential in it (signed off).
Stage 2: the suspension, steering links and front anti roll bar.

| File | What it is |
|---|---|
| `geometry.py` | Wheels and suspension points |
| `kinematics.py` | How a wheel carrier moves on its links, in 3D |
| `design_suspension.py` | Fits the points marked FIT |
| `report_suspension.py`, `check_suspension.py` | Stage 1's curves |
| `package.py` | The driver, and room for later parts and brakes |
| `diff_unit.py` | The differential unit |
| `frame.py`, `frame_fem.py`, `check_frame.py` | The frame and brackets |
| `solid.py`, `part.py` | The shapes every part is made of |
| `front_parts.py`, `rear_parts.py`, `arb.py` | The suspension parts, posed |
| `coilover.py`, `springs.py` | Spring and damper units, force laws |
| `assembly.py` | The whole car in one pose |
| `budget.py` | Weights, guesses for later parts named as such |
| `rates.py` | Wheel rates, ride, damping, cornering |
| `clearance.py` | Room over travel and lock; one piece bodies |
| `check_stage2.py`, `report_stage2.py` | Stage 2 checked and reported |
| `build_stage2.py` | The Blender model and pictures |

    python3 -B newcar/test_solid.py
    python3 -B newcar/test_kinematics.py
    python3 -B newcar/test_frame_fem.py
    python3 -B newcar/check_suspension.py
    python3 -B newcar/check_frame.py
    python3 -B newcar/check_stage2.py      # some minutes
    python3 -B newcar/report_stage2.py
    blender -b --factory-startup --python-exit-code 1 \
      -P newcar/build_stage2.py -- tmp/newcar2 --stills

The Python needs numpy. Axes: x forward from midway between the axles, y
left, z up from the ground, metres.

One box: the checks, the weights and the Blender model all use the same
solids. The builder stops if a corner it draws is off its solid, or if any
part of a solid is not drawn.

## What the checks ask of the parts

- **One piece.** Every rigid body is connected: each arm, upright, carrier,
  shaft, damper body and rod, bracket and the differential. Every bracket
  stands on a frame tube.
- **Fits.** Every joint is there on both its sides: a pin in a bore with a
  bearing's play, with something drawn that stops it sliding off; a ball
  in a ring held both ways; a stud through each ball joint's socket; two
  crossed pins in each universal joint; each spring on both seats.
- **Room.** Only the two faces of a fit may touch, and they may not run
  into one another. Only ball joint sockets and their studs, a universal
  joint's two pins, and a caliper astride its disc may share room. Near a
  joint two parts share, they keep 1.5 mm; elsewhere 3 mm if they never
  move against each other, 8 mm if they do, 15 mm for a moving tyre. Frame
  tubes get no let off. Stage 1's rough sweep, now replaced, asked 12 mm
  of moving parts, but let off 110 mm about each joint.

## The layout

- Wheelbase 2.35 m, track 1.30 m front and 1.28 m rear.
- The tyres differ on purpose: 330 mm radius and 130 mm wide in front, 355
  and 170 at the rear, so the hubs stand 322 and 347 mm up. The driven rear
  wheels need the larger tyre for grip under power; the smaller front ones
  weigh less unsprung, cut less air and steer more lightly, as was usual on
  rear driven racing cars. The car is drawn as it stands at rest and has no
  rake: all four tyres reach the same road, 8 mm squashed (checked).
- Front: double wishbones, coil over damper units from the lower arms to
  towers, rack and pinion steering ahead of the axle, an anti roll bar.
- Rear: a strut after Chapman's idea, its tube part of the hub carrier and
  its rod hung in a spherical bearing; a half shaft of fixed length with a
  universal joint at each end as the lateral link; a V radius arm with one
  rod end at the frame and two bushes side by side on the carrier.
- The room suits a tall man, about the 95th percentile, 1.85 m
  (`package.py`). Brakes outboard: discs 270 mm front, 250 mm rear.

## Joints

| Joint | What it frees | What holds it |
|---|---|---|
| Wishbone pivots | turn about a line | bush on a bolt between ears |
| Front ball joints, tie rod and link ends | turn any way | socket |
| Front coil over eyes | turn about a line along the car | bolt in clevis |
| Rack in its housing | slide across, ±75 mm | two bushes |
| Strut top | turn any way | ball in a cup, lip below |
| Strut rod in tube | slide and turn about the rod | gland and piston |
| Radius arm's frame end | turn any way | ball on a bolt, spacers |
| Radius arm on carrier | turn about the pins' line | bushes, washers |
| Half shaft ends | turn about two lines | crossed pins |
| Front hub | spin | bearing between shoulder and nut |
| Rear axle | spin | bearing, lips, spacer and collar |
| Differential outputs | spin | bearing, shoulder and collar |
| Anti roll bar | spin in bearings, and twist | collars |

## Springs, dampers and stops

Force laws are in `coilover.py`, the data in `springs.py`.

- Spring: rate G d⁴ / (8 D³ n), pushes only, leaves its seat past its free
  length. The lower seat is a collar set to the corner's weight.
- Damper: linear, one figure in bump and another in rebound. The rod is
  held straight by the piston and the gland: at full droop 118 mm apart in
  front, 60 mm at the rear.
- Bump stop: a polyurethane rubber on the rod that lands on the gland,
  force k1 x + k3 x³.
- Droop stop: a rubber on a spacer above the piston that meets the gland
  from inside, past 50 mm of droop.

Why these figures:

- Ride frequencies 1.62 to 1.66 Hz front and 1.82 to 1.87 Hz rear, the
  rear higher so that pitching after a bump dies quickly (Olley's rule).
  Tyres not counted.
- Damping ratio about 0.50 in bump and 0.80 in rebound: firm, and softer
  where the road pushes up than where the wheel returns.
- At 70 mm of bump the spring and bump rubber push with 2.8 to 3.1 times
  what they carry standing. The tyre's load then is about 2.6 times its
  standing load, since the unsprung weight does not go through the spring.

## The anti roll bar

On its springs alone the front takes 44% of the load moved across in a
corner but carries 53% of the weight, because the rear roll centre stands
112 mm above the front one. The tail would give way first.

- 16 mm solid spring steel, 0.84 m between its arms, in two bearings 40 mm
  inboard of the drop links, on a three tube outrigger from the front
  station.
- Its give counted is its twist (92%), the bending of its overhangs and of
  its arms. It adds 247 Nm a degree on the middle hole (210 and 294 on the
  others): the front then takes 56.3% (55.0%, 57.7%) and the car rolls 2.6
  degrees a g instead of 4.1. The tyres are taken as rigid, which they are
  not; they soften both ends.
- With the front wheels at full opposite travel, on its stiffest hole, it
  is stressed 762 MPa (von Mises: 416 shear, 248 bending). Spring steel
  hardened and tempered yields at about 1200.
- Fatigue: cornering one way and then the other swings its stress fully
  over. At 1 g, on the stiffest hole, by 294 MPa either side of nothing; at
  1.3 g, more than tyres of the period gave, by 383. Spring steel's
  endurance is about 500 MPa (the reviewer's figure, for a smooth bar): 1.7
  and 1.3 times under. The notches at the arm clamps and collars are not
  counted.

## Steering

±75 mm of rack turns the inner wheel 29.3 and the outer 27.6 degrees (+28%
Ackermann against the wheel track, +32% against the kingpins). At full
lock the middle of the rear axle turns on a 4.8 m radius, tyre slip not
counted. The wheels steer themselves 0.002 degrees
over the travel straight ahead, 0.66 at full lock. Caster 4.8 degrees with
14 mm of trail; kingpin lean 4.8 degrees; **scrub radius 71 mm**, large,
because the ball joints sit well inboard of the wheel (stage 1's points):
braking on unequal grip will tug the wheel. How hard, taking the pinion
(a later stage) at 2 turns lock to lock, 13.2 to 1, on the 370 mm wheel,
and no friction: braking at 1 g with grip 1.0 on one side and 0.4 on the
other, 38 N at the rim; with no grip on one side, 64 N. A driver holds
that with both hands. It is accepted rather than moving stage 1's ball
joints out. Neither end has any real anti
dive or anti squat: the contact patches and the rear wheel's middle move
almost straight up.

## Changes to stage 1 that stage 2 needed

Stage 1's suspension points sat where the frame's tubes meet. With real
joints drawn, the joints were inside the tubes. The points have not moved;
the nodes have, and brackets reach out to the joints.

- Front pivot nodes stand inboard of the pivots, the lower ones also below
  and the upper above. The radius arm's node is ahead of and above its
  joint. The spring tower nodes are further up their units' lines.
- Added: the anti roll bar's outriggers, a tube from behind the seat to
  each rear strut tower, and heavier tower tubes, to keep the
  differential's lugs under 0.5 mm. The front side diagonal runs the other
  way. The rack clamps are inboard, clear of the rack's ends.
- Twisting 2607 Nm a degree (was 2107), braces off 828 (was 715). Frame
  53.5 kg with brackets (was 45.7). The lug bosses once counted at 0.48 kg
  but drawn nowhere are gone.
- The differential unit is 22.4 kg (was 20.6): its output and input shafts
  are now weighed as drawn, and its outputs run in drawn bearings.
- The rear roll centre still moves 47 to 48 mm a degree.
- The steering arm moved: stage 1's gave about -43% Ackermann (the outer
  wheel turned more than the inner). The rack's end was refitted so the
  wheels still do not steer themselves.
- Room: the engine's box moved 40 mm right (same size), the sump's box
  15 mm right and is 2 mm narrower in all, and the front discs moved 30 mm
  and the rear 38 mm further out in the wheels.

## What the checks do not cover

- Stress, buckling and fatigue are not worked out for any tube, arm,
  bracket, upright, bolt or bearing. Only the springs and the anti roll bar
  have their stress checked.
- Fits are checked for their shape, play and that something holds them,
  not for bearing loads, bolt clamping or how they are assembled in turn.
- The wheels, tyres, discs and calipers are room and guessed masses. The
  caliper has no bracket yet. There is no steering pinion, column or wheel.
- Joints are taken without play, friction or give; the strut's slide
  carries side load, and its friction is not modelled yet.
- The cornering figures take the tyres as rigid, which they are not.
- Every weight for a later stage is a guess (`budget.py`). The ride check
  fails if later weights move the ride out of its range.
- The frame's welds are rigid and weightless, and loads into a bracket are
  taken to act at its node. The differential's inner parts have estimated
  masses.
- The room check samples each surface every 3 mm and poses one wheel at a
  time, with its own side of the bar, which it draws unbent.
