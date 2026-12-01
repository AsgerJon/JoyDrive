"""
Room in the new car that the frame must leave free: for the driver, and for
each part fitted in a later stage. None of these parts is designed yet; the
boxes are the room kept for them. Frame as in geometry.py.

The room suits a tall man, about the 95th percentile: 1.85 m. The lengths
are approximate figures for that size, rounded from commonly published
tables and not measured on any person: trunk from hip joint to shoulder
joint 0.50, thigh 0.46, shank 0.45, upper arm 0.32, forearm to the middle
of the grip 0.35, hips 0.40 wide, shoulder joints 0.42 apart, 0.50 over the
shoulders, the eyes 0.19 above the shoulder joints. A smaller driver sits
with the pedals brought back and a cushion behind.
"""
from __future__ import annotations

import numpy as np

import geometry as geo
import kinematics as kin

P = kin.point

STATURE = 1.85
TRUNK, THIGH, SHANK = 0.50, 0.46, 0.45
UPPER_ARM, FOREARM = 0.32, 0.35
HIP_HALF, SHOULDER_HALF = 0.200, 0.250
JOINT_HALF = 0.210
# the seat's back leans this far from upright
SEAT_BACK = 25.0

# the hip point, right of the middle so that the propeller shaft runs beside
# the seat on the left
HIP = P(-0.500, -0.150, 0.250)
_LEAN = np.radians(SEAT_BACK)
SHOULDER = HIP + P(-TRUNK * np.sin(_LEAN), 0.0, TRUNK * np.cos(_LEAN))
EYE = SHOULDER + P(0.105, 0.0, 0.190)
HEAD = SHOULDER + P(0.045, 0.0, 0.225)
# where the ankle rests as the foot works a pedal
ANKLE = P(0.300, -0.150, 0.240)

# the steering wheel: its middle, its radius, and how far its plane leans
# from upright, top away from the driver
WHEEL_AT = P(-0.165, -0.150, 0.680)
WHEEL_RADIUS = 0.185
WHEEL_LEAN = 15.0


def knee() -> np.ndarray:
  """The knee, from the thigh's and the shank's lengths, above the leg."""
  span = ANKLE - HIP
  d = np.linalg.norm(span)
  along = (THIGH ** 2 - SHANK ** 2 + d ** 2) / (2.0 * d)
  off = np.sqrt(THIGH ** 2 - along ** 2)
  u = span / d
  up = P(0.0, 0.0, 1.0) - u * u[2]
  return HIP + u * along + up / np.linalg.norm(up) * off


def wheel_point(angle: float) -> np.ndarray:
  """A point of the wheel's rim; angle 0 on the driver's left, 90 on top."""
  lean = np.radians(WHEEL_LEAN)
  up = P(np.sin(lean), 0.0, np.cos(lean))
  left = P(0.0, 1.0, 0.0)
  return WHEEL_AT + WHEEL_RADIUS * (left * np.cos(angle)
                                    + up * np.sin(angle))


def reach() -> dict:
  """How the driver reaches the wheel and the pedals, from the lengths."""
  hand = wheel_point(0.0)
  shoulder = SHOULDER + P(0.0, JOINT_HALF, -0.030)
  far = float(np.linalg.norm(hand - shoulder))
  inner = np.arccos((UPPER_ARM ** 2 + FOREARM ** 2 - far ** 2)
                    / (2.0 * UPPER_ARM * FOREARM))
  legs = float(np.linalg.norm(ANKLE - HIP))
  knee_in = np.arccos((THIGH ** 2 + SHANK ** 2 - legs ** 2)
                      / (2.0 * THIGH * SHANK))
  return {"elbow_bend": float(180.0 - np.degrees(inner)),
          "shoulder_to_hand": far,
          "knee_bend": float(180.0 - np.degrees(knee_in)),
          "hip_to_ankle": legs}


KNEE = knee()
# capsules: a name, two ends and a radius
DRIVER = [
  ("trunk", HIP + P(0.0, 0.0, 0.045), SHOULDER - P(0.0, 0.0, 0.035), 0.140),
  ("hips", HIP + P(0.0, -(HIP_HALF - 0.095), 0.0),
   HIP + P(0.0, HIP_HALF - 0.095, 0.0), 0.095),
  ("shoulders", SHOULDER + P(0.0, -(SHOULDER_HALF - 0.065), -0.030),
   SHOULDER + P(0.0, SHOULDER_HALF - 0.065, -0.030), 0.065),
  ("head", HEAD, HEAD, 0.120),
]
for _side in (1.0, -1.0):
  _across = P(0.0, _side * 0.098, 0.0)
  DRIVER.append(("thigh", HIP + _across, KNEE + _across, 0.078))
  DRIVER.append(("shank", KNEE + _across, ANKLE + _across, 0.055))

# boxes: a name, the least and the greatest corner
ROOMS = [
  # narrow below, between the lower wishbones' pivots, wider above
  ("engine sump", P(0.450, -0.114, 0.190), P(1.100, 0.114, 0.350)),
  ("engine", P(0.450, -0.190, 0.350), P(1.100, 0.190, 0.600)),
  ("gearbox", P(0.220, 0.040, 0.215), P(0.450, 0.240, 0.430)),
  # pedals hinge on the floor ahead of the driver's feet, the master
  # cylinders ahead of them
  ("pedals and master cylinders", P(0.295, -0.300, 0.165),
   P(0.440, -0.020, 0.400)),
  ("radiator", P(1.492, -0.170, 0.185), P(1.552, 0.170, 0.500)),
  ("fuel tank", P(-1.500, -0.220, 0.560), P(-0.880, 0.220, 0.780)),
  # to the driver's left, above the propeller shaft
  ("handbrake", P(-0.200, 0.095, 0.370), P(0.150, 0.125, 0.540)),
]
# round bars of room: a name, two ends and a radius
BARS = [
  # from the gearbox to the differential's input flange, universal joints
  # at both ends
  ("propeller shaft", P(0.220, 0.140, 0.300),
   P(-0.955, 0.045, float(geo.REAR["diff_flange"][2])), 0.034),
  ("steering rack", P(geo.FRONT["rack_end"][0], -0.250,
                      geo.FRONT["rack_end"][2]),
   P(geo.FRONT["rack_end"][0], 0.250, geo.FRONT["rack_end"][2]), 0.028),
]

# the steering wheel's rim, as short bars round it
for _k in range(16):
  BARS.append(("steering wheel", wheel_point(2.0 * np.pi * _k / 16),
               wheel_point(2.0 * np.pi * (_k + 1) / 16), 0.016))

# pairs of rooms that touch by design: what each joins or rests on
MEANT_TO_TOUCH = {
  frozenset(("engine", "engine sump")),
  frozenset(("engine", "gearbox")),
  frozenset(("engine sump", "gearbox")),
  frozenset(("gearbox", "propeller shaft")),
  # the feet work the pedals, the thighs pass under the wheel's rim
  frozenset(("pedals and master cylinders", "driver")),
}

# brakes, outboard at every wheel: disc radius, and how far the disc's
# middle lies inboard of the wheel's middle plane; calipers trail the axle
# (out in the wheel, clear of the suspension's joints on the carriers)
BRAKE_FRONT = (0.135, 0.050)
BRAKE_REAR = (0.125, 0.030)
BRAKE_THICK = 0.012
