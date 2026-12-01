"""
The new car's wheels and suspension points, designed from nothing. Frame: x
forward with 0 midway between the axles, y left, z up from the ground,
metres, the car standing at rest. Points are given for the left side; the
right side mirrors them. Numbers marked FIT were found by
design_suspension.py against the targets it states.
"""
from __future__ import annotations

from typing import Dict, List

import numpy as np

import kinematics as kin

P = kin.point

# ---------------------------------------------------------- the package
# A single seat racing car, engine ahead of the driver, driving the rear.
WHEELBASE = 2.35
TRACK_FRONT = 1.30
TRACK_REAR = 1.28
# tyres: outer radius, section width. The wheel centre sits TYRE_SQUASH
# below the radius, as the car stands on its springs
TYRE_FRONT = (0.330, 0.130)
TYRE_REAR = (0.355, 0.170)
TYRE_SQUASH = 0.008
X_FRONT = WHEELBASE / 2.0
X_REAR = -WHEELBASE / 2.0
WHEEL_FRONT = P(X_FRONT, TRACK_FRONT / 2.0,
                TYRE_FRONT[0] - TYRE_SQUASH)
WHEEL_REAR = P(X_REAR, TRACK_REAR / 2.0, TYRE_REAR[0] - TYRE_SQUASH)
# travel either way that every link, joint and clearance is judged over
TRAVEL = 0.070
# the rack's travel either way from straight ahead: full steering lock
RACK_LOCK = 0.075

# ---------------------------------------------------------------- front
# Double wishbones. The ball joints lie inside the wheel, just inboard of
# the tyre; the pin between them leans 4.8 degrees back (caster) and the
# same inward
FRONT = {
  "lower_ball": P(X_FRONT, 0.565, 0.170),
  "upper_ball": P(X_FRONT - 0.025, 0.540, 0.470),
  # inner pivots: wide fore and aft bases to take braking loads, the upper
  # and lower pair at the same two stations so one frame upright serves both
  "lower_front": P(X_FRONT + 0.170, 0.170, 0.160),
  "lower_rear": P(X_FRONT - 0.200, 0.170, 0.160),
  "upper_front": P(X_FRONT + 0.170, 0.290, 0.438),
  "upper_rear": P(X_FRONT - 0.200, 0.290, 0.438),
  # rack and pinion ahead of the axle line, clear in front of the engine.
  # The steering arm ends outside the brake disc's circle and outboard of
  # the kingpin, so that the inner wheel turns more than the outer
  # FIT y, z of the rack's end
  "rack_end": P(X_FRONT + 0.115, 0.2274, 0.2411),
  "steering_arm": P(X_FRONT + 0.150, 0.565, 0.260),
  # spring and damper unit: from the lower arm to the frame
  "spring_low": P(X_FRONT, 0.450, 0.185),
  "spring_top": P(X_FRONT, 0.330, 0.600),
}

# ----------------------------------------------------------------- rear
# A strut after Chapman's idea: the spring strut is part of the hub
# carrier and slides in a joint on the frame; a half shaft of fixed length,
# with a universal joint at each end and no sliding spline, is the lateral
# link; a V shaped radius arm, on one ball joint at the frame, takes the
# drive and braking loads and holds the toe. Its two legs reach the carrier
# at two pins side by side: a wide hinge about a line across the car, which
# lets the arm swing as the wheel travels, and keeps the carrier straight
# (Pins one above the other would leave it free to steer.)
REAR = {
  "diff_flange": P(X_REAR, 0.130, 0.3500),  # FIT z
  "hub_joint": P(X_REAR, 0.520, WHEEL_REAR[2]),
  "strut_top": P(X_REAR, 0.405, 0.835),  # FIT y
  "strut_foot": P(X_REAR, 0.5301, 0.440),  # FIT y
  # FIT y, z of the frame's joint
  "arm_frame": P(X_REAR + 0.800, 0.385, 0.2778),
  # FIT x, z of the pins
  "arm_in": P(X_REAR + 0.050, 0.450, 0.2646),
  "arm_out": P(X_REAR + 0.050, 0.545, 0.2646),
}

# ------------------------------------------------------- anti roll bar
# Front only. A torsion bar across the car just ahead of the wishbones'
# front pivots, in a bearing on each side, its arms trailing back to drop
# links that stand on the lower wishbones' front legs
ARB = {
  "lug": P(1.246, 0.400, 0.192),
  "bar": P(1.392, 0.400, 0.325),
  # close inboard of the arms, so that the bar is hardly bent
  "bearing": P(1.392, 0.360, 0.325),
}


def front_links(p: Dict[str, np.ndarray], rack: float = 0.0
                ) -> List[kin.Constraint]:
  """The left front wheel's links; rack moves the rack to the left."""
  slid = p["rack_end"] + P(0.0, rack, 0.0)
  tie = kin.rod(p["rack_end"], p["steering_arm"])
  if rack:
    long = np.linalg.norm(p["steering_arm"] - p["rack_end"])

    def tie(place: kin.Place) -> np.ndarray:
      return np.array([np.linalg.norm(place(p["steering_arm"]) - slid)
                       - long])

  return [kin.rod(p["lower_front"], p["lower_ball"]),
          kin.rod(p["lower_rear"], p["lower_ball"]),
          kin.rod(p["upper_front"], p["upper_ball"]),
          kin.rod(p["upper_rear"], p["upper_ball"]),
          tie]


def rear_links(p: Dict[str, np.ndarray]) -> List[kin.Constraint]:
  """The left rear wheel's links."""
  return [kin.strut(p["strut_top"], p["strut_foot"]),
          kin.rod(p["diff_flange"], p["hub_joint"]),
          kin.rod(p["arm_frame"], p["arm_in"]),
          kin.rod(p["arm_frame"], p["arm_out"])]


def shaft_angles(p: Dict[str, np.ndarray], rise: float
                 ) -> Dict[str, float]:
  """
  The working angles of the half shaft's two universal joints, degrees:
  against the differential's output, and against the wheel's axle.
  """
  place = kin.placer(rear_links(p), WHEEL_REAR, rise)
  shaft = place(p["hub_joint"]) - p["diff_flange"]
  axle = place(WHEEL_REAR + P(0.0, 1.0, 0.0)) - place(WHEEL_REAR)
  return {"inner": kin.angle_between(shaft, P(0.0, 1.0, 0.0)),
          "outer": kin.angle_between(shaft, axle)}
