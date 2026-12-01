"""
A coil spring round a damper, between two eyes, with its stops: the data of
a real unit and the force laws that follow from it. All lengths are eye to
eye along the unit, metres; forces push the eyes apart, newtons.
"""
from __future__ import annotations

import math

# shear modulus of chrome silicon spring steel, pascals
SHEAR = 79.3e9
# the most shear stress allowed in it at the bump stop's hardest, pascals
STRESS_MOST = 750.0e6


class Coilover:
  """
  The spring: wire diameter, mean coil diameter, active turns (two more are
  closed and ground at the ends) and free length. The seats: seat_top is how
  far below the top eye the upper seat bears; the lower seat is a threaded
  collar set from the static load (corner weighting). The damper: bump and
  rebound coefficients at the damper, N s/m. The bump stop is a rubber on
  the rod, free height bump_free, that meets the body's top, which lies
  body_top above the low eye; its force is k1 x + k3 x^3 of its squeeze x.
  The droop stop is a rubber inside the body that the piston meets at length
  droop_at, of stiffness droop_k.
  """

  def __init__(self, wire: float, mean: float, active: float, free: float,
               seat_top: float, bump: float, rebound: float,
               body_top: float, bump_free: float, k1: float, k3: float,
               droop_at: float, droop_k: float) -> None:
    self.wire, self.mean, self.active = wire, mean, active
    self.free, self.seat_top = free, seat_top
    self.bump, self.rebound = bump, rebound
    self.body_top, self.bump_free = body_top, bump_free
    self.k1, self.k3 = k1, k3
    self.droop_at, self.droop_k = droop_at, droop_k

  def rate(self) -> float:
    """The spring's rate, N/m: G d^4 / (8 D^3 n)."""
    return SHEAR * self.wire ** 4 / (8.0 * self.mean ** 3 * self.active)

  def solid_length(self) -> float:
    """The spring's length with every coil touching."""
    return (self.active + 2.0) * self.wire

  def turns(self) -> float:
    """All the turns, the closed end ones too."""
    return self.active + 2.0

  def installed(self, force: float) -> float:
    """The spring's length between its seats when it bears force."""
    return self.free - force / self.rate()

  def perch(self, length: float, force: float) -> float:
    """
    Where the lower seat bears, measured from the low eye, for the spring to
    bear force when the unit is length long.
    """
    return length - self.seat_top - self.installed(force)

  def spring_length(self, length: float, perch: float) -> float:
    """The spring's length at unit length, no longer than free."""
    return min(length - self.seat_top - perch, self.free)

  def spring_force(self, length: float, perch: float) -> float:
    """It only pushes: past its free length it leaves its seat."""
    return self.rate() * max(self.free - (length - self.seat_top - perch),
                             0.0)

  def stop_gap(self, length: float) -> float:
    """How far the body's top is below the upper cap, the rubber's room."""
    return length - self.seat_top - self.body_top

  def stop_force(self, length: float) -> float:
    """The bump stop's push; zero while the body has not reached it."""
    x = max(self.bump_free - self.stop_gap(length), 0.0)
    return self.k1 * x + self.k3 * x ** 3

  def droop_force(self, length: float) -> float:
    """The droop stop's pull (negative), zero short of it."""
    return -self.droop_k * max(length - self.droop_at, 0.0)

  def damper_force(self, speed: float) -> float:
    """speed is the rate the unit lengthens; the force opposes it."""
    return -(self.rebound if speed > 0.0 else self.bump) * speed

  def force(self, length: float, speed: float, perch: float) -> float:
    """Everything between the two eyes."""
    return (self.spring_force(length, perch) + self.stop_force(length)
            + self.droop_force(length) + self.damper_force(speed))

  def stress(self, force: float) -> float:
    """The wire's shear stress under a spring force, with Wahl's factor."""
    index = self.mean / self.wire
    wahl = (4 * index - 1) / (4 * index - 4) + 0.615 / index
    return 8.0 * force * self.mean * wahl / (math.pi * self.wire ** 3)

  def outer(self) -> float:
    """The coil's outer radius."""
    return (self.mean + self.wire) / 2.0

  def inner(self) -> float:
    """The coil's inner radius."""
    return (self.mean - self.wire) / 2.0
