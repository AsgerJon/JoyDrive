"""
The four spring and damper units: their data. Why each figure is what it is
is worked out by rates.py and held to its targets by check_stage2.py.
"""
from __future__ import annotations

import coilover as co

# front: from a lug on the lower wishbone to the tower above the upper rail
FRONT = co.Coilover(
  wire=0.011, mean=0.070, active=13.3, free=0.330, seat_top=0.036,
  bump=3100.0, rebound=4900.0, body_top=0.320, bump_free=0.049,
  k1=15.0e3, k3=2.2e8, droop_at=0.470, droop_k=2.0e5)

# rear: the strut, whose tube is part of the hub carrier and whose rod
# hangs from the bearing in the tower
REAR = co.Coilover(
  wire=0.010, mean=0.075, active=13.0, free=0.322, seat_top=0.055,
  bump=1600.0, rebound=2600.0, body_top=0.271, bump_free=0.047,
  k1=15.0e3, k3=5.6e7, droop_at=0.466, droop_k=2.0e5)
