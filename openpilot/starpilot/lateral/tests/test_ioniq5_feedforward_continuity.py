"""Isolate the Ioniq 5 feedforward response at a steady highway bend.

These are offline continuity probes, not vehicle acceptance criteria. The
test only samples a calculation. It never sends commands or opens CAN.
"""

import math
import sys

import pytest

from openpilot.common.constants import CV
from openpilot.starpilot.lateral.hkg_vehicle_shaping import get_ioniq_5_ff_scale


@pytest.mark.parametrize("accel", [0.0, 1.6, -1.6], ids=["straight", "positive-bend", "negative-bend"])
@pytest.mark.parametrize("side", [-1.0, 1.0], ids=["unwinding", "tightening"])
def test_ioniq5_zero_jerk_continuity(accel, side):
  """Approach steady demand from both sides at a fixed speed and acceleration."""
  speed = 60.0 * CV.MPH_TO_MS
  direction = math.copysign(1.0, accel)
  steady = get_ioniq_5_ff_scale(accel, 0.0, speed)
  # Shrink the jerk perturbation by six orders of magnitude. A finite
  # jump at zero will persist while a smooth phase adjustment vanishes.
  coarse = get_ioniq_5_ff_scale(accel, side * direction * 1e-6, speed)
  fine = get_ioniq_5_ff_scale(accel, side * direction * 1e-12, speed)
  assert all(math.isfinite(x) for x in (steady, coarse, fine))
  tolerance = math.sqrt(sys.float_info.epsilon)
  assert math.isclose(steady, fine, rel_tol=tolerance, abs_tol=tolerance), (
    f"acceleration={accel:+.1f} m/s^2, steady={steady:.10f}, "
    f"delta at 1e-6={coarse - steady:+.10f}, delta at 1e-12={fine - steady:+.10f}"
  )
