"""Archived simulation parity. These are numerical regression tests, not road acceptance tests."""
from dataclasses import astuple
import hashlib

import numpy as np
import pytest

from .cases import VEHICLE
from .revised import _Preference, _retain_memory, simulate


def digest(samples):
  # Digests are from the preceding scalar simulation, before this batch implementation.
  quantized = np.rint(samples * 1e5).astype('<i4')
  return hashlib.sha256(quantized.tobytes()).hexdigest()


@pytest.fixture(scope="module")
def bends():
  return simulate()


def test_matches_previous_curve_trajectories(bends):
  assert digest(bends.error_cm) == "4b06a6fed23494275642c9394e964fe14065868529592fc6246ce786a8d624e7"
  assert digest(bends.acceleration) == "9f497f83963ea77737e1bcbeea11ae2ee5047d6157b5479691db93a547a73a83"
  assert digest(bends.prefers_curve) == "491c58dee17fdaa119fce92dca43d6e51ec9f9d09545adf8f0633615167b9c10"
  assert digest(bends.curve_weight) == "744fce39ecaac0368c6930b241b2b354f3b4964f79555ffc39cc0287d1212e3d"
  assert np.all((bends.curve_weight >= 0) & (bends.curve_weight <= 1))


def test_straights_match_upstream():
  line = simulate(straight=True)
  assert not np.any(line.prefers_curve)
  assert not np.any(line.curve_weight)
  assert digest(line.error_cm) == "dc6dafaf2be40fe2098ef4c649c50fd902b3608a77cc0aac9537aa61908faf2c"
  assert digest(line.acceleration) == "4a442e70e378f832fc9f7f65499cb359f8d67dcc4634078478b7f99cf4f3e960"


def test_case_91_exit_regression_remains_visible(bends):
  i = 90
  np.testing.assert_array_equal(np.flatnonzero(np.diff(bends.prefers_curve[i])) + 1, [485, 4500])
  np.testing.assert_array_equal(np.flatnonzero(np.diff(bends.curve_weight[i] > 0.5)) + 1, [512, 4542])
  assert max(abs(bends.error_cm[i, 4000:])) == pytest.approx(29.70, abs=0.01)
  assert bends.error_cm[i, 4620] == pytest.approx(29.70, abs=0.01)


def test_new_batch_and_reordered_cases_do_not_share_memory(bends):
  indices = (91, 2, 1, 91)
  repeated = simulate(indices)
  for observed, original in zip(astuple(repeated), astuple(bends), strict=True):
    np.testing.assert_array_equal(observed, original[np.array(indices) - 1])


def test_integral_memory_is_separate_and_symmetric():
  level = np.array([0.0, 0.5, 1.0])
  upstream, b3 = _retain_memory(2.0, -3.0, level)
  np.testing.assert_allclose(upstream, [2.0, 1.994, 1.976])
  np.testing.assert_allclose(b3, [-2.964, -2.991, -3.0])


def test_missed_observations_hold_preference_but_not_blend():
  selector = _Preference(2)
  both, first = np.array([True, True]), np.array([True, False])
  ones, zeros = np.ones(2), np.zeros(2)
  for _ in range(8):
    selector.observe(both, ones, ones, ones)
    selector.advance()
  assert selector.active.all()
  initial = selector.weight.copy()
  for _ in range(80):
    selector.observe(first, zeros, zeros, zeros)
    selector.advance()
  assert not selector.active[0] and selector.active[1]
  assert selector.weight[1] > initial[1] and selector.clear[1] == 0
  assert not np.any(selector.history[:, 0])
  assert selector.history[:, 1].sum() == 8


@pytest.mark.parametrize("vehicle", [
  ("HYUNDAI_IONIQ_5_PE", "angle", "CANFD_HDA2"),
  ("HYUNDAI_IONIQ_5", "angle", "CANFD_HDA2"),
  ("HYUNDAI_IONIQ_5", "torque", "HDA1"),
  ("KIA_EV6", "torque", "CANFD_HDA2"),
  ("HONDA_HRV", "torque", "CANFD_HDA2"),
  ("HONDA_RIDGELINE", "torque", "CANFD_HDA2"),
  ("POLESTAR_2", "torque", "CANFD_HDA2"),
  ("unknown", VEHICLE[1], VEHICLE[2]),
  None,
])
def test_only_the_reviewed_fixture_is_accepted(vehicle):
  with pytest.raises(ValueError, match="Ioniq 5"):
    simulate((1,), vehicle=vehicle)


@pytest.mark.parametrize("ids", [(), (0,), (97,), (True,), (-1, 2)])
def test_invalid_case(ids):
  with pytest.raises(ValueError):
    simulate(ids)


@pytest.mark.parametrize(("first", "back", "cross", "return_cross"), [
  (1115, 1230, 1157, 1250),  # event 23, asymmetry and lag
  (2590, 2710, 2632, 2731),  # event 37, poor preview
  (3100, 3220, 3142, 3241),  # event 48, approaching bend occluded
])
def test_brief_reversal_timing(first, back, cross, return_cross):
  # Only the preference schedule is prescribed. Check the computed majority crossings.
  gate = _Preference(1)
  gate.weight.fill(1.0)
  gate.active.fill(True)
  crossings = []
  for tick in range(first, back + 100):
    gate.active.fill(tick >= back)
    previous = gate.weight[0] > 0.5
    if (gate.advance()[0] > 0.5) != previous:
      crossings.append(tick)
  assert crossings == [cross, return_cross]


def test_conversion_sensitivity_is_separate_from_the_reference(bends):
  alternative = simulate(stable_conversion=True)
  per_run = np.sqrt(np.mean(alternative.error_cm**2, axis=1))
  assert per_run.mean() == pytest.approx(20.92766171, abs=1e-6)
  assert np.all(per_run > np.sqrt(np.mean(bends.error_cm**2, axis=1)))
  line = simulate(straight=True, stable_conversion=True)
  assert np.sqrt(np.mean(line.error_cm**2, axis=1)).mean() == pytest.approx(4.39935212, abs=1e-6)
