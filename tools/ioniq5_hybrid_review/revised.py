"""Batch-only reproduction of the revised-memory Ioniq 5 simulation.

The public entry point accepts synthetic case numbers, never live messages. All
feedback and steering state are local to one bounded numerical experiment.
"""
from dataclasses import dataclass

import numpy as np

from .cases import CASES, TICKS, VEHICLE, fixtures

ALL_CASES = tuple(range(1, len(CASES) + 1))
DT = 0.01
SPEED = 60 * 0.44704
V2 = SPEED**2
DELAY = 0.263
BACK = int(DELAY / DT)
FILTER = DT / (1 / (2 * np.pi * 1.2) + DT)
FACTOR = 3.172929
FRICTION = 0.096019


@dataclass(frozen=True)
class Motion:
  error_cm: np.ndarray
  acceleration: np.ndarray
  prefers_curve: np.ndarray
  curve_weight: np.ndarray


class _Preference:
  """Revised hybrid's original preview and demand trigger, per independent case."""
  def __init__(self, size):
    self.demand = np.zeros(size)
    self.preview = np.zeros(size)
    self.evidence = np.zeros(size)
    self.clear = np.zeros(size)
    self.history = np.zeros((30, size))
    self.active = np.zeros(size, dtype=bool)
    self.weight = np.zeros(size)

  def observe(self, fresh, demand, near, far):
    # A dropped prediction holds the previous decision, including the history clock.
    self.demand[fresh] += 0.21 * (abs(demand[fresh]) - self.demand[fresh])
    look = np.maximum(abs(near), abs(far))
    self.preview[fresh] += 0.19 * (look[fresh] - self.preview[fresh])
    self.evidence[fresh] += 0.19 * (self.history[0, fresh] - self.evidence[fresh])
    self.history[:-1, fresh] = self.history[1:, fresh]
    self.history[-1, fresh] = abs(near[fresh])
    agreement = np.sqrt(self.demand * self.preview)
    strength = np.minimum(np.maximum(self.demand, agreement), np.maximum(self.preview, self.evidence))
    self.active[fresh & (strength > 0.25)] = True
    self.clear[fresh] = np.where(strength[fresh] < 0.115, self.clear[fresh] + 0.05, 0.0)
    self.active[fresh & (self.clear > 0.55)] = False

  def advance(self):
    # The blend continues at 100 Hz even between 20 Hz observations.
    delta = self.active.astype(float) - self.weight
    self.weight += np.where(delta > 0, 0.025, 0.016) * delta
    close = abs(self.weight - self.active) < 1e-5
    self.weight[close] = self.active[close]
    return self.weight


def _retain_memory(straight, curve, weight):
  # Apply after this tick's contributions. Never copy one integral to the other.
  return straight * (1 - 0.012 * weight**2), curve * (1 - 0.012 * (1 - weight)**2)


def _pi(p, i, ff, increment, freeze):
  candidate = i + increment
  projected = p + candidate + ff
  bounded = np.clip(candidate, np.where(projected < -FACTOR, i, -FACTOR), np.where(projected > FACTOR, i, FACTOR))
  return np.where(freeze, i, bounded)


def _phase_terms(target, jerk):
  # The B3 experiment retained the directional Ioniq 5 friction law. At
  # 60 mph the higher-speed HDA2 threshold adjustment is inactive.
  level = abs(target)
  envelope = 1 / (1 + np.exp((0.10 - level) / 0.05)) / (1 + np.exp((level - 1.20) / 0.30)) / (1 + (SPEED / 12.5)**2)
  phase = np.tanh(target * jerk / 0.10)
  onset, unwind = envelope * np.maximum(phase, 0), envelope * np.maximum(-phase, 0)
  positive = target >= 0
  threshold = 1 - np.where(positive, 0.05, 0.03) * onset + np.where(positive, 0.46, 0.50) * unwind
  scale = 1 + np.where(positive, 0.02, 0.01) * onset - np.where(positive, 0.42, 0.44) * unwind
  return 0.39 * np.clip(threshold, 0.86, 1.18), np.clip(scale, 0.86, 1.04)


def _curve_friction(target, jerk, error, conversion, friction):
  level = abs(target)
  threshold, scale = _phase_terms(target, jerk)
  center = 0.36 / (1 + np.exp((18 - SPEED) / 3)) / (1 + np.exp((level - 1.25) / 0.35))
  deadzone = np.maximum(center, 0.18 * np.clip((0.35 - level) / 0.17, 0, 1))
  residual = error + 0.22 * np.sign(jerk) * np.maximum(abs(jerk) - deadzone, 0)
  weight = (10 / 15) * np.clip((0.65 - level) / 0.40, 0, 1)
  threshold += np.maximum(0.65 - threshold, 0) * weight
  residual = np.sign(residual) * np.maximum(abs(residual) - 0.04 * weight, 0)
  return scale * friction * conversion * np.clip(residual / threshold, -1, 1)


def simulate(case_ids=ALL_CASES, *, straight=False, vehicle=VEHICLE, stable_conversion=False):
  """Return synthetic path error, motion and handoff history for complete 50 s cases."""
  if vehicle != VEHICLE:
    raise ValueError("Only the synthetic torque-controlled CAN FD HDA2 Ioniq 5 fixture is supported")
  if type(straight) is not bool:
    raise ValueError("Expected a boolean road selection")
  if type(stable_conversion) is not bool:
    raise ValueError("Expected a boolean for the conversion diagnostic")
  # This comparison changes the historical simulator's quantization and returned
  # feedback conversion together. Physical response per plant unit stays fixed.
  units = 409 if stable_conversion else 270
  batch = fixtures(case_ids, straight)
  size = len(case_ids)
  gate = _Preference(size)
  lane, accel, wanted, near, far, velocity, centering, last_target = np.zeros((8, size))
  i_straight, i_curve, jerk_straight, jerk_curve, last_applied, clipped = np.zeros((6, size))
  limited = np.zeros(size, dtype=bool)
  indices = np.arange(size)
  simulated_effort = np.zeros((size, TICKS + 20))
  history = np.zeros((TICKS + BACK, size))
  path, motion, share = np.zeros((3, size, TICKS))
  preference = np.zeros((size, TICKS), dtype=bool)
  kp = np.interp(SPEED, [15, 30], [2, 0.8])
  low_speed = (np.interp(SPEED, [20, 30], [8, 5]) / SPEED)**2
  response = DT / (batch.lag + DT)

  for t in range(TICKS):
    path[:, t], motion[:, t] = lane * 100, accel
    road = batch.road[:, t]
    if t % 5 == 0:
      j = t // 5
      fresh = batch.fresh[:, j]
      demand = road - (0.35 * lane + 1.05 * velocity) + batch.noise[:, j]
      wanted[fresh] = demand[fresh]
      near[fresh] = batch.road[fresh, (t + 150) % TICKS] + batch.preview[fresh, j]
      far[fresh] = batch.road[fresh, (t + 200) % TICKS] + batch.preview[fresh, j]
      gate.observe(fresh, wanted, near, far)

    # Both paths see the same zero-bank, fixed-speed target and the same
    # simulated motion. B3 had unity highway smoothing in this experiment.
    step = (5.0 / V2) * DT
    clipped = np.clip(np.clip(wanted / V2, clipped - step, clipped + step), -3 / V2, 3 / V2)
    future = clipped * V2
    history[t + BACK] = future
    expected = history[t]
    measured = (accel / V2) * V2

    # Upstream branch, including the delayed, centered jerk estimate.
    delta = (history[t + 20] - history[t + 18]) / (2 * DT)
    jerk_straight = (1 - FILTER) * jerk_straight + FILTER * delta
    error = expected - measured
    p = kp * error
    ff = future + FRICTION * FACTOR * np.clip((error + 0.3 * jerk_straight) / 0.2, -1, 1)
    i_straight = _pi(p, i_straight, ff, (0.15 * DT) * error, limited)
    upstream = np.clip(p + i_straight + ff, -FACTOR, FACTOR) / FACTOR

    # B3 uses the original shared plant, but its own friction and integral.
    level = np.maximum(abs(wanted), np.maximum(abs(near), abs(far)))
    x = np.clip((level - 0.04) / (0.15 - 0.04), 0, 1)
    centering += 0.06 * (1 - x * x * (3 - 2 * x) - centering)
    conversion = FACTOR * (0.95 + (0.52 - 0.95) * centering)
    friction = FRICTION * (1 + (0.30 - 1) * centering)
    delta = np.clip((future - expected) / DELAY, -2.5, 2.5)
    jerk_curve = (1 - FILTER) * jerk_curve + FILTER * delta
    target = expected + jerk_curve * DELAY
    unwind = ((target - last_target) / DT < -1) & (abs(target) < 0.3)
    last_target = target
    error = (target - measured) * (1 + low_speed / 0.6)
    p = 0.6 * error
    ff = future + _curve_friction(target, jerk_curve, error, conversion, friction)
    i_curve = _pi(p, i_curve, ff, (0.35 * DT) * error, limited | unwind)
    b3 = np.clip(np.clip(p + i_curve + ff, -FACTOR, FACTOR) / conversion, -1, 1)

    weight = gate.advance()
    share[:, t], preference[:, t] = weight, gate.active
    i_straight, i_curve = _retain_memory(i_straight, i_curve, weight)
    mixed = upstream * (1 - weight) + b3 * weight

    # Historical simulation's quantized, rate-limited plant. No device I/O.
    lower = np.where(last_applied > 0, np.maximum(last_applied - 3, -2), last_applied - 2)
    upper = np.where(last_applied > 0, last_applied + 2, np.minimum(last_applied + 3, 2))
    applied = np.clip(np.clip(np.rint(mixed * units), -units, units), lower, upper)
    limited = abs(mixed - last_applied / units) > 0.01
    last_applied = applied
    simulated_effort[:, t + 20] = applied
    drive = simulated_effort[indices, t + 20 - batch.delay] * FACTOR / 270 * batch.gain
    residual = drive - accel
    accel += response * np.sign(residual) * np.maximum(abs(residual) - 0.5 * FRICTION * FACTOR, 0)
    if t in (100, 1100):
      accel += batch.sign * 0.04
    velocity += DT * (accel - road)
    lane += DT * velocity
  return Motion(path, motion, preference, share)
