"""Synthetic fixtures for the 60 mph Ioniq 5 study. Times are sample indices at 100 Hz."""
from dataclasses import dataclass
from itertools import product
import math

import numpy as np

TICKS = 5000
VEHICLE = ('HYUNDAI_IONIQ_5', 'torque', 'CANFD_HDA2')
RESPONSES = (18309, 18311, 18303, 18318, 19108, 18317, 19110, 19103, 19119, 19118, 19116, 18310)
DISTURBANCES = (38720, 38729, 38738, 38747)
CASES = tuple(product(RESPONSES, DISTURBANCES, (-1, 1)))


@dataclass(frozen=True)
class Batch:
  road: np.ndarray
  noise: np.ndarray
  preview: np.ndarray
  fresh: np.ndarray
  sign: np.ndarray
  delay: np.ndarray
  gain: np.ndarray
  lag: np.ndarray


def _disturbance(seed):
  rng = np.random.default_rng(seed)
  n = TICKS // 5

  def correlated(seconds):
    decay = math.exp(-0.05 / seconds)
    values = rng.normal(size=n) * math.sqrt(1 - decay**2)
    for j in range(1, n):
      values[j] += decay * values[j - 1]
    return values

  strength = (0.5, 1.0, 1.6)[seed // 8 % 3]
  jitter, drift, preview = correlated(0.12), correlated(1.5), correlated(0.5)
  noise = 0.022 * jitter + 0.025 * drift + 0.018 * np.sin(np.arange(n) * 0.314 * rng.uniform(0.7, 1.6))
  for start in (230, 395, 645, 893):
    noise[start:start + 9] += rng.choice([-1, 1]) * 0.085 * np.hanning(9)
  fresh = rng.random(n) >= 0.018
  fresh[0] = True
  return noise * strength, preview * (strength * 0.04), fresh


def _response(seed):
  rng = np.random.default_rng(seed)
  # Keep the random stream aligned with the original variable-speed study.
  rng.uniform(58, 77)
  rng.uniform(0.91, 1.09)
  return rng.integers(6, 20), rng.uniform(0.8, 1.2), rng.uniform(0.125, 0.235), rng.integers(300, 501)


def fixtures(case_ids, straight):
  if not case_ids or any(type(k) is not int or not 1 <= k <= len(CASES) for k in case_ids):
    raise ValueError("Expected one or more case numbers from 1 to 96")
  selected = [CASES[k - 1] for k in case_ids]
  streams = {key: _disturbance(key) for key in DISTURBANCES}
  delay, gain, lag, rise = map(np.asarray, zip(*(_response(seed) for seed, _, _ in selected), strict=True))
  noise, preview, fresh = map(np.stack, zip(*(streams[key] for _, key, _ in selected), strict=True))
  sign = np.array([side for _, _, side in selected])
  t = np.arange(TICKS)

  def ramp(start):
    return 0.5 * np.cos(np.pi * np.clip((t - start) / rise[:, None], 0, 1))

  road = sign[:, None] * 1.6 * (0.5 - ramp(400)) * (0.5 + ramp(4000))
  if straight:
    road.fill(0)
  return Batch(road, noise * sign[:, None], preview * sign[:, None], fresh, sign, delay, gain, lag)
