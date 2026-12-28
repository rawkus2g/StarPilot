"""Check synthetic hybrid scores against archived summaries. No vehicle input or output."""
import argparse
import csv
from pathlib import Path

import numpy as np

from ..cases import CASES
from ..revised import simulate


HERE = Path(__file__).resolve().parent
METRICS = ("rms_cm", "steady_cm", "swing_m_s2", "jerk_m_s3", "entry_cm", "exit_cm")
MAPPINGS = ("upstream", "stable", "output_only", "feedback_only", "ceiling", "upstream_lag", "stable_lag", "rescaled")


def read_rows(name, keys, fields):
  with (HERE / name).open(encoding="utf-8", newline="") as f:
    rows = list(csv.DictReader(f))
  result = {tuple(row[k] for k in keys): np.array([float(row[k]) for k in fields]) for row in rows}
  if len(rows) != len(result) or not np.isfinite(list(result.values())).all():
    raise ValueError(f"Duplicate or nonfinite data in {name}")
  return result


def rms(x):
  return np.sqrt(np.mean(x**2, axis=1))


def scores(motion):
  path, a = motion.error_cm, motion.acceleration
  windows = np.lib.stride_tricks.sliding_window_view(a[:, 1000:4000], 700, axis=1)[:, ::50]
  x = np.arange(700) - 349.5
  slope = (windows @ x) / (x @ x)
  swing = np.ptp(windows - slope[:, :, None] * x, axis=2).max(axis=1)
  jerk = rms((a[:, 20:] - a[:, :-20]) / 0.2)
  entry = abs(path[:, 400:1000]).max(axis=1)
  exit_peak = abs(path[:, 4000:]).max(axis=1)
  return np.column_stack((rms(path), rms(path[:, 1000:4000]), swing, jerk, entry, exit_peak))


def check(full=False):
  references = read_rows("references.csv", ("road", "model", "case"), METRICS)
  expected = read_rows("conversions.csv", ("road", "mapping"), (*METRICS, "mismatch_pct"))
  if len(references) != 6 * len(CASES) or len(expected) != 2 * len(MAPPINGS):
    raise ValueError("Unexpected table length")
  for road in ("curve", "straight"):
    straight = road == "straight"
    print(road, *METRICS)
    base = {}
    for model in ("openpilot", "StarPilot", "B3"):
      base[model] = np.stack([references[road, model, str(k + 1)] for k in range(len(CASES))])
      print("archived", model, base[model].mean(axis=0).round(4))

    anchors = {}
    for mapping in ("upstream", "stable"):
      anchors[mapping] = simulate(straight=straight, stable_conversion=mapping == "stable")
      values = scores(anchors[mapping])
      np.testing.assert_allclose(values.mean(axis=0), expected[road, mapping][:-1], rtol=0, atol=1e-6)
      print("hybrid", mapping, values.mean(axis=0).round(4))
      if mapping == "upstream" and not straight:
        delta = values - base["openpilot"]
        lower = (delta < -1e-8).sum(axis=0)
        worse = np.flatnonzero(delta[:, -1] > 1e-8)
        print("lower than openpilot", lower, "worse exit cases", worse + 1)
        np.testing.assert_array_equal(lower, [89, 38, 26, 28, 92, 82])
        np.testing.assert_equal(len(worse), 14)
        np.testing.assert_equal(len({CASES[i][1] for i in worse}), 1)
        np.testing.assert_equal(len({CASES[i][0] for i in worse}), 7)
        np.testing.assert_equal((delta[worse, 0] < -1e-8).sum(), 12)
      if mapping == "upstream" and straight:
        np.testing.assert_allclose(values, base["openpilot"], rtol=0, atol=1e-6)

    if full:
      from ..scenarios import sensitivity  # Only present in the disposable copy described in METHODS.md.
      for mapping in MAPPINGS:
        motion, mismatch = sensitivity(mapping, straight=straight)
        actual = np.r_[scores(motion).mean(axis=0), mismatch]
        np.testing.assert_allclose(actual, expected[road, mapping], rtol=0, atol=1e-6)
        if mapping in ("upstream", "stable", "ceiling"):
          anchor = anchors["stable" if mapping == "stable" else "upstream"]
          np.testing.assert_array_equal(motion.error_cm, anchor.error_cm)
          np.testing.assert_array_equal(motion.acceleration, anchor.acceleration)
      print("checked all eight conversion rows and trajectory anchors")


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--full", action="store_true", help="include the extra diagnostics in a disposable copy")
  check(parser.parse_args().full)
