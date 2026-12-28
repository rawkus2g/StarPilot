"""Print synthetic motion scores from the local offline review."""
import numpy as np

from .revised import simulate


def report():
  for road in ("curve", "straight", "curve-stable-conversion", "straight-stable-conversion"):
    motion = simulate(straight=road.startswith("straight"), stable_conversion=road.endswith("conversion"))
    lane, acc = motion.error_cm, motion.acceleration
    windows = np.lib.stride_tricks.sliding_window_view(acc[:, 1000:4000], 700, axis=-1)[:, ::50]
    x = np.arange(700) - 349.5
    slope = (windows @ x) / (x @ x)
    swing = np.ptp(windows - slope[:, :, None] * x, axis=2).max(axis=1)
    rms = np.sqrt(np.mean(lane**2, axis=1))
    print(f"{road}  n={len(lane)}  mean RMS error {rms.mean():.3f} cm  mean worst 7 s swing {swing.mean():.4f} m/s²")
    if road == "curve":
      print(f"case 91 peak exit error {abs(lane[90, 4000:]).max():.2f} cm")


if __name__ == "__main__":
  report()
