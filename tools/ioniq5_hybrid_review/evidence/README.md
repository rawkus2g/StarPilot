# Ioniq 5 highway curves | Offline developer review

**Review question**

How closely does the simulator represent the Ioniq 5’s response to a steering command and the timing of the command returned to the controller? The response assumption changes the result enough to reverse the comparison with StarPilot.

This study covers the original torque-controlled CAN FD HDA2 Ioniq 5 only. The [revised hybrid](../revised.py) blends an openpilot-based straight path with the experimental B3 curve path. Each keeps separate accumulated error. The less active path gradually forgets its prior correction. The experiment runs entirely on synthetic inputs. This branch adds no vehicle integration.

## What the model shows

Each row averages 96 simulated curves and 96 matching straights at 60 mph. Only the first column of scores uses straights. Errors are in cm. Swing measures lateral acceleration in m/s². Lower values are better.

| Simulation | Straight RMS | Full curve run RMS | Steady bend RMS | Steady swing | Entry peak | Exit peak |
|---|---:|---:|---:|---:|---:|---:|
| openpilot reference | 4.71 | 10.01 | 8.39 | 0.212 | 23.92 | 20.45 |
| StarPilot stable reference | 9.94 | 18.68 | 22.03 | 1.641 | 14.57 | 30.22 |
| B3 | 4.80 | 10.12 | 8.63 | 0.225 | 16.70 | 23.71 |
| Revised hybrid with upstream conversion | 4.71 | 8.37 | 8.55 | 0.225 | 16.40 | 13.76 |
| Same hybrid with stable conversion | 4.40 | 20.93 | 23.13 | 0.313 | 39.26 | 36.03 |

**Most of the hybrid’s advantage came at entry and exit.** With upstream conversion it matched openpilot on straights and reduced full-run error in 89 of 96 curves. It beat openpilot on steady error in only 38 cases and on swing in 26. The model has yet to explain the reported gradual buildup of oscillation or its directional imbalance.

**Fourteen exits got worse.** One disturbance stream accounted for all seven mirrored pairs. Twelve of those 14 runs still looked better by full-run RMS. In case 91 peak exit error rose from 13.06 to 29.70 cm. The [regression test](../test_revised.py) preserves that failure.

## Why conversion matters

Both projects translate a normalized request to integer counts and return the limited command in normalized units. With a fixed simulated response per count, using upstream units both ways reduced mean curve error from 20.93 to 8.37 cm compared with the same hybrid using stable units. Changing only the outgoing side gave 19.52 cm. Altering the modeled vehicle response brought the stable-conversion result to 8.46 cm. **The physical response assumption needs independent validation.**

## Review materials

- [Methods, all eight conversion checks and reproduction commands](METHODS.md) · [Original model notes](../README.md)
- [Synthetic reference scores](references.csv) · [Conversion results](conversions.csv) · [Comparison script](check.py)
- [Separate feedforward correction](https://github.com/rawkus2g/StarPilot/commit/139a1f38715d006b6dfdc04992138a3f7cfe0da9) · [Changed function](https://github.com/rawkus2g/StarPilot/blob/139a1f38715d006b6dfdc04992138a3f7cfe0da9/openpilot/starpilot/lateral/hkg_vehicle_shaping.py#L1056-L1088) · [Six continuity probes](https://github.com/rawkus2g/StarPilot/blob/139a1f38715d006b6dfdc04992138a3f7cfe0da9/openpilot/starpilot/lateral/tests/test_ioniq5_feedforward_continuity.py)

The separate correction smooths the sustained turn-in term as requested jerk crosses zero. Its test examines continuity at a single speed. The hybrid omits that extra term. Neither the continuity check nor simulation parity establishes steering stability in a vehicle.

Prepared with ChatGPT assistance for engineering review. No raw recordings are included.
