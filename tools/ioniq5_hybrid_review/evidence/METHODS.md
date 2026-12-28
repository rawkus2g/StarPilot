# Reproducing the Ioniq 5 comparison

[Review summary](README.md) · [Fixture definitions](../cases.py) · [Hybrid model](../revised.py) · [Tests](../test_revised.py)

## Quick check

Run from the repository root. The review used Python 3.12.16, NumPy 2.3.5 and pytest 8.4.2. The commands only need the review directory and these Python dependencies.

```sh
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q -p no:cacheprovider tools/ioniq5_hybrid_review
python -m tools.ioniq5_hybrid_review.evidence.check
```

Expect 24 tests. The second command reruns the hybrid with each matched conversion, checks scores against the archived means and prints the adverse exits. The openpilot, StarPilot and B3 rows come from [576 archived synthetic case summaries](references.csv). Their original scalar harness is outside this package. The checker uses those archived scores for paired comparisons. It does not execute the three full driving stacks.

## Reproduce the eight conversion checks

The optional command uses `patch` to generate a diagnostic module in a disposable copy. It leaves the checkout unchanged. The [small diff](sensitivity.diff) separates command scale, return scale, ceiling, modeled response and feedback age in the **synthetic simulator only**.

```sh
(
  set -e
  scratch=$(mktemp -d)
  cp -R tools/ioniq5_hybrid_review "$scratch/offline"
  cd "$scratch"
  patch -s -F 0 -o offline/scenarios.py offline/revised.py < offline/evidence/sensitivity.diff
  python -m offline.evidence.check --full
)
```

Expect two confirmations of all eight rows. The [checker](check.py) validates the [16 aggregate results](conversions.csv) within 0.000001 in each reported unit. It also checks path and acceleration sample by sample against the original model for the two matched conversions and the ceiling control.

| Mapping in CSV | Out / return scale | Curve RMS (cm) | Straight RMS (cm) | Curve mismatch | Interpretation |
|---|---:|---:|---:|---:|---|
| upstream | 270 / 270 | 8.37 | 4.71 | 19.4% | Original hybrid |
| stable | 409 / 409 | 20.93 | 4.40 | 28.1% | Same hybrid, stable convention |
| output_only | 270 / 409 | 19.52 | 4.76 | 90.1% | Inconsistent units |
| feedback_only | 409 / 270 | 63.09 | 4.41 | 91.5% | Inconsistent units |
| ceiling | 270 / 270 | 8.37 | 4.71 | 19.4% | Higher ceiling alone |
| upstream_lag | 270 / 270 | 8.71 | 4.72 | 29.4% | One extra 10 ms feedback tick |
| stable_lag | 409 / 409 | 22.50 | 4.42 | 36.9% | One extra 10 ms feedback tick |
| rescaled | 409 / 409 | 8.46 | 4.89 | 25.1% | Counterfactual reduction in response per count |

The model compares the current blended request with a previous normalized output. A difference above 0.01 holds both paths’ integral updates on the following tick. Mismatch measures the share of ticks with that flag. It does not measure motor torque, safety faults or the frequency of physical clipping. The two inconsistent mappings are diagnostic controls.

At a fixed normalized request, 409 versus 270 means about 51.5% more counts before rounding and limits. The integer rate bounds stay fixed. The primary comparison keeps physical response per count constant. The rescaled case multiplies it by 270/409, nearly erasing the tracking difference. With matched upstream units the higher ceiling alone produced identical motion in these zero-driver-input cases. The matched upstream convention slightly increased straight error but reduced mean straight swing from 0.370 to 0.192 m/s².

## Cases and scoring

Each study uses the same 12 dry-friction responses × four disturbance streams × two mirrored directions on each road. Cases last 50 seconds at 60 mph with zero bank. The simulation updates motion at 100 Hz and demand at 20 Hz. Inputs include jitter, drift, pulses, preview error and dropped predictions. The 12 responses were screened using portions of one earlier recording. Reused inputs make the runs correlated. The 1,536 runs count all eight mappings across both road types.

- Pair by road and one-based case in [fixture order](../cases.py). Compute each metric per run, then average across runs. Differences within 1e-8 count as ties.
- RMS path error covers the full run or seconds 10–40 for steady tracking. Entry and exit use the largest absolute error over seconds 4–10 and 40–50. Windows exclude the end sample.
- Swing is the largest linearly detrended, peak-to-peak lateral acceleration in seven-second windows every half second within seconds 10–40. Jerk is the RMS of acceleration differences 200 ms apart divided by 0.2 s. Straight cases use the same windows.

## Engineering checks still open

1. **Request and return.** Compare the [upstream scale](https://github.com/commaai/opendbc/blob/1bce882c6330f8cc591f368f415ae5fa241ae225/opendbc/car/hyundai/values.py#L27-L33) and [return](https://github.com/commaai/opendbc/blob/1bce882c6330f8cc591f368f415ae5fa241ae225/opendbc/car/hyundai/carcontroller.py#L118-L126) with [StarPilot’s scale](https://github.com/rawkus2g/StarPilot/blob/60106ec62d70850bef2acac53588ffab6e0a9cb0/opendbc_repo/opendbc/car/hyundai/values.py#L30-L40), [speed refresh and limits](https://github.com/rawkus2g/StarPilot/blob/60106ec62d70850bef2acac53588ffab6e0a9cb0/opendbc_repo/opendbc/car/hyundai/carcontroller.py#L248-L265) and [return](https://github.com/rawkus2g/StarPilot/blob/60106ec62d70850bef2acac53588ffab6e0a9cb0/opendbc_repo/opendbc/car/hyundai/carcontroller.py#L349-L356). Verify the [publication order](https://github.com/rawkus2g/StarPilot/blob/60106ec62d70850bef2acac53588ffab6e0a9cb0/openpilot/selfdrive/car/card.py#L1922-L1935) against [feedback timing](https://github.com/rawkus2g/StarPilot/blob/60106ec62d70850bef2acac53588ffab6e0a9cb0/openpilot/selfdrive/controls/controlsd.py#L1061-L1079). The model uses the previous command. Real scheduling can differ.
2. **Scope and learning.** The [HDA2 policy](https://github.com/rawkus2g/StarPilot/blob/60106ec62d70850bef2acac53588ffab6e0a9cb0/openpilot/starpilot/lateral/hkg_vehicle_policy.py#L65-L82) and [vehicle identities](https://github.com/rawkus2g/StarPilot/blob/60106ec62d70850bef2acac53588ffab6e0a9cb0/opendbc_repo/opendbc/car/hyundai/values.py#L508-L536) matter. HDA1, PE, N and other cars are outside this study. The maximum also participates in [driver limits](https://github.com/rawkus2g/StarPilot/blob/60106ec62d70850bef2acac53588ffab6e0a9cb0/opendbc_repo/opendbc/car/lateral.py#L70-L90). Review [native learning and cache compatibility](https://github.com/rawkus2g/StarPilot/blob/60106ec62d70850bef2acac53588ffab6e0a9cb0/openpilot/selfdrive/locationd/torqued.py#L137-L217) and [FLM inputs](https://github.com/rawkus2g/StarPilot/blob/60106ec62d70850bef2acac53588ffab6e0a9cb0/openpilot/starpilot/flm/learning_producer.py#L139-L175) before assuming learned values transfer. Keep driver and safety protections intact.
3. **Independent validation.** An aggregate check on one earlier StarPilot recording found commands below both ceilings. Changes equaled a rate boundary on about 97% and 90% of steps in two selected bends versus 7% on a straight. A boundary step can happen without clipping. The cause of oscillation remains open.
4. **Model uncertainty.** With identical recorded commands, the median prediction across 48 response models gave 250 ms RMS errors of 0.224 and 0.301 m/s² in those bends for the original and reduced responses. The proxy was the change in the product of yaw rate and speed. The reduced response did slightly better on a gentle bend. Overlapping windows from the same recording do not provide independent validation. No recordings or replay inputs are distributed.

The model produced oscillation too early in the earlier stable comparison. The fixed-speed fixtures lack rapid reversals. Three additional tests supply a preference schedule and check handoff timing only. Examine the worse exits, reversals and feedback timing on independent simulations or a non-actuating bench. Camera inference, driver interaction, faults, disengagement, learning migration and the complete safety stack remain untested here.
