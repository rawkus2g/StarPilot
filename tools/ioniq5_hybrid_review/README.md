# Ioniq 5 revised hybrid • offline reference

This is the revised-memory candidate from the prior 60 mph synthetic comparison. Run from the repository root with Python 3.12, NumPy and pytest.

```sh
python -m tools.ioniq5_hybrid_review
python -m pytest -q tools/ioniq5_hybrid_review
```

The module accepts synthetic case numbers, a choice of curved or straight road and a fixed conversion comparison. It returns path error, lateral acceleration, controller preference and blend weight. The only supported fixture is the HDA2 CAN FD torque-controlled Ioniq 5. The tool has no runtime registration, device configuration, telemetry input or vehicle output. Running it leaves all driving software unchanged.

## Candidate

The two paths calculate their own corrections continuously from the same simulated motion. The straight path follows the pinned openpilot calculation. The B3 path uses the prior curve experiment, including its own near-center response, directional friction, and removal of the extra direction-dependent feedforward terms. Its simulated highway smoothing gain is unity. At the fixed speed and zero bank used here the two paths have equivalent curvature histories, so the batch implementation shares that array. Each path has its own jerk filter and integral.

At each fresh prediction, filtered current demand, preview magnitude and older preview evidence determine the preferred path. Missing observations hold that decision. The blend keeps moving between observations. After calculating the two contributions, the less influential path gradually forgets more of its accumulated error. This is the original revised-memory version. The later selective handoff experiments and the separate feedforward continuity patch are excluded.

- [Upstream calculation at ad4c9cdf](https://github.com/commaai/openpilot/blob/ad4c9cdf1857034bb06c12e4b0cfba093e6ae3d6/openpilot/selfdrive/controls/lib/latcontrol_torque.py#L35-L110)
- [Stable HKG torque policy](https://github.com/rawkus2g/StarPilot/blob/60106ec62d70850bef2acac53588ffab6e0a9cb0/openpilot/starpilot/lateral/hkg_torque_policy.py#L95-L158)
- [Ioniq 5 vehicle shaping](https://github.com/rawkus2g/StarPilot/blob/60106ec62d70850bef2acac53588ffab6e0a9cb0/openpilot/starpilot/lateral/hkg_vehicle_policy.py#L131-L144)

## Reading the checks

Each of 12 dry-friction response models sees four disturbance streams mirrored in two directions. The 96 curve cases and 96 matching straight cases last 50 seconds each. Response and disturbance seeds are separate. All response models were selected using the same prior recording. These cases are regression fixtures, not independent real-world observations.

Tests compare all 5,000 samples in each case with digests from the original scalar simulator. Hash inputs are rounded to 0.00001 in the reported units and encoded as little-endian signed 32-bit integers. A mismatch warrants sample-by-sample investigation, especially across numerical environments. The suite checks case independence, missing model updates, separate memory, and three brief reversals with the earlier preference schedule supplied. It also retains case 91, where peak exit error rose by 16.64 cm compared with openpilot. Reproducing an undesirable outcome is a passing parity test.

## Limits of this comparison

The simulated steering conversion differs from [stable's torque-controlled Hyundai mapping](https://github.com/rawkus2g/StarPilot/blob/60106ec62d70850bef2acac53588ffab6e0a9cb0/opendbc_repo/opendbc/car/hyundai/values.py#L30-L39). [StarPilot's controller](https://github.com/rawkus2g/StarPilot/blob/60106ec62d70850bef2acac53588ffab6e0a9cb0/openpilot/selfdrive/controls/controlsd.py#L759-L857) also processes the requested path and [compares the requested and returned steering values](https://github.com/rawkus2g/StarPilot/blob/60106ec62d70850bef2acac53588ffab6e0a9cb0/openpilot/selfdrive/controls/controlsd.py#L1061-L1079). The simulation uses a simplified path reference, quantized rate-limited response and delayed feedback. It cannot establish equivalence in that runtime. It also omits live camera inference, actuator hardware, driver intervention, disengagement and re-entry, faults, learned tuning and the complete safety stack.

The command prints a separate sensitivity check that uses stable's normalized-request and returned-feedback conversion in the same simulated plant. It leaves response per plant unit, rate bounds, controller math and fixtures fixed. Mean whole-run RMS error rises from 8.37 cm to 20.93 cm across the 96 curve cases. This finding is conditional on the assumed response model. It does not establish the correct conversion for an actual vehicle.

Before any integration decision, review the conversion and feedback assumptions, examine the adverse exits and repeat with an independent vehicle model. A passing result establishes reproduction of this numerical experiment only.
