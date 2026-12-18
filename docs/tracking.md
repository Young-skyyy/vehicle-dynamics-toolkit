# Measuring the cost of steering delay

The lab runs each of 27 prescribed lane changes twice. Both runs start from the same rear-axle pose and speed, follow the same path at 100 Hz, and end at the same elapsed time. Each controller sees its own current state. Replaying commands recorded in the ideal run would miss the interaction between steering lag and feedback.

## Result to reproduce

At 12 m/s, the vehicle shifts 3.5 m over 24 m. The ranking by lateral RMSE changes as the actuator model changes.

| Steering | Lookahead | Bend RMSE (cm) | Peak applied angle (°) | Settling after exit (s) |
|---|---:|---:|---:|---:|
| Ideal | 4 m | 18.46 | 8.13 | 0.96 |
| Ideal | 8 m | 22.07 | 4.14 | 2.22 |
| Constrained | 4 m | 24.97 | 11.39 | 4.79 |
| Constrained | 8 m | 24.66 | 5.47 | 2.05 |

The constrained error difference is only 0.31 cm. The more pronounced difference is the time to settle. At 4 m, the error stays inside ±5 cm for only the final fraction of a second. Recovering later than the recording yields an unknown settling time. The simulation cannot establish a preferred setting for a real vehicle.

From the repository root after installing the project, run the following in Python.

```python
from lab.pursuit import ReferencePath, compare_steering, metrics, s_curve

path = ReferencePath(s_curve(length=24))
for distance in (4, 8):
    ideal, limited = compare_steering(path, distance, speed=12, length=24)
    for samples in (ideal, limited):
        print(distance, metrics(samples, length=24))
```

## Controller and measurement

The package module `vehicle_dynamics_toolkit.tracking` accepts a directed, finite polyline in meters. `ReferencePath.pursue` projects the rear axle onto the nearest segment, finds the first forward intersection with the lookahead circle, then uses the target displacement in vehicle coordinates. For target lateral offset *y*, target distance *d* and wheelbase *L*, the requested angle is **atan(2Ly/d²)**. Positive angles turn left. This controller assumes an unambiguous nearest segment. Crossing routes need separate progress tracking.

The sample stores the unconstrained request in `command_rad` and the applied front-wheel angle in `sample.front_steer_rad`. Commands are held over the interval beginning at the sample time. Lateral error is signed distance to the projected point. Bend statistics include projected x in [12, 12 + length) meters. The settling clock starts at the first sample beyond this interval. The peak steering metric spans the full recording.

## Actuator assumptions

The default sensitivity experiment uses illustrative front-wheel parameters. They were chosen to keep all 27 paired runs on the path within the lookahead radius. No measured steering actuator data were used.

1. Queue requests for 40 ms with zero initial history. Delay must be an integer number of sample periods.
2. Clip the delayed request to ±12°.
3. Compute a first-order update toward that target with time constant 50 ms. The change equals the remaining difference times `1 - exp(-dt / lag)`. A zero time constant applies the full difference.
4. Limit each change to ±45°/s times the step size, then integrate the vehicle using the resulting angle.

A stronger perturbation exposes tracking loss. With 60 ms delay, 80 ms lag, a 12° stop and 35°/s rate limit, the 12 m/s, 24 m, 4 m case loses the forward circle intersection. The test `test_tracking_loss_is_explicit_in_harsher_stress_case` asserts this failure. A missing target cannot yield a complete tracking score.

The underlying plant uses linear tires without load transfer, combined slip or steering feedback torque. In particular, severe maneuvers can exceed the tire model's range. Run `python -m pytest tests/test_tracking.py` to check geometry, step response, reversal, feedback and the failure case.
