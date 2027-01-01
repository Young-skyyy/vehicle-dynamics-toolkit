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

## Reading the linear tire warning

The Python metrics and steering table screen the whole recording. A peak absolute lateral acceleration above 1 g or a peak absolute front or rear slip angle above 5 degrees triggers a warning. These are illustrative screening thresholds. A result below both thresholds does not establish physical validity. The model never clips the acceleration to pass this check.

Each sample reports acceleration and slip from the **previous** held steering input. The initial sample has neither value. The final logged command has no effect. Slip is evaluated at positive speed, including the low-speed implicit branch. Traces without valid slip samples have an unknown range flag.

At 12 m/s over 24 m, constrained 4 m Pure Pursuit reaches 0.892 g and 5.49 degrees of slip. The slip threshold alone triggers the warning. The stress test in `tests/test_plant_limits.py` uses 18.4375 m/s with ideal steering outside the CLI grid. Its 2.413 g peak illustrates extrapolation of the linear force law. It cannot establish achievable road grip.

## Brake delivery during a lane change

Use the existing Python loop after installation. This forward-running example
reports projected road distance from the path origin, including the approach.
It withholds the full-bend tracking score if the rear axle falls short.

```python
import numpy as np
from vehicle_dynamics_toolkit.control import (
    PurePursuit, ReferencePath, SteeringLimits, metrics, s_curve, simulate,
)
from vehicle_dynamics_toolkit.planar import PlanarConfig

path = ReferencePath(s_curve(length=42))
trace = simulate(
    path, PurePursuit(4), speed=12, duration=6, limits=SteeringLimits(),
    planar=PlanarConfig(mu=0.45),
    brake=lambda s: 0.5 if 110 <= round(s.time_s * 100) < 170 else 0,
    on_braking=print,
)
# The example path is monotone in x. Its bend spans x=12 to x=54 m.
arc = np.r_[0, np.cumsum(np.linalg.norm(path.segments, axis=1))]
done, goal = np.interp([trace[-1].reference_x_m, 54], path.points[:, 0], arc)
print("road m", min(done, goal), "of", goal, "remaining m", max(0, goal - done))
print("bend RMSE m", metrics(trace, 42)["bend_rmse_m"] if done >= goal else None)
```

The callback receives one BrakeSummary after success. duration_s adds only
positive brake holds. requested_ns and delivered_ns are positive wheel-axis
brake impulses in N s. The latter integrates both axles after friction limits
with the same RK4 weights as the plant, before steering projection and road
loads. vx_drop_mps sums body longitudinal speed drops on those same holds.
The final logged command has no duration. With no braking all four totals
are zero and a delivery ratio is undefined. With braking, legacy delivery is
None. Any unresolved braking hold makes total delivery unknown. At plant
level, mixed throttle and brake, net wheel-force inputs, and braking during
contact cannot identify separate forward brake delivery. The loop cuts
throttle while braking. The callback covers the whole run, even if the bend
is unfinished. The existing RMSE uses time samples inside the bend.
