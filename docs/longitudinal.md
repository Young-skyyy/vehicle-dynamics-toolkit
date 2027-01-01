# How much does the plant add to speed replay?

On the original two Audi evaluation drives the plant and a three-coefficient
linear model have nearly identical speed RMSE. The linear model exceeds the
3 m/s peak limit in fewer windows. Both fail the original speed screen.
The extra comparisons are retrospective and do not change the [road test](road-test.md).

## Primary comparison

Fit on A (20180810150607) only. Evaluate B (20190401121727, 183 windows)
and C (20190401145936, 149 windows). All speed errors below are in m/s.
The pooled column weights all 83,000 post-initialization samples equally.
Each endpoint column scores exactly 332 observations.

| Model | Pooled RMSE | 1 s | 3 s | 5 s | Peak | Windows above 3 m/s |
|---|---:|---:|---:|---:|---:|---:|
| Hold speed | 1.3622 | 0.5774 | 1.4733 | 2.1724 | 7.2389 | 58 |
| Hold initial longitudinal acceleration | 1.4006 | 0.2637 | 1.3979 | 2.5829 | 11.6280 | 66 |
| Linear | 0.8421 | 0.3927 | 0.9221 | 1.3184 | 4.3972 | 17 |
| VDT | 0.8401 | 0.3729 | 0.9035 | 1.3525 | 5.2278 | 28 |

The 95% paired bootstrap percentile interval for VDT minus linear RMSE is
[−0.0397, +0.0340] m/s. We resample circular blocks of six consecutive
windows (nominally 30 s) separately inside each drive, keeping paired errors
together and trimming to its original length. Each of 2,000 draws (seed 42)
recomputes both pooled RMSEs. The sign is uncertain. This interval conditions
on the fitted models and these drives. It cannot establish equivalence or
quantify uncertainty across vehicles.

## Information and identification

All methods reset to observed speed at each five-second boundary, use actual
timestamp differences and enforce nonnegative speed. Constant acceleration
uses only the initial aligned acceleration. VDT also initializes yaw motion.
VDT and linear use the recorded controls as they arrive, with prior pedal
history across resets. These are conditional replays, not forecasts of driver
actions. Incomplete trailing windows are excluded.

The linear baseline fits acceleration = gain × delayed pedal fraction +
intercept − pressure gain × positive brake pressure in bar. For every candidate
delay (0, 5, 10, 15, 20 samples), use identical nonoverlapping 50-step
intervals starting at sample 20, including stops. Regress measured speed change
per elapsed second on time-weighted inputs using full-rank ordinary least
squares. Choose minimum training RMSE, breaking ties toward smaller delays.
The plant keeps its existing moving-sample IMU calibration. The two models
differ in training targets as well as structure. This comparison measures
end-to-end performance, not the isolated value of plant complexity.

| Fit drive | Plant throttle gain | Plant loss (m/s²) | Plant pressure gain | Plant delay (steps) | Linear pedal gain | Linear intercept | Linear pressure gain | Linear delay |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| A | 0.8804 | 0.4407 | 0.0945 | 15 | 5.6980 | −0.5726 | 0.0581 | 0 |
| B | 0.6933 | 0.2028 | 0.0890 | 20 | 5.1096 | −0.3272 | −0.0063 | 5 |
| C | 0.7015 | 0.1691 | 0.1071 | 20 | 5.0673 | −0.2380 | 0.0112 | 0 |

Linear pedal gain and intercept use m/s², both pressure gains use m/s²/bar.
The unconstrained B fit gives brake pressure the wrong sign. Treat it as an
empirical comparator only. The B and C plant delays hit the search boundary.
Neither estimates a verified actuator latency.

## Record transfer

The retrospective matched comparator uses the same 24,066 calibration
samples above 1 m/s as VDT, the same measured longitudinal acceleration,
candidate delays and nonnegative gain/loss rules. It fits net acceleration
directly. VDT accounts for resistance before fitting wheel force. Both
select their own delay. The linear fit selects 5 steps and VDT selects 15.
The linear RMSE becomes 0.969 m/s with 29 peak misses. VDT minus linear
has a paired interval of [−0.1723, −0.0824] m/s on the same two drives.
This controls the observation set and target but does not separate the
effects of changing targets, constraints and sampling in the two linear fits.
Only the original split includes this comparator.

Fit one complete recording at a time, test each other recording separately.
Only the first row uses the original evaluation split. B and C were previously
inspected, and training on them is exploratory. Never pool these six cells.

| Train | Test A (VDT / linear) | Test B | Test C |
|---|---:|---:|---:|
| A | — | 0.7680 / 0.7710 | 0.9211 / 0.9220 |
| B | 1.0613 / 1.7090 | — | 0.7648 / 1.1361 |
| C | 1.0212 / 1.7246 | 0.7321 / 0.9697 | — |

## Paired sensitivity to effective loss and delay

On the primary split change only the constant pedal-off loss and throttle
delay, without refitting. Rolling resistance remains. Groups use initial speed
only. A low start can include stationary windows. Entries are speed MSE
in m²/s² except for counts and original squared-error shares.

| Initial speed | Windows | Share | VDT | Zero loss | Zero delay | Both zero |
|---|---:|---:|---:|---:|---:|---:|
| Below 0.5 m/s | 103 | 29.7% | 0.6762 | 0.4121 | 0.6712 | 0.3774 |
| At least 0.5 m/s | 229 | 70.3% | 0.7191 | 0.9421 | 0.7469 | 0.9342 |

Removing loss alone reduces peak violations from 28 to 3 but increases pooled
RMSE from 0.8401 to 0.8819. Its peak remains 3.3906 m/s. Keep the original
model. The interaction in the JSON equals both-zero MSE minus both single
ablation MSEs plus original MSE. These are model sensitivities. They cannot
identify actual road grade, drivetrain creep or sensor offsets. Reserve a new
drive before testing any adapted loss law.

## Reproduce

From the repository root after editable installation, use the existing
verified A2D2 cache. The first command downloads missing files only (~440 MB).
Omit it if the three archives are already cached.

```bash
python -m lab.a2d2 --download --verify
python -m lab.longitudinal --verify
python -m pytest -q tests/test_longitudinal.py
```

Pass `--cache PATH` to both replay commands for another cache location.
The second command runs offline. It checks the original speed RMSE and
endpoints, then compares the entire [aggregate report](../lab/data/longitudinal.json)
with the pinned result. Add `--output PATH` to save a separate JSON.
Verification success means numerical reproduction. The original accuracy
screen remains `python -m lab.a2d2 --check`.
