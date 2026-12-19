# Audi Q7 e-tron road test

**Both held-out recordings miss the project limits.** The largest speed errors occur during launches from rest. Across 332 five-second windows the model predicts all four signals more accurately in pooled RMSE than holding their initial values. Peak speed and yaw-rate errors still exceed the limits on both drives.

[Explore the results](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?mode=validation) · [Aggregate JSON](../lab/data/road-test.json) · [Reproduction workflow](../.github/workflows/road-test.yml)

## Results

Each cell for a test drive lists RMSE followed by maximum absolute error. Limits apply separately to each signal on each recording. Both numbers must be within the limits. The thresholds are illustrative project targets fixed before scoring these recordings. They have no regulatory or manufacturer standing.

| Signal | RMSE / peak limits | Run 1 | Run 2 | Pooled RMSE | Hold initial value RMSE |
|---|---:|---:|---:|---:|---:|
| Speed (m/s) | 1.0 / 3.0 | 0.768 / **4.796** | 0.921 / **5.228** | 0.840 | 1.362 |
| Yaw rate (rad/s) | 0.05 / 0.20 | 0.031 / **0.316** | 0.047 / **0.535** | 0.039 | 0.086 |
| Longitudinal acceleration (m/s²) | 0.6 / 3.0 | 0.414 / 2.540 | 0.416 / **3.202** | 0.415 | 0.773 |
| Lateral acceleration (m/s²) | 0.6 / 3.0 | 0.300 / 2.096 | 0.323 / 2.480 | 0.310 | 0.544 |

Pooled metrics weight all 83,000 post-initialization observations per signal equally. Bias is predicted minus measured. Pooled speed bias is −0.362 m/s. A separate horizon calculation takes exactly one sample per window at steps 50, 150 and 250. Speed RMSE grows from 0.373 to 0.904 to 1.352 m/s. These are nominal 1, 3 and 5 second endpoints. The table above includes every step.

### Why the model barely moves in window 113

The largest speed error occurs at step 250 of run 2 (`20190401145936`), 560.006563–565.006673 s on the aligned clock. The car starts at 0 m/s and reaches 5.228 m/s. The model reaches only 0.029 m/s before returning to zero. All 250 speed predictions match the saved baseline.

With the original cache and results, run this [single-window diagnostic](../scripts/diagnose_a2d2_launch.py) from the repository root. It makes no downloads or fits. Use `--cache` and `--results` for non-default paths. It writes `diagnosis.json` and a local `window-113.csv` under `--output`.

```bash
python -m scripts.diagnose_a2d2_launch --cache build/a2d2 --results build/road-test --output build/launch-113
```

Each row starts from the original pedal map. The two changes are independent. The plant, initial state, time steps, input history and measured targets stay fixed. RMSE here covers only this selected window. All three peak errors occur at the last sample.

| Single change | First positive model speed (s) | Final speed (m/s) | Peak absolute error (m/s) | RMSE (m/s) |
|---|---:|---:|---:|---:|
| None | 1.360 | 0.000 | 5.228 | 3.351 |
| Remove the constant deceleration | 0.700 | 2.001 | 3.226 | 2.254 |
| Remove the 15-step pedal delay | 1.060 | 0.000 | 5.228 | 3.352 |

**Input check.** The recorded speed first becomes positive at +0.180 s, before the first positive accelerator reading at +0.341 s. Holding the last available reading gives the first positive pedal at +0.360 s. The fitted delay moves the first positive throttle command to +0.660 s. The latest raw samples used on the speed clock are at most 9.966 ms old. The initial yaw rate is −0.003316 rad/s, which sets lateral speed to −0.005461 m/s under the rear-axle assumption. All comparisons use the 15 preceding pedal samples across the window boundary.

**Force check.** Pressure ranges from −0.3 to 0 bar. The pressure term is zero throughout. The normalized brake command of 0.05621 comes entirely from the constant loss fitted above 1 m/s. At rest, [wheel force](../src/vehicle_dynamics_toolkit/vehicle.py) uses the proxy curve's 0 rpm point (350 N·m). At the peak pedal of 15.6%, available acceleration is 0.6041 m/s². Rolling resistance consumes 0.1470 and the fitted loss consumes 0.4407 m/s², leaving 0.0164 m/s². The calculated pedal threshold to move from rest at zero pressure is 15.18%.

Removing that loss reduces peak error by 2.001 m/s (38.3%) and still exceeds the 3 m/s peak limit. Removing the delay alone changes onset but leaves the peak unchanged. These results isolate sensitivities of this model in one window selected after seeing the error. The data cannot distinguish actual hybrid creep, road grade, sensor latency or launch torque. The original fit, thresholds and failed recording verdicts stand.

The [initial-speed breakdown](../lab/data/road-test.json) includes 103 windows starting below 0.5 m/s. Their lateral acceleration RMSE is 0.249 m/s², worse than holding the initial value at 0.141 m/s². In the remaining 229 windows it is 0.334 versus 0.648 m/s². This diagnostic split was added after looking at errors. It changes no acceptance decision.

## Reproduce locally

From an editable installation at the repository root, run the following.

```bash
python -m pip install -e ".[test]"
python -m lab.a2d2 --download --verify
# Reuse the verified cache, with an exit status of 1 for the current accuracy misses
python -m lab.a2d2 --check
```

The first run downloads about 440 MB of bus archives. There are no image or LiDAR downloads. Set `--cache PATH` and `--output PATH` to change the defaults of `build/a2d2` and `build/road-test`. Without `--download` the command requires the three cached files and makes no network request. It verifies SHA-256 before reading the specific JSON member from each archive.

- `--verify` compares the experiment to the checked-in aggregate values, with relative tolerance 1e-6 and absolute tolerance 1e-8. CI checks this reproducibility and exercises both local viewers. A green workflow can reproduce an accuracy failure.
- `--check` applies the error limits. Exit 1 indicates unmet limits, while a data or verification error stops the experiment separately.
- `summary.json` contains the aggregate results. Each test directory contains `inputs.csv`, `reference.csv`, `actual.csv`, `metadata.json`, `report.json` and a self-contained `review.html`. The viewer rounds plotting values to six decimals. Use the CSVs for calculations. The four peak links open the corresponding worst windows.
- `inputs.csv` specifies each interval's start time, duration, controls and window number. Only the first row of each window includes initial speed and yaw rate. Reference and prediction rows correspond to interval ends. The comparator checks identical timestamps and sample counts and records both file hashes.

The following command independently checks run 2 using its saved rows. The current model returns 1.

```bash
python scripts/compare_measured_trace.py --reference build/road-test/20190401145936/reference.csv --actual build/road-test/20190401145936/actual.csv --metadata build/road-test/20190401145936/metadata.json --output build/road-test/recheck.json
```

## Data and split

[Jakob Geyer et al., Audi AG, *A2D2: Audi Autonomous Driving Dataset* (2020)](https://arxiv.org/abs/2004.06320) describes the Q7 e-tron platform. The [Audi dataset](https://a2d2-dataset.github.io/) uses [CC BY-ND 4.0](https://creativecommons.org/licenses/by-nd/4.0/). See the [bus channel inventory](https://aev-autonomous-driving-dataset.s3.eu-central-1.amazonaws.com/README-SensorFusion.txt) and [pinned archive hashes](../lab/a2d2_source.py). Only aggregate statistics and the code are published here. Keep the downloaded files, aligned traces and local reviews out of public artifacts.

| Recording | Use | Speed rows | Aligned rows | Complete windows | Scored samples |
|---|---|---:|---:|---:|---:|
| 20180810150607 | Fit pedal conversion | 26,288 | — | — | 0 |
| [20190401121727](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?mode=validation&run=20190401121727) | Run 1 | 45,984 | 45,983 | 183 | 45,750 |
| [20190401145936](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?mode=validation&run=20190401145936) | Run 2 | 37,260 | 37,259 | 149 | 37,250 |

The test recordings come from the same day and vehicle platform. They test transfer between drives, with limited support for conclusions about other roads, vehicles or conditions. Neighboring samples are correlated.

### Timing and controls

1. Keep the intersection of the eight signal clocks. Use the unmodified `vehicle_speed` timestamps in microseconds, about 50 Hz. Require consecutive intervals within 20 ± 2.5 ms. For every other channel, take the last observation at or before that timestamp, rejecting ages over 15 ms. This causal alignment happens before the strict CSV comparison.
2. Convert speed from km/h to m/s and z angular velocity from degrees/s to rad/s. Combine steering magnitude with sign bit 0 positive and 1 negative, convert to radians and divide by 15.8. Treat the two acceleration channels as body-axis measurements in m/s². No fitted IMU offset or gravity correction is applied.
3. Each window uses 250 consecutive speed intervals with their actual durations. The first measurement initializes longitudinal speed and yaw rate. Initial lateral speed assumes zero rear tire slip. Each subsequent step uses only the recorded controls and the model state. The baseline holds each signal at its window-start reading. Shared boundary samples are scored only as the previous window's endpoint. Incomplete tails of 232 and 8 intervals are excluded, respectively. Stops are retained.
4. Fit one pedal map using the first drive before opening either test drive. Include calibration samples above 1 m/s with at least 20 preceding intervals. Fit measured longitudinal acceleration plus modeled resistance per unit mass to three terms by least squares. They are delayed pedal fraction times available full-throttle acceleration, a constant loss and an additional loss proportional to positive brake pressure. Select the lowest training residual among full-rank nonnegative fits for delays of 0, 5, 10, 15 or 20 samples. No test outcomes enter this fit.

The selected throttle gain is 0.8804 with 15 steps of delay (about 300 ms). At the start of a recording the first pedal sample fills unavailable history. The fitted braking command is (0.4407 + 0.09450 × positive pressure in bar) / (0.8 × 9.8). Both effective commands are clipped to [0, 1]. The fitted delay and losses describe this approximation, with no claim that they identify physical actuators.

### Model scope

The existing [Python DynamicsModel](../src/vehicle_dynamics_toolkit/simulation.py) runs both longitudinal and lateral motion. The [vehicle configuration](../lab/road_test.py) uses the [Q7 e-tron 3.0 TDI quattro technical sheet](https://www.forum-audi.com/img/members/2/fiche-technique-audi-q7-e-tron-quattro.pdf) as a proxy. It supplies nominal mass with driver (2,520 kg), wheelbase (2.994 m), gear and steering ratios, drag coefficient and area. Radius is derived from the nominal 255/55 R19 tire. The exact A2D2 trim, sensor payload, effective rolling radius, grade and tire conditions are unknown.

The torque curve, center of gravity, yaw inertia and axle stiffnesses are approximations. The plant omits explicit electric torque, hybrid mode switching, road bank and grade, load transfer and tire saturation. The bus speed is a proxy for body longitudinal velocity. Accelerometer readings may include sensor position, attitude and gravity effects. This test measures end-to-end replay error under these assumptions. It gives no certification of vehicle safety, long-duration trajectory accuracy, or ROS 2 and FMU performance on these drives.

## Low-speed longitudinal study

**The candidate misses the 1 m/s peak target.** This experiment leaves the published failed replay, its limits and the production plant unchanged. Each five-second window must meet both peak absolute speed error ≤ 1 m/s and speed RMSE ≤ 0.3 m/s. Group RMSE pools all scored samples. A low group average can hide failed windows.

| Held-out windows | Count | Peak, original → candidate (m/s) | RMSE, original → candidate (m/s) | Peak passes, original → candidate | Candidate passes both |
|---|---:|---:|---:|---:|---:|
| Initial speed < 5 m/s | 191 | 5.228 → 1.440 | 1.069 → 0.307 | 101 → 176 | 138 |
| ↳ Launch | 31 | 5.228 → 1.440 | 1.498 → 0.338 | 5 → 26 | 21 |
| ↳ Stayed below 0.5 m/s | 72 | 0.456 → 0.456 | 0.043 → 0.041 | 72 → 72 | 72 |
| ↳ Initial speed in [0.5, 5) m/s | 88 | 4.840 → 1.325 | 1.299 → 0.403 | 24 → 78 | 45 |
| Initial speed ≥ 5 m/s | 141 | 3.067 → 1.232 | 0.338 → 0.389 | 129 → 129 | 70 |
| All | 332 | 5.228 → 1.440 | 0.840 → 0.344 | 230 → 305 | 208 |

Launch windows start below 0.5 m/s and reach at least 0.5 m/s in the measured trace. This grouping is for reporting only. The faster group loses accuracy on average, so the candidate remains experimental.

### Calibration and checks

The [input map](../lab/launch.py) fits changes in measured speed over moving intervals above 0.05 m/s, accounting for integrated road load. Near rest, braking offsets rolling resistance while pressure still opposes motion. Creep tapers to zero by 6 m/s or 2 bar. Pedal response bends at 20% and blends between low and high gains from 2 to 20 m/s. The fit also includes coasting loss and speed-dependent braking. These are effective terms inferred from bus data. The calibration drive contains only six upward crossings of 0.5 m/s.

We searched 81 combinations on 20180810150607 alone. Four contiguous validation blocks use overlapping five-second windows at one-second strides. Training excludes validation endpoints and delayed pedal inputs from the held block. For initial speeds below 5 and below 0.5 m/s, we sum each group's RMSE divided by 0.3 m/s and peak divided by 1 m/s. This weights near-rest windows twice. Selection simulates requested force before drivetrain limits. The selected 50-interval fit with 20 samples of pedal delay (~400 ms) already missed the low-speed targets in cross-validation (peak 1.475, RMSE 0.305 m/s).

We froze the [coefficients](../lab/data/launch-map.json) before evaluating this candidate on either test run. Earlier baseline analysis had identified window 113, so these are previously inspected drives. The final replay uses the same clocks, initialization and non-overlapping windows as the original. It converts demanded force to bounded throttle or brake using simulated speed, checks agreement with DynamicsModel and verifies the original speed metrics to 1e-8 m/s. No measured speed feeds back within a window.

### Two opposite errors

- Run 2, window 113 ends at 4.036 m/s predicted versus 5.228 measured. Removing only the creep coefficient raises peak error from 1.192 to 3.080 m/s. Across all low-speed windows this change raises the peak from 1.440 to 3.170 m/s.
- Run 1, window 96 now sets the peak. At 2.00 s pedal and pressure read zero, yet the model predicts 0.555 m/s while the bus reports zero. At 3.96 s the model predicts 1.993 versus 0.553 m/s. Removing creep gives 0.871 m/s at that instant.

The ablation isolates how the model responds to creep. The signals cannot establish whether brake hold, hybrid torque availability, road grade or another unobserved state explains the real launch timing. A uniform increase in creep risks worsening early motion.

### Reproduce the study

With the same verified archive cache and installation as above, run

```sh
python -m lab.launch_study train --cache build/a2d2 --output build/launch-study
python -m lab.launch_study evaluate --cache build/a2d2 --output build/launch-study
```

To skip training, create the output directory and copy `lab/data/launch-map.json` to `build/launch-study/frozen.json` before running only the second command. Training writes `selection.json` and `frozen.json`. Evaluation writes `comparison.json` and local CSV traces for each recording's worst low-speed window and window 113 of run 2. Window and step indices start at one. CSV inputs are aligned at interval start before pedal delay, and speeds refer to interval end.

## Brake release and force buildup

**Rejected for replacement.** The [response model](../lab/launch_response.py) improves typical launch timing but misses the low-speed peak target. It also loses faster-speed RMSE against the original and faster-speed peak against the previous experiment. No window switches models. The official results and default model remain unchanged.

| Held-out windows | Previous peak → response | Previous RMSE → response | Peak ≤ 1 m/s | Both targets |
|---|---:|---:|---:|---:|
| Low (191) | 1.440 → 1.511 | 0.307 → 0.287 | 176 → 182 | 138 → 143 |
| Launch (31, subset of low) | 1.440 → 1.312 | 0.338 → 0.305 | 26 → 28 | 21 → 21 |
| Moving low (88) | 1.325 → 1.511 | 0.403 → 0.381 | 78 → 82 | 45 → 50 |
| Faster (141) | 1.232 → 1.396 | 0.389 → 0.384 | 129 → 128 | 70 → 70 |

Errors are in m/s. The original faster-speed RMSE was 0.338. Run 1 regressed from 0.275 to 0.379 while run 2 improved from 0.394 to 0.389. The pooled low-speed RMSE includes 72 stopped windows. Each of the two experimental models missed the same three launches and predicted no crossings on those 72 stopped windows. For the 28 launches detected by both, mean absolute first-crossing time error fell from 261 to 209 ms and median absolute error fell from 150 to 40 ms. A crossing is the first sample at or above 0.5 m/s, even if motion subsequently stops.

### What changed

Only 20180810150607 supplied training data. A 2 bar brake application resets creep readiness. On release, the selected model ramps readiness over 20 intervals (~400 ms). Pedal demand uses a trailing 31-sample mean delayed five samples, with a further slope change at 30% pedal. Pressure acts directly on the linear brake term. The speed-dependent braking terms use a 31-sample pressure mean. Input history continues across resets, while measured speed only initializes each window.

The experiment adds the same archive's body pitch in degrees, aligned causally with a 15 ms age limit. It uses a fitted coefficient on the sine of pitch with a gravity prior (penalty 4 × squared deviation from 9.8). Body pitch can reflect suspension motion and acceleration. This is sensor-assisted replay and cannot establish grade, motor torque or a controller mode. The zero-pitch control keeps the remaining coefficients fixed.

The final grid contains 224 distinct settings. Four blocked calibration folds exclude the full history and integration span of held samples. We require faster-speed peak and RMSE to match or beat the previous map's blocked scores on overlapping windows and the original's calibration replay on fixed windows. Of 59 eligible settings, we minimize the sum of RMSE / 0.3 and peak / 1 over low, near-rest and faster groups. The selected calibration peaks were 1.155, 0.540 and 1.581 m/s respectively. These selection scores use requested force. The two previously inspected test recordings use bounded commands and the full plant with [frozen coefficients](../lab/data/launch-response.json). They supplied no fitting data. The [evaluation](../lab/response_study.py) checks both faster-speed metrics against both references.

### Single-factor tests and traces

| Fixed-coefficient replay | Launch peak (m/s) | Low peak (m/s) | Faster RMSE (m/s) |
|---|---:|---:|---:|
| Full response | 1.312 | 1.511 | 0.384 |
| Immediate creep | 1.543 | 1.543 | 0.385 |
| Pure pedal delay with equal mean lag | 1.360 | 1.511 | 0.383 |
| Instant pressure response | 1.312 | 1.511 | 0.380 |
| Zero pitch | 1.393 | 1.393 | 0.425 |

- Run 1, window 96. Pressure first drops below 2 bar at 1.06 s, returns at 2.20 s and releases again at 2.62 s. The prediction crosses 0.5 m/s at 2.04 s, falls back below it and recrosses at 3.14 s. The bus first crosses at 3.94 s. Even the second crossing is 0.80 s early. The ramp alone cannot explain the wait.
- Run 2, window 113. The first crossing is just 40 ms late. From 1 to 3 s, speed differences imply mean net acceleration of 1.108 versus 1.511 m/s² observed. By 5 s the model trails by 1.176 m/s. This isolates a buildup deficit after motion begins. The data do not identify its torque source.
- Run 1, window 11. At zero pedal and light brake pressure, the measured speed stays near 1.5 m/s. Between 1 and 3 s, predicted net acceleration averages −0.406 versus +0.001 m/s² observed. At 3.60 s prediction reaches zero versus 1.511 measured. Neither pure delay nor instant pressure removes this peak. The brake and creep balance during rolling deserves independent calibration.

### Reproduce

With the same archive cache, run the following from the repository root. Keep training and confirmation in separate directories. Confirmation requires the exact frozen file, so platform-dependent least-squares rounding cannot change the evaluated model.

```sh
python -m lab.response_study train --cache build/a2d2 --output build/response-fit
python -c "from pathlib import Path; from shutil import copyfile; p=Path('build/response-study'); p.mkdir(parents=True,exist_ok=True); copyfile('lab/data/launch-response.json',p/'frozen.json')"
python -m lab.response_study evaluate --cache build/a2d2 --output build/response-study
```

Training writes the grid to `selection.json`. Confirmation writes `comparison.json` with all crossing times, paired errors, per-drive groups and regression checks, plus interval CSV files. For mean net acceleration, divide the change in end-of-interval speed by the change in end time. The recorded controls and pitch correspond to interval start.

## Rolling creep under light braking

**The low-speed peak fell to 1.318 m/s and remains above 1 m/s.** The [coupling experiment](../lab/creep.py) leaves the default map unchanged. The frozen response from the preceding study is the direct control. Both use the same recorded pitch and controls. These drives have been inspected in earlier studies and provide a repeat comparison, with no holdout fitting or window-specific model selection.

| Held-out windows | Count | Peak, response → coupled | RMSE, response → coupled | Peak passes | Both passes |
|---|---:|---:|---:|---:|---:|
| Low | 191 | 1.511 → 1.318 | 0.287 → 0.269 | 182 → 183 | 143 → 148 |
| Light brake exposure | 35 | 1.511 → 1.189 | 0.361 → 0.287 | 33 → 33 | 20 → 25 |
| Launch | 31 | 1.312 → 1.318 | 0.305 → 0.297 | 28 → 29 | 21 → 22 |
| Moving low | 88 | 1.511 → 1.189 | 0.381 → 0.354 | 82 → 82 | 50 → 54 |
| Faster | 141 | 1.396 → 1.396 | 0.3838 → 0.3834 | 128 → 128 | 70 → 71 |
| All | 332 | 1.511 → 1.396 | 0.332 → 0.323 | 310 → 311 | 213 → 219 |

Units are m/s. Light brake exposure means a low initial speed and at least 20 intervals in total at zero pedal and 2 ≤ pressure < 5 bar. Scores cover the entire window. This subset overlaps other groups. The worst low window is now run 1 window 96. The worst overall is run 2 window 2.

The [evaluation](../lab/creep_study.py) asserts exact equality to the response trace on all 96 faster windows where simulated speed stays at or above 5 m/s at every interval start. The other 45 faster windows enter the low-speed regime. Their RMSE falls from 0.3470 to 0.3456. The faster group still fails the original map's RMSE (0.338) and the first launch map's peak (1.232). The replacement check requires both metrics to match or improve against every reference.

### Torque estimate and calibration

On 20180810150607, 63 overlapping 20-interval spans at zero pedal, moving below 3 m/s with 2–5 bar of pressure, averaged −0.191 m/s² from speed differences. The prior map averaged −0.323 m/s² at the same measured states. This is a calibration diagnostic. The spans are correlated and do not represent 63 separate maneuvers.

The [frozen correction](../lab/data/creep-map.json) adds up to 0.395 m/s² of effective wheel force per unit mass. Its factors multiply.

- The speed factor rises linearly from zero at rest to one at 2 m/s, then fades from 3 to 5 m/s. The delayed, filtered pedal factor falls from one to zero by 10%.
- The pressure factor rises from zero to one at 2 bar, then fades to zero at 10 bar. A second factor fades from one to zero over 2–10 bar using the last 100 pressure samples, including the current sample. This suppresses retained drive after heavier braking.
- Multiplying the addition by 2,520 kg and 0.38155 m gives an equivalent total wheel torque before actuator limits. The log cannot separate motor torque from a brake-force error or unmodeled resistance.

Fit one nonnegative ridge coefficient to 20-interval speed residuals above 0.05 and below 5 m/s. Four blocked folds refit the base coefficients and exclude training spans whose endpoints or input history touch validation data. Search 100 combinations of speed, pressure and history. Reject faster-speed peak or RMSE regressions versus the response map, then minimize summed normalized peak and RMSE over low, near-rest and light-braking subsets. A second sweep of extra release delays selected zero. Calibration light-braking RMSE improved from 0.176 to 0.142, but peak worsened from 0.468 to 0.496. On the held-out light-braking subset, replacing only the pressure mean with instantaneous pressure increased peak from 1.189 to 1.215 and RMSE from 0.287 to 0.290.

### Why window 11 still stops too soon

At 3.60 s in run 1 window 11, bus speed was 1.511 m/s. The prior prediction had stopped, while the correction kept it at 0.635 m/s. By 4.58 s the prediction was 0.011 versus 1.200 m/s observed. The earlier error has partly shifted later in the window.

| Interval (s) | Retained wheel torque (N·m) | Speed contribution | Pressure and history contribution |
|---|---:|---:|---:|
| 2.00–3.60 | 146.2 → 68.5 | −55.2 | −22.4 |
| 3.60–4.58 | 68.5 → 0.3 | −35.9 | −32.4 |

At zero pedal, substitute the two endpoint speeds and pressure histories in both orders and average the marginal changes. This partitions the change in requested correction at recorded model states. It cannot assign causal shares of the vehicle's speed error. The speed ramp weakens drive as predicted speed falls, amplifying an existing underestimate. Independently calibrated rolling-to-stop hysteresis would test whether torque persists closer to standstill.

### Reproduce with the existing cache

```sh
python -m lab.creep_study train --cache build/a2d2 --output build/creep-study
python -m lab.creep_study evaluate --cache build/a2d2 --output build/creep-study
```

Training writes `selection.json`, `recovery.json` and `frozen.json`. Evaluation always reads the checked-in frozen map and can run separately. It writes `comparison.json`, interval CSVs and `window11-torque.json`. All model inputs use interval starts and speeds in the CSV refer to interval ends.

## Hysteresis between rolling and rest

**The candidate misses the 1 m/s target.** Compared with the preceding coupling experiment, the low-speed peak improved by 0.033 m/s but one fewer window passed the peak test. The default implementation and earlier results remain unchanged.

| Held-out group | Windows | Peak, coupled → hysteresis (m/s) | RMSE, coupled → hysteresis (m/s) | Peak passes | Both passes |
|---|---:|---:|---:|---:|---:|
| Low | 191 | 1.318 → 1.285 | 0.269 → 0.271 | 183 → 182 | 148 → 146 |
| Light brake exposure | 35 | 1.189 → 1.160 | 0.287 → 0.292 | 33 → 33 | 25 → 25 |
| Launch | 31 | 1.318 → 1.285 | 0.297 → 0.308 | 29 → 28 | 22 → 20 |
| Moving low | 88 | 1.189 → 1.173 | 0.354 → 0.354 | 82 → 82 | 54 → 54 |
| Faster | 141 | 1.396 → 1.396 | 0.383392 → 0.383392 | 128 → 128 | 71 → 71 |

All 35,250 predicted speed samples in faster windows matched the parent exactly, including the 45 windows entering low speed. This equality is specific to these drives. The overall peak remains 1.396 m/s in run 2 window 2. The faster group still exceeds the original RMSE of 0.338 and the first experimental map's peak of 1.232 m/s. The [evaluation](../lab/hysteresis_study.py) checks the parent replay against archived faster-group scores and compares both metrics with every earlier map.

### Two independently switchable rules

The [state model](../lab/hysteresis.py) resets the rolling latch from initial speed each window. Control history continues across boundaries. There is no subsequent measured-speed correction.

- **Rolling to stop.** Enter rolling at 0.5 m/s. Exit at rest or when speed falls to 0.35 m/s or below with at least 3 bar. Between thresholds the previous state matters. While rolling after 100 clear samples following a pressure of 5 bar or higher, floor the speed factor of retained creep at 0.5. Pressure, pedal and speed taper still apply. Once rolling ends, disconnect the retained component until rolling resumes. This does not force the simulated speed to zero.
- **Release from rest.** Hold at zero with pressure at or above 2 bar and during the first 15 samples (~300 ms) below it. A nonzero filtered pedal command overrides the hold. Brake reapplication restarts the count. The rule cannot lock a moving vehicle.

Only 20180810150607 supplied calibration data. It includes seven transitions to zero and six departures from zero. Four contiguous folds refit the underlying coefficients and coupling gain while keeping their earlier shapes. A first floor without pressure history and then a one-second pressure check both failed the faster-speed constraint. The final grid tested 162 rolling rules using the existing 100-sample pressure horizon. Of those, 54 preserved both faster metrics. Six release durations were then compared for the selected rolling rule. The objective sums peak / 1 and RMSE / 0.3 for low, light and near-rest groups plus the two timing losses in seconds. Each loss sums absolute timing differences and a full window duration per missed or spurious event, divided by observed events. Overlapping calibration windows are correlated. The two previously inspected test drives were excluded from fitting and selection.

### What the separate controls show

| Enabled rules | Low peak | Light peak | Low RMSE |
|---|---:|---:|---:|
| Neither | 1.3176 | 1.1890 | 0.2693 |
| Rolling only | 1.3172 | 1.1599 | 0.2699 |
| Release only | 1.2852 | 1.1890 | 0.2707 |
| Both | 1.2848 | 1.1599 | 0.2714 |

The launch group above retains the earlier 0.5 m/s definition. The separate event audit measures first motion at 0.1 m/s from exactly zero, and first stop at or below 0.05 m/s from initial speeds in [0.5, 5) m/s. It counts the first crossing per window.

- Run 1 window 96 still sets the low peak. At 4.060 s the bus reports 0.708 m/s versus 1.993 predicted. The first 0.5 m/s crossing shifted from 2.040 to 2.100 s, still well ahead of 3.940 s observed. The prediction crossed again at 3.181 s after briefly dropping below the threshold.
- Across 25 first motions detected by both maps, mean absolute timing error fell from 240 to 190 ms. One of 26 observed events was lost. In run 2 window 112 a short release with zero pedal produced maxima of 0.206 measured, 0.129 parent and 0.085 m/s with hysteresis. Including the miss, launch timing loss rose from 0.235 to 0.375 s.
- Both versions detected 18 of 19 stops and predicted eight spurious stops. The rolling rule softened run 1 window 11's peak but still predicted a stop. The data do not establish the actual vehicle's hold logic.

### Reproduce the transition study

```sh
python -m lab.hysteresis_study train --cache build/a2d2 --output build/hysteresis
python -m lab.hysteresis_study evaluate --cache build/a2d2 --output build/hysteresis
```

Training writes `selection.json`, `launches.json` and `frozen.json`. Evaluation uses the [checked-in rule](../lab/data/hysteresis.json) independently. See `comparison.json` for group metrics, events, checks and per-drive audits. CSV rows pair interval-start controls and state flags with interval-end speeds. The rolling torque column excludes the separate stationary hold.
