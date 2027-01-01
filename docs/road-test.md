# Audi Q7 e-tron road test

**Both held-out recordings miss the project limits.** The largest speed errors occur during launches from rest. Across 332 five-second windows the model predicts all four signals more accurately in pooled RMSE than holding their initial values. Peak speed and yaw-rate errors still exceed the limits on both drives.

[Explore the results](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?mode=validation) · [Aggregate JSON](../lab/data/road-test.json) · [Reproduction workflow](../.github/workflows/road-test.yml)

[CommonRoad comparison and parameter identification](#reference-model-and-identifiability)

[Cross-record speed comparisons and loss ablations](longitudinal.md)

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

## Reference model and identifiability

**The biggest speed miss survives both measurement choices.** Across 332 five-second windows, fitting the same three coefficients from speed changes brought pooled speed RMSE from 0.840 to 0.801 m/s. All three fits still miss the same launch by 5.228 m/s. The 88 windows starting between 0.5 and 5 m/s account for **63.4% of the published squared speed error**. The 103 starting below 0.5 m/s contribute 29.7%. Optimizing a single launch misses most of the error budget.

[Aggregate results](../lab/data/reference.json) · [Identification](../lab/identification.py) · [CommonRoad adapter and replay](../lab/reference.py)

### What an external model can check

We run the upstream [CommonRoad Vehicle Models 3.0.2](https://pypi.org/project/commonroad-vehicle-models/3.0.2/) rear-axle kinematic single-track model (KS, BSD-3-Clause) on the same 83,000 samples. The optional dependency stays outside the production plant. The toolkit integrates lateral velocity and yaw rate above 1 m/s. KS computes yaw rate algebraically and has no independent yaw-rate initial state.

| Yaw-rate RMSE (rad/s) | All | Initial speed < 5 m/s | Initial speed ≥ 5 m/s |
|---|---:|---:|---:|
| Toolkit | 0.03902 | 0.05100 | **0.00781** |
| CommonRoad KS | 0.03882 | 0.05045 | 0.01011 |
| KS with measured endpoint speed, diagnostic only | 0.00594 | 0.00464 | 0.00734 |

Both open-loop paths start at the same measured forward speed and use the same Q7 geometry, published pedal conversion, timestamps and held road-wheel angle. KS receives the toolkit's net acceleration evaluated at its own simulated speed. We set the steering state at each interval start and supply zero steering rate within the interval. We check that the library leaves the acceleration command unchanged, advance forward speed with the same zero floor and read the heading derivative at interval end. Absolute pose does not enter either quantity. Agreement in speed to 1e-10 m/s checks the adapter. KS supplies no independent engine, brake or hybrid model.

Replacing only the speed in the KS yaw calculation with the measured endpoint speed reduces pooled yaw RMSE by 85%. This diagnostic uses the target channel and is excluded from prediction scores. It shows strong sensitivity to the longitudinal trajectory. It cannot identify tire stiffness or prove that all remaining errors are lateral.

### What the data identify

The published fit uses individual accelerometer samples. For the paired experiment we keep the same pedal, constant-loss and pressure terms, with one common set of 475 disjoint 50-interval spans from 20180810150607. Every included speed sample exceeds 1 m/s. Integrate the design and nominal resistance over the actual interval durations, divide by elapsed time, then use either time-weighted IMU acceleration or endpoint speed change per second as the target. Both use the same resistance correction and full-rank least-squares solver. Delay candidates are 0, 5, 10, 15 and 20 samples. Reject negative coefficients.

| Calibration target | Throttle gain | Fixed loss (m/s²) | Pressure gain (m/s²/bar) | Selected delay | Zero-pressure pedal threshold |
|---|---:|---:|---:|---:|---:|
| Published IMU samples | 0.8804 | 0.4407 | 0.09450 | 300 ms | 15.18% |
| Matched IMU averages | 0.8992 | 0.4655 | 0.09557 | 300 ms | 15.49% |
| Matched speed changes | 0.9079 | 0.4097 | 0.09288 | 200 ms | 13.94% |

The three normalized design columns have rank three. Adding a free constant rolling coefficient gives **rank three for four unknowns**. Its column is exactly gravity times the fixed-loss column. Changing rolling resistance and offsetting fixed loss leaves the moving-force balance unchanged. Independent coastdown or force measurements would be needed to separate them. The zero-pressure thresholds extrapolate the moving model to zero speed using the proxy's standstill torque.

Resample the 26 occupied 20-second blocks in pairs 500 times with seed 42, reselecting the lag for both targets on each draw. All draws were identifiable. The central 95% resampling range for the difference (speed minus IMU) is −0.101 to −0.009 m/s² for fixed loss. The corresponding ranges include zero for throttle gain and pressure gain. The zero-pressure pedal thresholds span 13.71–17.18% for IMU averages and 12.47–15.25% for speed changes. These are within-drive sensitivity ranges conditional on the proxy and block size.

Only 232 of 500 IMU draws chose 300 ms. Only 256 of 500 speed draws chose 200 ms. The speed-fit objective at 200 and 300 ms differs by 0.00043 m/s². Neither optimum establishes actuator latency.

### Separate coefficient effects from delay effects

Freeze both fits before opening the two evaluation recordings. Cross the two coefficient sets and delays without further fitting. The following values are pooled speed RMSE in m/s.

| Coefficients | 200 ms | 300 ms |
|---|---:|---:|
| Matched IMU | 0.858 | 0.855 |
| Matched speed changes | 0.801 | 0.800 |

The coefficient change matters more than the 100 ms delay change on these drives. The speed-change fit at its calibration-selected 200 ms gives 0.744 and 0.867 m/s on runs 1 and 2. Faster-window RMSE is 0.3373 versus 0.3382 published. These recordings were examined during earlier model development. They provide a repeat comparison, with no new independent confirmation. No crossed variant replaces the published map.

### Account for the peak

At each scored endpoint, predicted minus measured speed equals the integral of simulated acceleration minus aligned IMU acceleration, plus the difference between integrated IMU acceleration and measured speed change. The code checks the equality at every sample. The aggregate report includes the cross term because these contributions can cancel.

| Published speed peak | Integrated acceleration gap | IMU vs speed change | Signed error |
|---|---:|---:|---:|
| Run 1, window 181, step 231 | −5.305 | +0.508 | −4.796 m/s |
| Run 2, window 113, step 250 | −5.145 | −0.082 | −5.228 m/s |

The two recorded channels agree closely on net speed change in window 113. The model produces too little net acceleration there. This accounting cannot distinguish actual motor torque, grade, sensor orientation or brake hold. The first measured motion precedes the first positive pedal sample. A positive pedal gain alone cannot initiate that motion under the model's zero-pedal force balance.

### Reproduce the comparison

From the repository root, reuse the verified archive cache from the road test above.

```sh
python -m pip install -e ".[reference,test]"
python -m pytest -q tests/test_reference.py tests/test_road_test.py
python -m lab.reference --cache build/a2d2 --output build/reference.json --verify
```

The command checks the published map and per-drive scores first, then compares the new aggregate report to the committed reference. No telemetry is downloaded by this command. The original acceptance gate remains `python -m lab.a2d2 --check`.

### Retired experiments

The four empirical launch variants remain reproducible from the [experiment checkpoint](https://github.com/Young-skyyy/vehicle-dynamics-toolkit/blob/a3cbb94ef6b57c5c1fe17345920d643f9b8c15c7/docs/road-test.md). Their respective low-speed peak errors were 1.440, 1.511, 1.318 and 1.285 m/s. None met 1 m/s. The last variant also retained a faster-window RMSE of 0.3834 m/s versus 0.3382 originally. These numbers describe different models from the published baseline. Their rules and parameter searches no longer ship in the active study.
