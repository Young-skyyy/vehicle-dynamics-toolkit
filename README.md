# Vehicle Dynamics Toolkit

[![Tests](https://github.com/Young-skyyy/vehicle-dynamics-toolkit/actions/workflows/test.yml/badge.svg)](https://github.com/Young-skyyy/vehicle-dynamics-toolkit/actions/workflows/test.yml)
[![Vehicle lab](https://github.com/Young-skyyy/vehicle-dynamics-toolkit/actions/workflows/lab-pages.yml/badge.svg)](https://github.com/Young-skyyy/vehicle-dynamics-toolkit/actions/workflows/lab-pages.yml)
[![Audi replay](https://github.com/Young-skyyy/vehicle-dynamics-toolkit/actions/workflows/road-test.yml/badge.svg)](https://github.com/Young-skyyy/vehicle-dynamics-toolkit/actions/workflows/road-test.yml)

Replay a real Audi Q7 e-tron through a vehicle model, compare steering controllers, test car following and trace a CAN fault back to the byte that changed. Each experiment includes a baseline, a way to reproduce the result and a failure case to investigate.

[Compare speed models](#how-well-does-the-model-replay-speed) · [Inspect failure windows](docs/diagnostics.md) · [Reproduce the experiments](#reproduce-the-experiments)

## Interactive vehicle lab

**[Audi road test](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?mode=validation)** · **[Steering delay](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?speed=12&length=24&steering=limited&play=1)** · **[US-101 car following](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?mode=following&episode=1&model=fitted&play=1)** · **[CAN bit flip](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?mode=bus&fault=bit_flip)** · [Open paused](https://young-skyyy.github.io/vehicle-dynamics-toolkit/)

Click the image to replay a lane change. Switch steering models, drag either plot to inspect a sample or download the traces as CSV. The viewer runs in the browser without installation.

[![Compare 4 m and 8 m lookahead at 8 m/s on a 30 m lane change](docs/lab-lane.png)](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?speed=8&length=30&play=1)

| Experiment | What to look for |
|---|---|
| [Audi A2D2 road test](docs/road-test.md) | The model beats a constant-initial-value baseline on all four pooled signals over **83,000 held-out samples**. Both drives still miss the speed and yaw-rate peak limits. [Inspect the second drive](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?mode=validation&run=20190401145936). |
| [Pure Pursuit on 27 lane-change settings](docs/tracking.md) | At 12 m/s over 24 m, 4 m lookahead beats 8 m with ideal steering (18.46 vs 22.07 cm lateral RMSE). With actuator limits the errors nearly tie (24.97 vs 24.66 cm), yet the shorter lookahead takes **4.79 vs 2.05 s** to settle. |
| [IDM on 41 measured episodes](docs/following.md) | Fit the time headway on two recordings and test on the third. Pooled gap RMSE falls from **4.907 to 4.371 m**, but two of the three recordings get worse. The default stays at 1.5 s. |
| [EngineData on a virtual CAN bus](docs/observations.md) | Flip one speed bit at 8.00 s. Frame count and timing still pass. Decoding the raw payload reveals a **0.64 km/h** change in the transmitted speed. Try a 3 ms delay to see the timing check fail instead. |

<details>
<summary><strong>Check the road-test results</strong> · 332 five-second windows across two evaluation drives</summary>

[![Compare Audi Q7 road-test errors and limits for speed, yaw rate and two acceleration channels](docs/lab-validation.png)](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?mode=validation)

[Run 1](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?mode=validation&run=20190401121727) · [Run 2](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?mode=validation&run=20190401145936) · [Source and method](docs/road-test.md)

**[CommonRoad comparison and parameter identification](docs/road-test.md#reference-model-and-identifiability).** The toolkit and CommonRoad KS give nearly identical pooled yaw-rate RMSE with a shared longitudinal model. The 88 windows starting between 0.5 and 5 m/s contribute 63.4% of squared speed error. The paired fit shows why constant rolling resistance and lift-off loss cannot be estimated separately from these observations.

</details>

<details>
<summary><strong>Pick an ideal-steering lane change</strong> · 9 speed and length combinations</summary>

Each cell shows lateral RMSE in centimeters for **4 m / 8 m** lookahead. Click a pair to replay that maneuver. The viewer also offers 6 m lookahead.

| Speed | 24 m change | 30 m change | 42 m change |
|---|---:|---:|---:|
| 6 m/s | [4.36 / 17.71](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?speed=6&length=24&play=1) | [2.78 / 11.46](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?speed=6&length=30&play=1) | [1.37 / 5.54](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?speed=6&length=42&play=1) |
| 8 m/s | [6.75 / 17.02](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?speed=8&length=24&play=1) | [4.43 / 11.16](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?speed=8&length=30&play=1) | [2.24 / 5.78](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?speed=8&length=42&play=1) |
| 12 m/s | [18.46 / 22.07](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?speed=12&length=24&play=1) | [11.46 / 16.37](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?speed=12&length=30&play=1) | [5.39 / 10.24](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?speed=12&length=42&play=1) |

At 8 m/s over 30 m, shorter lookahead reduces lateral RMSE from 11.16 to 4.43 cm, but peak steering rises from 2.60° to 3.62°.

</details>

<details>
<summary><strong>Inspect a prediction miss</strong> · Measured vs. predicted car following</summary>

[![Open the US-101 episode with the largest IDM gap error](docs/lab-following.png)](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?mode=following&episode=1&play=1)

Default IDM improves on constant speed in 30 of 41 US-101 episodes. [Watch the largest IDM miss](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?mode=following&episode=1&play=1) or [compare the smallest IDM error](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?mode=following&episode=41&play=1).

| Gap RMSE | IDM | Constant speed |
|---|---:|---:|
| All 41 episodes | 4.91 m | 7.77 m |
| Largest IDM miss | 16.12 m | 4.09 m |

The measured traces evaluate following behavior only. The lane changes are simulations.

</details>

<details>
<summary><strong>Inspect a CAN frame</strong> · Original capture and four fault cases</summary>

[![Inspect the changed speed byte and the original UDS log](docs/lab-audit.png)](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?mode=bus&fault=bit_flip)

[Original](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?mode=bus&fault=original) · [Bit flip](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?mode=bus&fault=bit_flip) · [Delay](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?mode=bus&fault=delay) · [Duplicate](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?mode=bus&fault=duplicate) · [Drop](https://young-skyyy.github.io/vehicle-dynamics-toolkit/?mode=bus&fault=missing)

</details>

## How well does the model replay speed?

We calibrated on one Audi A2D2 recording and replayed two others in **332 five-second windows**. Each window starts at the measured speed. VDT and the linear model use the recorded controls as they arrive.

| Model | Pooled RMSE (m/s) | 5 s endpoint RMSE (m/s) | Windows with peak error above 3 m/s |
|---|---:|---:|---:|
| Hold initial speed | 1.362 | 2.172 | 58 |
| Hold initial acceleration | 1.401 | 2.583 | 66 |
| Fitted linear model | 0.842 | 1.318 | 17 |
| VDT | 0.840 | 1.352 | 28 |

The linear model and VDT nearly tie across all 83,000 samples. The linear model has fewer peak violations. The paired 95% bootstrap interval for the pooled RMSE difference (VDT minus linear) spans −0.040 to +0.034 m/s. These two drives give no clear overall winner. [See the identification method and cross-record comparisons](docs/longitudinal.md).

### Where do errors concentrate?

Across speed, yaw rate and both acceleration channels, **36 windows** exceed a peak limit. Two of six driving-condition clusters contain 29 of those windows. The [offline diagnostics dashboard](docs/diagnostics.md) ranks windows and compares the same inputs with the fitted pedal-off loss, pedal delay or both removed.

On the second drive, start with **window 48** for a yaw-rate error of 0.535 rad/s, or **window 113** for a missed launch. Removing the loss term cuts the launch peak from 5.228 to 3.226 m/s, yet raises pooled speed RMSE to 0.882 m/s. This experiment measures model sensitivity. The physical cause remains open.

## Reproduce the experiments

Run from the repository root with Python 3.10 or newer. CI covers Python 3.10–3.12.

```bash
python -m pip install -e ".[test]"
python -m lab.build
python -m pytest tests -q
```

The default `python -m pytest -q` runs unit and offline integration checks. Run `python -m pytest reproduction -q` separately to reproduce US-101, lane-change, showcase and parity inputs, inspect exports and check the two published Audi reports for consistency. The reproduction suite builds once in a temporary directory. CI sets `VDT_LAB_OUTPUT=build/lab` to publish that same tested build. Replaying the raw Audi measurements is a separate opt-in step below.

Open `build/lab/index.html` offline. The same directory holds full-precision CSVs, the three recording splits, a JSON report and the original CAN capture. The [lab guide](lab/README.md) documents the data source, scoring and file formats.

### Replay the Audi bus recordings

```bash
python -m lab.a2d2 --download --verify
python -m lab.longitudinal --verify
python -m lab.diagnostics --verify
```

This separate experiment downloads three [Audi A2D2](https://a2d2-dataset.github.io/) bus archives (440 MB total, [CC BY-ND 4.0](https://creativecommons.org/licenses/by-nd/4.0/)). The first recording fits the pedal map. Two later drives test speed, yaw rate and both acceleration channels. Open `build/road-test/20190401145936/review.html` to inspect the largest speed miss. You can scrub through all 149 windows of that drive.

The last two commands reuse the verified cache offline. Open **`build/diagnostics/index.html`** to filter by recording, signal, cluster or window number. The dashboard and per-window data stay local. The repository includes [speed comparisons](lab/data/longitudinal.json) and [diagnostic counts](lab/data/diagnostics.json).

`--verify` checks reproducibility. Run `python -m lab.a2d2 --check` to enforce the accuracy limits. The current model fails that check. The public viewer uses [aggregate scores](lab/data/road-test.json) and needs no download.

### Run and recheck the CAN/UDS scenario

```bash
python -m vehicle_dynamics_toolkit --output build/showcase
python -m vehicle_dynamics_toolkit.observations build/showcase
```

The reference vehicle accelerates, turns, coasts and brakes over 20 seconds. A scheduled loss at 9.00 s produces a 20 ms reception interval at 9.01 s. The diagnostic tester reads and clears a simulated P0301 over UDS/ISO-TP. This changes diagnostic status only.

The second command independently decodes `can.asc` and checks 1,999 EngineData frames against 2,000 physical samples in `states.csv`. It exits with a failure on a mismatch. The original run also writes `signals.dbc`, `events.json`, `overview.png` and `report.json`.

<details>
<summary>View the simulated trajectory, controls and CAN observations</summary>

![Reference vehicle states and CAN observations](docs/showcase_overview.png)

</details>

### Check the reference vehicle

```bash
python scripts/validate_physics.py
# The remaining checks require a C++17 compiler.
python scripts/compare_py_cpp.py --check
python scripts/check_fmu_install.py --compiler c++ --output build/fmu/report.json
```

The first command checks 34 analytical results. The C++ runner and native FMU each replay 12 scenarios with 18,600 samples against Python. The FMU test also checks 198 CAN/UDS observations. Use `python -m vehicle_dynamics_toolkit --with-fmu --compiler c++` to include the FMU in the 20-second scenario.

**Scope.** The plant uses linear tires, a simplified powertrain and a low-speed kinematic approximation. The steering actuator parameters are illustrative. US-101 observations test car following only. The [measured road test](docs/road-test.md) exposes low-speed launch errors. Full vehicle accuracy remains `NOT_VALIDATED`. For external measurements, see [trace alignment and acceptance criteria](docs/dynamics_validation.md) and [the comparison script](scripts/compare_measured_trace.py).

<details>
<summary>Build and run ROS 2 Humble on Ubuntu 22.04</summary>

Source the Humble environment first. Run the launch file, server and client in separate terminals with the workspace sourced.

```bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash

# Vehicle dynamics simulation (100 Hz)
ros2 launch vehicle_dynamics_node vehicle_sim.launch.py

# UDS diagnostic server (5 ECUs)
ros2 run uds_server uds_server_node

# UDS automated test client (separate terminal)
python3 src/uds_server/scripts/uds_test_client.py EMS
```

</details>

[Module boundaries and units](docs/architecture.md) · [UDS test design](docs/test_case_design_uds_0x27.md) · [Example defect report](docs/bug_report_uds_spr.md) · [Changelog](CHANGELOG.md)
