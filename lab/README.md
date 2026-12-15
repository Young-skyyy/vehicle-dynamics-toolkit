# Vehicle Dynamics Lab

Compare lane-change controllers and replay measured traffic in a browser. The two experiments share a viewer and use independent data.

[Open the live lab](https://young-skyyy.github.io/vehicle-dynamics-toolkit/) or build it locally. GitHub Pages publishes only the self-contained viewer after the lab tests pass on main.

Use `?speed=12&length=24&play=1` to start a lane change or `?mode=following&episode=1&play=1` to start the highest-error episode. Episodes are numbered from 1 in descending order of gap RMSE. Browsers with reduced motion enabled start paused.

From the repository root, run these commands with Python 3.10–3.12.

```bash
python -m pip install -e ".[test]"
python -m lab.build
python -m pytest tests/test_lab.py -q
```

Open `build/lab/index.html` offline. The Python 3.12 test job also uploads the **vehicle-lab** artifact. The page embeds the traces and illustrative overhead vehicle artwork. The generated coupe image represents a generic vehicle.

## Lane change

Select speed, maneuver length and two lookahead distances. Each cell in the matrix shows the lateral RMSE for A and B in centimeters. Darker cells indicate a larger error for the worse of the two runs. Select a cell to replay that speed and length. The camera follows A in close-up. The ring marks each controller's target and the trail follows its rear axle.

The 27 runs combine 6, 8 and 12 m/s with 24, 30 and 42 m lane changes and 4, 6 and 8 m lookaheads. The rear axle starts at the origin. A quintic curve begins at x = 12 m and shifts the path laterally by 3.5 m. The path uses 0.1 m longitudinal spacing. Pure Pursuit targets the first forward intersection with the lookahead circle after the nearest projection. DynamicsModel runs at 100 Hz with throttle set to balance longitudinal resistance.

Lateral error is the signed distance from the rear axle to the closest path segment. The projected coordinate determines whether the sample lies in the bend. Peak steering uses the maximum absolute front-wheel angle over the entire run. Settling time counts from bend exit until the error stays within ±5 cm for the rest of the run, roughly five seconds after exit.

At 8 m/s over 30 m, shortening lookahead from 8 to 4 m reduces lateral RMSE from 11.16 to 4.43 cm and increases peak steering from 2.60° to 3.62°. The linear tire model omits saturation and steering actuator delay. Treat the results as simulation comparisons.

## US-101 car following

Select an episode from the bars, sorted by decreasing IDM gap RMSE. The dashed outline shows the measured follower. The leader stays fixed in the moving view. Playback interpolates between 10 Hz samples at the browser's refresh rate. Scoring and CSV exports retain the sample grid.

Source: [USDOT / FHWA Next Generation Simulation (NGSIM) Vehicle Trajectories and Supporting Data](https://data.transportation.gov/d/8ect-6jqj), [DOI 10.21949/1504477](https://doi.org/10.21949/1504477). The derived subset in `data/us101.csv` supports offline tests. Run `python -m lab.prepare` to regenerate it from the official API, or pass a local CSV of the query in prepare.py.

The query returns 12,101 observations from the first 250 frames of each US-101 recording. For each follower per recording, take the first 101 consecutive frames with one leader, two passenger cars in the same lane and a positive gap throughout. Join on timestamp and vehicle ID. Subtract leader length and follower front position from leader front position (Local_Y). Convert feet to meters with 0.3048. Integrating measured relative speeds produces a maximum endpoint discrepancy of 0.553 m against position-derived gaps.

The existing acc_simulation uses default IDM parameters, an 80 km/h setpoint and a 0.1 s step. Initialize the follower once from measured speed and gap. Only the measured leader speed drives subsequent steps. The baseline holds the initial follower speed constant with identical leader motion. Excluding initial states leaves 4,100 scored samples across 41 ten-second episodes. Bias is prediction minus observation. No parameters were fitted to the episodes.

| Quantity | IDM RMSE | Constant speed RMSE | IDM MAE | IDM bias |
|---|---:|---:|---:|---:|
| Follower speed (m/s) | 1.055 | 2.024 | 0.784 | −0.263 |
| Net gap (m) | 4.907 | 7.766 | 3.341 | +2.054 |

IDM reduced gap RMSE in 30 of 41 episodes. In episode 1118846989600-47-20 it overpredicted speed by 2.90 m/s on average and underestimated the gap by 13.20 m. Gap RMSE reached 16.12 m against 4.09 m for constant speed. Episodes may share traffic conditions and vehicles. The follower's controller is unknown. These results evaluate following behavior only and cannot establish full vehicle accuracy.

## Files

- `following.csv` and `samples.csv` contain full traces. The latter includes heading and target coordinates.
- `summary.csv` contains lane-change metrics. In `report.json`, score arrays store RMSE, MAE and signed bias in that order. Trace columns follow the CSVs, excluding the episode ID or the first three scenario fields.
- Click either plot to seek. Use Space to play or pause, arrow keys to move 0.1 s and Peak to locate the largest absolute error. Export CSV saves the selected episode or both lane-change traces.
