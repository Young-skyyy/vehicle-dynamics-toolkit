# Window diagnostics

Start with the [road test](road-test.md) and the [speed study](longitudinal.md).
With the three verified A2D2 bus archives in build/a2d2, run from the repository root:

```bash
python -m lab.diagnostics --verify
```

Use `--cache PATH` for a different archive directory and `--output DIR` for
a different report directory. This command never downloads data. It checks
the archive hashes, fits only the 2018 recording, and checks the original
per-drive metrics and all four plant speed variants against the published
reports. The verify flag additionally checks the [aggregate counts and
cluster centers](../lab/data/diagnostics.json). Open build/diagnostics/index.html
locally. The Chinese dashboard embeds its data and makes no network requests.
Keep the dashboard and windows.json local. Only summary.json contains the
aggregate data intended for publication.

## Read the queue

Each row covers 250 post-initialization steps. Window and peak step numbers
start at 1. For each signal divide the absolute peak and RMSE by their own
original project limits. Take the larger ratio, then rank the window by the
largest signal ratio. Equality is within limits. A window RMSE above a
recording-level limit prompts review only. The official verdict is unchanged.

Of 332 windows, 77 trigger review and 36 have at least one peak violation.
Counts overlap across speed (28), yaw rate (16), longitudinal acceleration (2)
and lateral acceleration (0). Select a signal to rank by it alone. Select
peak mode to rank only signals with peak violations. Row labels use the last
six digits of the recording. Reset filters before looking up another window.

## Group similar conditions

Cluster all windows, including passing ones. Features are initial speed,
mean throttle pedal fraction before delay, mean positive-part brake pressure
and mean absolute road-wheel angle. The latter three use the 250 input ticks.
Standardize each feature over both evaluation recordings. Use Euclidean
k-means with six descriptive groups, 16 random restarts from distinct feature
vectors (seed 42), minimum within-cluster squared distance and IDs ordered
by centroid initial speed. No residual enters the fit. Six groups are an
exploratory choice. IDs and rates are specific to these recordings.

| Group | Windows | Any peak | Speed peak | Yaw peak |
|---|---:|---:|---:|---:|
| G1 | 30 | 0 | 0 | 0 |
| G2 | 89 | 5 | 4 | 0 |
| G3 | 39 | 18 | 18 | 5 |
| G4 | 17 | 11 | 4 | 11 |
| G5 | 96 | 2 | 2 | 0 |
| G6 | 61 | 0 | 0 | 0 |

G3 and G4 contain 29 of the 36 windows with a peak violation. G4 has the
largest mean absolute steering angle. In 20190401145936 window 48 the
yaw-rate error reaches +0.535 rad/s at step 212. With constant pedal-off
loss removed the peak is still 0.255 rad/s, above the 0.20 limit.

## Interpret a paired change

Each window uses identical initial conditions, timestamps and input history
for all four settings. Each variant gets its own peak location. A single
change enters `improves_both` only when both RMSE and peak decrease by
more than 1e-8 in the signal's SI units. A joint change cannot earn a
single-factor label. This numerical filter does not establish significance
or a real-world cause.

Removing the fitted loss lowers speed RMSE and peak in all 28 original
speed peak violations. Two remain above the limit (20190401145936 windows
53 and 113). One new miss appears in 20190401121727 window 78. The latter
illustrates why the dashboard counts newly introduced violations separately.
Window 113 reproduces the earlier speed peak of 5.228 m/s and 3.226 m/s
without loss. The overall speed RMSE still worsens. Do not select a different
model per window using observed errors.

## Regression checks

Run `python -m reproduction.audit_windows --cache PATH` to audit timing,
group stability and yaw sensitivity. The diagnostic first reproduces the
plant yaw trace using its simulated endpoint speeds (absolute tolerance
1e-10 rad/s). It then substitutes measured endpoint speed at every step
while keeping steering, initial conditions and lateral integration unchanged.
This changes the low-speed mode switch too. All 16 yaw peak violations
disappear. Window 48 peaks at 0.03563 rad/s and 113 at 0.00663 rad/s.
This is a retrospective intervention with information unavailable to an
open-loop prediction. It neither validates the lateral model independently
nor identifies a physical fault.

Across seeds 0–9 the two clusters with most peak violations contain 29 of 36
at k=6, but 24–32 when varying k from 4 to 8. Those clusters were selected
after seeing errors. Treat them as navigation aids only. The 41 extra
RMSE-only prompts cannot be labeled false alarms without independent
fault annotations. Neither physical fault recall nor precision is known.

```bash
python -m pytest -q tests/test_diagnostics.py
node tests/diagnostics_browser.cjs
```

The browser check needs playwright-core and Chrome, and runs after report
generation. Optional arguments are the generated HTML path and browser
channel. CI regenerates the local reports without uploading them.
