# Does a fitted IDM headway transfer to another recording?

**The fitted model improves pooled gap error but loses on two of three recordings.** Keep the 1.5 s default. A single pooled number would hide those failures.

From an editable installation, run `python -m lab.follow` to reproduce the following results. The [lab guide](../lab/README.md) describes extraction from the [US-101 NGSIM data](https://data.transportation.gov/d/8ect-6jqj). No network connection is needed for evaluation.

## What changes between runs

The Intelligent Driver Model (IDM) computes a desired gap in meters from the follower speed $v$, leader speed $u$ and headway $T$ in seconds.

$$s^* = s_0 + \max\left(0, vT + \frac{v(v-u)}{2\sqrt{ab}}\right)$$

Only $T$ changes. The free-road setpoint remains 80 km/h, standstill gap 2 m, acceleration parameter 1.4 m/s², comfortable braking parameter 2 m/s² and speed exponent 4. Commands are bounded to [−8, 1.4] m/s². Each run receives the same measured leader speed profile, initial follower speed and initial gap. The constant-speed baseline keeps that follower speed. Future follower observations serve only as scoring targets.

The library exposes `acc_simulation(..., headway_s=1.5)` and `car_following_simulation(..., headway_s=1.5)` in `vehicle_dynamics_toolkit.following`. The original imports from `vehicle` still work.

## Hold out a whole recording

US-101 vehicles can share a lane and a leader can become another vehicle's follower. Splitting arbitrary samples or vehicle pairs could share those trajectories across training and test data. Each fold excludes all windows from one recording.

1. Recover recording origins as `global_time - 100 * frame_id` in milliseconds. The three origins in this extract are 1118846978900, 1118847842000 and 1118848757000. Each query covers frames through 250. A complete 10 s window must start within the first 15 s. Unknown windows are rejected.
2. On the remaining two recordings, sweep 25 headways from 0.6 to 3.0 s in 0.1 s increments. Minimize the root mean square gap error over all training samples after initialization. Break ties by distance from 1.5 s, then by smaller headway.
3. Freeze that headway for all episodes of the excluded recording. Score the 100 post-initialization samples in each episode. Preserve every episode, including cases where the tuned model loses. Report any predicted nonpositive gap as an overlap.

## Held-out results

All errors in this table are gap RMSE in meters. Wins count episodes where fitting reduces gap RMSE relative to default IDM.

| Test recording | Train / test episodes | Fitted T (s) | Train error | Constant speed | Default IDM | Fitted IDM | Wins |
|---|---:|---:|---:|---:|---:|---:|---:|
| 1 | 15 / 26 | 1.3 | 1.614 | 5.339 | 6.016 | 5.270 | 20 / 26 |
| 2 | 38 / 3 | 1.1 | 4.191 | 5.912 | 1.468 | 1.659 | 0 / 3 |
| 3 | 29 / 12 | 1.0 | 4.673 | 11.643 | 1.821 | 2.102 | 5 / 12 |
| Pooled | 41 held out once each | varies | — | 7.766 | 4.907 | 4.371 | 25 / 41 |

The pooled calculation weights all 4,100 scored samples equally. Recording 1 contributes 26 of 41 episodes, has the largest default errors and drives most of the improvement. Pooled speed RMSE falls from 1.055 to 1.007 m/s. None of the fitted runs predicts an overlap at a sampled instant.

This is a retrospective comparison across three short windows on the same road, some with only a few vehicles. A fold may train on later recordings. The experiment estimates transfer between these recordings and provides no prospective forecast or evidence of real-vehicle safety. The fitted parameters describe a group of trajectories, with no claim to identify an individual driver's preferred gap. More roads, dates and an untouched final test set would be needed before changing the default.

## Audit the predictions

```python
from lab.follow import cross_validate, replay

report = cross_validate(replay())
for key, prediction in report["predictions"].items():
    session = report["episode_session"][key]
    fold = report["folds"][session - 1]
    print(key, fold["headway_s"], prediction[-1])
```

Each prediction contains 101 pairs of speed (m/s) and gap (m), including initialization. The leakage test changes every post-initialization follower observation in recording 1. Its fitted headway, training score and held-out predictions must stay fixed while its test error changes.
