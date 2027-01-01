# R25 paired braking protocol

Use this command for exact R25 case reproduction, paired kernel traces and numerical checks. For a simple estimate it can be more expensive than a standalone calculation. It does not accept arbitrary vehicle parameters, certify safety or predict measured accuracy.

Install the checkout with the experiment extra ('python -m pip install ".[experiment]"') in a dedicated environment. The CLI and API share the same runner.

    vdt experiment --config examples/r25.json --output new_run
    vdt experiment --config examples/r25_suite.json --output new_suite

    from vehicle_dynamics_toolkit.experiment import load_config, run_experiment
    report = run_experiment(load_config("examples/r25.json"), "new_api_run")

Use a fresh output directory every time. For this PC use a unique subfolder of D:/Codex-Output/Builds. The stored experiment.json can be passed back to --config. The versioned request has exactly two keys.

    {"schema":"r25.v1","profiles":["straight","light","boundary"]}

Select any nonempty subset without duplicates. Unsupported settings are rejected, never silently applied. Straight uses zero steering and 60% pedal. Light and boundary use 0.030 rad and 20% or 60%. Each pair starts at 90 km/h on RefSedan, all other motion states zero, no throttle, static loads, mu 0.70. The steering ramp is 0.4 to 1.2 s. Pedal ramps up from 2 to 2.4 s and down from 4 to 4.4 s. Hold left-endpoint commands for 20 ms, sample at interval ends through 5 s. Half-step checks keep each command for two 10 ms steps. The planar internal maximum step also halves from 5 ms. Legacy has no friction cap. Its longitudinal axle forces are offline 60/40 estimates. Planar reports simulated delivered wheel forces.

Read stdout as JSON after successful argument parsing. Exit 0 means scoped checks passed, 1 means a completed run failed a check, 2 means input, environment or output-path error. Syntax errors use argparse stderr. A completed report alone does not imply passing. Inspect verification_passed, legacy_exceeds_limit, real_vehicle_accuracy and historical_locks separately. Do not use partial folders without report.json.

report.json contains peak utilization in percent, front then rear, end speed and inter-vehicle gaps. observed is the actual pair of implementations. reference is the independent world-frame DOP853 pair under the same assumptions. Their difference is not a real-car error. physics.json holds the existing analytical checks. Each profile contains legacy.csv and planar.csv with an initial row and 250 end samples, plus legacy_ref.csv and planar_ref.csv without the initial row. SI units except speed_kmh. useF and useR are ratios. errors.json gives maximum errors at the sampled instants against each respective reference. Suffix 1 denotes original steps, 2 denotes halved steps.

The original analytical tolerances and the 1e-12 planar circle allowance remain unchanged. Additional regression ceilings for these three profiles were chosen using the prior acceptance data, not independent accuracy requirements. For position (m), yaw rate (rad/s), speed (km/h), force component (N), planar bounds are 2e-6, 4e-7, 3e-6, 0.004. Legacy bounds are 0.41, 0.003, 0.0041, 47 and errors must not grow on refinement. Reference code uses its own constants and wheel projection and does not call the production solver. A shared modeling assumption or wrong scenario definition could affect both. No P0, Blind5 or road data are used here.
