# VDT local regression protocol R3

Fixed before running R3. The baseline is the uncommitted tree on cf12bbbc69e0c5b50a623492683471523f6c927e identified by the hashes below (LF-normalized). Compare any corrected working copy with this snapshot, preserve both hashes, and record failures. Historical comparator is the pinned Audi package at that same Git revision with its own original locks. Historical data have been seen. No blind evaluation, recalibration or threshold fitting. No Civic inputs.

1. Use the default reference plant with constant 0.5 m/s (drag and rolling disabled) and a front angle step of 0.1 rad. Compare the first and 20 ms endpoint to the continuous linear two-state ODE via a matrix exponential. Use steps 10, 5, 1, 0.5 and 0.1 ms. Report ay, vy and yaw rate. Require the first 0.1 ms sample within 2% of Cf*delta/m and the maximum absolute state error at 20 ms to decrease under refinement. Flag absolute ay error above 0.1 m/s? at 20 ms. Compare an angle ramp over 100 ms to the instantaneous step. Neither is a tire validation.
2. Parked with zero input and with steering alone, all motion and accelerations must remain zero. Coast and brake to rest from 0.5 m/s with straight and 0.1 rad steering, including a final partial step. Check finite values, no reverse, motionless subsequent samples and report peak lateral acceleration and terminal step. Test 0.5 and 1 m/s switch neighborhoods at ?1e-6 and the existing reversal tests.
3. Review 10 ms integration cost at 0.1, 0.01, 0.001, 1e-6 and 1e-12 m/s, default linear Euler, RK4 and Pacejka. Count explicit substeps analytically, time feasible calls, never execute more than 100000 substeps per call. Above 100000 must fail promptly with a clear error or use a bounded stable solver. No silent force or acceleration clipping. Preserve ordinary-speed numerical results.
4. Pacejka Euler and RK4 for 80 km/h at 3 and 6 degrees and 120 km/h at 10 degrees over 15 s. Record tail derivatives, side velocity, peak axle slip, first excursion past 5 degrees and |vy|/vx past 1. Screen large-angle extrapolation independently of the existing 0.5 s settling criterion (both derivatives <=0.001 SI). No physical validity claim for any settled endpoint.
5. Regression only on known Audi A2D2 runs 20190401121727 and 20190401145936, 250-step nonoverlapping windows, historical pedal map, Q7 proxy, same measured initial state and controls. Compare historical, R3 baseline, candidate and persistence. Report per-drive and pooled RMSE and absolute peak in vx, yaw rate, ax, ay. Require both gates for each channel using unchanged road_test limits (RMSE/peak in SI 1/3, 0.05/0.2, 0.6/3, 0.6/3 respectively). Flag any increase above 1e-9 versus R3 baseline. Do not score current code as frozen.
6. Run unfiltered pytest and report all failures including fingerprint refusal. Run frozen tests independently. Compare Python/C++ at 1e-9 absolute/relative tolerance, FMU using original adapter gate (1e-6 + 0.001 relative, 1e-9 time, exact gear). Include 12 standard cases and 48 previous transition and reversal cases, plus parked steering, stopping and ultra-low speeds. Only the linear plant is shared. Keep all outputs outside the checkout.

## Baseline SHA-256
- simulation.py bf6a200a36c50c687b60736fc71c5fd67709da2c5dfaed1928060cf14552a90f
- vehicle.py d5a7cd805ad6c316efa418dde23d388c3daa1bb2e16af78c88fa5058e9917aaa
- native/dynamics_core.hpp d4ddfacfdeda72152487736b410db546e676aeb27107358c5e2925cf2d5a73f6
- lateral_dynamics.py 5a5773fb25a0c2fb2f291e448ae38580890745495447815384028ce8cce8070c
- kinematics.py 19c8f24350fcd2c432e7b505f6d6472ef2bd5cbee31f760819c6cba7c229c86d
- control/closed_loop.py adb97816a32d26a13a5698a0231e2bda6a0a9a48ff31b0365e5b3996a5deb54b
- ../../lab/road_test.py 8ce31feb8e9b015d60fcc6cbe7b379f27710720dfbdc97babbda6d6008793aca
- ../../lab/p0.py 33dcee29e32b9f9baff2c3cad17f68af0625d8ee114818fef0a44dd89c044bf4
- ../../lab/a2d2_source.py 7acd8f4f807e0babeeb271cc2d8d4d63257b5aaa4e847ef24f42da5d244d853e
- ../../lab/data/p0-lock.json 5291a6e0f87526e2a363439ed5a8cdb002f4c84c613e88bc9e5591868c1af174
