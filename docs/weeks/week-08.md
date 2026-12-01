# Week 8: Camera calibration, pose filtering and precision

## Goal
Replace the placeholder camera intrinsics with a real calibration, stabilise the robot poses with a filter, and measure the precision of the estimation.

## 1. Camera calibration
- Printed checkerboard: 8 x 10 squares (7 x 9 inner corners), squares of 21.3 mm.
- Calibrated with the ROS 2 `camera_calibration` package at 640 x 480. Full result in `src/aruco_perception/config/calibration/ost.yaml`.
- The detector now reads `camera_matrix` and `distortion_coefficients` as parameters from `params.yaml`.

| Parameter | Placeholder | Calibrated |
|-----------|-------------|------------|
| fx, fy [px] | 800, 800 | 528.4, 530.2 |
| cx, cy [px] | 320, 240 | 333.6, 225.5 |
| Distortion | 0 | 0.067, 0.027, -0.011, 0.007, 0 |

The placeholder focal length overestimated the distance to each marker about 1.5 times. Quick check: a marker at about 0.30 m (A4 sheet as reference) was measured at 0.32 m.

## 2. Pose filter
Exponential filter per robot in `robot_pos_node`:

`filtered = alpha * previous + (1 - alpha) * new`

- `alpha` is a parameter in `params.yaml` (0 = off), and can be changed live.
- The heading is filtered as a unit vector (cos, sin), so the +-pi wrap does not break the average.
- The filter restarts if a robot is not seen for `reset_timeout` (0.5 s).
- Raw poses are still published on `/positions_raw` for comparison.

## 3. Precision (static marker)
Marker 2 static on the table for 30 s, about 18 samples/s. Recorded with `tools/record_poses.py`, analysed in MATLAB with `analysis/analyze_variance.m` (data in `docs/data/`).

| alpha | Source | std x [mm] | std y [mm] | std heading [deg] | Ratio filtered/raw (x) | Theory (white noise) |
|-------|--------|-----------|-----------|-------------------|------------------------|----------------------|
| 0 | raw | 0.068 | 0.115 | 0.063 | | |
| 0 | filtered | 0.068 | 0.116 | 0.063 | 1.00 | 1 |
| 0.5 | raw | 0.063 | 0.104 | 0.053 | | |
| 0.5 | filtered | 0.039 | 0.065 | 0.031 | 0.62 | 0.58 |
| 0.9 | raw | 0.074 | 0.106 | 0.043 | | |
| 0.9 | filtered | 0.020 | 0.032 | 0.010 | 0.27 | 0.23 |

**Conclusions**
- With a static marker at close range, the noise is below 0.2 mm and 0.1 deg.
- The filter reduces the noise close to the theoretical factor sqrt((1 - alpha) / (1 + alpha)).
- At about 18 samples/s, the filter time constant is about 0.08 s for alpha = 0.5 and 0.5 s for alpha = 0.9. Since the noise is already very small, alpha = 0.5 is kept; it should be measured again with the camera on the ceiling.
- The main limitation is now the absolute accuracy (centimetre level), not the noise.

## Next
- Absolute accuracy: compare with positions measured with a ruler.
- Repeat the measurements with the camera at the final height.
