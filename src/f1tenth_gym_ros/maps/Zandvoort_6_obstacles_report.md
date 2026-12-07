# Zandvoort 6-Obstacle Course Report

## Overview
- **Base map:** `src/f1tenth_gym_ros/maps/Zandvoort_map.png` (2000 x 2000 px, `0.05109 m/cell`, origin `[-19.704744951133563, -57.90249552267154, 0.000000]`)
- **Number of static obstacles:** 6 (solid `0` / black pixels inside the `255` drivable track corridor, detectable by 2D LiDAR)
- **Validation:** All 6 obstacles sit strictly inside the drivable track (`0.42–0.51 m` minimum clearance from the near wall) and leave a `1.24–1.32 m` open passing corridor (`>= 0.90 m` continuous loop clearance verified by grid search).

## Obstacle Locations, Dimensions, and Path Impact

| # | Role | Track Distance `s` | Center World `(x, y)` | Center Pixel `(px, py)` | Size (`L × W`) | Near-Wall Gap | Open Passing Corridor | Effect on Driving Path |
| :-: | :--- | :-: | :-: | :-: | :-: | :-: | :-: | :--- |
| 1 | Offset obstacle on front straight (right side) | 18.0 m | `(6.67, 15.79)` m | `(516, 556)` | `0.40 m × 0.40 m` (62 px) | `0.42 m` | `1.26 m` | Shifts the car left of centerline down the main straight before braking for Turn 1. |
| 2 | Opposite side on back straight (left side) | 262.0 m | `(45.44, -6.61)` m | `(1275, 995)` | `0.40 m × 0.40 m` (49 px) | `0.44 m` | `1.32 m` | Forces an avoidance pass on the right lane on the opposite side relative to Obstacle 1. |
| 3 | Near Turn 1 corner exit (right / outer lane) | 50.0 m | `(15.81, 21.30)` m | `(695, 449)` | `0.40 m × 0.40 m` (61 px) | `0.43 m` | `1.29 m` | Prevents running wide on Turn 1 exit, requiring a tighter inside/left exit trajectory. |
| 4 | Near east corner entrance (right / inner lane) | 155.0 m | `(67.04, 2.68)` m | `(1698, 813)` | `0.40 m × 0.40 m` (64 px) | `0.43 m` | `1.27 m` | Blocks the early inside apex at corner entry, forcing a wider left setup before turning right. |
| 5 | Gentle S-shaped avoidance obstacle (mid S-bend, left side) | 123.0 m | `(37.87, -3.61)` m | `(1127, 936)` | `0.46 m × 0.38 m` (72 px) | `0.52 m` | `1.24 m` | Guides the car slightly right past the obstacle before flowing left into the rising bend, forming a smooth S-path. |
| 6 | Southern straight section (right side) | 322.0 m | `(10.42, -30.43)` m | `(590, 1461)` | `0.40 m × 0.40 m` (61 px) | `0.44 m` | `1.30 m` | Requires a controlled left-lane transition prior to setting up entry for the lower sweeping turn. |

## Files Created
- `src/f1tenth_gym_ros/maps/Zandvoort_6_obstacles.png`
- `src/f1tenth_gym_ros/maps/Zandvoort_6_obstacles.yaml`
- `src/f1tenth_gym_ros/maps/Zandvoort_6_obstacles_report.md`

## Files Not Modified
- `src/f1tenth_gym_ros/maps/Zandvoort_map.png` (original track preserved)
- `src/f1tenth_gym_ros/maps/Zandvoort_map.yaml` (original YAML preserved)
- `src/f1tenth_gym_ros/maps/Zandvoort_5_obstacles.png` and `Zandvoort_5_obstacles.yaml`
- `src/f1tenth_gym_ros/config/sim.yaml` (simulator remains pointed at `Zandvoort_map` until testing)
- `submission/gap_node.py` and `submission/lap_recorder.py` (no controller or recorder edits in this step)
- All files in `assignment_results/` and `evidence/`
