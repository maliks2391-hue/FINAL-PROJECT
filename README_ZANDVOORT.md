# F1TENTH Zandvoort 4-Car Reactive Overtaking Competition

Autonomous reactive Follow-the-Gap + Disparity Extender overtaking system on the **Zandvoort** track with **6 static obstacles** and **4 vehicles simultaneously** inside the track (`ego_racecar`, `opp_racecar`, `car3_racecar`, `car4_racecar`).

## Key Components
- **Static Obstacle Map (`src/f1tenth_gym_ros/maps/Zandvoort_6_obstacles.png` & `.yaml`):**
  - Base Zandvoort circuit (`387.94 m` centerline, `2.20 m` corridor width) with 6 validated static obstacles placed strictly inside the track (`1.24–1.32 m` open passing corridors).
- **4-Agent ROS 2 Simulator Bridge (`src/f1tenth_gym_ros/f1tenth_gym_ros/gym_bridge.py`):**
  - Extended `GymBridge` to support `num_agent: 1..4`, publishing `/scan`, `/opp_scan`, `/car3_scan`, `/car4_scan`, odometry, TF trees, and `/ego_collision`..`/car4_collision`.
- **Reactive Overtaking & Pace Controllers (`src/controllers/controllers/`):**
  - `reactive_utils.py`: Shared LiDAR preprocessing, Disparity Extender, forward-cone safety bubble, gap scoring with steering hysteresis, and side-clearance guard.
  - `gap_node.py`: Fast overtaking controller for Ego (`car 1`).
  - `opp_node.py`: Parameterized pace-car controller for `car 2`, `car 3`, and `car 4`.
  - `lap_recorder.py`: Multi-car lap, collision, and wrapped-arc-length overtake recorder (`assignment_results/lap_times.csv` & `final_report.txt`).

## Quick Start (Ubuntu + ROS 2 Humble)
```bash
cd ~/F1Tenth-Repository
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# Launch RViz + Zandvoort 6-Obstacle Map + All 4 Cars + Lap Recorder:
ros2 launch f1tenth_gym_ros four_car_zandvoort_launch.py
```

## Record ROS 2 Bag (Verified Commands)
```bash
ros2 bag record -o ~/F1Tenth-Repository/assignment_results/zandvoort_4car_bag \
  --compression-mode file --compression-format zstd --max-bag-size 300000000 \
  /scan /drive /ego_racecar/odom /ego_collision \
  /opp_scan /opp_drive /opp_racecar/odom /opp_collision \
  /car3_scan /car3_drive /car3_racecar/odom /car3_collision \
  /car4_scan /car4_drive /car4_racecar/odom /car4_collision /tf

# Verify after stopping with Ctrl+C:
ros2 bag info ~/F1Tenth-Repository/assignment_results/zandvoort_4car_bag
ros2 bag play ~/F1Tenth-Repository/assignment_results/zandvoort_4car_bag
```
