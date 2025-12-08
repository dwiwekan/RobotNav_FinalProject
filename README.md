# Cartographer SLAM – Easy and Medium Analysis

Instructor: **Professor Junghyun Oh**

This project evaluates Google Cartographer on various rosbag with different sensor combinations and loop-closure settings. There are 3 scenarios: easy and medium are created in simulations, and hard uses real datasets. The setup uses **Ubuntu 20.04** and **ROS Noetic**.

**Rosbags (easy + medium):** 👉 [Google Drive](https://drive.google.com/drive/folders/1g5UCBmp7RIII9syUdG1rly-iEBxeKSPo) <br>
**Rosbags (hard):** 👉 [Google Drive](https://drive.google.com/file/d/1sG9S3RtiDNKh2tRHmZ46f456DMomNKRG/view?usp=sharing)

---

## 1. Project Summary

We test Cartographer using **four sensor configurations**:
- LiDAR only
- LiDAR + Odometry
- LiDAR + IMU
- LiDAR + Odometry + IMU

And **four loop-closure modes**:
- NONE
- RARE
- NORMAL
- OFTEN

All settings are controlled in `config/tb3_common.lua` (for easy and medium) and `config/backpack_2d.lua` (for hard).

---

## 2. Installation

```bash
mkdir -p ~/carto_ws/src
cd ~/carto_ws/src
catkin_create_pkg my_cartographer_ros cartographer_ros roscpp rospy std_msgs tf
cd my_cartographer_ros
mkdir config launch rviz
cd ~/carto_ws
catkin_make
source devel/setup.bash
```

Place your `.lua`, `.launch`, `.rviz`, and `.script` files inside the appropriate folders.

Note : make sure you have build the Noetic Cartographer from the source
---

## 3. How to Run the System

### 3.1 Easy and Medium Rosbags

Use four terminals.

#### Terminal 1 — Launch Cartographer

```bash
source ~/carto_ws/devel/setup.bash
roslaunch my_cartographer_ros cartographer_offline.launch
```

#### Terminal 2 — Publish missing static TF

Your `/scan` frame is `base_scan`, but TF tree does not include it:

```bash
rosrun tf static_transform_publisher 0 0 0 0 0 0 base_footprint base_scan 100
```

#### Terminal 3 — Performance Evaluator (Check SLAM vs Ground Truth)

Run this script to monitor SLAM accuracy against Gazebo ground truth:

```bash
source ~/carto_ws/devel/setup.bash
rosrun my_cartographer_ros loop_closure_drift_complete.py _model_name:=turtlebot3_waffle
```

**Important:** This script will show progress during the run and calculate errors continuously. **Press `Ctrl+C` at the end** (after the rosbag finishes) to see the final results including **ATE RMSE, ATE Max Error, ATE Final, RPE RMSE and RPE Max Error** for both SLAM and Odometry compared to ground truth

#### Terminal 4 — Play rosbag

```bash
rosparam set use_sim_time true
rosbag play <your_bag>.bag --clock
```

### 3.2 Hard Rosbags

#### Terminal 1 — Perfomance Evaluator

```bash
source ~/carto_ws/devel/setup.bash
rosrun my_cartographer_ros compare_with_reference.py _reference_file:=hard_ref_best.csv
```

#### Terminal 2 — Run Cartographer (Check SLAM vs Ground Truth)

Run this script to monitor SLAM accuracy agains the Ground Truth

```bash
source ~/carto_ws/devel/setup.bash
roslaunch my_cartographer_ros demo_backpack_2d.launch bag_filename:=/home/rail/final_project_easymed/hard_scenario.bag
```

**Important:** This script will show progress during the run and calculate errors continuously. **Press `Ctrl+C` at the end** (after the rosbag finishes) to see the final results including **ATE RMSE, ATE Max Error, ATE Final, RPE RMSE and RPE Max Error** for both SLAM and Odometry compared to ground truth


---

## 4. Sensor Configuration

Edit `tb3_common.lua` and `backpakc_2d.lua` to enable/disable sensors:

### LiDAR only

```lua
use_odometry = false
TRAJECTORY_BUILDER_2D.use_imu_data = false
```

### LiDAR + Odometry

```lua
use_odometry = true
TRAJECTORY_BUILDER_2D.use_imu_data = false
```

### LiDAR + IMU

```lua
use_odometry = false
TRAJECTORY_BUILDER_2D.use_imu_data = true
```

### LiDAR + Odometry + IMU

```lua
use_odometry = true
TRAJECTORY_BUILDER_2D.use_imu_data = true
```

---

## 5. Loop-Closure Tuning Assignment

**Your task:** Configure Cartographer to demonstrate four distinct loop-closure behaviors by modifying parameters in `tb3_common.lua` and `backpack_2d.lua`.

### Required Scenarios

Test and tune parameters to achieve these four behaviors:
- **NONE**: No loop closure detection or optimization
- **RARE**: Conservative loop closure (infrequent detections)
- **NORMAL**: Balanced loop closure (recommended baseline)
- **OFTEN**: Aggressive loop closure (frequent detections)

### Key Parameters to Adjust

The main parameters that control loop-closure behavior are:

```lua
POSE_GRAPH.constraint_builder.sampling_ratio = ?
POSE_GRAPH.global_sampling_ratio = ?
POSE_GRAPH.optimize_every_n_nodes = ?
POSE_GRAPH.constraint_builder.min_score = ?
POSE_GRAPH.constraint_builder.global_localization_min_score = ?
```

**Your assignment:** Experiment with different values for `sampling_ratio`, `global_sampling_ratio`, and `optimize_every_n_nodes` to achieve the four distinct scenarios.

### Deliverables
Document your chosen parameter values for each scenario and analyze:
1. Map quality and consistency
2. Computational performance
3. When each configuration performs best/worst

---

## 6. Troubleshooting

### Missing `base_scan` frame

Use:

```bash
rosrun tf static_transform_publisher 0 0 0 0 0 0 base_footprint base_scan 100
```

### No map appearing

- Use `--clock` when playing the rosbag
- Set sim time:

```bash
rosparam set use_sim_time true
```

### IMU Behavior

- Gazebo IMU often behaves poorly; examine and analyze its effects
- Consider disabling IMU for cleaner results if needed

---

## Notes

- Ensure all dependencies are installed: `cartographer_ros`, `roscpp`, `rospy`, `std_msgs`, `tf`
- Always source your workspace before running: `source ~/carto_ws/devel/setup.bash`
- Monitor RViz to visualize the mapping process in real-time
- Use the performance evaluator to quantitatively compare different configurations
- You can added more parameter, but you need to explained detailed why you need that parameters. **Max 5 tunable Cartographer parameters**
