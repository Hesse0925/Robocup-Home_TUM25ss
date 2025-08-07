# RoboCup@Home Group 03  
## Task: Storing Groceries

---

## 📌 Task Statement

This project focuses on solving the **Storing Groceries** task, inspired by the RoboCup@Home challenge. The original version required detecting, classifying, and storing a wide range of grocery items. Due to time and personnel constraints, we have **simplified** the task while preserving its core challenges in perception, manipulation, and navigation.

### 🧠 Objective

- Detect **two bottles** and **one can** placed on **Table A**.
- Classify them into categories: `bottle` or `can`.
- Navigate to **Cabinet B** and place the items at **two designated locations** based on their categories.
- Return to Table A to repeat the process.

The task demonstrates the integration of:

- **RGB-D perception** using YOLOv3 and red dot detection for object identification.
- **Pose estimation** and classification based on bounding box and spatial location.
- **Motion planning** using MoveIt! for grasp execution.
- **Collision avoidance** using Octomap and head-scanning.
- **Autonomous navigation** between Table A and Cabinet B using the ROS navigation stack.

---

## 🔁 System Pipeline Overview

```text
navigate to Table A
    ↓
open YOLOv3 + red dot detection
    ↓
enable Octomap
    ↓
shake head to build obstacle map
    ↓
grasp execution
    ↓
navigate to Table B
    ↓
red dot detection + head shaking (obstacle awareness)
    ↓
place execution
    ↓
navigate back to Table A
    ↓
(repeat)
```

---

## 🛠️ Instructions

### 1. 🔑 Login to Tiago Robot

```bash
ssh pal@tiago-46c
# password: pal
```

---

### 2. ❌ Kill the old `/map` process

Before starting the new localization, terminate the existing `/map` provider:

```bash
rostopic info /map
# identify the node providing /map
rosnode kill /pal_map_manager_tiago_46c_...
```

---

### 3. 🚀 Launch TIAGo Real Robot Stack

This launches the full hardware interface, MoveIt, controllers, and sensor pipelines.

```bash
roslaunch ics_gazebo tiago_main_real.launch
```

---

### 4. 🗺️ Run Localization (AMCL)

Run the AMCL-based localization and allow the robot to converge on the global map.

```bash
roslaunch ics_gazebo tiago_map_localization.launch
```

---

---

### 5. 🤖 Run the Full State Machine

This step executes the autonomous grasp-and-place loop, including navigation and manipulation.

```bash
roslaunch tiago_task_manager run_state_machine.launch
```

---

## 🧩 Components Summary

| Component        | Description                                                                 |
|------------------|-----------------------------------------------------------------------------|
| YOLOv3 Detector  | Detects predefined object classes (`bottle`, `can`) from RGB image stream   |
| Red Dot Detector | Detects markers to assist in object localization and categorization         |
| Octomap          | Builds a 3D occupancy map for collision-aware motion planning               |
| MoveIt           | Plans and executes arm trajectories for grasping and placing                |
| AMCL             | Localization module using LiDAR and odometry                                |
| TEB Planner      | Local path planner for smooth and safe navigation                           |
| SMACH            | State machine managing task sequencing and fallback handling                |

---

