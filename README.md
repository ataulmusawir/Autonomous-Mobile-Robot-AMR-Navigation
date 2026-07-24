# Autonomous Mobile Robot (AMR) Navigation 🧭🤖

![ROS 2](https://img.shields.io/badge/ROS2-Humble-blue)
![Python](https://img.shields.io/badge/Language-Python3-green)
![Status](https://img.shields.io/badge/Status-Production_Ready-orange)

**Developed by:** Ata Ul Musawir  
**Program:** BS Electrical Engineering, GIK Institute (GIKI)

## 📌 Project Overview
This repository contains the architecture for a fully autonomous mobile robot (AMR) navigation stack. The primary objective is to grant a mobile robot spatial intelligence by processing simulated LiDAR data, mapping physical constraints into 2D Occupancy Grids, finding optimal paths, and dynamically avoiding moving obstacles[cite: 3].

## 🏗️ Architecture & SLAM Pipeline
This system answers the three fundamental questions of robotics[cite: 3]:

### 1. Where am I? (State Estimation & Localization)
Because microscopic wheel slip compounds into massive positional drift, wheel odometry alone is unreliable[cite: 3]. This stack uses the `robot_localization` package to deploy an **Extended Kalman Filter (EKF)**[cite: 3]. The EKF mathematically fuses noisy simulated LiDAR (LaserScan) feeds with drifting wheel odometry to publish a smooth, highly confident state estimate (`odom/filtered`)[cite: 3].

### 2. Where am I going? (Global Planning)
The robot converts physical constraints into a discrete Matrix Tensor (Occupancy Grid)[cite: 3]:
*   `0`: Verified free space[cite: 3]
*   `100`: Verified walls/obstacles (Impassable)[cite: 3]
*   `-1`: Unknown territory[cite: 3]

To navigate this grid, the system utilizes the **$A^*$ (A-Star) Algorithm**[cite: 3]. By combining the exact cost traveled ($g(n)$) with an optimistic heuristic ($h(n)$), it guarantees the shortest possible route[cite: 3]. This implementation utilizes the **Manhattan Distance** heuristic, which perfectly matches a constrained grid-based reality without underestimating travel cost[cite: 3].

### 3. How do I avoid that wall? (Local Control)
While $A^*$ calculates the long-term route, a dynamic **Local Costmap** acts as a rolling spatial window around the robot to detect unmapped anomalies[cite: 3]. If a dynamic obstacle is detected, a reflex-level override engages[cite: 3]. The controller calculates proximity error and applies a **Hyperbolic Tangent ($\tanh$) function** to smoothly map closing distance to motor speed, gracefully decelerating the robot to a halt instead of violently crashing[cite: 3].

## 🚀 Key Deliverables Included
1. **EKF Config:** Tuning file for fusing Odometry and IMU sensors[cite: 3].
2. **Global Planner Node:** $A^*$ pathfinding array utilizing Manhattan geometry[cite: 3].
3. **Dynamic Avoidance Node:** Local costmap subscriber executing non-linear `Twist` velocity deceleration[cite: 3].
