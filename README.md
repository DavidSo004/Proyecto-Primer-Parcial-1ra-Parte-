# 🏎️ First Midterm Project — F1Tenth Follow the Gap

[Part 2: Obstacle avoidance and overtaking at Zandvoort](P1/README.md)

[Download the ROS 2 recordings and CSV exports for both project parts](telemetry/README.md)

## Overview

Project developed for the **Unmanned Vehicles (VEHÍCULOS NO TRIPULADOS)** course at **ESPOL**.

This project implements a reactive **Follow the Gap** controller for autonomous navigation of an F1Tenth vehicle on the **Zandvoort** circuit.

The controller uses LiDAR measurements to identify free space, select a driving direction, and regulate the vehicle's speed.

It also includes an automatic lap counter and a lap timer based on odometry.

## Objectives

- Complete 10 consecutive laps without collisions.
- Achieve the lowest possible lap time.
- Implement autonomous navigation using LiDAR.
- Adapt vehicle speed to the characteristics of the track.
- Automatically record individual lap times.

## Technologies Used

- Ubuntu 24.04 LTS
- ROS 2 Jazzy
- Python 3
- NumPy
- F1Tenth simulator
- LiDAR sensor
- Ackermann steering model

## How the Controller Works

The controller implements a reactive Follow the Gap algorithm.

### 1. LiDAR Processing

Measurements are received from the `/scan` topic. Invalid readings are handled, and filtering is applied to reduce noise.

### 2. Obstacle Inflation

Obstacle boundaries are virtually expanded to provide safety margins during navigation.

### 3. Free-Space Selection

The controller identifies traversable gaps and selects a driving direction.

### 4. Steering Control

The required steering angle is calculated to follow the selected target.

In clear corridors, the algorithm also uses information from the surrounding walls to improve trajectory stability.

### 5. Speed Control

Vehicle speed is adjusted based on:

- Steering direction.
- Estimated path curvature.
- Available free distance.
- Lateral acceleration limits.
- Required braking distance.
- Anticipation of obstacles and upcoming corners.

### 6. Lap Counter and Timer

Using the `/ego_racecar/odom` topic, the controller detects crossings of the start/finish line and records:

- Number of completed laps.
- Individual lap times.
- Fastest recorded lap.
- Total run time.

The system is configured to stop after 10 laps.

## Controller Architecture (`gap_node.py`)

The controller was developed in Python using ROS 2 Jazzy. Its reactive architecture continuously processes LiDAR data to determine the vehicle's steering angle and speed.

The main node is called `ReactiveFollowGap` and uses three ROS 2 topics:

- `/scan`: receives LiDAR measurements.
- `/ego_racecar/odom`: receives vehicle position and orientation data.
- `/drive`: publishes Ackermann steering and speed commands.

The algorithm is organized into the following stages.

### 1. Node Initialization — `__init__()`

This method configures the components required to run the controller.

Its main responsibilities are to:

- Create the LiDAR and odometry subscribers.
- Create the Ackermann command publisher.
- Set the vehicle's geometric parameters.
- Define speed, acceleration, and steering limits.
- Initialize lap-counting and timing variables.
- Configure a monitoring mechanism to detect interruptions in LiDAR readings.

### 2. LiDAR Preprocessing — `prepare_scan()`

This method prepares LiDAR measurements before they are used for navigation.

It performs the following operations:

1. Converts the readings into a NumPy array.
2. Handles invalid values, including `NaN` and infinity.
3. Limits the measured distances to the configured planning horizon.
4. Applies a five-sample median filter to reduce irregularities while preserving nearby obstacles.

The resulting distance measurements are used to identify traversable areas.

### 3. Obstacle Inflation — `widen_obstacles()`

This method implements a technique known as the *Disparity Extender*.

The algorithm detects significant differences between the distances measured by consecutive LiDAR beams.

When a discontinuity is found, the obstacle is virtually extended toward the free space, taking a safety margin into account.

In addition, an exclusion bubble is applied around the selected nearby obstacle.

**Purpose:** prevent the vehicle from choosing paths too close to walls, especially when entering corners.

### 4. Free-Space Identification — `find_gap()`

After preprocessing, this method identifies consecutive intervals representing free space.

The controller considers:

- The angular width of the available space.
- The gap's orientation relative to the vehicle.
- Continuity with the previously selected target.
- The availability of a clear corridor directly ahead.

When sufficient space is available in front of the vehicle, a forward corridor is preferred. Otherwise, the controller uses a score based on gap width and trajectory continuity.

### 5. Corridor Center Estimation — `corridor_center()`

This method improves vehicle stability on straight sections.

First, it converts polar LiDAR measurements into Cartesian coordinates:

$$
x = r\cos(\theta)
$$

$$
y = r\sin(\theta)
$$

It then uses points detected on both sides of the vehicle to approximate the walls through linear fitting.

When the walls are sufficiently regular and approximately parallel, the controller calculates a central reference.

This allows the vehicle to follow a more stable trajectory instead of constantly chasing the farthest LiDAR point.

**Purpose:** reduce side-to-side oscillation and improve stability at higher speeds.

### 6. Target Selection — `select_target()`

This method determines the direction in which the vehicle should travel.

The controller uses two strategies:

**On clear straight sections:**

It attempts to calculate a target based on the estimated geometric center of the corridor.

**In corners or irregular spaces:**

It selects a target within the available gap, smoothing the target direction relative to the previous one.

This combines straight-line stability with the ability to react to corners.

### 7. Steering Calculation — `scan_callback()`

The main callback processes LiDAR measurements and coordinates the stages of the algorithm.

After selecting the target, the steering angle is calculated using a geometric relationship based on the Ackermann steering model:

$$
\delta = \tan^{-1}\left(\frac{2L\sin(\alpha)}{L_d}\right)
$$

Where:

- $\delta$: steering angle.
- $L$: vehicle wheelbase.
- $\alpha$: angle toward the target.
- $L_d$: lookahead distance.

The change in steering angle between updates is also limited to avoid excessively abrupt commands.

Finally, driving commands are published to the `/drive` topic.

### 8. Adaptive Speed Control — `safe_speed()`

The vehicle does not travel at a constant speed throughout the circuit.

Instead, the controller calculates a target speed using several criteria.

**Path curvature**

Speed is reduced when the vehicle must negotiate sharper turns.

**Lateral acceleration**

The relationship between speed, curvature, and lateral acceleration is considered:

$$
a_y = v^2\kappa
$$

This gives an approximate speed limit:

$$
v_{\max} = \sqrt{\frac{a_{y,\max}}{|\kappa|}}
$$

**Braking distance**

The controller considers the space available before an obstacle:

$$
v_{\max} = \sqrt{2ad}
$$

Here, $a$ represents the available deceleration and $d$ represents the usable braking distance.

**Corner anticipation**

Forward LiDAR measurements are used to adjust speed before reaching areas with less available space.

Longitudinal acceleration is also limited to avoid sudden increases in speed.

The goal is to maintain high speeds on straight sections while reducing speed in advance whenever track conditions require it.

### 9. Lap Counting — `odom_callback()`

This method uses odometry to automatically count completed laps.

At startup, the system establishes a virtual finish line using the first recorded vehicle position and orientation.

It then checks:

- Whether the virtual line is crossed in the correct direction.
- The vehicle's lateral distance from the starting position.
- A minimum distance traveled.
- A minimum elapsed time since the start of the lap.
- Whether the vehicle has previously left the starting area.

These conditions help prevent false lap counts caused by small movements near the finish line.

When a valid lap is completed, the controller records its time and updates the statistics.

### 10. Stopwatch and Automatic Stop

The system automatically records:

- Individual lap times.
- Total accumulated time.
- Fastest recorded lap.
- Number of completed laps.

The `format_time()` function displays elapsed time in `MM:SS.cc` format.

After 10 laps have been recorded, the controller commands the vehicle to stop and prints a summary in the terminal.

---

## Main Controller Parameters

The following table summarizes selected parameters from the final V8 implementation.

| Parameter | Value | Description |
|---|---:|---|
| LiDAR planning horizon | 28.0 m | Maximum processed distance |
| Field of view | ±85° | Considered forward region |
| Wall safety margin | 0.30 m | Virtual obstacle inflation |
| Minimum gap distance | 1.35 m | Threshold for identifying free space |
| Wheelbase | 0.33 m | Ackermann geometric parameter |
| Maximum steering angle | 0.4189 rad | Steering limit |
| Configured maximum speed | 11.0 m/s | Target speed on straights |
| Assumed maximum lateral acceleration | 3.6 m/s² | Limit used to regulate speed |
| Assumed deceleration | 4.0 m/s² | Parameter used for braking calculations |
| Maximum longitudinal acceleration | 3.2 m/s² | Speed-increase limit |
| Target laps | 10 | Number of laps for the test |

**Note:** the configured maximum speed is not necessarily the speed reached throughout the simulation. The requested speed adapts to navigation conditions and the limits calculated by the controller.

## Repository Structure

```text
Proyecto-Primer-Parcial-1ra-Parte/
├── controlador/
│   └── gap_node.py
├── config/
│   └── sim.yaml
├── mapas/
│   ├── Zandvoort_map.png
│   └── Zandvoort_map.yaml
├── evidencias/
│   ├── 01_simulacion_zandvoort.png
│   ├── 02_controlador_funcionando.png
│   └── 03_resultados_10_vueltas.png
├── README.md
└── .gitignore
```

## Installation

ROS 2 Jazzy, the F1Tenth simulator, and their dependencies must already be installed.

This repository contains the files developed and configured for the project. It **does not** include a complete installation of the simulator.

To integrate the files into an existing F1Tenth workspace:

1. Copy `controlador/gap_node.py` to `src/controllers/controllers/`.
2. Copy `config/sim.yaml` to `src/f1tenth_gym_ros/config/`.
3. Copy the files from `mapas/` to `src/f1tenth_gym_ros/maps/`.
4. Update the `map_path` setting in `sim.yaml` to point to the actual map location on your computer.
5. Build the workspace.

## Build

From the root of the existing F1Tenth workspace:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select controllers f1tenth_gym_ros
source install/setup.bash
```

## Running the Simulation

Run the following commands from the root of the F1Tenth workspace in separate terminals.

### Terminal 1 — Simulator

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

### Terminal 2 — Controller

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run controllers gap_node
```

The required Python dependencies must be available in the environment used to run ROS 2.

## ROS 2 Topics

| Topic | Message Type | Purpose |
|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | LiDAR readings |
| `/drive` | `ackermann_msgs/AckermannDriveStamped` | Driving commands |
| `/ego_racecar/odom` | `nav_msgs/Odometry` | Odometry and lap counting |

## Implementation Evidence

### Zandvoort Circuit Simulation

The controller was implemented and tested with the F1Tenth simulator on ROS 2 Jazzy.

![F1Tenth simulation on the Zandvoort circuit](evidencias/01_simulacion_zandvoort.png)

### Reactive Controller in Operation

The following screenshot shows the Follow the Gap controller running, including navigation data, speed, and completed laps.

![Follow the Gap controller running](evidencias/02_controlador_funcionando.png)

### Results of the 10-Lap Run

The controller includes an automatic odometry-based lap counter and stopwatch.

It records each lap time, identifies the fastest lap, and calculates the total elapsed time.

![Results of the 10-lap run](evidencias/03_resultados_10_vueltas.png)

## Demonstration Video

The following video demonstrates the F1Tenth project developed for the Unmanned Vehicles course.

[![F1Tenth Follow the Gap demonstration](https://img.youtube.com/vi/2QzToQebeSE/hqdefault.jpg)](https://youtu.be/2QzToQebeSE)

**[Watch the demonstration on YouTube](https://youtu.be/2QzToQebeSE)**

---

## Author

**David Solís Andrade**

Escuela Superior Politécnica del Litoral — ESPOL

Course: **Unmanned Vehicles (VEHÍCULOS NO TRIPULADOS)**
