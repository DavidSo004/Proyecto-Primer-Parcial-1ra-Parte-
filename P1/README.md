# F1TENTH at Zandvoort — First Midterm Project, Part 2

**David Solís Andrade · Unmanned Vehicles · ESPOL**

Can a reactive race car pass a long obstacle without braking beside it, then catch and overtake another car on the same narrow circuit? This project extends the Part 1 Follow the Gap controller with two ten-lap trials on a modified Zandvoort occupancy map. [Part 1 project](https://github.com/DavidSo004/Proyecto-Primer-Parcial-1ra-Parte-)

| Trial | Starting grid | Completion criterion |
|---|---|---|
| Static obstacle avoidance | One car starts at the map origin. | Complete ten laps around the painted obstacles without a collision. |
| Overtaking with static obstacles | The orange opponent starts 5 m ahead of the blue ego car, on the clear section beyond the long obstacle. | Give the opponent a ten-second head start, pass it while both cars are moving, and finish ten laps with each car. |

## How the cars drive

The [obstacle avoidance controller](controllers/obstacle_avoidance.py) filters each LiDAR scan, widens nearby obstacle boundaries to account for vehicle width, and steers toward a reachable gap. Along the long obstacle, it uses the opposite wall as a lateral reference until the passage opens. This keeps the car from steering back toward the center too soon. Steering curvature and available braking distance limit the requested speed.

The [overtaking controller](controllers/overtaking.py) uses the same controller for both cars. The opponent has a 4 m/s speed limit. The ego car starts its timer when its ten-second wait ends. Each car uses its own LiDAR for clearance and the other car's simulator odometry to coordinate the pass. On the designated finish straight, the opponent takes the right side and the ego car passes on the left. The ego car logs `PASS 1 COMPLETE` after it has been alongside the moving opponent and gained more than 1.5 m longitudinally. Each car counts crossings of its own starting line and commands a stop after lap ten.

## Run with ROS 2 and RViz

The tested environment uses Ubuntu 24.04, ROS 2 Jazzy, Python 3, NumPy, PyYAML, RViz2, and a built F1TENTH Gym ROS workspace with two-agent support. The bridge supplies the vehicle models, simulated LiDAR, odometry, and Ackermann drive interfaces. [Simulator workspace used for this project](https://github.com/widegonz/F1Tenth-Repository)

Run the setup block in **each terminal**. These paths match the tested layout. Adjust them if your Python environment, simulator workspace, or project checkout is elsewhere.

```bash
source /opt/ros/jazzy/setup.bash
source ~/f1tenth_env/bin/activate
source ~/F1Tenth-Repository/install/setup.bash
cd ~/Documents/F1TENTH-Zandvoort/P1
```

### Trial 1 — Static obstacles

**Terminal 1** selects the bundled map and one-car grid, then opens the standard simulator and RViz.

```bash
python3 scripts/configure_simulator.py static
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

**Terminal 2** starts the vehicle.

```bash
python3 controllers/obstacle_avoidance.py
```

### Trial 2 — Overtaking on the obstacle circuit

When switching trials, stop the previous controller and simulator with `Ctrl+C`. The bridge reads the vehicle count and starting poses at startup. Keep both terminals in the same ROS domain.

**Terminal 1** opens the same RViz setup with both cars.

```bash
python3 scripts/configure_simulator.py overtaking
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

**Terminal 2** starts both controllers.

```bash
ros2 launch "$PWD/launch/overtaking_controllers.launch.py"
```

The orange car moves first. Look for `Opponent moving`, then `EGO START` about ten seconds later. To change the opponent's speed, append an argument such as `opponent_speed:=3.5` to the controller launch command. The reported trials used `4.0`.

The configuration script resolves the map relative to this project and saves the previous bridge settings as `sim.yaml.before_zandvoort` on the first change. Run it again after moving the project. For a fresh two-car session from a single terminal, the standalone launcher loads the bundled configuration directly:

```bash
ros2 launch "$PWD/launch/overtaking_race.launch.py"
```

## Four-car race on the obstacle circuit

[Watch the four-car race at Zandvoort on YouTube](https://youtu.be/3lX0t-jWZiQ)

[Download the four-car ROS bag and the 12 telemetry CSVs from Google Drive](https://drive.google.com/drive/folders/1MfCH-d-vuegeUXKUrAChGbokSTijpNI7?usp=drive_link)

### Run all four vehicles in two terminals

Stop any running race with Ctrl+C. These commands use the project workstation paths. If you cloned the repository elsewhere, change the `cd` line in both blocks to the location of its `P1` directory.

**Terminal 1 — Open the simulator and RViz with all four cars**

```bash
source /opt/ros/jazzy/setup.bash
source ~/f1tenth_env/bin/activate
source ~/F1Tenth-Repository/install/setup.bash
cd ~/Documents/F1TENTH-Zandvoort/P1
ros2 launch "$PWD/four_car/simulator.launch.py"
```

**Terminal 2 — Start the race and display all four lap timers**

Once the track and four cars appear in RViz, leave Terminal 1 running. Open a second terminal and paste this block.

```bash
source /opt/ros/jazzy/setup.bash
source ~/f1tenth_env/bin/activate
source ~/F1Tenth-Repository/install/setup.bash
cd ~/Documents/F1TENTH-Zandvoort/P1
ros2 launch "$PWD/four_car/controllers.launch.py"
```

The three opponents start first. The blue car starts ten seconds after it detects an opponent moving. Terminal 2 shows each car’s lap, time and speed. After all four complete ten laps, it reports the lap times, total times, fastest lap and best total.

| Car | Speed limit | LiDAR | Odometry | Command |
|---|---:|---|---|---|
| Blue (ego) | 11.0 m/s | `/scan` | `/ego_racecar/odom` | `/drive` |
| Orange | 6.2 m/s | `/opp_scan` | `/opp_racecar/odom` | `/opp_drive` |
| Green | 5.0 m/s | `/green_scan` | `/green_racecar/odom` | `/green_drive` |
| Purple | 4.0 m/s | `/purple_scan` | `/purple_racecar/odom` | `/purple_drive` |

The three opponents start ahead of the blue car. The blue driver waits ten seconds after detecting opponent motion. Each driver inherits the obstacle avoidance and straight-line passing controller, receives its own LiDAR and reads the other three odometry topics. Drivers use the tightest applicable following-speed limit. On the designated straight a faster car can pass on the left while a yielding car keeps right. Each confirmed pass logs both vehicle names. Each car closes its lap timer after ten laps and continues circulating until the last car finishes. All four then stop together so the finish straight stays open. The speed limits and grid positions are in [four_car/grid.py](four_car/grid.py). The four-car bridge loads the bundled obstacle map directly. It advances the shared simulation clock in 52 ms control intervals after receiving one command per car for that sensor snapshot. With several cars in view, a nearby opponent can hide a wall from the LiDAR. Outside the active passing lane the driver bounds its steering against a clear lap recorded on this same obstacle map. The reference points in `four_car/obstacle_lap.csv` are spaced about 0.25 m apart and were resampled from the single-car Part 2 odometry. Outside the passing lane, the driver also uses the recorded speeds over the next five metres to slow down before tighter bends. The LiDAR continues to select free space, check the passing lane and limit speed.

At the first hairpin, the drivers leave the passing lane early and estimate the gap to a leading car along the recorded racing line. In the four-car simulation trial, all four completed ten laps without a collision.

## Recorded ROS 2 topics

[Download the obstacle and overtaking recordings, with full LiDAR, odometry and Ackermann command CSVs](../telemetry/README.md)

## Simulation results

Both trials were run at control intervals of 52, 56, and 60 ms. Each static run completed ten laps without a collision. In all three overtaking runs, both cars completed ten laps without a collision. The table measures the first completed pass from the start of the simulation. The lateral separation is the distance between the car centers when they were alongside each other. [Recorded lap times](evidence/lap_times.csv)

| Control interval | Opponent travel before ego release | First pass complete | Lateral separation |
|---:|---:|---:|---:|
| 52 ms | 35.0 m | 103.84 s | 1.05 m |
| 56 ms | 34.8 m | 103.54 s | 1.09 m |
| 60 ms | 35.0 m | 104.34 s | 0.96 m |

Across 27 complete passes of the long static obstacle, average speed increased from **5.07 to 6.31 m/s** compared with the preceding controller version. The average speed drop alongside the obstacle fell from **1.29 to 0.07 m/s**.

## Demonstration video

[Watch the project walkthrough on YouTube](https://youtu.be/vv-1X6D4jXk)
1 https://youtu.be/fXWoBQm5V1E?si=5XtC0B-UVdTxQJyQ

2 https://youtu.be/N1ukOFbYft4

The short replay shows the staggered start and the first overtake in the 52 ms run. It was reconstructed from the recorded odometry of both cars. [View or download the overtaking replay](evidence/overtaking_replay.mp4)

## ROS 2 interfaces

| Data | Ego topic | Opponent topic | Message |
|---|---|---|---|
| LiDAR | `/scan` | `/opp_scan` | `sensor_msgs/msg/LaserScan` |
| Own pose and velocity | `/ego_racecar/odom` | `/opp_racecar/odom` | `nav_msgs/msg/Odometry` |
| Other vehicle's odometry | `/ego_racecar/opp_odom` | `/opp_racecar/opp_odom` | `nav_msgs/msg/Odometry` |
| Steering and speed commands | `/drive` | `/opp_drive` | `ackermann_msgs/msg/AckermannDriveStamped` |

## Project files

RECORDED DATA:
https://drive.google.com/drive/folders/1RZr1jkXUfDBQ7miOCK1_WkgfdEOSVhP5?usp=sharing
| Directory | Contents |
|---|---|
| [controllers](controllers/) | Single-car obstacle avoidance and the two-car overtaking extension |
| [maps](maps/) | Zandvoort obstacle image, resolution, and world origin |
| [config](config/) | Bridge settings and two-car starting grid |
| [launch](launch/) | Controller-only launch, standalone race launch, and RViz view |
| [scripts](scripts/) | Scenario selector for the standard simulator launcher |
| [evidence](evidence/) | Lap times, straight-line performance plot, and overtaking replay |
