# F1TENTH ROS 2 telemetry

## Full Part 2 race recordings

The [full race folder on Google Drive](https://drive.google.com/drive/folders/1RZr1jkXUfDBQ7miOCK1_WkgfdEOSVhP5) is organized by recording timestamp. The [CSV export folder](https://drive.google.com/drive/folders/1fs_EiedMsiQQyEUMedMHqfKVmj4ZIbpP) uses the same names. The table reports the message counts from the original bags.

| Run | Recording folder | Duration | Messages |
|---|---|---:|---:|
| Single car with static obstacles | `obstaculos_20261126_134633` | 14 min 32.56 s | 456,618 |
| Two-car overtaking | `rebase_20261126_151443` | 22 min 10.64 s | 1,568,036 |

The full-run CSV files are separated by vehicle and topic. In each run, `ego_odom.csv` contains position and linear and angular velocities, `ego_scan.csv` contains all LiDAR ranges, and `ego_drive.csv` contains Ackermann commands. The overtaking run also has three corresponding `opponent_*.csv` files.

## Short recordings for Parts 1 and 2

Each ZIP contains a ROS 2 Jazzy bag in MCAP format (`rosbag/metadata.yaml` and `rosbag/rosbag_0.mcap`) and three CSV tables exported from that bag. Extract the ZIP before opening the CSVs or replaying the bag.

| Trial | Vehicles | Recorded time | ROS messages | Download |
|---|---:|---:|---:|---|
| Part 1 · Zandvoort time trial | 1 | 76.180 s | 4,398 | [Repository ZIP](part1_time_trial.zip) · [Google Drive](https://drive.google.com/file/d/1ndfuyWN-TTm7zi6y8uuEYSNAkKHUb1HA/view?usp=drivesdk) |
| Part 2 · Static obstacles | 1 | 81.224 s | 4,689 | [Repository ZIP](part2_obstacles.zip) · [Google Drive](https://drive.google.com/file/d/1YuuI0GWtnf674qOxVNlppVMf8unEhjvc/view?usp=drivesdk) |
| Part 2 · Cooperative overtake | 2 | 103.896 s | 11,994 | [Repository ZIP](part2_overtaking.zip) · [Google Drive](https://drive.google.com/file/d/103i1ExB6jgmKnu9HgvX6N2AHLLEb17ar/view?usp=drivesdk) |

The two single-car recordings run from the starting grid through the first completed lap. The overtaking recording includes the staggered start, a completed lap for each car and the first confirmed pass. These are new headless simulation runs with the repository controllers and maps. The simulator advanced in 10 ms physics steps, and sensor publication and control ran every 52 ms of simulation time. A ROS 2 subscriber recorded the published messages at each step. Times refer to this simulation clock.

## CSV columns

| File | Topics | Measurements |
|---|---|---|
| `csv/scan.csv` | `/scan`, `/opp_scan` | All 1,080 LiDAR ranges per scan in metres, beam count, scan angles and range limits. Beam `i` has angle `angle_min_rad + i * angle_increment_rad`. |
| `csv/odom.csv` | `/ego_racecar/odom`, `/opp_racecar/odom` | Position in metres, orientation quaternion, derived yaw in radians, three linear velocity components in m/s and three angular velocity components in rad/s. On this planar track, `angular_z_rad_s` is the reported yaw rate. |
| `csv/drive.csv` | `/drive`, `/opp_drive` | Ackermann speed and steering commands, commanded steering rate, acceleration and jerk. Use odometry for the resulting motion. |

Opponent topics appear only in the overtaking trial. Each row corresponds to one original message and includes the vehicle, topic, frame ID, bag and header timestamps in nanoseconds, and time since capture start in seconds. Filter by `vehicle` to inspect either car. The export was checked against the bag for message counts, positions, velocities, steering, speed commands and every LiDAR range.

## Inspect or replay a recording

From the extracted trial directory, in a ROS 2 Jazzy environment with the project message types installed:

```bash
ros2 bag info rosbag
ros2 bag play rosbag
```
