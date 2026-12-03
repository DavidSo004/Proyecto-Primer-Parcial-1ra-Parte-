#!/usr/bin/env python3
"""Follow the Gap controller with early obstacle avoidance and a ten-lap timer for ROS 2 Jazzy."""

import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped


class ReactiveFollowGap(Node):
    MAX_LAPS = 10
    FINISH_HALF_WIDTH = 3.0    # Meters on either side of the start point.
    MIN_LAP_DISTANCE = 50.0   # Reject short loops near the start line.
    MIN_LAP_TIME = 8.0

    def __init__(self, *, odom_topic='/ego_racecar/odom'):
        super().__init__('reactive_node')
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.create_subscription(Odometry, odom_topic, self.odom_callback, 10)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.create_timer(0.1, self.watchdog)

        self.fov, self.lidar_max = math.radians(85), 28.0
        self.wall_margin, self.min_gap_dist = 0.30, 1.35
        self.wheelbase, self.max_steer = 0.33, 0.4189
        self.speed_straight, self.max_lateral_accel = 11.0, 3.6
        self.braking_decel, self.max_accel = 4.0, 3.2
        self.prev_target = self.prev_steer = self.prev_speed = 0.0
        self.last_time, self.last_scan = None, self.control_time()

        # Continue a pass only while the current scan confirms the opening.
        # Store the side and longitudinal range from the last accepted scan.
        self.passage_speed = None
        self.passage_side = None
        self.pass_clearance = None
        self.near_edge = None
        self.avoidance_active = False
        self.last_avoidance_log = 0.0

        # Anchor the finish line to the first position and heading.
        self.start_pose = self.last_pose = self.last_line = None
        self.lap_start = self.race_start = self.last_odom_time = None
        self.lap_distance, self.armed = 0.0, False
        self.lap_times, self.finished = [], False
        self.get_logger().info('Follow the Gap | wall-relative straight-line guidance | ten-lap timer enabled')

    @staticmethod
    def control_time():
        return time.monotonic()

    def command_stamp(self):
        return self.get_clock().now().to_msg()

    def drive(self, steer, speed):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.command_stamp()
        msg.drive.steering_angle = float(steer)
        msg.drive.speed = float(speed)
        self.drive_pub.publish(msg)

    def stop(self, reason):
        if self.pass_clearance is not None:
            self.get_logger().info(f'STRAIGHT PASS ENDED | {reason}')
        self.passage_speed = None
        self.passage_side = None
        self.pass_clearance = None
        self.near_edge = None
        if self.avoidance_active:
            self.get_logger().info(f'AVOIDANCE ENDED | {reason}')
            self.avoidance_active = False
        self.prev_speed = self.prev_steer = 0.0
        self.drive(0.0, 0.0)
        self.get_logger().warn(reason, throttle_duration_sec=1.0)

    def watchdog(self):
        if not self.finished and self.prev_speed > 0 and self.control_time() - self.last_scan > 0.5:
            self.stop('No recent LiDAR scan')

    # RACE TIMER
    @staticmethod
    def format_time(seconds):
        centiseconds = max(0, round(seconds * 100))
        minutes, remainder = divmod(centiseconds, 6000)
        secs, hundredths = divmod(remainder, 100)
        return f'{minutes:02d}:{secs:02d}.{hundredths:02d}'

    def finish_race(self):
        self.finished = True
        self.stop('10 LAPS COMPLETED')

    # LAP COUNTER
    def odom_callback(self, msg):
        if len(self.lap_times) >= self.MAX_LAPS or self.finished:
            return

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        x, y = p.x, p.y

        yaw = math.atan2(
            2 * (q.w*q.z + q.x*q.y),
            1 - 2 * (q.y*q.y + q.z*q.z)
        )

        stamp = (
            msg.header.stamp.sec
            + msg.header.stamp.nanosec * 1e-9
        )

        now = stamp

        # Initialize the timer and finish line.
        if self.start_pose is None:
            self.start_pose = (
                x, y, math.cos(yaw), math.sin(yaw)
            )

            self.last_pose = (x, y)
            self.last_line = (0.0, 0.0)

            self.lap_start = now
            self.race_start = now
            self.last_odom_time = now

            self.get_logger().info(
                'TIMER STARTED | Lap 01/10'
            )
            return

        x0, y0, c, s = self.start_pose

        longitudinal = (x-x0)*c + (y-y0)*s
        lateral = -(x-x0)*s + (y-y0)*c

        prev_long, prev_lat = self.last_line

        step = math.hypot(
            x-self.last_pose[0],
            y-self.last_pose[1]
        )

        # Check for a completed lap.
        if step < 5.0 and now >= self.last_odom_time:

            self.lap_distance += step

            if math.hypot(x-x0, y-y0) > 12.0:
                self.armed = True

            crossed = prev_long < 0 <= longitudinal

            aligned = (
                c*math.cos(yaw) + s*math.sin(yaw) > 0.5
            )

            if crossed and self.armed and aligned:

                fraction = (
                    -prev_long / (longitudinal-prev_long)
                )

                crossing_lat = (
                    prev_lat
                    + fraction*(lateral-prev_lat)
                )

                crossing_time = (
                    self.last_odom_time
                    + fraction*(now-self.last_odom_time)
                )

                duration = crossing_time - self.lap_start

                if (
                    abs(crossing_lat) <= self.FINISH_HALF_WIDTH
                    and self.lap_distance >= self.MIN_LAP_DISTANCE
                    and duration >= self.MIN_LAP_TIME
                ):

                    self.lap_times.append(duration)

                    n = len(self.lap_times)
                    best = min(self.lap_times)

                    total = crossing_time - self.race_start

                    # Report the completed lap.
                    self.get_logger().info(
                        f'LAP {n:02d}/{self.MAX_LAPS} COMPLETE | '
                        f'Time: {self.format_time(duration)} | '
                        f'Total: {self.format_time(total)} | '
                        f'Best: {self.format_time(best)}'
                    )

                    # Restart the lap timer.
                    self.lap_start = crossing_time
                    self.lap_distance = 0.0
                    self.armed = False

                    # Complete the scored race after ten laps.
                    if n == self.MAX_LAPS:

                        best_lap = (
                            self.lap_times.index(best) + 1
                        )

                        self.finish_race()

                        self.get_logger().info(
                            '========== FINAL RESULTS =========='
                        )

                        for i, lap_time in enumerate(
                            self.lap_times, start=1
                        ):

                            marker = (
                                ' <-- FASTEST'
                                if i == best_lap else ''
                            )

                            self.get_logger().info(
                                f'Lap {i:02d}: '
                                f'{self.format_time(lap_time)}'
                                f'{marker}'
                            )

                        self.get_logger().info(
                            f'BEST LAP: #{best_lap} | '
                            f'{self.format_time(best)}'
                        )

                        self.get_logger().info(
                            f'TOTAL TIME: '
                            f'{self.format_time(total)}'
                        )

        # Display the running timer.
        if len(self.lap_times) < self.MAX_LAPS and now >= self.lap_start:

            current_lap = len(self.lap_times) + 1

            elapsed_lap = now - self.lap_start
            elapsed_total = now - self.race_start

            self.get_logger().info(
                f'TIMER | '
                f'Lap {current_lap:02d}/{self.MAX_LAPS} | '
                f'Current lap: {self.format_time(elapsed_lap)} | '
                f'Total time: {self.format_time(elapsed_total)}',
                throttle_duration_sec=1.0
            )

        self.last_pose = (x, y)
        self.last_line = (longitudinal, lateral)
        self.last_odom_time = now

    # LIDAR PROCESSING
    @staticmethod
    def sector(r, angles, center, width):
        samples = r[np.abs(angles-center) <= width]
        return float(np.percentile(samples, 20)) if samples.size else 0.0

    def prepare_scan(self, ranges):
        r = np.clip(np.nan_to_num(np.asarray(ranges, dtype=float),
                      nan=0.0, posinf=self.lidar_max, neginf=0.0), 0, self.lidar_max)
        if r.size >= 5:
            window = np.lib.stride_tricks.sliding_window_view(np.pad(r, 2, mode='edge'), 5)
            r = np.minimum(r, np.median(window, axis=1))
        return r

    def widen_obstacles(self, r, angles, step):
        safe = r.copy()
        for i in np.flatnonzero(np.abs(np.diff(r)) > 0.55):
            near = min(r[i], r[i+1])
            if not 0.07 < near < 6.0:
                continue
            n = math.ceil(math.atan2(self.wall_margin, near) / step)
            if r[i] < r[i+1]:
                safe[i+1:i+n+1] = np.minimum(safe[i+1:i+n+1], near)
            else:
                lo = max(0, i-n+1)
                safe[lo:i+1] = np.minimum(safe[lo:i+1], near)

        candidates = np.flatnonzero((np.abs(angles) < math.radians(75)) & (r > 0.05))
        if candidates.size:
            i = candidates[np.argmin(r[candidates])]
            if r[i] < 2.5:
                n = math.ceil(math.atan2(0.28, r[i]) / step)
                safe[max(0, i-n):min(len(safe), i+n+1)] = 0.0
        return safe

    def find_gap(self, safe, angles, front):
        changes = np.diff(np.pad((safe > self.min_gap_dist).astype(np.int8), (1, 1)))
        starts, ends = np.flatnonzero(changes == 1), np.flatnonzero(changes == -1)-1
        gaps = [(a, b) for a, b in zip(starts, ends)
                if angles[b]-angles[a] >= math.radians(10)]
        if not gaps:
            return None
        if front > 6.0:
            forward = [g for g in gaps if angles[g[0]] <= 0 <= angles[g[1]]]
            if forward:
                return forward[0]
        return max(gaps, key=lambda g:
                   angles[g[1]]-angles[g[0]]
                   + (0.25 if angles[g[0]] <= self.prev_target <= angles[g[1]] else 0)
                   - 0.15*abs((angles[g[0]]+angles[g[1]])/2))

    @staticmethod
    def corridor_center(r, angles, lookahead):
        x, y = r*np.cos(angles), r*np.sin(angles)
        valid = (r > 0.4) & (r < 14.8) & (x > 0.8) & (x < 4.5)
        walls = []
        for mask in (valid & (y > 0.35), valid & (y < -0.35)):
            xx, yy = x[mask], y[mask]
            if len(xx) < 12 or np.ptp(xx) < 0.7:
                return None
            slope, intercept = np.polyfit(xx, yy, 1)
            if np.median(np.abs(yy-slope*xx-intercept)) > 0.18:
                return None
            walls.append((slope, slope*lookahead+intercept))
        (ml, yl), (mr, yr) = walls
        if abs(ml-mr) > 0.20 or yl < 0.4 or yr > -0.4:
            return None
        return float(np.clip((yl+yr)/2, -1.25, 1.25))

    def select_target(self, gap, angles, front, r, lookahead):
        a, b = angles[gap[0]], angles[gap[1]]
        straight = front > 7.0 and a < -math.radians(12) and b > math.radians(12)
        if straight:
            center = self.corridor_center(r, angles, lookahead)
            if center is not None:
                self.prev_target = float(np.clip(math.atan2(center, lookahead), a, b))
                return self.prev_target, True
        previous = float(np.clip(self.prev_target, a, b))
        alpha = 0.45 if straight else 0.85
        target = float(np.clip(previous+alpha*((a+b)/2-previous), a, b))
        self.prev_target = 0.0 if straight and abs(target) < math.radians(1.5) else target
        return self.prev_target, straight

    def obstacle_target(self, r, angles, gap, target):
        """Aim early for the center of a narrowing beside a visible free wall."""
        x, y = r*np.cos(angles), r*np.sin(angles)
        ahead = (x > 0.4) & (x < 13.0) & (r < self.lidar_max-0.1)
        choices = []
        track_width = 2.1  # Typical measured track width on the Zandvoort straight.
        # Mark the near return at each depth jump. This is the visible edge
        # of a surface that occludes the background in this scan.
        jumps = np.diff(r)
        silhouette = np.zeros(r.shape, dtype=bool)
        silhouette[:-1] |= jumps > 0.55
        silhouette[1:] |= jumps < -0.55
        for side in (-1, 1):
            near = ahead & (x < 2.8) & (side*y > 0.15)
            if np.count_nonzero(near) < 10 or np.ptp(x[near]) < 1.2:
                continue
            slope, intercept = np.polyfit(x[near], y[near], 1)
            offset = -side*(y-slope*x-intercept)
            if abs(slope) > 0.35 or np.percentile(abs(offset[near]), 80) > 0.09:
                continue
            wall_x = x[ahead & (abs(offset)<0.10)]
            if len(wall_x) < 4 or max(wall_x) < 5.0:
                continue
            obstacle = (ahead & (x > 1.0) & (x < max(wall_x))
                        & (offset > 2*self.wall_margin) & (offset < 0.70*track_width))
            # Require returns from the free wall beside the narrowing.
            # A distant wall in a different part of the bend cannot confirm the passage.
            support = np.sort(wall_x)
            idx = np.searchsorted(support, x)
            nearest = np.minimum(abs(x-support[np.maximum(idx-1, 0)]),
                                 abs(x-support[np.minimum(idx, len(support)-1)]))
            obstacle &= nearest < 0.6
            if np.count_nonzero(obstacle) < 4:
                continue
            if not np.any(obstacle & silhouette):
                continue
            distance = float(np.min(x[obstacle]))
            local = obstacle & (x < distance+4.0)
            if np.count_nonzero(local) < 3:
                continue
            width = float(np.percentile(offset[local], 15))
            lead = max(2.5, 0.50*distance)
            # Keep an extra 8 cm next to the obstacle.
            wall_clearance = max(self.wall_margin, width/2 - 0.08)
            center = slope*lead+intercept-side*wall_clearance
            aim = math.atan2(center, lead)
            # Check a vehicle-width fan out to the guidance point.
            mask = abs(angles-aim) < math.atan2(0.16, lead)
            if not np.any(mask) or np.min(x[mask]) < lead:
                continue
            choices.append((float(max(wall_x)), aim, distance, side))
        if choices:
            _, aim, distance, side = max(choices)
            if not self.avoidance_active:
                aim = target + float(np.clip(aim-target, -math.radians(6), math.radians(6)))
            return float(np.clip(aim,angles[gap[0]],angles[gap[1]])), distance, side
        return target, math.inf, None

    def recessed_wall_pass(self, r, angles, gap, nominal):
        """Detect a protrusion by measuring the wall immediately before its edge."""
        x, y = r*np.cos(angles), r*np.sin(angles)
        jumps = np.diff(r)
        choices = []
        for j in np.flatnonzero(abs(jumps) > 0.75):
            side = 1 if jumps[j] > 0 else -1
            edge = j if side == 1 else j+1
            at = x[edge]
            continuing = (self.near_edge is not None and side == self.near_edge[0]
                          and abs(at-self.near_edge[1]) < 1.5 and at < 5.0)
            if not 0.8 < at < 12.0 or (not continuing and not gap[0] <= edge <= gap[1]):
                continue
            # Require at least one meter of the wall on the opposite side
            # from which the obstacle protrudes.
            wall = np.arange(edge-side, len(r) if side < 0 else -1, -side)
            wall = wall[(x[wall] > max(0.5, at-5.0)) & (x[wall] < at-1.7)]
            if not continuing:
                if wall.size < 6 or np.ptp(x[wall]) < 1.0:
                    continue
                slope, intercept = np.polyfit(x[wall], y[wall], 1)
                if abs(slope) > 0.40 or np.percentile(abs(y[wall]-slope*x[wall]-intercept), 80) > 0.08:
                    continue
                if self.near_edge is None:
                    # Start this maneuver only if the wall direction changes
                    # between the vehicle and the protruding edge.
                    near = (x > 0.4) & (x < 2.8) & (side*y < -0.15)
                    if np.count_nonzero(near) < 10 or np.ptp(x[near]) < 1.2:
                        continue
                    close_slope, _ = np.polyfit(x[near], y[near], 1)
                    if -side*(math.atan(slope)-math.atan(close_slope)) < math.radians(2.5):
                        continue
                inset = side*(y[edge]-slope*at-intercept)
                if not 0.35 < inset < 1.35:
                    continue

            # Measure the adjacent opening beyond the protruding edge.
            bound = gap[1] if side == 1 else gap[0]
            rays = np.arange(edge+side, bound+side, side)
            blocked = np.flatnonzero(x[rays] <= at+0.55)
            if blocked.size:
                rays = rays[:blocked[0]]
            if rays.size < 3:
                continue
            width = at*abs(math.tan(angles[rays[-1]])-math.tan(angles[edge]))
            if not 2*self.wall_margin < width < 2.0:
                continue
            offset = min(width/2 + 0.09, width-self.wall_margin)
            if continuing:
                lead = at
                center = y[edge]+side*offset
            else:
                lead = max(2.5, at*0.50)
                center = slope*lead + intercept + side*(inset + offset)
            aim = math.atan2(center, lead)
            if not angles[gap[0]] <= aim <= angles[gap[1]]:
                continue
            footprint = abs(angles-aim) < math.atan2(0.16, lead)
            if not np.any(footprint) or np.min(x[footprint]) <= lead:
                continue
            choices.append((at, aim, side, max(2.5, lead)))
        if not choices:
            return None
        distance, aim, side, lookahead = min(choices)
        if not self.avoidance_active:
            aim = nominal + float(np.clip(aim-nominal, -math.radians(6), math.radians(6)))
        return aim, distance, side, lookahead

    def follow_passage(self, r, angles, gap, side, dt):
        """Track the free wall until the vehicle clears a long obstacle on a straight."""
        x, y = r*np.cos(angles), r*np.sin(angles)
        hits = (r > 0.05) & (r < self.lidar_max-0.1)
        near = hits & (x > 0.25) & (x < 2.8) & (side*y > 0.15)
        if np.count_nonzero(near) < 10 or np.ptp(x[near]) < 1.5:
            return None
        slope, intercept = np.polyfit(x[near], y[near], 1)
        offset = -side*(y-slope*x-intercept)
        if abs(slope) > 0.20 or np.percentile(abs(offset[near]), 85) > 0.08:
            return None
        # Extrapolating a fit based only on nearby points amplifies noise.
        # Use widely separated returns to estimate the wall direction and
        # confirm that the intermediate section agrees.
        far = hits & (x > 7) & (x < 12) & (abs(offset) < 0.36)
        if np.count_nonzero(far) < 2:
            return None
        slope = float(np.median((y[far]-intercept)/x[far]))
        offset = -side*(y-slope*x-intercept)
        aligned = hits & (abs(offset) < 0.10)
        if not all(np.any(aligned & (x > a) & (x < b)) for a, b in ((3, 5), (5, 7), (7, 12))):
            return None
        aligned &= (x > 0.25) & (x < 12)
        slope, intercept = np.polyfit(x[aligned], y[aligned], 1)
        offset = -side*(y-slope*x-intercept)
        opposite = hits & (x > 0.1) & (x < 11.0) & (offset > 2*self.wall_margin) & (offset < 2.35)
        nearby = opposite & (x < 3.5)
        if np.count_nonzero(nearby) < 8 or np.ptp(x[nearby]) < 0.75:
            return None
        narrowed = opposite & (offset < 1.62)
        has_obstacle = np.count_nonzero(narrowed) >= 4 and np.ptp(x[narrowed]) > 0.8
        far_wall = hits & (x > 12) & (x < 25) & (abs(offset) < 0.20)
        if not np.any(far_wall & (x > 17)) or not np.any(far_wall & (x < 17)):
            return None
        if self.pass_clearance is None:
            if not has_obstacle:
                return None
            # The obstacle edge must coincide with a LiDAR range discontinuity.
            boundary = np.flatnonzero(abs(np.diff(r)) > 0.55)
            foreground = np.where(r[boundary] <= r[boundary+1], boundary, boundary+1)
            if not np.any(narrowed[foreground]):
                return None
        edge = float(np.min(x[narrowed])) if has_obstacle else 0.0
        width_points = narrowed if has_obstacle else nearby
        width = float(np.percentile(offset[width_points], 12))
        goal = max(self.wall_margin, width/2 - 0.04)
        previous = self.pass_clearance
        if previous is None:
            previous = float(np.clip(side*intercept, self.wall_margin, goal))
        # As the passage widens, shift the reference toward the center at
        # up to 0.38 m/s. Measure the wall again on each scan.
        clearance = min(goal, previous + 0.38*dt)
        if width > 1.95 and abs(clearance-goal) < 0.025 and abs(side*intercept-goal) < 0.09:
            return None
        lead = max(3.0, 0.60*edge)
        aim = math.atan2(slope*lead + intercept-side*clearance, lead)
        fan = abs(angles-aim) < math.atan2(self.wall_margin, lead)
        if not angles[gap[0]] <= aim <= angles[gap[1]] or not np.any(fan) or min(x[fan]) < lead:
            return None
        self.pass_clearance = clearance
        # Increase passing speed as the vehicle aligns with the wall.
        self.passage_speed = float(np.interp(abs(slope), [0.03, 0.18], [6.4, 5.2]))
        return aim, lead

    # SPEED CONTROL
    @staticmethod
    def smoothstep(x):
        x = float(np.clip(x, 0.0, 1.0))
        return x*x*(3-2*x)

    def safe_speed(self, steer, front, path, dt, front_safety, front_preview):
        angle = abs(math.degrees(steer))
        turn = float(np.interp(angle, [0, 5, 14, 24], [self.speed_straight, 7.0, 3.8, 2.0]))
        curvature = abs(math.tan(steer))/self.wheelbase
        lateral = math.sqrt(self.max_lateral_accel/max(curvature, 0.001))
        distance = min(front, path)
        braking = math.sqrt(2*self.braking_decel*max(0.0, distance-0.70))
        base = min(self.speed_straight, turn, lateral, braking)

        factor = self.smoothstep((2.5-angle)/2.0) * self.smoothstep((distance-7.0)/3.0)
        fast = min(self.speed_straight,
                   math.sqrt(4.5**2 + 2*self.braking_decel*max(0.0, distance-1.2)))
        desired = base + factor*max(0.0, fast-base)

        anticipation = math.sqrt(3.5**2 + 2*4.0*max(0.0, front-0.70))
        preview = math.sqrt(4.0**2 + 2*3.0*max(0.0, front_preview-1.2-11.0*0.20))
        before = desired
        desired = min(desired, anticipation, preview)
        if front_safety < 1.1:
            desired = min(desired, 0.6)

        passage_limited = self.passage_speed is not None and desired > self.passage_speed
        if passage_limited:
            desired = self.passage_speed
        previous = self.prev_speed
        cap_active = False
        if self.near_edge is not None:
            # Shape the approach speed around the visible tip of the obstacle.
            distance_left = max(0.0, self.near_edge[1]-2.5)
            comfort = 1.5
            envelope = math.sqrt(4.3**2 + 2*comfort*distance_left)
            limit = max(envelope, previous-comfort*dt)
            cap_active = limit < desired
            desired = min(desired, limit)
        self.prev_speed = float(np.clip(min(desired, previous+self.max_accel*dt),
                                        0.0, self.speed_straight))
        # Identify the active speed limit for diagnostics.
        if front_safety < 1.1 and desired == 0.6:
            reason = 'CLOSE OBSTACLE'
        elif preview < before and preview <= anticipation:
            reason = 'PREVIEW BRAKING (front +/-2 degrees)'
        elif anticipation < before:
            reason = 'FORWARD PREVIEW (front +/-5 degrees)'
        elif before > base:
            reason = 'FAST STRAIGHT' if factor > 0.8 else 'ANTICIPATION'
        else:
            limits = {'STEERING': turn, 'LATERAL': lateral, 'DISTANCE': braking,
                      'MAXIMUM SPEED': self.speed_straight}
            reason = min(limits, key=limits.get)
        if passage_limited:
            reason = 'STRAIGHT PASS'
        if cap_active:
            reason = 'APPROACHING WALL PROTRUSION'
        if previous-self.prev_speed > 0.7:
            self.get_logger().warn(
                f'BRAKING | {previous:.2f} -> {self.prev_speed:.2f} m/s | {reason} | '
                f'front5={front:.2f} m | path_range={path:.2f} m | front2={front_preview:.2f} m')
        return self.prev_speed, reason

    def guidance_point(self, target, lookahead):
        return target, lookahead

    # MAIN CONTROL LOOP
    def scan_callback(self, data):
        if self.finished:
            self.drive(0.0, 0.0)
            return
        now = self.control_time()
        self.last_scan = now
        dt = 0.05 if self.last_time is None else now-self.last_time
        if dt < 0.05:
            return
        self.last_time, dt = now, min(dt, 0.15)
        if not data.ranges or data.angle_increment <= 0:
            self.stop('Invalid LiDAR scan')
            return

        all_angles = data.angle_min + np.arange(len(data.ranges))*data.angle_increment
        selected = np.abs(all_angles) <= self.fov
        if not np.any(selected):
            self.stop('No forward LiDAR readings')
            return
        angles, r = all_angles[selected], self.prepare_scan(np.asarray(data.ranges)[selected])
        front9 = self.sector(r, angles, 0.0, math.radians(9))
        front5 = self.sector(r, angles, 0.0, math.radians(5))
        front2 = self.sector(r, angles, 0.0, math.radians(2))
        if front9 <= 0.50:
            self.stop('Wall too close')
            return

        gap = self.find_gap(self.widen_obstacles(r, angles, data.angle_increment), angles, front9)
        if gap is None:
            self.stop('No sufficiently wide gap')
            return
        lookahead = float(np.clip(0.32*front9, 0.9, 2.5))
        nominal, straight = self.select_target(gap, angles, front9, r, lookahead)
        target, obstacle_distance, pass_side = nominal, math.inf, None
        # Start on a straight. Continuing requires fresh evidence from obstacle_target().
        if front9 > 1.2 and (straight or self.avoidance_active):
            aim, distance, side = self.obstacle_target(r, angles, gap, nominal)
            if side is not None:
                target, obstacle_distance, pass_side = aim, distance, side
                lookahead = max(2.5, 0.50*distance)
        tracking_edge = self.near_edge is not None
        local_pass = None
        if (pass_side is None or tracking_edge) and front9 > 1.2 and (
                tracking_edge or abs(nominal) < math.radians(25)):
            local_pass = self.recessed_wall_pass(r, angles, gap, nominal)
        if local_pass is None:
            self.near_edge = None
        else:
            target, obstacle_distance, pass_side, lookahead = local_pass
            self.near_edge = (pass_side, obstacle_distance)
        was_passing = self.pass_clearance is not None
        self.passage_speed = None
        side = self.passage_side if was_passing else pass_side
        passage = None
        if front9 > 2.5:
            candidates = (-1, 1) if straight else ()
            if side is not None:
                candidates = (side,)
            for side in candidates:
                passage = self.follow_passage(r, angles, gap, side, dt)
                if passage is not None:
                    break
        if passage is None:
            if was_passing:
                self.get_logger().info('STRAIGHT PASS ENDED | resuming gap guidance')
            self.pass_clearance = None
            self.passage_side = None
        else:
            if not was_passing:
                direction = 'left' if side == 1 else 'right'
                self.get_logger().info(f'STRAIGHT PASS STARTED | free wall on the {direction}')
            self.near_edge = None
            target, lookahead = passage
            self.passage_side = side
        target, lookahead = self.guidance_point(target, lookahead)
        desired_steer = np.clip(math.atan2(2*self.wheelbase*math.sin(target), lookahead),
                                -self.max_steer, self.max_steer)
        steer = float(np.clip(desired_steer, self.prev_steer-3*dt, self.prev_steer+3*dt))
        self.prev_steer = steer
        path = self.sector(r, angles, target, math.radians(5))
        speed, reason = self.safe_speed(steer, front5, path, dt, front9, front2)
        self.drive(steer, speed)
        active = math.isfinite(obstacle_distance)
        if active and (not self.avoidance_active or now-self.last_avoidance_log >= 0.25):
            event = 'STARTED' if not self.avoidance_active else 'ACTIVE'
            side = 'left' if (self.passage_side if passage else pass_side) == 1 else 'right'
            self.get_logger().info(
                f'AVOIDANCE {event} | longitudinal distance={obstacle_distance:.2f} m | pass on the {side} | '
                f'V8={math.degrees(nominal):+.1f}° | target={math.degrees(target):+.1f}° | '
                f'steering={math.degrees(steer):+.1f}° | speed command={speed:.2f} m/s | '
                f'front5={front5:.1f} m | front2={front2:.1f} m | path_range={path:.1f} m | {reason}')
            self.last_avoidance_log = now
        elif not active and self.avoidance_active:
            guide = 'continuing straight pass' if passage else 'resuming nominal target'
            self.get_logger().info(f'AVOIDANCE ENDED | {guide}')
        self.avoidance_active = active
        self.get_logger().info(
            f'{"STRAIGHT" if straight else "CURVE"} | Dir: {math.degrees(steer):+.1f}° | '
            f'Forward range: {front9:.1f} m | V: {speed:.1f} m/s | {reason} | '
            f'Laps: {len(self.lap_times)}/{self.MAX_LAPS}',
            throttle_duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = ReactiveFollowGap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.drive(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
