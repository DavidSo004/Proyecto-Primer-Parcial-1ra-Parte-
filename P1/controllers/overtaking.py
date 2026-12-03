#!/usr/bin/env python3
"""Cooperative overtaking on the Zandvoort finish straight using two reactive controllers."""
import math
import sys

import numpy as np
import rclpy
from rclpy.utilities import remove_ros_args
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor

from obstacle_avoidance import ReactiveFollowGap


HEADING = 1.19
FORWARD = (math.cos(HEADING), math.sin(HEADING))


def straight_coordinates(x, y):
    c, s = FORWARD
    return c*x+s*y, -s*x+c*y


class TrafficCar(ReactiveFollowGap):
    FINISH_HALF_WIDTH = 1.2

    def __init__(self, role, *, subscribe_peer=True, odom_topic='/ego_racecar/odom', opponent_limit=4.0):
        super().__init__(odom_topic=odom_topic)
        self.side = 1 if role == 'ego' else -1
        self.pose = None
        self.waiting_for_start = role == 'ego'
        self.release_time = None
        self.peer = None
        self.hold_lane = False
        self.was_behind = False
        self.was_alongside = False
        self.passes = 0
        if subscribe_peer:
            self.create_subscription(Odometry, '/ego_racecar/opp_odom', self.peer_callback, 10)
        self.lane_steer = None
        if role == 'opponent':
            cap = self.declare_parameter('opponent_speed', opponent_limit,
                                         ParameterDescriptor(dynamic_typing=True)).value
            self.speed_straight = float(cap)
            if not 0.0 < self.speed_straight < 11.0:
                raise ValueError('Opponent speed must be greater than 0 and less than 11 m/s')
        self.get_logger().info(f'Overtaking trial | {role} | speed limit {self.speed_straight:.1f} m/s')

    def peer_callback(self, msg):
        p = msg.pose.pose.position
        now = self.control_time()
        speed = msg.twist.twist.linear.x
        self.peer = (*straight_coordinates(p.x, p.y), speed, now)
        if self.waiting_for_start and self.release_time is None and speed > 0.01:
            self.release_time = now + 10.0
            self.get_logger().info('Opponent moving | ego starts in 10 seconds')

    def request_lane(self, along, across, now):
        # Hold the finishing lane so the other vehicle can complete its race.
        if len(self.lap_times) == self.MAX_LAPS-1 and along < 8:
            self.hold_lane = True
        if self.peer is None or now-self.peer[3] > 0.3:
            return self.hold_lane
        other, offset, speed, _ = self.peer
        lead = along-other
        if abs(offset) < 1.5 and -30 < other < 30 and abs(lead) < 14:
            self.hold_lane = True
            if self.side == 1 and speed > 0.5:
                if lead < -1.5:
                    self.was_behind = True
                    self.was_alongside = False
                if self.was_behind and abs(lead) < 0.8 and abs(across-offset) > 0.5:
                    self.was_alongside = True
                if self.was_alongside and lead > 1.5:
                    self.passes += 1
                    self.get_logger().info(f'PASS {self.passes} COMPLETE | lead {lead:.2f} m')
                    self.was_behind = self.was_alongside = False
        return self.hold_lane

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.pose = (p.x, p.y, yaw, self.control_time())
        if self.waiting_for_start:
            if self.release_time is None or self.control_time() < self.release_time:
                return
            self.waiting_for_start = False
            self.get_logger().info('EGO START | ten-second head start complete')
        super().odom_callback(msg)

    def lane_target(self, scan, now):
        if self.pose is None or now-self.pose[3] > 0.30 or not scan.ranges or scan.angle_increment <= 0:
            return None
        x, y, yaw, _ = self.pose
        # Straight axis relative to the Zandvoort map start at (0, 0).
        along, across = straight_coordinates(x, y)
        if not 2.5 < along < 27 or abs(across) > 1.45 or math.cos(yaw-HEADING) < 0.95:
            self.hold_lane = self.was_behind = self.was_alongside = False
            return None
        if not self.request_lane(along, across, now):
            return None
        entry = self.smoothstep((along-2.5)/4.5)
        exit_weight = self.smoothstep((27-along)/9)
        clearance = 1.05 - 0.55*min(entry, exit_weight)
        angles = scan.angle_min + np.arange(len(scan.ranges))*scan.angle_increment
        ranges = np.clip(np.nan_to_num(np.asarray(scan.ranges), nan=0.0,
                                       posinf=self.lidar_max, neginf=0.0), 0.0, self.lidar_max)
        valid = np.isfinite(ranges) & (ranges > 0.05) & (ranges < self.lidar_max)
        x = ranges[valid]*np.cos(angles[valid])
        y = ranges[valid]*np.sin(angles[valid])
        tangent = math.tan(HEADING-yaw)
        lateral = self.side*(y-tangent*x)
        wall = (x > 0.30) & (x < 5) & (lateral > 0.28) & (lateral < 2.0)
        if np.count_nonzero(wall) < 10:
            return None
        distance = np.percentile(lateral[wall], 75)
        wall &= abs(lateral-distance) < 0.10
        if np.count_nonzero(wall) < 8 or np.ptp(x[wall]) < 1.5:
            return None
        slope, intercept = np.polyfit(x[wall], y[wall], 1)
        lead = 3.1
        aim = math.atan2(slope*lead+intercept-self.side*clearance, lead)
        fan = abs(angles-aim) < math.atan2(self.wall_margin, lead)
        if not np.any(fan) or not np.all(ranges[fan]*np.cos(angles[fan]) > lead):
            return None
        return (math.atan2(2*self.wheelbase*math.sin(aim), lead),
                self.sector(np.minimum(ranges, self.lidar_max), angles, aim, math.radians(3)))

    def scan_callback(self, data):
        now = self.control_time()
        if self.waiting_for_start:
            self.last_scan = now
            self.drive(0.0, 0.0)
            return
        if not self.finished and self.last_time is not None and now-self.last_time < 0.05:
            self.last_scan = now
            return
        if not self.finished:
            self.lane_steer = self.lane_target(data, now)
            self.steer_before_scan = self.prev_steer
        super().scan_callback(data)

    def following_limit(self):
        """Keep a following distance when both cars share a passage."""
        if self.pose is None or self.peer is None or self.control_time()-self.peer[3] > 0.3:
            return math.inf
        x, y, yaw, _ = self.pose
        along, across = straight_coordinates(x, y)
        other, offset, speed, _ = self.peer
        ds, dl = other-along, offset-across
        c, s = math.cos(yaw-HEADING), math.sin(yaw-HEADING)
        front, lateral = c*ds+s*dl, -s*ds+c*dl
        if not 0 < front < 11 or abs(lateral) > min(2.2, 1.0+0.16*front):
            return math.inf
        if self.hold_lane and self.lane_steer is not None and 2.5 < other < 29 and abs(dl) > 0.60:
            return math.inf
        return max(0.0, speed + 0.85*(front-4.5))

    def safe_speed(self, steer, front, path, dt, front_safety, front_preview):
        in_lane = self.lane_steer is not None
        if in_lane:
            target, path = self.lane_steer
            self.lane_command = float(np.clip(target, self.steer_before_scan-2*dt, self.steer_before_scan+2*dt))
            steer = self.lane_command
        speed, reason = super().safe_speed(steer, front, path, dt, front_safety, front_preview)
        if in_lane:
            speed = min(speed, 7.0)
            reason = f'PASSING LANE | applied steering {math.degrees(steer):+.1f}° | {reason}'
        limit = self.following_limit()
        if limit < speed:
            speed, reason = limit, 'FOLLOWING DISTANCE'
        self.prev_speed = speed
        return speed, reason

    def drive(self, steer, speed):
        if speed > 0 and self.lane_steer is not None:
            steer = self.prev_steer = self.lane_command
        super().drive(steer, speed)


def main():
    args = remove_ros_args(sys.argv)
    if len(args) != 2 or args[1] not in ('ego', 'opponent'):
        raise SystemExit('Select the ego or opponent role.')
    rclpy.init()
    node = TrafficCar(args[1])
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
