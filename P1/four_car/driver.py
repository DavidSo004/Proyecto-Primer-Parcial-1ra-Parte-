"""Reactive four-car traffic on the shared Zandvoort circuit."""
import math
import sys
from functools import partial

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.utilities import remove_ros_args
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Bool, Float64MultiArray

from grid import GRID, PROJECT
from builtin_interfaces.msg import Time
sys.path.insert(0, str(PROJECT / 'controllers'))
from overtaking import TrafficCar, straight_coordinates, HEADING


# The bundled lap is sampled every 0.25 m. These samples span the first
# hairpin, from the end of the passing straight to the outgoing straight.
FIRST_BEND = slice(72, 145)
LANE_END = 29.5


class GridDriver(TrafficCar):
    def __init__(self, car):
        self.stamp = Time()
        self.step_ns = -1
        self.latest_odom = {}
        self.latest_scan = None
        super().__init__('ego' if car == GRID[0] else 'opponent', subscribe_peer=False,
                         odom_topic=car.odom, opponent_limit=car.limit)
        self.car = car
        if car == GRID[0]:
            self.speed_straight = car.limit
        self.get_logger().info(f'{car.name} | maximum {self.speed_straight:.1f} m/s')
        self.traffic = {}
        lap = np.loadtxt(PROJECT/'four_car/obstacle_lap.csv', delimiter=',', skiprows=1)
        self.reference, self.reference_speed = lap[:, :2], lap[:, 2]
        self.curve_speed = math.inf
        self.pass_progress = {}
        self.yield_to_faster = False
        self.completed = set()
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.last_timing_key = None
        self.timing_pub = self.create_publisher(Float64MultiArray, f'/{car.namespace}/timing', qos)
        self.finish_pub = self.create_publisher(Bool, f'/{car.namespace}/finished', qos)
        for other in GRID:
            if other != car:
                self.create_subscription(Odometry, other.odom, partial(self.observe, other), 10)
                self.create_subscription(Bool, f'/{other.namespace}/finished',
                                         partial(self.on_finish, other), qos)

    def finish_race(self):
        # A parked car on this narrow straight can block the other finish lines.
        # Close scoring at lap ten and keep circulating until the grid is done.
        message = Bool(data=True)
        self.finish_pub.publish(message)
        self.on_finish(self.car, message)

    def on_finish(self, car, msg):
        if msg.data:
            self.completed.add(car)
        if len(self.completed) == len(GRID) and not self.finished:
            self.finished = True
            self.stop('All four cars completed ten laps')

    def control_time(self):
        return self.step_ns / 1e9

    def command_stamp(self):
        return self.stamp

    def odom_callback(self, msg):
        self.observe(self.car, msg)

    def observe(self, car, msg):
        self.latest_odom[car] = msg
        self.process_snapshot()

    def scan_callback(self, msg):
        if msg.header.stamp == self.stamp and self.step_ns >= 0:
            # The bridge retries a snapshot if DDS discovery missed a command.
            self.drive(self.prev_steer, self.prev_speed)
            return
        self.latest_scan = msg
        self.process_snapshot()

    def process_snapshot(self):
        # DDS can deliver different topics in any order. Drive only from a
        # complete scan + four poses from the same physics step.
        scan = self.latest_scan
        if scan is None or len(self.latest_odom) != len(GRID):
            return
        stamp = scan.header.stamp
        ns = stamp.sec*10**9 + stamp.nanosec
        if ns <= self.step_ns or any(m.header.stamp != stamp for m in self.latest_odom.values()):
            return
        self.stamp, self.step_ns = stamp, ns
        for other, msg in self.latest_odom.items():
            if other == self.car:
                continue
            p = msg.pose.pose.position
            self.traffic[other] = (*straight_coordinates(p.x, p.y), msg.twist.twist.linear.x, self.control_time())
            if self.waiting_for_start:
                self.peer_callback(msg)
        super().odom_callback(self.latest_odom[self.car])
        super().scan_callback(scan)
        self.publish_timing()

    def publish_timing(self):
        # Preserve the interpolated crossing times from the inherited lap timer.
        count = len(self.lap_times)
        second = self.stamp.sec if count < self.MAX_LAPS else None
        key = (second, count, self.lap_start is not None)
        if key == self.last_timing_key:
            return
        self.last_timing_key = key
        elapsed = -1.0 if self.lap_start is None else max(0.0, self.control_time() - self.lap_start)
        self.timing_pub.publish(Float64MultiArray(data=[elapsed, *self.lap_times]))

    def request_lane(self, along, across, now):
        nearby = {}
        for other, (position, offset, speed, stamp) in self.traffic.items():
            if now - stamp <= 0.3 and abs(offset) < 1.5 and abs(position-along) < 15:
                nearby[other] = (along-position, offset, speed)

        self.yield_to_faster = any(other.limit > self.car.limit and -2.0 < lead < 14 and speed > 0.5
                                   for other, (lead, _, speed) in nearby.items())
        if not self.hold_lane:
            self.pass_progress.clear()
            if not nearby and len(self.lap_times) < self.MAX_LAPS-1:
                return False
            # A single faster car claims the passing side. Cars in a group
            # yield to a faster contender approaching from behind.
            can_pass = any((other.limit < self.car.limit or speed < 0.15) and lead < 0
                           for other, (lead, _, speed) in nearby.items())
            self.side = 1 if can_pass and not self.yield_to_faster else -1
            self.hold_lane = True

        for other, (lead, offset, speed) in nearby.items():
            stage = self.pass_progress.get(other, 0)
            if speed <= 0.5 or self.side != 1:
                continue
            if lead < -1.5:
                self.pass_progress[other] = 1
            elif stage == 1 and abs(lead) < 0.8 and abs(across-offset) > 0.5:
                self.pass_progress[other] = 2
            elif stage == 2 and lead > 1.5:
                self.passes += 1
                self.pass_progress[other] = 0
                self.get_logger().info(f'PASS {self.passes} COMPLETE | {self.car.name} passed {other.name}')
        return True

    def lane_target(self, scan, now):
        if self.pose is None or not scan.ranges:
            return None
        x, y, yaw, _ = self.pose
        along, across = straight_coordinates(x, y)
        if not 2.5 < along < LANE_END or abs(across) > 1.45 or math.cos(yaw-HEADING) < 0.85:
            self.hold_lane = False
            return None
        if not self.request_lane(along, across, now):
            return None
        # The two walls of this mapped straight are about 2.1 m apart.
        # A second car between us and the wall must not move the lane reference.
        lead = 2.8
        ahead = along + lead
        weight = min(self.smoothstep((ahead-2.5)/5), self.smoothstep((31-ahead)/7))
        center = 0.04 + 0.004*min(ahead, 33)
        offset = center + self.side*0.52*weight - across
        aim = HEADING - yaw + math.atan2(offset, lead)
        aim = math.atan2(math.sin(aim), math.cos(aim))
        distance = math.hypot(lead, offset)
        steer = math.atan2(2*self.wheelbase*math.sin(aim), distance)
        angles = scan.angle_min + np.arange(len(scan.ranges))*scan.angle_increment
        ranges = self.prepare_scan(scan.ranges)
        # Measure clearance across the car's projected width. Keep the lane
        # reference while slowing for a car that temporarily blocks that lane.
        clear = self.sector(ranges, angles, aim, math.atan2(self.wall_margin, distance))
        return steer, clear

    def guidance_point(self, target, lookahead):
        # Bound the reactive steering when traffic obscures the track edges.
        # The reference is a measured clear lap around the same painted obstacles.
        self.curve_speed = math.inf
        if self.pose is None:
            return target, lookahead
        x, y, yaw, _ = self.pose
        distances = self.reference - (x, y)
        nearest = int(np.argmin(np.einsum('ij,ij->i', distances, distances)))
        # Preview the recorded curve speed with room for smooth deceleration.
        ahead = np.arange(21)
        profile = self.reference_speed[(nearest+ahead) % len(distances)]
        self.curve_speed = float(np.sqrt(np.min((0.88*profile)**2 + 2*3.0*0.25*ahead)))
        if self.lane_steer is not None:
            return target, lookahead
        steps = round((0.8 + min(self.prev_speed, 8.0)*0.10) / 0.25)
        dx, dy = distances[(nearest + steps) % len(distances)]
        length = max(0.25, math.hypot(dx, dy))
        lateral = -math.sin(yaw)*dx + math.cos(yaw)*dy
        curvature = 2*math.sin(target)/lookahead
        reference = 2*lateral / length**2
        tolerance = 0.12 / length**2
        if abs(curvature-reference) <= tolerance:
            return target, lookahead
        bounded = float(np.clip(curvature, reference-tolerance, reference+tolerance))
        return math.asin(float(np.clip(bounded*length/2, -1., 1.))), length

    def safe_speed(self, steer, front, path, dt, front_safety, front_preview):
        previous = self.prev_speed
        speed, reason = super().safe_speed(steer, front, path, dt, front_safety, front_preview)
        if self.curve_speed < speed:
            speed, reason = self.curve_speed, 'CURVE PREVIEW'
            self.prev_speed = speed
        if self.side < 0 and self.lane_steer is not None and self.yield_to_faster:
            # Give the passing car time to clear the narrowing before the bend.
            yielding = max(2.8, previous - 1.8*dt)
            if yielding < speed:
                self.prev_speed = yielding
                return yielding, 'YIELDING ON THE RIGHT'
        return speed, reason

    def following_limit(self):
        if self.pose is None:
            return math.inf
        x, y, yaw, _ = self.pose
        along, across = straight_coordinates(x, y)
        c, s = math.cos(yaw-HEADING), math.sin(yaw-HEADING)
        limit = math.inf
        now = self.control_time()
        for other, (position, offset, speed, stamp) in self.traffic.items():
            if now-stamp > 0.3:
                continue
            ds, dl = position-along, offset-across
            front, lateral = c*ds+s*dl, -s*ds+c*dl
            if LANE_END <= along < 36 and -5 < across < 1.5 and math.hypot(ds, dl) < 11:
                # Across a hairpin, a straight-line gap shrinks even when the
                # cars maintain their separation along the racing line.
                p = self.latest_odom[other].pose.pose.position
                segment = self.reference[FIRST_BEND]
                own = np.argmin(np.sum((segment - (x, y))**2, axis=1))
                peer = np.argmin(np.sum((segment - (p.x, p.y))**2, axis=1))
                if own < peer < len(segment)-1 and math.dist(segment[peer], (p.x, p.y)) < 1.3:
                    front = 0.25 * (peer-own)
                    limit = min(limit, max(0., speed + 0.85*(front-4.5)))
                    continue
            if self.lane_steer is not None and 0 < position < 36:
                # Use one common forward axis while two cars run side by side.
                # Opposite steering angles can otherwise make both see a leader.
                if abs(dl) > 0.60:
                    continue
                front, lateral = ds, dl
            if not 0 < front < 11 or abs(lateral) > min(2.2, 1.0+0.16*front):
                continue
            gap = 4.5 if self.lane_steer is not None else 6.0
            limit = min(limit, max(0.0, speed + 0.85*(front-gap)))
        return limit


def main():
    name, = remove_ros_args(sys.argv)[1:]
    car = next(car for car in GRID if car.name == name)
    rclpy.init()
    node = GridDriver(car)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.drive(0., 0.)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
