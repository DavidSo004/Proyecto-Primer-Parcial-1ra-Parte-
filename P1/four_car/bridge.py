"""ROS 2 bridge for a single F1TENTH Gym world shared by four vehicles."""
import math
from functools import partial
import sys
import time

import numpy as np
import pyglet
pyglet.options['shadow_window'] = False
import gym
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

from grid import GRID, PROJECT, CONTROL_MS
sys.path.insert(0, str(PROJECT / 'controllers'))
from overtaking import HEADING


def odometry(car, observations, i, stamp):
    msg = Odometry()
    msg.header.stamp = stamp
    msg.header.frame_id = 'map'
    msg.child_frame_id = car.namespace + '/base_link'
    pose = msg.pose.pose
    pose.position.x = float(observations['poses_x'][i])
    pose.position.y = float(observations['poses_y'][i])
    heading = observations['poses_theta'][i]
    pose.orientation.z = math.sin(heading/2)
    pose.orientation.w = math.cos(heading/2)
    twist = msg.twist.twist
    twist.linear.x = float(observations['linear_vels_x'][i])
    twist.linear.y = float(observations['linear_vels_y'][i])
    twist.angular.z = float(observations['ang_vels_z'][i])
    return msg


def laser_scan(car, ranges, stamp):
    msg = LaserScan()
    msg.header.stamp = stamp
    msg.header.frame_id = car.namespace + '/laser'
    msg.angle_min, msg.angle_max = -2.35, 2.35
    msg.angle_increment = 4.7 / (len(ranges) - 1)
    msg.range_max = 30.0
    msg.ranges.frombytes(np.asarray(ranges, dtype=np.float32).tobytes())
    return msg


def transform(parent, child, stamp, yaw=0.):
    msg = TransformStamped()
    msg.header.stamp = stamp
    msg.header.frame_id, msg.child_frame_id = parent, child
    msg.transform.rotation.z = math.sin(yaw/2)
    msg.transform.rotation.w = math.cos(yaw/2)
    return msg


class RaceBridge(Node):
    def __init__(self):
        super().__init__('four_car_bridge')
        self.env = gym.make('f110_gym:f110-v0', map=str(PROJECT/'maps/zandvoort_obstacles'),
                            map_ext='.png', num_agents=len(GRID))
        positions = [[car.grid_m*math.cos(HEADING), car.grid_m*math.sin(HEADING), HEADING] for car in GRID]
        self.obs, _, _, _ = self.env.reset(np.array(positions))
        self.controls = np.zeros((len(GRID), 2))
        self.received = set()
        self.sim_ms = 0
        self.last_retry = 0.
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.odom_pubs = []
        self.scan_pubs = []
        self.tf = TransformBroadcaster(self)
        for i, car in enumerate(GRID):
            self.odom_pubs.append(self.create_publisher(Odometry, car.odom, 10))
            self.scan_pubs.append(self.create_publisher(LaserScan, car.scan, 10))
            self.create_subscription(AckermannDriveStamped, car.drive, partial(self.command, i), 10)
        self.collided = False
        self.create_timer(CONTROL_MS / 1000, self.step)

    def command(self, i, msg):
        stamp = msg.header.stamp
        if stamp.sec*10**9 + stamp.nanosec == (1000+self.sim_ms)*10**6:
            self.controls[i] = [msg.drive.steering_angle, msg.drive.speed]
            self.received.add(i)

    def step(self):
        if len(self.received) == len(GRID) and not self.collided:
            # Advance all agents together, holding their commands over the
            # same interval. Gym integrates in 10 ms steps.
            next_ms = self.sim_ms + CONTROL_MS
            for _ in range(next_ms//10 - self.sim_ms//10):
                self.obs, _, _, _ = self.env.step(self.controls)
                if any(self.obs['collisions']):
                    names = [car.name for car, hit in zip(GRID, self.obs['collisions']) if hit]
                    self.get_logger().error(f'Collision involving {names}. Restart the heat.')
                    self.collided = True
                    break
            self.sim_ms = next_ms
            self.received.clear()
        elif time.monotonic() - self.last_retry < 0.25:
            return
        self.last_retry = time.monotonic()
        self.publish_state()

    def publish_state(self):
        stamp = Time(nanoseconds=(1000+self.sim_ms)*10**6).to_msg()
        self.clock_pub.publish(Clock(clock=stamp))
        frames = []
        for i, car in enumerate(GRID):
            odom = odometry(car, self.obs, i, stamp)
            self.odom_pubs[i].publish(odom)
            self.scan_pubs[i].publish(laser_scan(car, self.obs['scans'][i], stamp))
            base = transform('map', odom.child_frame_id, stamp, self.obs['poses_theta'][i])
            base.transform.translation.x = odom.pose.pose.position.x
            base.transform.translation.y = odom.pose.pose.position.y
            frames.extend([base, transform(odom.child_frame_id, car.namespace+'/laser', stamp)])
            for side in ('left', 'right'):
                prefix = f'{car.namespace}/front_{side}'
                frames.append(transform(prefix+'_hinge', prefix+'_wheel', stamp, self.controls[i, 0]))
        self.tf.sendTransform(frames)


def main():
    rclpy.init()
    node = RaceBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.env.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
