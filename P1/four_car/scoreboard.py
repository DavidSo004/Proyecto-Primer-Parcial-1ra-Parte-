"""Display the four lap timers and the final race results in the controller terminal."""
import math
import sys
from functools import partial

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64MultiArray

from grid import GRID, PROJECT

sys.path.insert(0, str(PROJECT / 'controllers'))
from obstacle_avoidance import ReactiveFollowGap

format_time = ReactiveFollowGap.format_time
LAPS = ReactiveFollowGap.MAX_LAPS
NAMES = ('Blue', 'Orange', 'Green', 'Purple')


class Scoreboard(Node):
    def __init__(self, live):
        super().__init__('race_scoreboard')
        self.live = live
        self.times = {}
        self.speeds = {}
        self.previous = None
        self.done = False
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for i, car in enumerate(GRID):
            self.create_subscription(Odometry, car.odom, partial(self.receive_speed, i), 1)
            self.create_subscription(Float64MultiArray, f'/{car.namespace}/timing',
                                     partial(self.receive, i), qos)
        self.create_timer(0.5, self.display)

    def receive(self, i, msg):
        self.times[i] = list(msg.data)

    def receive_speed(self, i, msg):
        linear = msg.twist.twist.linear
        self.speeds[i] = math.hypot(linear.x, linear.y)

    def display(self):
        if self.done or len(self.times) < len(GRID):
            return
        rows = [self.times[i] for i in range(len(GRID))]
        cells = []
        for i, (elapsed, *laps) in enumerate(rows):
            if len(laps) == LAPS:
                value = f'FIN {format_time(sum(laps))}'
            elif elapsed < 0:
                value = f'--/{LAPS} --:--.--'
            else:
                value = f'{len(laps)+1:02}/{LAPS} {format_time(elapsed)}'
            speed = f'{self.speeds[i]:5.2f}' if i in self.speeds else '   --'
            cells.append(f'{NAMES[i]:<6} {value}  {speed} m/s')
        line = ('\n' if self.live else ' | ').join(cells)
        if line != self.previous:
            # ROS launch forwards complete lines. Redraw the four short rows on a terminal.
            prefix = f'\033[{len(GRID)}A' if self.live and self.previous else ''
            print(prefix + (line.replace('\n', '\033[K\n') + '\033[K' if self.live else line), flush=True)
            self.previous = line
        if all(len(row) == LAPS + 1 for row in rows):
            self.done = True
            laps = [row[1:] for row in rows]
            print('\nLap    ' + '    '.join(f'{name:>8}' for name in NAMES))
            for n, times in enumerate(zip(*laps), 1):
                print(f'{n:02}     ' + '    '.join(format_time(t) for t in times))
            totals = [sum(car) for car in laps]
            print('Total  ' + '    '.join(format_time(t) for t in totals))
            best, i, n = min((t, i, n) for i, car in enumerate(laps) for n, t in enumerate(car, 1))
            print(f'Fastest lap   {NAMES[i]}  #{n}  {format_time(best)}')
            i = min(range(len(totals)), key=totals.__getitem__)
            print(f'Best total    {NAMES[i]}  {format_time(totals[i])}', flush=True)


if __name__ == '__main__':
    rclpy.init()
    node = Scoreboard('--live' in sys.argv)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
