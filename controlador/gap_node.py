#!/usr/bin/env python3
"""Follow the Gap V8 compacto + cronometro de 10 vueltas (ROS 2 Jazzy)."""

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
    FINISH_HALF_WIDTH = 3.0    # Metros a cada lado del punto de salida
    MIN_LAP_DISTANCE = 50.0   # Evita contar cruces cercanos como vueltas
    MIN_LAP_TIME = 8.0

    def __init__(self):
        super().__init__('reactive_node')
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.create_subscription(Odometry, '/ego_racecar/odom', self.odom_callback, 10)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.create_timer(0.1, self.watchdog)

        self.fov, self.lidar_max = math.radians(85), 28.0
        self.wall_margin, self.min_gap_dist = 0.30, 1.35
        self.wheelbase, self.max_steer = 0.33, 0.4189
        self.speed_straight, self.max_lateral_accel = 11.0, 3.6
        self.braking_decel, self.max_accel = 4.0, 3.2
        self.prev_target = self.prev_steer = self.prev_speed = 0.0
        self.last_time, self.last_scan = None, time.monotonic()

        # La linea de meta se crea en la primera posicion y orientacion recibidas.
        self.start_pose = self.last_pose = self.last_line = None
        self.lap_start = self.race_start = self.last_odom_time = None
        self.lap_distance, self.armed = 0.0, False
        self.lap_times, self.finished = [], False
        self.get_logger().info('FTG V8 Zandvoort | cronometro de 10 vueltas activo')

    def drive(self, steer, speed):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive.steering_angle = float(steer)
        msg.drive.speed = float(speed)
        self.drive_pub.publish(msg)

    def stop(self, reason):
        self.prev_speed = self.prev_steer = 0.0
        self.drive(0.0, 0.0)
        self.get_logger().warn(reason, throttle_duration_sec=1.0)

    def watchdog(self):
        if not self.finished and self.prev_speed > 0 and time.monotonic() - self.last_scan > 0.5:
            self.stop('Sin LiDAR reciente')

    22

    # ------------------- CRONOMETRO -------------------
    @staticmethod
    def format_time(seconds):
        centiseconds = max(0, round(seconds * 100))
        minutes, remainder = divmod(centiseconds, 6000)
        secs, hundredths = divmod(remainder, 100)
        return f'{minutes:02d}:{secs:02d}.{hundredths:02d}'

    # ------------------- CONTADOR DE VUELTAS -------------------
    def odom_callback(self, msg):
        if self.finished:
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

        # Inicializar cronometro y linea de salida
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
                'CRONOMETRO INICIADO | Vuelta 01/10'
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

        # Detectar vueltas completas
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

                    # Mostrar tiempo de vuelta completada
                    self.get_logger().info(
                        f'VUELTA {n:02d}/{self.MAX_LAPS} COMPLETADA | '
                        f'Tiempo: {self.format_time(duration)} | '
                        f'Total: {self.format_time(total)} | '
                        f'Mejor: {self.format_time(best)}'
                    )

                    # Reiniciar tiempo de la siguiente vuelta
                    self.lap_start = crossing_time
                    self.lap_distance = 0.0
                    self.armed = False

                    # Finalizar despues de 10 vueltas
                    if n == self.MAX_LAPS:

                        self.finished = True

                        best_lap = (
                            self.lap_times.index(best) + 1
                        )

                        self.stop(
                            '10 VUELTAS COMPLETADAS'
                        )

                        self.get_logger().info(
                            '========== RESULTADOS FINALES =========='
                        )

                        for i, lap_time in enumerate(
                            self.lap_times, start=1
                        ):

                            marca = (
                                ' <-- MAS RAPIDA'
                                if i == best_lap else ''
                            )

                            self.get_logger().info(
                                f'Vuelta {i:02d}: '
                                f'{self.format_time(lap_time)}'
                                f'{marca}'
                            )

                        self.get_logger().info(
                            f'MEJOR VUELTA: #{best_lap} | '
                            f'{self.format_time(best)}'
                        )

                        self.get_logger().info(
                            f'TIEMPO TOTAL: '
                            f'{self.format_time(total)}'
                        )

        # Cronometro en tiempo real
        if not self.finished and now >= self.lap_start:

            current_lap = len(self.lap_times) + 1

            elapsed_lap = now - self.lap_start
            elapsed_total = now - self.race_start

            self.get_logger().info(
                f'CRONO | '
                f'Vuelta {current_lap:02d}/{self.MAX_LAPS} | '
                f'En esta vuelta: {self.format_time(elapsed_lap)} | '
                f'Tiempo total: {self.format_time(elapsed_total)}',
                throttle_duration_sec=1.0
            )

        self.last_pose = (x, y)
        self.last_line = (longitudinal, lateral)
        self.last_odom_time = now

    # ------------------- PROCESAMIENTO LIDAR -------------------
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

    # ------------------- CONTROL DE VELOCIDAD -------------------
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

        previous = self.prev_speed
        self.prev_speed = float(np.clip(min(desired, previous+self.max_accel*dt),
                                        0.0, self.speed_straight))
        reason = 'CERCA' if front_safety < 1.1 else (
            'ANTICIPO CURVA' if anticipation < before-0.05 else
            'PRE-FRENO' if preview < min(before, anticipation)-0.05 else
            'RECTA RAPIDA' if factor > 0.8 and fast > base else
            'ANTICIPANDO' if factor > 0.05 and fast > base else
            min({'TRAZADO': turn, 'LATERAL': lateral, 'FRENADO': braking},
                key={'TRAZADO': turn, 'LATERAL': lateral, 'FRENADO': braking}.get))
        if previous-self.prev_speed > 0.7:
            self.get_logger().warn(f'FRENADA | {previous:.1f} -> {self.prev_speed:.1f} m/s | {reason}')
        return self.prev_speed, reason

    # ------------------- CONTROL PRINCIPAL -------------------
    def scan_callback(self, data):
        if self.finished:
            self.drive(0.0, 0.0)
            return
        now = time.monotonic()
        self.last_scan = now
        dt = 0.05 if self.last_time is None else now-self.last_time
        if dt < 0.05:
            return
        self.last_time, dt = now, min(dt, 0.15)
        if not data.ranges or data.angle_increment <= 0:
            self.stop('LiDAR no valido')
            return

        all_angles = data.angle_min + np.arange(len(data.ranges))*data.angle_increment
        selected = np.abs(all_angles) <= self.fov
        if not np.any(selected):
            self.stop('Sin LiDAR frontal')
            return
        angles, r = all_angles[selected], self.prepare_scan(np.asarray(data.ranges)[selected])
        front9 = self.sector(r, angles, 0.0, math.radians(9))
        front5 = self.sector(r, angles, 0.0, math.radians(5))
        front2 = self.sector(r, angles, 0.0, math.radians(2))
        if front9 <= 0.50:
            self.stop('Pared demasiado cerca')
            return

        gap = self.find_gap(self.widen_obstacles(r, angles, data.angle_increment), angles, front9)
        if gap is None:
            self.stop('No hay gap suficientemente ancho')
            return
        lookahead = float(np.clip(0.32*front9, 0.9, 2.5))
        target, straight = self.select_target(gap, angles, front9, r, lookahead)
        desired_steer = np.clip(math.atan2(2*self.wheelbase*math.sin(target), lookahead),
                                -self.max_steer, self.max_steer)
        steer = float(np.clip(desired_steer, self.prev_steer-3*dt, self.prev_steer+3*dt))
        self.prev_steer = steer
        path = self.sector(r, angles, target, math.radians(5))
        speed, reason = self.safe_speed(steer, front5, path, dt, front9, front2)
        self.drive(steer, speed)
        self.get_logger().info(
            f'{"RECTA" if straight else "CURVA"} | Dir: {math.degrees(steer):+.1f}° | '
            f'Frente: {front9:.1f} m | V: {speed:.1f} m/s | {reason} | '
            f'Vueltas: {len(self.lap_times)}/{self.MAX_LAPS}',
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