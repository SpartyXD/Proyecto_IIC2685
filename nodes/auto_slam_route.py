#!/usr/bin/env python3
"""Recorrido autónomo optimizado sobre mapa_bodega para generar un mapa SLAM limpio.

Suscribe a /real_pose (publicado por kobuki_simulator) y publica comandos suaves
en /cmd_vel siguiendo una ruta libre de colisiones por todos los pasillos,
esquinas y un cierre de lazo final para slam_toolbox.
"""

import math
import time

import rclpy
from geometry_msgs.msg import Pose, Twist
from rclpy.node import Node
from tf_transformations import euler_from_quaternion


# Waypoints (x, y, spin_360) en coordenadas de world_map [m],
# validados contra mapa_bodega.pgm (holgura >= 0.30 m en todos los tramos).
ROUTE = [
    (1.0, 1.0, True),
    # Pasillo inferior (y=1.10) con giros 360 para cubrir nichos inferiores
    (7.0, 1.10, True),
    (13.5, 1.10, True),
    (20.0, 1.10, True),
    (27.0, 1.10, False),
    # Paso por el extremo inferior derecho hacia el pasillo 6
    (32.0, 0.95, True),
    # Subida por pasillo 6 (extremo derecho)
    (32.0, 6.0, False),
    (32.0, 16.60, True),
    # Barrido en serpentina de pasillos 5b, 5a, 4, 3, 2b, 2a y 1
    (27.0, 16.60, True),
    (27.0, 5.8, True),
    (22.5, 5.8, False),
    (22.5, 16.60, True),
    (17.6, 16.60, False),
    (17.6, 5.8, False),
    (13.45, 5.8, False),
    (13.45, 16.60, True),
    (9.0, 16.60, True),
    (9.0, 5.8, False),
    (6.0, 5.8, False),
    (6.0, 16.60, False),
    (1.0, 16.60, True),
    (1.0, 5.8, False),
    (1.0, 1.0, True),
    # Cierre de lazo (loop closure) por pasillo medio -> pasillo 5b -> superior -> pasillo 1
    (27.0, 5.8, False),
    (27.0, 16.60, False),
    (1.0, 16.60, False),
    (1.0, 1.0, True),
]


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class AutoSlamRoute(Node):
    def __init__(self) -> None:
        super().__init__('auto_slam_route')
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.sub_pose = self.create_subscription(Pose, '/real_pose', self.pose_cb, 10)

        self.x = None
        self.y = None
        self.yaw = None

        self.idx = 0
        self.state = 'WAIT_POSE'  # WAIT_POSE -> TURN -> GO -> SPIN -> PAUSE -> DONE
        self.spin_accum = 0.0
        self.last_yaw = None
        self.pause_until = 0.0
        self.done = False
        self.start_time = time.monotonic()

        # Velocidades conservadoras para scan-matching limpio en slam_toolbox
        self.v_max = 0.90       # m/s
        self.w_max = 0.85       # rad/s
        self.w_spin = 0.70      # rad/s
        self.pos_tol = 0.18     # m
        self.ang_tol = 0.08     # rad

        self.timer = self.create_timer(0.05, self.step)  # 20 Hz

    def pose_cb(self, msg: Pose) -> None:
        self.x = msg.position.x
        self.y = msg.position.y
        q = msg.orientation
        _, _, self.yaw = euler_from_quaternion((q.x, q.y, q.z, q.w))

    def send_vel(self, v: float, w: float) -> None:
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.pub_cmd.publish(t)

    def step(self) -> None:
        if self.done:
            self.send_vel(0.0, 0.0)
            return

        if self.x is None:
            return

        now = time.monotonic()

        if self.state == 'WAIT_POSE':
            self.get_logger().info(
                f'Pose inicial recibida: ({self.x:.2f}, {self.y:.2f}, yaw={self.yaw:.2f}). '
                f'Iniciando recorrido de {len(ROUTE)} waypoints...'
            )
            self.state = 'TURN'
            return

        if self.state == 'PAUSE':
            self.send_vel(0.0, 0.0)
            if now >= self.pause_until:
                if self.idx >= len(ROUTE):
                    elapsed = now - self.start_time
                    self.get_logger().info(
                        f'Recorrido completado en {elapsed:.1f} s ({elapsed/60.0:.1f} min).'
                    )
                    self.done = True
                else:
                    self.state = 'TURN'
            return

        tx, ty, do_spin = ROUTE[self.idx]

        if self.state == 'SPIN':
            dyaw = wrap_angle(self.yaw - self.last_yaw)
            self.spin_accum += abs(dyaw)
            self.last_yaw = self.yaw
            if self.spin_accum >= 2.0 * math.pi + 0.15:
                self.send_vel(0.0, 0.0)
                self.idx += 1
                self.state = 'PAUSE'
                self.pause_until = now + (4.0 if self.idx >= len(ROUTE) else 0.3)
            else:
                self.send_vel(0.0, self.w_spin)
            return

        dx = tx - self.x
        dy = ty - self.y
        dist = math.hypot(dx, dy)

        if dist < self.pos_tol:
            self.send_vel(0.0, 0.0)
            elapsed = now - self.start_time
            self.get_logger().info(
                f'[{self.idx + 1}/{len(ROUTE)}] Llegado a ({tx:.2f}, {ty:.2f}) '
                f't={elapsed:.0f}s' + (' -> giro 360' if do_spin else '')
            )
            if do_spin:
                self.spin_accum = 0.0
                self.last_yaw = self.yaw
                self.state = 'SPIN'
            else:
                self.idx += 1
                self.state = 'PAUSE'
                self.pause_until = now + (4.0 if self.idx >= len(ROUTE) else 0.2)
            return

        desired_yaw = math.atan2(dy, dx)
        ang_err = wrap_angle(desired_yaw - self.yaw)

        if self.state == 'TURN':
            if abs(ang_err) < self.ang_tol:
                self.state = 'GO'
            else:
                w = max(-self.w_max, min(self.w_max, 1.8 * ang_err))
                if abs(w) < 0.18:
                    w = math.copysign(0.18, ang_err)
                self.send_vel(0.0, w)
            return

        if self.state == 'GO':
            if abs(ang_err) > 0.45:
                self.state = 'TURN'
                self.send_vel(0.0, 0.0)
                return
            v = min(self.v_max, max(0.20, 1.1 * dist))
            w = max(-0.6, min(0.6, 1.8 * ang_err))
            self.send_vel(v, w)


def main() -> None:
    rclpy.init()
    node = AutoSlamRoute()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.send_vel(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
