#!/usr/bin/env python3
"""Recorrido SLAM de alta precisión (~40 min) con anclaje en zona geométricamente rica.

Estrategia (Hub-and-Spoke / lazos concéntricos crecientes):
1. Va primero al nodo central HUB = (15.5, 4.5), una zona con alta riqueza geométrica
   y asimetría (esquinas de los estantes 2, 3 y 4 + nichos inferiores asimétricos,
   todos dentro del rango de 12 m del LiDAR).
2. Ejecuta 9 lazos de exploración progresivamente más amplios (centro en ambos
   sentidos, izquierda media/extrema, derecha media/extrema, barrido inferior y
   perímetro completo en sentido horario y antihorario).
3. Vuelve al HUB con un giro 360° lento al terminar CADA lazo para forzar cierres
   de lazo (loop closures) y eliminar deriva angular/translacional.
4. Usa velocidades conservadoras (0.45 m/s lineal, 0.45 rad/s angular) para que
   slam_toolbox haga scan-matching con máxima precisión.

Uso (con simulador.xml + mapping.launch.py corriendo):
    python3 ~/ros2_ws/src/Proyecto_IIC2685/nodes/auto_slam_precision.py
    python3 ~/ros2_ws/src/Proyecto_IIC2685/nodes/auto_slam_precision.py --save-map ~/ros2_ws/mapa_slam_ultra
"""

import argparse
import math
import subprocess
import time

import rclpy
from geometry_msgs.msg import Pose, Twist
from rclpy.node import Node
from tf_transformations import euler_from_quaternion


# Zona ancla geométricamente descriptiva (x, y, spin_360, etiqueta)
HUB_XY = (15.5, 4.5)


def hub(label: str) -> tuple:
    return (HUB_XY[0], HUB_XY[1], True, label)


# Waypoints (x, y, spin_360, fase) validados contra mapa_bodega.pgm
# (holgura >= 0.30 m en los 82 tramos; distancia total 577.9 m; ~40 min).
ROUTE = [
    # --- Fase 0: Desplazamiento inicial al HUB ---
    (1.0, 1.0, False, "Init -> HUB"),
    (1.0, 4.5, False, "Init -> HUB"),
    hub("HUB ancla inicial"),

    # --- Lazo 1: Núcleo central (pasillo 3 arriba, pasillo 4 abajo) ---
    (15.5, 1.15, True, "Lazo 1/9: Centro"),
    (11.5, 1.15, False, "Lazo 1/9: Centro"),
    (11.5, 5.8, False, "Lazo 1/9: Centro"),
    (13.45, 5.8, False, "Lazo 1/9: Centro"),
    (13.45, 16.60, True, "Lazo 1/9: Centro"),
    (17.6, 16.60, True, "Lazo 1/9: Centro"),
    (17.6, 5.8, False, "Lazo 1/9: Centro"),
    hub("Cierre Lazo 1 -> HUB"),

    # --- Lazo 2: Núcleo central inverso (cobertura bidireccional 181°) ---
    (17.6, 5.8, False, "Lazo 2/9: Centro inverso"),
    (17.6, 16.60, False, "Lazo 2/9: Centro inverso"),
    (13.45, 16.60, False, "Lazo 2/9: Centro inverso"),
    (13.45, 5.8, False, "Lazo 2/9: Centro inverso"),
    (19.5, 4.5, False, "Lazo 2/9: Centro inverso"),
    (19.5, 1.15, True, "Lazo 2/9: Centro inverso"),
    (15.5, 1.15, False, "Lazo 2/9: Centro inverso"),
    hub("Cierre Lazo 2 -> HUB"),

    # --- Lazo 3: Expansión izquierda media (pasillos 2b y 2a) ---
    (9.0, 4.5, False, "Lazo 3/9: Izq. media"),
    (9.0, 5.8, False, "Lazo 3/9: Izq. media"),
    (9.0, 16.60, True, "Lazo 3/9: Izq. media"),
    (6.0, 16.60, True, "Lazo 3/9: Izq. media"),
    (6.0, 5.8, False, "Lazo 3/9: Izq. media"),
    (6.0, 1.15, True, "Lazo 3/9: Izq. media"),
    (11.5, 1.15, False, "Lazo 3/9: Izq. media"),
    (11.5, 4.5, False, "Lazo 3/9: Izq. media"),
    hub("Cierre Lazo 3 -> HUB"),

    # --- Lazo 4: Expansión izquierda extrema (pasillo 1 + esquinas izq.) ---
    (6.0, 4.5, False, "Lazo 4/9: Izq. extrema"),
    (1.0, 4.5, False, "Lazo 4/9: Izq. extrema"),
    (1.0, 1.0, True, "Lazo 4/9: Izq. extrema"),
    (1.0, 5.8, False, "Lazo 4/9: Izq. extrema"),
    (1.0, 16.60, True, "Lazo 4/9: Izq. extrema"),
    (6.0, 16.60, False, "Lazo 4/9: Izq. extrema"),
    (9.0, 16.60, False, "Lazo 4/9: Izq. extrema"),
    (9.0, 5.8, False, "Lazo 4/9: Izq. extrema"),
    (9.0, 4.5, False, "Lazo 4/9: Izq. extrema"),
    hub("Cierre Lazo 4 -> HUB"),

    # --- Lazo 5: Expansión derecha media (pasillo ancho 5a y 5b) ---
    (22.5, 4.5, False, "Lazo 5/9: Der. media"),
    (22.5, 5.8, False, "Lazo 5/9: Der. media"),
    (22.5, 16.60, True, "Lazo 5/9: Der. media"),
    (27.0, 16.60, True, "Lazo 5/9: Der. media"),
    (27.0, 5.8, True, "Lazo 5/9: Der. media"),
    (23.5, 4.5, False, "Lazo 5/9: Der. media"),
    (23.5, 1.15, True, "Lazo 5/9: Der. media"),
    (19.5, 1.15, False, "Lazo 5/9: Der. media"),
    (19.5, 4.5, False, "Lazo 5/9: Der. media"),
    hub("Cierre Lazo 5 -> HUB"),

    # --- Lazo 6: Expansión derecha extrema (pasillo 6 + bloque inf. der.) ---
    (27.0, 4.5, False, "Lazo 6/9: Der. extrema"),
    (27.0, 1.15, True, "Lazo 6/9: Der. extrema"),
    (32.0, 0.95, True, "Lazo 6/9: Der. extrema"),
    (32.0, 6.0, False, "Lazo 6/9: Der. extrema"),
    (32.0, 16.60, True, "Lazo 6/9: Der. extrema"),
    (27.0, 16.60, False, "Lazo 6/9: Der. extrema"),
    (22.5, 16.60, False, "Lazo 6/9: Der. extrema"),
    (22.5, 5.8, False, "Lazo 6/9: Der. extrema"),
    (22.5, 4.5, False, "Lazo 6/9: Der. extrema"),
    hub("Cierre Lazo 6 -> HUB"),

    # --- Lazo 7: Barrido detallado de nichos inferiores ---
    (1.0, 4.5, False, "Lazo 7/9: Nichos inferiores"),
    (1.0, 1.15, True, "Lazo 7/9: Nichos inferiores"),
    (7.0, 1.15, True, "Lazo 7/9: Nichos inferiores"),
    (13.5, 1.15, True, "Lazo 7/9: Nichos inferiores"),
    (20.0, 1.15, True, "Lazo 7/9: Nichos inferiores"),
    (27.0, 1.15, True, "Lazo 7/9: Nichos inferiores"),
    (32.0, 0.95, True, "Lazo 7/9: Nichos inferiores"),
    (27.0, 1.15, False, "Lazo 7/9: Nichos inferiores"),
    (27.0, 4.5, False, "Lazo 7/9: Nichos inferiores"),
    hub("Cierre Lazo 7 -> HUB"),

    # --- Lazo 8: Gran cierre perimetral (sentido horario) ---
    (1.0, 4.5, False, "Lazo 8/9: Perímetro horario"),
    (1.0, 16.60, True, "Lazo 8/9: Perímetro horario"),
    (15.5, 16.60, True, "Lazo 8/9: Perímetro horario"),
    (32.0, 16.60, True, "Lazo 8/9: Perímetro horario"),
    (32.0, 0.95, False, "Lazo 8/9: Perímetro horario"),
    (27.0, 1.15, False, "Lazo 8/9: Perímetro horario"),
    (27.0, 4.5, False, "Lazo 8/9: Perímetro horario"),
    hub("Cierre Lazo 8 -> HUB"),

    # --- Lazo 9: Gran cierre perimetral (sentido antihorario) -> HUB final ---
    (27.0, 4.5, False, "Lazo 9/9: Perímetro antihorario"),
    (27.0, 16.60, False, "Lazo 9/9: Perímetro antihorario"),
    (1.0, 16.60, False, "Lazo 9/9: Perímetro antihorario"),
    (1.0, 1.0, True, "Lazo 9/9: Perímetro antihorario"),
    (15.5, 1.15, False, "Lazo 9/9: Perímetro antihorario"),
    hub("Cierre final -> HUB"),
]


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class AutoSlamPrecision(Node):
    def __init__(self) -> None:
        super().__init__('auto_slam_precision')
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.sub_pose = self.create_subscription(Pose, '/real_pose', self.pose_cb, 10)

        self.x = None
        self.y = None
        self.yaw = None

        self.idx = 0
        self.state = 'WAIT_POSE'  # WAIT_POSE -> TURN -> GO -> PRE_SPIN -> SPIN -> PAUSE -> DONE
        self.spin_accum = 0.0
        self.last_yaw = None
        self.pause_until = 0.0
        self.done = False
        self.start_time = time.monotonic()

        # Velocidades bajas para scan-matching de alta precisión (~4.5 cm/scan y ~2.3°/scan)
        self.v_max = 0.45       # m/s
        self.w_max = 0.45       # rad/s
        self.w_spin = 0.40      # rad/s
        self.pos_tol = 0.16     # m
        self.ang_tol = 0.06     # rad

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
                f'Pose inicial: ({self.x:.2f}, {self.y:.2f}, yaw={self.yaw:.2f}). '
                f'Iniciando recorrido de alta precisión ({len(ROUTE)} waypoints, ~40 min)...'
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

        tx, ty, do_spin, phase = ROUTE[self.idx]

        if self.state == 'PRE_SPIN':
            self.send_vel(0.0, 0.0)
            if now >= self.pause_until:
                self.spin_accum = 0.0
                self.last_yaw = self.yaw
                self.state = 'SPIN'
            return

        if self.state == 'SPIN':
            dyaw = wrap_angle(self.yaw - self.last_yaw)
            self.spin_accum += abs(dyaw)
            self.last_yaw = self.yaw
            if self.spin_accum >= 2.0 * math.pi + 0.15:
                self.send_vel(0.0, 0.0)
                self.idx += 1
                self.state = 'PAUSE'
                self.pause_until = now + (6.0 if self.idx >= len(ROUTE) else 0.6)
            else:
                self.send_vel(0.0, self.w_spin)
            return

        dx = tx - self.x
        dy = ty - self.y
        dist = math.hypot(dx, dy)

        if dist < self.pos_tol:
            self.send_vel(0.0, 0.0)
            elapsed_m = (now - self.start_time) / 60.0
            self.get_logger().info(
                f'[{self.idx + 1}/{len(ROUTE)}] {phase} -> ({tx:.2f}, {ty:.2f}) '
                f'| t={elapsed_m:.1f}m' + (' | giro 360°' if do_spin else '')
            )
            if do_spin:
                self.state = 'PRE_SPIN'
                self.pause_until = now + 0.6
            else:
                self.idx += 1
                self.state = 'PAUSE'
                self.pause_until = now + (6.0 if self.idx >= len(ROUTE) else 0.3)
            return

        desired_yaw = math.atan2(dy, dx)
        ang_err = wrap_angle(desired_yaw - self.yaw)

        if self.state == 'TURN':
            if abs(ang_err) < self.ang_tol:
                self.state = 'GO'
            else:
                w = max(-self.w_max, min(self.w_max, 1.4 * ang_err))
                if abs(w) < 0.12:
                    w = math.copysign(0.12, ang_err)
                self.send_vel(0.0, w)
            return

        if self.state == 'GO':
            if abs(ang_err) > 0.40:
                self.state = 'TURN'
                self.send_vel(0.0, 0.0)
                return
            v = min(self.v_max, max(0.12, 0.85 * dist))
            w = max(-0.35, min(0.35, 1.4 * ang_err))
            self.send_vel(v, w)


def main() -> None:
    parser = argparse.ArgumentParser(description='Recorrido SLAM de alta precisión (~40 min).')
    parser.add_argument(
        '--save-map',
        default='',
        help='Ruta base (sin extensión) para guardar automáticamente el mapa al terminar con map_saver_cli.',
    )
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = AutoSlamPrecision()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.get_logger().info('Interrumpido por usuario; deteniendo robot.')
    finally:
        node.send_vel(0.0, 0.0)
        finished = node.done
        node.destroy_node()
        rclpy.shutdown()

    if finished and args.save_map:
        print(f'Guardando mapa en {args.save_map}.{{pgm,yaml}} ...')
        subprocess.run(
            [
                'ros2', 'run', 'nav2_map_server', 'map_saver_cli',
                '-f', args.save_map,
                '--ros-args', '-p', 'save_map_timeout:=15.0',
            ],
            check=False,
        )


if __name__ == '__main__':
    main()
