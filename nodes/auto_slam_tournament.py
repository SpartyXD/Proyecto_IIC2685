#!/usr/bin/env python3
"""Torneo SLAM con 4 estrategias (2 Hub + 2 Perimeter) para el SLAM default del lab.

Todas las estrategias incluyen:
  - Giro de anclaje 360° en el origen (0.5, 0.5) antes de desplazarse.
  - Entrada explícita a la esquina inferior izquierda (-0.85, -0.45) con giro 360°.
  - Velocidades suaves (0.45 m/s lineal, 0.45 rad/s angular) y holgura >= 0.30 m.

Estrategias (--strategy):
  - hub_a:       Hub-and-Spoke (centro -> izq -> der -> nichos -> perímetro doble).
  - hub_b:       Hub-and-Spoke (centro -> der -> izq -> nichos -> perímetro doble).
  - perimeter_a: Perímetro antihorario -> horario -> pasillos ida/vuelta -> HUB.
  - perimeter_b: Perímetro horario -> antihorario -> pasillos con retornos al HUB.
"""

import argparse
import math
import subprocess
import time

import rclpy
from geometry_msgs.msg import Pose, Twist
from rclpy.node import Node
from tf_transformations import euler_from_quaternion


HUB_XY = (15.5, 4.5)


def hub(label: str) -> tuple:
    return (HUB_XY[0], HUB_XY[1], True, label)


def bottom_left_visit(label: str) -> list:
    return [
        (1.0, 0.30, False, label),
        (1.0, -0.45, False, label),
        (-0.85, -0.45, True, label),
        (1.0, -0.45, False, label),
        (1.0, 1.15, False, label),
    ]


def rack5_pocket_visit(label: str) -> list:
    return [
        (32.0, 5.8, False, label),
        (30.1, 5.8, False, label),
        (30.1, 4.9, True, label),
        (30.1, 5.8, False, label),
        (32.0, 5.8, False, label),
    ]


def build_route_hub_a() -> list:
    return (
        [
            (0.5, 0.5, True, "Anclaje origen"),
            (1.0, 1.0, False, "Init -> HUB"),
            (1.0, 4.5, False, "Init -> HUB"),
            hub("HUB ancla inicial"),

            # Lazo 1: Centro
            (15.5, 1.15, True, "Lazo 1/9: Centro"),
            (11.5, 1.15, False, "Lazo 1/9: Centro"),
            (11.5, 5.8, False, "Lazo 1/9: Centro"),
            (13.45, 5.8, False, "Lazo 1/9: Centro"),
            (13.45, 16.60, True, "Lazo 1/9: Centro"),
            (17.6, 16.60, True, "Lazo 1/9: Centro"),
            (17.6, 5.8, False, "Lazo 1/9: Centro"),
            hub("Cierre Lazo 1 -> HUB"),

            # Lazo 2: Centro inverso
            (17.6, 5.8, False, "Lazo 2/9: Centro inv."),
            (17.6, 16.60, False, "Lazo 2/9: Centro inv."),
            (13.45, 16.60, False, "Lazo 2/9: Centro inv."),
            (13.45, 5.8, False, "Lazo 2/9: Centro inv."),
            (19.5, 4.5, False, "Lazo 2/9: Centro inv."),
            (19.5, 1.15, True, "Lazo 2/9: Centro inv."),
            (15.5, 1.15, False, "Lazo 2/9: Centro inv."),
            hub("Cierre Lazo 2 -> HUB"),

            # Lazo 3: Izq. media
            (9.0, 4.5, False, "Lazo 3/9: Izq. media"),
            (9.0, 5.8, False, "Lazo 3/9: Izq. media"),
            (9.0, 16.60, True, "Lazo 3/9: Izq. media"),
            (6.0, 16.60, True, "Lazo 3/9: Izq. media"),
            (6.0, 5.8, False, "Lazo 3/9: Izq. media"),
            (6.0, 1.15, True, "Lazo 3/9: Izq. media"),
            (11.5, 1.15, False, "Lazo 3/9: Izq. media"),
            (11.5, 4.5, False, "Lazo 3/9: Izq. media"),
            hub("Cierre Lazo 3 -> HUB"),

            # Lazo 4: Izq. extrema + esquina inferior izquierda
            (6.0, 4.5, False, "Lazo 4/9: Izq. extrema"),
            (1.0, 4.5, False, "Lazo 4/9: Izq. extrema"),
        ]
        + bottom_left_visit("Lazo 4/9: Esq. inf. izq.")
        + [
            (1.0, 5.8, False, "Lazo 4/9: Izq. extrema"),
            (1.0, 16.60, True, "Lazo 4/9: Izq. extrema"),
            (6.0, 16.60, False, "Lazo 4/9: Izq. extrema"),
            (9.0, 16.60, False, "Lazo 4/9: Izq. extrema"),
            (9.0, 5.8, False, "Lazo 4/9: Izq. extrema"),
            (9.0, 4.5, False, "Lazo 4/9: Izq. extrema"),
            hub("Cierre Lazo 4 -> HUB"),

            # Lazo 5: Der. media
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

            # Lazo 6: Der. extrema + bolsillo bajo estante 5
            (27.0, 4.5, False, "Lazo 6/9: Der. extrema"),
            (27.0, 1.15, True, "Lazo 6/9: Der. extrema"),
            (32.0, 0.95, True, "Lazo 6/9: Der. extrema"),
        ]
        + rack5_pocket_visit("Lazo 6/9: Bolsillo E5")
        + [
            (32.0, 16.60, True, "Lazo 6/9: Der. extrema"),
            (27.0, 16.60, False, "Lazo 6/9: Der. extrema"),
            (22.5, 16.60, False, "Lazo 6/9: Der. extrema"),
            (22.5, 5.8, False, "Lazo 6/9: Der. extrema"),
            (22.5, 4.5, False, "Lazo 6/9: Der. extrema"),
            hub("Cierre Lazo 6 -> HUB"),

            # Lazo 7: Nichos inferiores + esquina inf. izq.
            (1.0, 4.5, False, "Lazo 7/9: Nichos inf."),
        ]
        + bottom_left_visit("Lazo 7/9: Esq. inf. izq.")
        + [
            (7.0, 1.15, True, "Lazo 7/9: Nichos inf."),
            (13.5, 1.15, True, "Lazo 7/9: Nichos inf."),
            (20.0, 1.15, True, "Lazo 7/9: Nichos inf."),
            (27.0, 1.15, True, "Lazo 7/9: Nichos inf."),
            (32.0, 0.95, True, "Lazo 7/9: Nichos inf."),
            (27.0, 1.15, False, "Lazo 7/9: Nichos inf."),
            (27.0, 4.5, False, "Lazo 7/9: Nichos inf."),
            hub("Cierre Lazo 7 -> HUB"),

            # Lazo 8: Perímetro horario + segunda pasada bolsillo E5
            (1.0, 4.5, False, "Lazo 8/9: Perím. hor."),
            (1.0, 16.60, True, "Lazo 8/9: Perím. hor."),
            (15.5, 16.60, True, "Lazo 8/9: Perím. hor."),
            (32.0, 16.60, True, "Lazo 8/9: Perím. hor."),
        ]
        + rack5_pocket_visit("Lazo 8/9: Bolsillo E5")
        + [
            (32.0, 0.95, False, "Lazo 8/9: Perím. hor."),
            (27.0, 1.15, False, "Lazo 8/9: Perím. hor."),
            (27.0, 4.5, False, "Lazo 8/9: Perím. hor."),
            hub("Cierre Lazo 8 -> HUB"),

            # Lazo 9: Perímetro antihorario -> HUB
            (27.0, 4.5, False, "Lazo 9/9: Perím. antih."),
            (27.0, 16.60, False, "Lazo 9/9: Perím. antih."),
            (1.0, 16.60, False, "Lazo 9/9: Perím. antih."),
            (1.0, 1.15, True, "Lazo 9/9: Perím. antih."),
            (15.5, 1.15, False, "Lazo 9/9: Perím. antih."),
            hub("Cierre final -> HUB"),
        ]
    )


def build_route_hub_b() -> list:
    return (
        [
            (0.5, 0.5, True, "Anclaje origen"),
        ]
        + bottom_left_visit("Init: Esq. inf. izq.")
        + [
            (1.0, 4.5, False, "Init -> HUB"),
            hub("HUB ancla inicial"),

            # Lazo 1: Centro inverso primero
            (17.6, 5.8, False, "Lazo 1/9: Centro"),
            (17.6, 16.60, True, "Lazo 1/9: Centro"),
            (13.45, 16.60, True, "Lazo 1/9: Centro"),
            (13.45, 5.8, False, "Lazo 1/9: Centro"),
            (15.5, 1.15, True, "Lazo 1/9: Centro"),
            hub("Cierre Lazo 1 -> HUB"),

            # Lazo 2: Der. media primero
            (22.5, 4.5, False, "Lazo 2/9: Der. media"),
            (22.5, 5.8, False, "Lazo 2/9: Der. media"),
            (22.5, 16.60, True, "Lazo 2/9: Der. media"),
            (27.0, 16.60, True, "Lazo 2/9: Der. media"),
            (27.0, 5.8, True, "Lazo 2/9: Der. media"),
            (23.5, 1.15, True, "Lazo 2/9: Der. media"),
            (19.5, 1.15, False, "Lazo 2/9: Der. media"),
            hub("Cierre Lazo 2 -> HUB"),

            # Lazo 3: Der. extrema
            (27.0, 4.5, False, "Lazo 3/9: Der. extrema"),
            (27.0, 1.15, True, "Lazo 3/9: Der. extrema"),
            (32.0, 0.95, True, "Lazo 3/9: Der. extrema"),
            (32.0, 6.0, False, "Lazo 3/9: Der. extrema"),
            (32.0, 16.60, True, "Lazo 3/9: Der. extrema"),
            (27.0, 16.60, False, "Lazo 3/9: Der. extrema"),
            (22.5, 16.60, False, "Lazo 3/9: Der. extrema"),
            (22.5, 5.8, False, "Lazo 3/9: Der. extrema"),
            hub("Cierre Lazo 3 -> HUB"),

            # Lazo 4: Izq. media
            (9.0, 4.5, False, "Lazo 4/9: Izq. media"),
            (9.0, 5.8, False, "Lazo 4/9: Izq. media"),
            (9.0, 16.60, True, "Lazo 4/9: Izq. media"),
            (6.0, 16.60, True, "Lazo 4/9: Izq. media"),
            (6.0, 5.8, False, "Lazo 4/9: Izq. media"),
            (6.0, 1.15, True, "Lazo 4/9: Izq. media"),
            (11.5, 1.15, False, "Lazo 4/9: Izq. media"),
            hub("Cierre Lazo 4 -> HUB"),

            # Lazo 5: Izq. extrema + esquina inf. izq.
            (6.0, 4.5, False, "Lazo 5/9: Izq. extrema"),
            (1.0, 4.5, False, "Lazo 5/9: Izq. extrema"),
            (1.0, 16.60, True, "Lazo 5/9: Izq. extrema"),
            (6.0, 16.60, False, "Lazo 5/9: Izq. extrema"),
            (6.0, 5.8, False, "Lazo 5/9: Izq. extrema"),
            (1.0, 5.8, False, "Lazo 5/9: Izq. extrema"),
        ]
        + bottom_left_visit("Lazo 5/9: Esq. inf. izq.")
        + [
            (7.0, 1.15, True, "Lazo 5/9: Izq. extrema"),
            (13.5, 1.15, True, "Lazo 5/9: Izq. extrema"),
            hub("Cierre Lazo 5 -> HUB"),

            # Lazo 6: Centro directo (refuerzo bidireccional)
            (13.45, 5.8, False, "Lazo 6/9: Centro dir."),
            (13.45, 16.60, False, "Lazo 6/9: Centro dir."),
            (17.6, 16.60, False, "Lazo 6/9: Centro dir."),
            (17.6, 5.8, False, "Lazo 6/9: Centro dir."),
            (20.0, 1.15, True, "Lazo 6/9: Centro dir."),
            (27.0, 1.15, True, "Lazo 6/9: Centro dir."),
            (27.0, 4.5, False, "Lazo 6/9: Centro dir."),
            hub("Cierre Lazo 6 -> HUB"),

            # Lazo 7: Perímetro antihorario
            (27.0, 4.5, False, "Lazo 7/8: Perím. antih."),
            (27.0, 1.15, False, "Lazo 7/8: Perím. antih."),
            (32.0, 0.95, True, "Lazo 7/8: Perím. antih."),
            (32.0, 16.60, True, "Lazo 7/8: Perím. antih."),
            (15.5, 16.60, True, "Lazo 7/8: Perím. antih."),
            (1.0, 16.60, True, "Lazo 7/8: Perím. antih."),
            (1.0, 1.15, True, "Lazo 7/8: Perím. antih."),
            (15.5, 1.15, False, "Lazo 7/8: Perím. antih."),
            hub("Cierre Lazo 7 -> HUB"),

            # Lazo 8: Perímetro horario -> HUB final
            (1.0, 4.5, False, "Lazo 8/8: Perím. hor."),
            (1.0, 16.60, False, "Lazo 8/8: Perím. hor."),
            (27.0, 16.60, False, "Lazo 8/8: Perím. hor."),
            (27.0, 4.5, False, "Lazo 8/8: Perím. hor."),
            hub("Cierre final -> HUB"),
        ]
    )


def build_route_perimeter_a() -> list:
    return (
        [
            # Fase 1: Anclaje + esquina inf. izq. + marco exterior antihorario
            (0.5, 0.5, True, "Anclaje origen"),
        ]
        + bottom_left_visit("Marco 1: Esq. inf. izq.")
        + [
            (7.0, 1.15, True, "Marco exterior 1"),
            (13.5, 1.15, True, "Marco exterior 1"),
            (20.0, 1.15, True, "Marco exterior 1"),
            (27.0, 1.15, True, "Marco exterior 1"),
            (32.0, 0.95, True, "Marco exterior 1"),
        ]
        + rack5_pocket_visit("Marco 1: Bolsillo E5")
        + [
            (32.0, 16.60, True, "Marco exterior 1"),
            (22.5, 16.60, True, "Marco exterior 1"),
            (13.45, 16.60, True, "Marco exterior 1"),
            (6.0, 16.60, True, "Marco exterior 1"),
            (1.0, 16.60, True, "Marco exterior 1"),
            (1.0, 5.8, False, "Marco exterior 1"),
            (1.0, 1.15, True, "Cierre marco 1"),

            # Fase 2: Marco exterior horario -> HUB
            (1.0, 16.60, False, "Marco exterior 2"),
            (15.5, 16.60, True, "Marco exterior 2"),
            (32.0, 16.60, False, "Marco exterior 2"),
            (32.0, 0.95, False, "Marco exterior 2"),
            (27.0, 1.15, False, "Marco exterior 2"),
            (15.5, 1.15, False, "Marco exterior 2"),
            hub("HUB central"),

            # Fase 3: Pasillos interiores izq -> der
            (6.0, 4.5, False, "Pasillos izq->der"),
            (6.0, 16.60, False, "Pasillos izq->der"),
            (9.0, 16.60, True, "Pasillos izq->der"),
            (9.0, 5.8, False, "Pasillos izq->der"),
            (13.45, 5.8, False, "Pasillos izq->der"),
            (13.45, 16.60, True, "Pasillos izq->der"),
            (17.6, 16.60, True, "Pasillos izq->der"),
            (17.6, 5.8, False, "Pasillos izq->der"),
            (22.5, 5.8, False, "Pasillos izq->der"),
            (22.5, 16.60, True, "Pasillos izq->der"),
            (27.0, 16.60, True, "Pasillos izq->der"),
            (27.0, 5.8, True, "Pasillos izq->der"),
            (27.0, 1.15, False, "Pasillos izq->der"),
            hub("HUB intermedio"),

            # Fase 4: Pasillos interiores der -> izq + esquina inf. izq.
            (27.0, 4.5, False, "Pasillos der->izq"),
            (27.0, 16.60, False, "Pasillos der->izq"),
            (22.5, 16.60, False, "Pasillos der->izq"),
            (22.5, 5.8, False, "Pasillos der->izq"),
            (17.6, 5.8, False, "Pasillos der->izq"),
            (17.6, 16.60, False, "Pasillos der->izq"),
            (13.45, 16.60, False, "Pasillos der->izq"),
            (13.45, 5.8, False, "Pasillos der->izq"),
            (9.0, 5.8, False, "Pasillos der->izq"),
            (9.0, 16.60, False, "Pasillos der->izq"),
            (6.0, 16.60, False, "Pasillos der->izq"),
            (6.0, 5.8, False, "Pasillos der->izq"),
            (6.0, 1.15, True, "Pasillos der->izq"),
            (1.0, 1.15, False, "Pasillos der->izq"),
        ]
        + bottom_left_visit("Cierre: Esq. inf. izq.")
        + [
            # Fase 5: Cierre final por pasillo medio, bolsillo E5 y perímetro
            (1.0, 4.5, False, "Cierre final"),
            (27.0, 4.5, True, "Cierre final"),
            (27.0, 1.15, False, "Cierre final"),
            (32.0, 0.95, True, "Cierre final"),
        ]
        + rack5_pocket_visit("Cierre: Bolsillo E5")
        + [
            (32.0, 16.60, False, "Cierre final"),
            (1.0, 16.60, False, "Cierre final"),
            (1.0, 4.5, False, "Cierre final"),
            hub("Cierre final -> HUB"),
        ]
    )


def build_route_perimeter_b() -> list:
    return (
        [
            # Fase 1: Anclaje + marco exterior horario primero (subiendo por pasillo 1)
            (0.5, 0.5, True, "Anclaje origen"),
        ]
        + bottom_left_visit("Marco 1: Esq. inf. izq.")
        + [
            (1.0, 5.8, False, "Marco horario 1"),
            (1.0, 16.60, True, "Marco horario 1"),
            (9.0, 16.60, True, "Marco horario 1"),
            (17.6, 16.60, True, "Marco horario 1"),
            (27.0, 16.60, True, "Marco horario 1"),
            (32.0, 16.60, True, "Marco horario 1"),
            (32.0, 6.0, False, "Marco horario 1"),
            (32.0, 0.95, True, "Marco horario 1"),
            (27.0, 1.15, True, "Marco horario 1"),
            (20.0, 1.15, True, "Marco horario 1"),
            (13.5, 1.15, True, "Marco horario 1"),
            (7.0, 1.15, True, "Marco horario 1"),
            (1.0, 1.15, True, "Cierre marco 1"),

            # Fase 2: Retorno al HUB y pasillos en pares con cierre al HUB
            (1.0, 4.5, False, "Hacia HUB"),
            hub("HUB ancla"),

            # Par 1: Pasillos 3 y 4
            (13.45, 5.8, False, "Par 1: Pasillos 3-4"),
            (13.45, 16.60, True, "Par 1: Pasillos 3-4"),
            (17.6, 16.60, True, "Par 1: Pasillos 3-4"),
            (17.6, 5.8, False, "Par 1: Pasillos 3-4"),
            hub("Cierre Par 1 -> HUB"),

            # Par 2: Pasillos 2b y 2a
            (9.0, 5.8, False, "Par 2: Pasillos 2"),
            (9.0, 16.60, True, "Par 2: Pasillos 2"),
            (6.0, 16.60, True, "Par 2: Pasillos 2"),
            (6.0, 5.8, False, "Par 2: Pasillos 2"),
            (6.0, 1.15, True, "Par 2: Pasillos 2"),
            (13.5, 1.15, False, "Par 2: Pasillos 2"),
            hub("Cierre Par 2 -> HUB"),

            # Par 3: Pasillos 5a y 5b
            (22.5, 5.8, False, "Par 3: Pasillos 5"),
            (22.5, 16.60, True, "Par 3: Pasillos 5"),
            (27.0, 16.60, True, "Par 3: Pasillos 5"),
            (27.0, 5.8, True, "Par 3: Pasillos 5"),
            (27.0, 1.15, False, "Par 3: Pasillos 5"),
            (20.0, 1.15, False, "Par 3: Pasillos 5"),
            hub("Cierre Par 3 -> HUB"),

            # Par 4: Refuerzo inverso pasillos 4->3 y 2a->2b
            (17.6, 5.8, False, "Refuerzo inverso"),
            (17.6, 16.60, False, "Refuerzo inverso"),
            (13.45, 16.60, False, "Refuerzo inverso"),
            (13.45, 5.8, False, "Refuerzo inverso"),
            (6.0, 5.8, False, "Refuerzo inverso"),
            (6.0, 16.60, False, "Refuerzo inverso"),
            (1.0, 16.60, True, "Refuerzo inverso"),
            (1.0, 1.15, False, "Refuerzo inverso"),
        ]
        + bottom_left_visit("Cierre: Esq. inf. izq.")
        + [
            # Fase 3: Marco antihorario final -> HUB
            (27.0, 1.15, False, "Marco final antih."),
            (32.0, 0.95, True, "Marco final antih."),
            (32.0, 16.60, False, "Marco final antih."),
            (1.0, 16.60, False, "Marco final antih."),
            (1.0, 4.5, False, "Marco final antih."),
            hub("Cierre final -> HUB"),
        ]
    )


STRATEGIES = {
    "hub_a": build_route_hub_a,
    "hub_b": build_route_hub_b,
    "perimeter_a": build_route_perimeter_a,
    "perimeter_b": build_route_perimeter_b,
}


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class AutoSlamRunner(Node):
    def __init__(self, strategy: str, route: list, speed_scale: float = 1.0) -> None:
        super().__init__(f'auto_slam_{strategy}')
        self.strategy = strategy
        self.route = route
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.sub_pose = self.create_subscription(Pose, '/real_pose', self.pose_cb, 10)

        self.x = None
        self.y = None
        self.yaw = None

        self.idx = 0
        self.state = 'WAIT_POSE'
        self.spin_accum = 0.0
        self.last_yaw = None
        self.pause_until = 0.0
        self.done = False
        self.start_time = time.monotonic()

        self.v_max = 0.45 * speed_scale
        self.w_max = 0.45 * speed_scale
        self.w_spin = 0.40 * speed_scale
        self.pos_tol = 0.16
        self.ang_tol = 0.06

        self.timer = self.create_timer(0.05, self.step)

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
                f'[{self.strategy}] Pose inicial ({self.x:.2f}, {self.y:.2f}, yaw={self.yaw:.2f}). '
                f'Iniciando {len(self.route)} waypoints...'
            )
            self.state = 'TURN'
            return

        if self.state == 'PAUSE':
            self.send_vel(0.0, 0.0)
            if now >= self.pause_until:
                if self.idx >= len(self.route):
                    elapsed = now - self.start_time
                    self.get_logger().info(
                        f'[{self.strategy}] Completado en {elapsed:.1f}s ({elapsed/60.0:.1f}m).'
                    )
                    self.done = True
                else:
                    self.state = 'TURN'
            return

        tx, ty, do_spin, phase = self.route[self.idx]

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
                self.pause_until = now + (6.0 if self.idx >= len(self.route) else 0.5)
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
                f'[{self.strategy}] [{self.idx + 1}/{len(self.route)}] {phase} '
                f'-> ({tx:.2f}, {ty:.2f}) | t={elapsed_m:.1f}m'
                + (' | giro 360°' if do_spin else '')
            )
            if do_spin:
                self.state = 'PRE_SPIN'
                self.pause_until = now + 0.5
            else:
                self.idx += 1
                self.state = 'PAUSE'
                self.pause_until = now + (6.0 if self.idx >= len(self.route) else 0.25)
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
    parser = argparse.ArgumentParser(description='Torneo SLAM default del lab (4 estrategias).')
    parser.add_argument('--strategy', choices=list(STRATEGIES.keys()), default='hub_a')
    parser.add_argument('--speed-scale', type=float, default=1.0)
    parser.add_argument('--save-map', default='')
    args, ros_args = parser.parse_known_args()

    route = STRATEGIES[args.strategy]()
    rclpy.init(args=ros_args)
    node = AutoSlamRunner(args.strategy, route, speed_scale=args.speed_scale)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.send_vel(0.0, 0.0)
        finished = node.done
        node.destroy_node()
        rclpy.shutdown()

    if finished and args.save_map:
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
