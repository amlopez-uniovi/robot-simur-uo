"""Operaciones geométricas básicas en dos dimensiones."""

import math


def is_angle_in_range(angle, angle_min, angle_max):
    """Indica si un ángulo pertenece a un intervalo circular."""
    full_turn = 2.0 * math.pi
    angle = angle % full_turn
    angle_min = angle_min % full_turn
    angle_max = angle_max % full_turn

    if angle_min == angle_max:
        return True

    if angle_min < angle_max:
        return angle_min <= angle <= angle_max

    return angle >= angle_min or angle <= angle_max


def transform_points(points, pose):
    """Transforma puntos locales al sistema de coordenadas global."""
    robot_x, robot_y, robot_angle = pose
    cosine = math.cos(robot_angle)
    sine = math.sin(robot_angle)
    transformed_points = []

    for point_x, point_y in points:
        global_x = robot_x + point_x * cosine - point_y * sine
        global_y = robot_y + point_x * sine + point_y * cosine
        transformed_points.append((global_x, global_y))

    return transformed_points


def polar_to_cartesian(points):
    """Convierte pares ``(ángulo, distancia)`` en puntos ``(x, y)``."""
    cartesian_points = []

    for angle, distance in points:
        x = distance * math.cos(angle)
        y = distance * math.sin(angle)
        cartesian_points.append((x, y))

    return cartesian_points


class RobotPose:
    """Posición ``(x, y)`` y orientación ``theta`` de un robot."""

    def __init__(self, x=0.0, y=0.0, theta=0.0):
        self.x = x
        self.y = y
        self.theta = theta

    def to_tuple(self):
        return self.x, self.y, self.theta

    def __str__(self):
        return f"RobotPose(x={self.x:.2f}, y={self.y:.2f}, theta={self.theta:.2f})"

    def __repr__(self):
        return self.__str__()
