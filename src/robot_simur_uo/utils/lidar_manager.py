"""Acceso sencillo a un LiDAR de Webots."""

import math

from .coordinates import is_angle_in_range


class LidarManager:
    """Habilita el LiDAR y devuelve sus distancias con sus ángulos."""

    def __init__(self, robot, device_name="laser", time_step=32):
        self.lidar = robot.getDevice(device_name)
        self.lidar.enable(time_step)
        self.lidar.enablePointCloud()

        self.range_count = self.lidar.getNumberOfPoints()
        self.min_range = self.lidar.getMinRange()
        self.max_range = self.lidar.getMaxRange()
        self.fov = self.lidar.getFov()
        self.set_sweep_range((math.pi, -math.pi))

    def set_sweep_range(self, sweep_range):
        """Establece los ángulos inicial y final del barrido."""
        start_angle, end_angle = sweep_range
        self.angles = []

        if self.range_count == 1:
            self.angles.append(start_angle)
            return

        angle_step = (end_angle - start_angle) / (self.range_count - 1)

        for index in range(self.range_count):
            self.angles.append(start_angle + index * angle_step)

    def get_raw_data(self):
        """Devuelve las distancias del último barrido."""
        return list(self.lidar.getRangeImage())

    def get_raw_data_with_angles(self):
        """Devuelve pares ``(distancia, ángulo)``."""
        distances = self.get_raw_data()
        return list(zip(distances, self.angles))

    def get_range_count(self):
        return self.range_count

    def get_min_range(self):
        return self.min_range

    def get_max_range(self):
        return self.max_range

    def get_fov(self):
        return self.fov

    def get_closest_obstacle_in_angle_range(self, angle_min, angle_max):
        """Devuelve ángulo y distancia del obstáculo más cercano de un sector."""
        closest_angle = float("inf")
        closest_distance = float("inf")

        for distance, angle in self.get_raw_data_with_angles():
            is_valid = distance > 0.0 and math.isfinite(distance)
            is_inside = is_angle_in_range(angle, angle_min, angle_max)

            if is_valid and is_inside and distance < closest_distance:
                closest_angle = angle
                closest_distance = distance

        return closest_angle, closest_distance

    def get_obstacle_points_xy(self):
        """Separa puntos ocupados y puntos libres en coordenadas locales."""
        obstacles = []
        free_points = []

        for distance, angle in self.get_raw_data_with_angles():
            if distance > 0.0 and math.isfinite(distance):
                x = distance * math.cos(angle)
                y = distance * math.sin(angle)
                obstacles.append((x, y))
            elif math.isinf(distance):
                x = self.max_range * math.cos(angle)
                y = self.max_range * math.sin(angle)
                free_points.append((x, y))

        return obstacles, free_points
