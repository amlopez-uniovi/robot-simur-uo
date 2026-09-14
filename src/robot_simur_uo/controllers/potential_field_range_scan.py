"""Navegación mediante campos potenciales y un barrido de distancias."""

import math

from ..capabilities import RANGE_SCAN
from .navigation import NavigationController


class PotentialFieldRangeScanController(NavigationController):
    """Combina una fuerza atractiva y otra repulsiva."""

    required_capabilities = NavigationController.required_capabilities | {RANGE_SCAN}

    def __init__(
        self,
        linear_gain=1.0,
        steering_gain=2.0,
        attraction_gain=1.0,
        repulsion_gain=0.2,
        repulsion_threshold=1.0,
    ):
        super().__init__(linear_gain, steering_gain)
        self.attraction_gain = attraction_gain
        self.repulsion_gain = repulsion_gain
        self.repulsion_threshold = repulsion_threshold

    def get_closest_obstacle(self, robot, pose):
        """Devuelve la posición global del obstáculo más cercano."""
        closest_distance = float("inf")
        closest_angle = 0.0

        for distance, angle in robot.get_range_scan():
            is_valid = distance > 0.0 and math.isfinite(distance)
            if is_valid and distance < closest_distance:
                closest_distance = distance
                closest_angle = angle

        if not math.isfinite(closest_distance):
            return None

        obstacle_angle = pose.theta + closest_angle
        obstacle_x = pose.x + closest_distance * math.cos(obstacle_angle)
        obstacle_y = pose.y + closest_distance * math.sin(obstacle_angle)
        return obstacle_x, obstacle_y

    def update(self, robot):
        """Lee pose y LiDAR y devuelve el siguiente comando."""
        pose = robot.get_pose()
        obstacle = self.get_closest_obstacle(robot, pose)
        return self.calculate_control_commands(
            pose.x,
            pose.y,
            pose.theta,
            obstacle,
        )

    def calculate_control_commands(
        self,
        current_x,
        current_y,
        current_angle,
        obstacle,
    ):
        """Convierte la fuerza resultante en velocidad lineal y angular."""
        if self.target_x is None or self.target_y is None:
            return 0.0, 0.0

        if self.is_target_reached(current_x, current_y):
            return 0.0, 0.0

        attractive_x = self.attraction_gain * (self.target_x - current_x)
        attractive_y = self.attraction_gain * (self.target_y - current_y)

        repulsive_x = 0.0
        repulsive_y = 0.0

        if obstacle is not None:
            obstacle_x, obstacle_y = obstacle
            away_x = current_x - obstacle_x
            away_y = current_y - obstacle_y
            obstacle_distance = math.hypot(away_x, away_y)

            if 0.0 < obstacle_distance < self.repulsion_threshold:
                strength = self.repulsion_gain * (
                    1.0 / obstacle_distance - 1.0 / self.repulsion_threshold
                )
                repulsive_x = strength * away_x / obstacle_distance
                repulsive_y = strength * away_y / obstacle_distance

        force_x = attractive_x + repulsive_x
        force_y = attractive_y + repulsive_y
        force_angle = math.atan2(force_y, force_x)

        angle_error = force_angle - current_angle
        angle_error = math.atan2(math.sin(angle_error), math.cos(angle_error))

        linear_speed = self.linear_gain * math.hypot(force_x, force_y)
        angular_speed = self.steering_gain * angle_error
        return linear_speed, angular_speed
