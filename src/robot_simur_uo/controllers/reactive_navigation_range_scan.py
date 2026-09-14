"""Navegación reactiva con detección frontal de obstáculos."""

import math

from ..capabilities import RANGE_SCAN
from .navigation import NavigationController


class ReactiveNavigationRangeScanController(NavigationController):
    """Avanza al objetivo y gira cuando encuentra un obstáculo delante."""

    required_capabilities = NavigationController.required_capabilities | {RANGE_SCAN}

    def __init__(
        self,
        linear_gain=1.0,
        steering_gain=2.0,
        obstacle_threshold=0.5,
        turn_speed=1.0,
    ):
        super().__init__(linear_gain, steering_gain)
        self.obstacle_threshold = obstacle_threshold
        self.turn_speed = turn_speed

    def get_front_distance(self, robot):
        """Devuelve la menor distancia del sector frontal del barrido."""
        front_distance = float("inf")

        for distance, angle in robot.get_range_scan():
            is_in_front = -math.pi / 4 <= angle <= math.pi / 4
            is_valid = distance > 0.0 and math.isfinite(distance)

            if is_in_front and is_valid and distance < front_distance:
                front_distance = distance

        return front_distance

    def update(self, robot):
        """Lee pose y distancia frontal y devuelve el siguiente comando."""
        pose = robot.get_pose()
        front_distance = self.get_front_distance(robot)
        return self.calculate_control_commands(
            pose.x,
            pose.y,
            pose.theta,
            front_distance,
        )

    def calculate_control_commands(
        self,
        current_x,
        current_y,
        current_angle,
        front_distance,
    ):
        """Gira ante un obstáculo; en otro caso avanza hacia el objetivo."""
        if self.target_x is None or self.target_y is None:
            return 0.0, 0.0

        if self.is_target_reached(current_x, current_y):
            return 0.0, 0.0

        if front_distance < self.obstacle_threshold:
            return 0.0, self.turn_speed

        return super().calculate_control_commands(
            current_x,
            current_y,
            current_angle,
        )
