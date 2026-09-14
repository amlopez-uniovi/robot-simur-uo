"""Controlador proporcional para dirigir un robot hacia un punto."""

import math

from ..capabilities import DIFFERENTIAL_DRIVE, POSE_2D


class NavigationController:
    """Calcula velocidades para avanzar hacia un objetivo ``(x, y)``."""

    required_capabilities = frozenset({DIFFERENTIAL_DRIVE, POSE_2D})

    def __init__(self, linear_gain=2.0, steering_gain=2.0):
        self.linear_gain = linear_gain
        self.steering_gain = steering_gain
        self.target_x = None
        self.target_y = None
        self.tolerance = 0.1

    def check_compatibility(self, robot):
        """Comprueba que el robot tiene las capacidades necesarias."""
        robot.require_capabilities(
            self.required_capabilities,
            consumer_name=type(self).__name__,
        )

    def set_target(self, x, y, tol=0.1):
        """Establece el objetivo y la tolerancia en metros."""
        self.target_x = x
        self.target_y = y
        self.tolerance = tol

    def update(self, robot):
        """Lee la pose del robot y devuelve ``(velocidad, giro)``."""
        pose = robot.get_pose()
        return self.calculate_control_commands(pose.x, pose.y, pose.theta)

    def calculate_direction_to_target(self, current_x, current_y, current_angle):
        """Devuelve el error angular y la distancia hasta el objetivo."""
        if self.target_x is None or self.target_y is None:
            return 0.0, 0.0

        dx = self.target_x - current_x
        dy = self.target_y - current_y
        target_angle = math.atan2(dy, dx)

        angle_error = target_angle - current_angle
        angle_error = math.atan2(math.sin(angle_error), math.cos(angle_error))
        distance = math.hypot(dx, dy)

        return angle_error, distance

    def calculate_control_commands(self, current_x, current_y, current_angle):
        """Calcula un control proporcional para alcanzar el objetivo."""
        angle_error, distance = self.calculate_direction_to_target(
            current_x,
            current_y,
            current_angle,
        )

        if distance < self.tolerance:
            return 0.0, 0.0

        linear_speed = self.linear_gain * distance
        angular_speed = self.steering_gain * angle_error
        return linear_speed, angular_speed

    def is_target_reached(self, current_x, current_y):
        """Indica si la posición está dentro de la tolerancia del objetivo."""
        if self.target_x is None or self.target_y is None:
            return False

        dx = self.target_x - current_x
        dy = self.target_y - current_y
        return math.hypot(dx, dy) < self.tolerance
