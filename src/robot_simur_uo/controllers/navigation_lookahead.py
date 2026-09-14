"""Navegación mediante un punto de anticipación o *look-ahead*."""

import math

from .navigation import NavigationController


class NavigationLookAhead(NavigationController):
    """Dirige el robot hacia un punto situado por delante de su posición."""

    def __init__(
        self,
        linear_gain=2.0,
        steering_gain=2.0,
        lookahead_distance=0.3,
    ):
        super().__init__(linear_gain, steering_gain)
        self.lookahead_distance = lookahead_distance

    def calculate_lookahead_point(self, current_x, current_y):
        """Calcula un punto intermedio en dirección al objetivo final."""
        if self.target_x is None or self.target_y is None:
            return current_x, current_y

        dx = self.target_x - current_x
        dy = self.target_y - current_y
        distance = math.hypot(dx, dy)

        if distance <= self.lookahead_distance:
            return self.target_x, self.target_y

        direction_x = dx / distance
        direction_y = dy / distance
        lookahead_x = current_x + self.lookahead_distance * direction_x
        lookahead_y = current_y + self.lookahead_distance * direction_y
        return lookahead_x, lookahead_y

    def calculate_control_commands(self, current_x, current_y, current_angle):
        """Calcula velocidades usando el punto de anticipación."""
        if self.is_target_reached(current_x, current_y):
            return 0.0, 0.0

        lookahead_x, lookahead_y = self.calculate_lookahead_point(
            current_x,
            current_y,
        )

        dx = lookahead_x - current_x
        dy = lookahead_y - current_y
        target_angle = math.atan2(dy, dx)

        angle_error = target_angle - current_angle
        angle_error = math.atan2(math.sin(angle_error), math.cos(angle_error))

        linear_speed = self.linear_gain * math.hypot(dx, dy)
        angular_speed = self.steering_gain * angle_error
        return linear_speed, angular_speed
