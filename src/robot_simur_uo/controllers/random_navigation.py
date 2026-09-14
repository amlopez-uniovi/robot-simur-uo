"""Navegación hacia objetivos aleatorios."""

import random

from .navigation import NavigationController


class RandomNavigationController(NavigationController):
    """Elige un nuevo objetivo aleatorio al alcanzar el objetivo actual."""

    def __init__(
        self,
        workspace_bounds=(-2.0, 2.0, -2.0, 2.0),
        linear_gain=1.0,
        steering_gain=2.0,
        goal_tolerance=0.15,
    ):
        super().__init__(linear_gain, steering_gain)
        self.min_x, self.max_x, self.min_y, self.max_y = workspace_bounds
        self.tolerance = goal_tolerance

    def choose_new_target(self):
        """Elige un punto al azar dentro de los límites indicados."""
        x = random.uniform(self.min_x, self.max_x)
        y = random.uniform(self.min_y, self.max_y)
        self.set_target(x, y, self.tolerance)

    def update(self, robot):
        """Elige un objetivo cuando hace falta y calcula el movimiento."""
        pose = robot.get_pose()

        if self.target_x is None or self.is_target_reached(pose.x, pose.y):
            self.choose_new_target()

        return self.calculate_control_commands(pose.x, pose.y, pose.theta)
