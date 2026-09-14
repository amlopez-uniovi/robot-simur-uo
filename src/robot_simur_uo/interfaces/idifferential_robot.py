"""Interfaz para robots con tracción diferencial."""

from abc import abstractmethod

from ..capabilities import DIFFERENTIAL_DRIVE
from .irobot_base import IRobotBase


class IDifferentialRobot(IRobotBase):
    """Convierte un comando ``(velocidad, giro)`` en velocidades de ruedas."""

    def __init__(self, wheel_radius, wheel_base):
        super().__init__()
        self.wheel_radius = wheel_radius
        self.wheel_base = wheel_base
        self.capabilities.add(DIFFERENTIAL_DRIVE)

    @abstractmethod
    def set_differential_motor_velocities(self, left_speed, right_speed):
        """Aplica las velocidades angulares de las ruedas."""
        pass

    def set_drive_command(self, forward_speed, steering_speed):
        """Convierte velocidad lineal y angular en velocidades de ruedas."""
        wheel_speed = forward_speed / self.wheel_radius
        turn_difference = (
            steering_speed * self.wheel_base / (2.0 * self.wheel_radius)
        )

        left_speed = wheel_speed - turn_difference
        right_speed = wheel_speed + turn_difference

        self.set_differential_motor_velocities(left_speed, right_speed)
