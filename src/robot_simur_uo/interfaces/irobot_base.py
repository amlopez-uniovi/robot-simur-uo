"""Operaciones comunes a cualquier robot móvil."""

from abc import ABC, abstractmethod


class IRobotBase(ABC):
    """Interfaz independiente del simulador y del robot concreto."""

    def __init__(self):
        self.capabilities = set()
        self.sensor_types = set()

    def get_capabilities(self):
        """Devuelve las capacidades funcionales del robot."""
        return frozenset(self.capabilities)

    def get_sensor_types(self):
        """Devuelve los tipos de sensores físicos del robot."""
        return frozenset(self.sensor_types)

    def supports(self, required_capabilities):
        """Indica si el robot ofrece todas las capacidades solicitadas."""
        return set(required_capabilities).issubset(self.capabilities)

    def require_capabilities(self, required_capabilities, consumer_name="El componente"):
        """Genera un error claro si falta alguna capacidad."""
        missing = set(required_capabilities) - self.capabilities

        if missing:
            missing_text = ", ".join(sorted(missing))
            raise RuntimeError(
                f"{consumer_name} no es compatible con {type(self).__name__}. "
                f"Faltan las capacidades: {missing_text}."
            )

    def is_ready(self, required_capabilities=None):
        """Indica si las capacidades necesarias ya pueden utilizarse.

        Un robot ROS 2 podrá redefinir este método para esperar a que hayan
        llegado los primeros mensajes de sus sensores.
        """
        if required_capabilities is None:
            required_capabilities = self.capabilities

        return self.supports(required_capabilities)

    @abstractmethod
    def get_pose(self):
        """Devuelve la pose actual del robot."""
        pass

    @abstractmethod
    def set_drive_command(self, forward_speed, steering_speed):
        """Establece la velocidad lineal y angular del robot."""
        pass

    def stop(self):
        """Detiene el robot."""
        self.set_drive_command(0.0, 0.0)

    def cleanup(self):
        """Deja el robot detenido al finalizar el programa."""
        self.stop()

    def move_forward(self, speed=2.0):
        self.set_drive_command(speed, 0.0)

    def move_backward(self, speed=2.0):
        self.set_drive_command(-speed, 0.0)

    def turn_left(self, speed=2.0):
        self.set_drive_command(0.0, speed)

    def turn_right(self, speed=2.0):
        self.set_drive_command(0.0, -speed)
