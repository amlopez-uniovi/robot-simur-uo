"""Adaptación del ciclo síncrono de Webots."""

from ..interfaces.isynchronous_simulation import ISynchronousSimulation

try:
    from controller import Robot as _WebotsRobot
except ImportError:
    class _WebotsRobot:
        def __init__(self):
            raise RuntimeError(
                "El módulo controller solo está disponible dentro de Webots."
            )


class WebotsSimulation(ISynchronousSimulation):
    """Simulación síncrona controlada mediante la API de Webots."""

    def __init__(self, time_step=64):
        super().__init__()
        self.time_step = time_step
        self.webots_robot = _WebotsRobot()

    def step(self):
        """Avanza Webots y devuelve ``False`` cuando termina la simulación."""
        result = self.webots_robot.step(self.time_step)

        if result == -1:
            return False

        self._has_completed_step = True
        return True
