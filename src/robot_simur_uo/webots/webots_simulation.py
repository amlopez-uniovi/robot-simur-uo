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
    """Adapta el ciclo síncrono de Webots al contrato de simulación.

    La clase mantiene una única instancia de ``controller.Robot`` y el paso
    temporal compartido por los robots del entorno. De este modo, los robots
    acceden a sus dispositivos, pero no son responsables de hacer avanzar el
    reloj del mundo.

    Aunque actualmente sea una envoltura pequeña, preserva la separación entre
    simulación y robot y deja un lugar claro para futuras responsabilidades del
    entorno (tiempo simulado, reinicio, finalización o coordinación de varios
    robots). Además, permite que otros simuladores síncronos implementen el
    mismo ciclo sin modificar los controladores ni atribuirles ``step()`` a
    los robots.
    """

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
