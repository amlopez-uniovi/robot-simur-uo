"""Contrato común para simuladores que avanzan de forma síncrona."""

from abc import ABC, abstractmethod


class ISynchronousSimulation(ABC):
    """Contrato para entornos cuyo tiempo avanza mediante ``step()``.

    Esta abstracción mantiene el reloj de la simulación fuera del robot: un
    paso hace avanzar el entorno completo, no un robot particular. También
    proporciona un punto común para incorporar en el futuro otros simuladores
    síncronos con ciclos o necesidades de ejecución más complejos.

    No pretende representar sistemas asíncronos como ROS 2, cuyo ciclo se
    organiza mediante eventos, callbacks y temporizadores en lugar de
    llamadas a ``step()``.
    """

    def __init__(self):
        self._has_completed_step = False

    @abstractmethod
    def step(self):
        """Avanza un paso y devuelve ``True`` mientras la simulación continúe."""
        pass

    def has_completed_step(self):
        """Indica si ya se ha completado al menos un paso de simulación."""
        return self._has_completed_step
