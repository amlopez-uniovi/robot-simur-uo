"""Contrato común para simuladores que avanzan de forma síncrona."""

from abc import ABC, abstractmethod


class ISynchronousSimulation(ABC):
    """Entorno de simulación cuyo tiempo avanza mediante ``step()``."""

    def __init__(self):
        self._has_completed_step = False

    @abstractmethod
    def step(self):
        """Avanza un paso y devuelve ``True`` mientras la simulación continúe."""
        pass

    def has_completed_step(self):
        """Indica si ya se ha completado al menos un paso de simulación."""
        return self._has_completed_step
