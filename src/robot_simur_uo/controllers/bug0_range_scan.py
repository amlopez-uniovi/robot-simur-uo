"""
Controlador de navegación Bug0 simple.

Algoritmo simple:
    1. Ir hacia el objetivo
    2. Si hay obstáculo frontal, girar a la izquierda
    3. Cuando no hay obstáculo, volver a ir al objetivo

Ejemplo:
    >>> ctrl = Bug0RangeScanController()
    >>> ctrl.set_target(1.0, 2.0)
    >>> v, w = ctrl.calculate_control_commands(0, 0, 0, front_distance=0.6)
    >>> print(v, w)
"""

from typing import Tuple
from ..capabilities import RANGE_SCAN
from .navigation import NavigationController


class Bug0RangeScanController(NavigationController):
    """
    Controlador Bug0 simple: ir al objetivo, si hay obstáculo girar a la izquierda.
    """

    required_capabilities = NavigationController.required_capabilities | {RANGE_SCAN}
    
    def __init__(self, linear_gain: float = 1.0, steering_gain: float = 2.0, obstacle_threshold: float = 0.5):
        """Inicializa el controlador Bug0 simple."""
        super().__init__(linear_gain, steering_gain)
        self.obstacle_threshold = obstacle_threshold 
        
    def calculate_control_commands(self, 
                                 current_x: float, 
                                 current_y: float, 
                                 current_angle: float,
                                 front_distance: float) -> Tuple[float, float]:
        """
        Bug0 simple: ir al objetivo, si hay obstáculo girar izquierda.
        
        Args:
            current_x: Posición X actual
            current_y: Posición Y actual  
            current_angle: Ángulo actual
            front_distance: Distancia frontal obtenida del barrido de distancias

        Returns:
            Tupla (velocidad_lineal, velocidad_angular)
        """
        if front_distance is None:
            raise ValueError(
                "Bug0RangeScanController necesita una distancia frontal válida"
            )
 
        if front_distance < self.obstacle_threshold:
            # Hay obstáculo: girar a la izquierda
            return 0.0, 1.0  # velocidad nula, girar izquierda
        else:
            # No hay obstáculo: ir al objetivo
            return super().calculate_control_commands(current_x, current_y, current_angle)
