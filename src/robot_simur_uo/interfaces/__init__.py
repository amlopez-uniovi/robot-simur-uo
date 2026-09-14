"""Interfaces de robot independientes del entorno de ejecución."""

from .irobot_base import IRobotBase
from .idifferential_robot import IDifferentialRobot
from .isynchronous_simulation import ISynchronousSimulation

__all__ = [
    'IRobotBase',
    'IDifferentialRobot',
    'ISynchronousSimulation',
]
