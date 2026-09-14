"""Interfaces de robot independientes del entorno de ejecución."""

from .irobot_base import IRobotBase
from .idifferential_robot import IDifferentialRobot

__all__ = [
    'IRobotBase',
    'IDifferentialRobot',
]
