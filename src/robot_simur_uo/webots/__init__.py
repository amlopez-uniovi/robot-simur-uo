"""
Módulo webots para robot_simur_uo.

Contiene las clases para interactuar con robots en Webots:
	- WebotsDifferentialRobotWithLidarGpsCompass: base diferencial con LiDAR, GPS y brújula
	- EPuck: Implementación específica para robot E-puck
	- RosBot: Implementación específica para robot RosBot
"""

from .webots_differential_robot_with_lidar_gps_compass import (
    WebotsDifferentialRobotWithLidarGpsCompass,
)
from .epuck_robot import EPuck
from .rosbot_robot import RosBot

__all__ = ['WebotsDifferentialRobotWithLidarGpsCompass', 'EPuck', 'RosBot']
