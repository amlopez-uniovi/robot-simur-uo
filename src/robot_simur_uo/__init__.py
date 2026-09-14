"""Herramientas docentes para controlar robots móviles."""

from importlib.metadata import PackageNotFoundError, version

from .controllers import (
    NavigationController,
    NavigationLookAhead,
    PotentialFieldRangeScanController,
    RandomNavigationController,
    ReactiveNavigationRangeScanController,
    WaypointNavigationController,
)
from .interfaces import IDifferentialRobot, IRobotBase, ISynchronousSimulation
from .utils import LidarManager, RobotPose, polar_to_cartesian, transform_points
from .webots import (
    EPuck,
    RosBot,
    WebotsDifferentialRobotWithLidarGpsCompass,
    WebotsSimulation,
)

try:
    __version__ = version("robot-simur-uo")
except PackageNotFoundError:
    __version__ = "unknown"

__all__ = [
    "EPuck",
    "IDifferentialRobot",
    "IRobotBase",
    "ISynchronousSimulation",
    "LidarManager",
    "NavigationController",
    "NavigationLookAhead",
    "PotentialFieldRangeScanController",
    "RandomNavigationController",
    "ReactiveNavigationRangeScanController",
    "RobotPose",
    "RosBot",
    "WaypointNavigationController",
    "WebotsDifferentialRobotWithLidarGpsCompass",
    "WebotsSimulation",
    "polar_to_cartesian",
    "transform_points",
]
