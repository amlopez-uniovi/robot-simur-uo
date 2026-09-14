"""Base Webots para los robots diferenciales utilizados en el curso."""

import math

from ..capabilities import POSE_2D, RANGE_SCAN
from ..interfaces.idifferential_robot import IDifferentialRobot
from ..utils.coordinates import RobotPose
from ..utils.lidar_manager import LidarManager

try:
    from controller import Robot
except ImportError:
    class Robot:
        def __init__(self):
            raise RuntimeError(
                "El módulo controller solo está disponible dentro de Webots."
            )


class WebotsDifferentialRobotWithLidarGpsCompass(IDifferentialRobot):
    """Robot diferencial Webots con GPS, brújula y LiDAR."""

    def __init__(self, wheel_radius, wheel_base, time_step=64):
        super().__init__(wheel_radius, wheel_base)
        self.robot = Robot()
        self.time_step = time_step
        self._has_completed_step = False

        self._init_common_sensors()
        self._init_specific_components()
        self._declare_common_capabilities()

    def _find_device(self, possible_names):
        """Devuelve el primer dispositivo presente en Webots."""
        for name in possible_names:
            try:
                device = self.robot.getDevice(name)
                if device is not None:
                    return device
            except Exception:
                pass

        return None

    def _init_common_sensors(self):
        self.gps = self._find_device(["gps", "GPS", "Gps"])
        self.compass = self._find_device(["compass", "Compass", "COMPASS"])

        if self.gps is not None:
            self.gps.enable(self.time_step)

        if self.compass is not None:
            self.compass.enable(self.time_step)

        lidar_names = ["laser", "lidar", "Lidar", "LIDAR"]
        lidar_name = None

        for name in lidar_names:
            if self._find_device([name]) is not None:
                lidar_name = name
                break

        self.lidar_manager = None
        if lidar_name is not None:
            self.lidar_manager = LidarManager(
                self.robot,
                lidar_name,
                self.time_step,
            )
            self.lidar_manager.set_sweep_range((math.pi, -math.pi))

    def _init_specific_components(self):
        raise NotImplementedError

    def _declare_common_capabilities(self):
        if self.gps is not None:
            self.sensor_types.add("gps")

        if self.compass is not None:
            self.sensor_types.add("compass")

        if self.lidar_manager is not None:
            self.sensor_types.add("lidar")
            self.capabilities.add(RANGE_SCAN)

        if self.gps is not None and self.compass is not None:
            self.capabilities.add(POSE_2D)

    def get_gps_position(self):
        """Devuelve la posición ``[x, y, z]`` del GPS."""
        if self.gps is None:
            raise RuntimeError("El robot no dispone de GPS")

        return self.gps.getValues()

    def get_compass_orientation(self):
        """Devuelve el vector de brújula y la orientación en radianes."""
        if self.compass is None:
            raise RuntimeError("El robot no dispone de brújula")

        direction = self.compass.getValues()
        angle = math.pi / 2 - math.atan2(direction[1], direction[0])
        return direction, angle

    def get_pose(self):
        """Calcula la pose 2D a partir del GPS y la brújula."""
        position = self.get_gps_position()
        _, angle = self.get_compass_orientation()
        return RobotPose(position[0], position[1], angle)

    def get_range_scan(self):
        """Devuelve pares ``(distancia, ángulo)`` del LiDAR."""
        if self.lidar_manager is None:
            raise RuntimeError("El robot no dispone de LiDAR")

        return self.lidar_manager.get_raw_data_with_angles()

    def get_lidar_manager(self):
        """Devuelve el gestor LiDAR para las prácticas de mapeo."""
        return self.lidar_manager

    def is_ready(self, required_capabilities=None):
        """Espera al primer paso antes de permitir lecturas."""
        return self._has_completed_step and super().is_ready(required_capabilities)

    def step(self, time_step=None):
        """Avanza Webots un paso. No forma parte de ``IRobotBase``."""
        if time_step is None:
            time_step = self.time_step

        result = self.robot.step(time_step)

        if result != -1:
            self._has_completed_step = True

        return result
