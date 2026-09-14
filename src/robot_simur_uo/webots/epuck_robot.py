"""Configuración del robot e-puck utilizado en Webots."""

from ..capabilities import PROXIMITY_DISTANCES, RGB_IMAGE
from .webots_differential_robot_with_lidar_gps_compass import (
    WebotsDifferentialRobotWithLidarGpsCompass,
)


class EPuck(WebotsDifferentialRobotWithLidarGpsCompass):
    """e-puck con motores, sensores de proximidad y cámara RGB."""

    def __init__(self, simulation):
        self.distance_sensor_names = [
            "ps0",
            "ps1",
            "ps2",
            "ps3",
            "ps4",
            "ps5",
            "ps6",
            "ps7",
        ]

        super().__init__(simulation, wheel_radius=0.0205, wheel_base=0.052)

        self.max_velocity = 6.28 * 0.99
        self.sensor_types.update({"distance_sensors", "rgb_camera"})
        self.capabilities.update({PROXIMITY_DISTANCES, RGB_IMAGE})

    def _init_specific_components(self):
        self._init_motors()
        self._init_distance_sensors()
        self.rgb_camera = self.webots_robot.getDevice("camera")
        self.rgb_camera.enable(self.time_step)

    def _init_motors(self):
        self.left_motor = self.webots_robot.getDevice("left wheel motor")
        self.right_motor = self.webots_robot.getDevice("right wheel motor")

        self.left_motor.setPosition(float("inf"))
        self.right_motor.setPosition(float("inf"))
        self.left_motor.setVelocity(0.0)
        self.right_motor.setVelocity(0.0)

    def _init_distance_sensors(self):
        self.distance_sensors = []

        for name in self.distance_sensor_names:
            sensor = self.webots_robot.getDevice(name)
            sensor.enable(self.time_step)
            self.distance_sensors.append(sensor)

    def get_distance_sensor_values(self):
        """Devuelve las ocho lecturas de proximidad."""
        values = []

        for sensor in self.distance_sensors:
            values.append(sensor.getValue())

        return values

    def get_rgb_image(self):
        """Devuelve la imagen actual de la cámara RGB."""
        return self.rgb_camera.getImageArray()

    def set_differential_motor_velocities(self, left_speed, right_speed):
        """Aplica velocidades a las ruedas izquierda y derecha."""
        largest_speed = max(abs(left_speed), abs(right_speed))

        if largest_speed > self.max_velocity:
            scale = self.max_velocity / largest_speed
            left_speed = left_speed * scale
            right_speed = right_speed * scale

        self.left_motor.setVelocity(left_speed)
        self.right_motor.setVelocity(right_speed)
