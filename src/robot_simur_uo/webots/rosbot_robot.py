"""Configuración del robot RosBot utilizado en Webots."""

from ..capabilities import (
    DEPTH_IMAGE,
    IMU_MEASUREMENTS,
    PROXIMITY_DISTANCES,
    RGB_IMAGE,
    WHEEL_ODOMETRY,
)
from .webots_differential_robot_with_lidar_gps_compass import (
    WebotsDifferentialRobotWithLidarGpsCompass,
)


class RosBot(WebotsDifferentialRobotWithLidarGpsCompass):
    """RosBot con cuatro ruedas y todos los sensores usados en el curso."""

    def __init__(self, simulation):
        super().__init__(simulation, wheel_radius=0.043, wheel_base=0.22)

        self.max_velocity = 26.0 * 0.99
        self.sensor_types.update(
            {"distance_sensors", "wheel_encoders", "rgb_camera", "depth_camera", "imu"}
        )
        self.capabilities.update(
            {
                PROXIMITY_DISTANCES,
                WHEEL_ODOMETRY,
                RGB_IMAGE,
                DEPTH_IMAGE,
                IMU_MEASUREMENTS,
            }
        )

    def _init_specific_components(self):
        self._init_motors()
        self._init_position_sensors()
        self._init_distance_sensors()

        self._init_cameras()
        self._init_imu()

    def _init_motors(self):
        self.front_left_motor = self.webots_robot.getDevice("fl_wheel_joint")
        self.front_right_motor = self.webots_robot.getDevice("fr_wheel_joint")
        self.rear_left_motor = self.webots_robot.getDevice("rl_wheel_joint")
        self.rear_right_motor = self.webots_robot.getDevice("rr_wheel_joint")

        motors = [
            self.front_left_motor,
            self.front_right_motor,
            self.rear_left_motor,
            self.rear_right_motor,
        ]

        for motor in motors:
            motor.setPosition(float("inf"))
            motor.setVelocity(0.0)

    def _init_position_sensors(self):
        names = [
            "front left wheel motor sensor",
            "front right wheel motor sensor",
            "rear left wheel motor sensor",
            "rear right wheel motor sensor",
        ]
        self.position_sensors = []

        for name in names:
            sensor = self.webots_robot.getDevice(name)
            sensor.enable(self.time_step)
            self.position_sensors.append(sensor)

    def _init_distance_sensors(self):
        names = ["fl_range", "rl_range", "fr_range", "rr_range"]
        self.distance_sensors = []

        for name in names:
            sensor = self.webots_robot.getDevice(name)
            sensor.enable(self.time_step)
            self.distance_sensors.append(sensor)

    def _init_cameras(self):
        self.rgb_camera = self.webots_robot.getDevice("camera rgb")
        self.depth_camera = self.webots_robot.getDevice("camera depth")
        self.rgb_camera.enable(self.time_step)
        self.depth_camera.enable(self.time_step)

    def _init_imu(self):
        self.accelerometer = self.webots_robot.getDevice("imu accelerometer")
        self.gyro = self.webots_robot.getDevice("imu gyro")
        self.imu_compass = self.webots_robot.getDevice("imu compass")

        self.accelerometer.enable(self.time_step)
        self.gyro.enable(self.time_step)
        self.imu_compass.enable(self.time_step)

    def get_distance_sensor_values(self):
        """Devuelve las cuatro lecturas de proximidad."""
        values = []
        for sensor in self.distance_sensors:
            values.append(sensor.getValue())
        return values

    def get_position_sensor_values(self):
        """Devuelve las posiciones angulares de las cuatro ruedas."""
        values = []
        for sensor in self.position_sensors:
            values.append(sensor.getValue())
        return values

    def get_accelerometer_values(self):
        return self.accelerometer.getValues()

    def get_gyro_values(self):
        return self.gyro.getValues()

    def get_imu_compass_values(self):
        return self.imu_compass.getValues()

    def get_rgb_image(self):
        return self.rgb_camera.getImageArray()

    def get_depth_image(self):
        return self.depth_camera.getRangeImageArray()

    def set_differential_motor_velocities(self, left_speed, right_speed):
        """Aplica una velocidad a las ruedas de cada lado."""
        largest_speed = max(abs(left_speed), abs(right_speed))

        if largest_speed > self.max_velocity:
            scale = self.max_velocity / largest_speed
            left_speed = left_speed * scale
            right_speed = right_speed * scale

        self.front_left_motor.setVelocity(left_speed)
        self.rear_left_motor.setVelocity(left_speed)
        self.front_right_motor.setVelocity(right_speed)
        self.rear_right_motor.setVelocity(right_speed)
