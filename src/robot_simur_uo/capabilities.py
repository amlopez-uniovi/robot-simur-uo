"""Nombres comunes para describir las capacidades de los robots.

Los controladores dependen de estas capacidades funcionales, no de sensores
concretos. Por ejemplo, ``POSE_2D`` puede proceder de GPS y brújula, de
odometría o de un sistema de localización externo.
"""

DIFFERENTIAL_DRIVE = "differential_drive"
POSE_2D = "pose_2d"
RANGE_SCAN = "range_scan"
PROXIMITY_DISTANCES = "proximity_distances"
RGB_IMAGE = "rgb_image"
DEPTH_IMAGE = "depth_image"
IMU_MEASUREMENTS = "imu_measurements"
WHEEL_ODOMETRY = "wheel_odometry"
