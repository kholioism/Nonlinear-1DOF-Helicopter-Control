"""Your own IMU calibration and filtering, run on the Pi (sensors.imu_processing: python).

Replace the body of UserImu.process with your code. It is called once per STATE packet
(100 Hz) with the MPU6050 values exactly as the STM32 read them:
    accel: (ax, ay, az) raw int16, 8192 LSB per g     (+-4 g range)
    gyro:  (gx, gy, gz) raw int16, 65.5 LSB per deg/s  (+-500 deg/s range)
    dt:    seconds since the previous packet (about 0.005)
Return (theta, theta_dot) in RADIANS and RAD/S: theta = 0 with the arm hanging straight down,
pi/2 (90 deg) = horizontal, increasing as the propeller end rises.
The Pi then uses them as they are: no bias removal, no zero offset, no complementary filter.

The example below is a plain complementary filter so the framework runs out of the box.
"""
from __future__ import annotations

import math


class UserImu:
    def __init__(self, cfg: dict):
        self.cfg = cfg
        self.theta = None
        # --- put your calibration constants here (biases, offsets, axis signs, filter state)
        self.gyro_bias = (0.0, 0.0, 0.0)
        self.zero_rad = 0.0

    def process(self, accel, gyro, dt):
        ax, ay, az = accel
        gx, gy, gz = (g - b for g, b in zip(gyro, self.gyro_bias))
        theta_acc = math.pi / 2 + math.atan2(ax, az) - self.zero_rad   # chip x to the motor, z up
        omega = -math.radians(gy / 65.5)                    # chip y on the pivot axis
        if self.theta is None:
            self.theta = theta_acc
        a = 0.5 / (0.5 + dt)
        self.theta = a * (self.theta + omega * dt) + (1 - a) * theta_acc
        return self.theta, omega
