"""
Mahony filter (non-linear complementary) — quaternion-based attitude estimation.

Reference: "Nonlinear Complementary Filters on the Special Orthogonal Group"
           by Mahony, Hamel, Pflimlin (2008).

Uses accelerometer to correct gyro drift via PI feedback.
Output: quaternion [w, x, y, z]
"""

import numpy as np


class MahonyFilter:
    def __init__(self, sample_rate=100, kp=0.5, ki=0.0):
        self.kp = kp
        self.ki = ki
        self.dt = 1.0 / sample_rate
        self.q = np.array([1.0, 0.0, 0.0, 0.0])  # w, x, y, z
        self._integral_fb = np.zeros(3)
        self._initialized = False

    def update(self, ax, ay, az, gx, gy, gz, dt=None):
        if dt is not None:
            self.dt = dt

        gx_r = np.radians(gx)
        gy_r = np.radians(gy)
        gz_r = np.radians(gz)

        acc = np.array([ax, ay, az])
        acc_norm = np.linalg.norm(acc)
        if acc_norm < 1e-6:
            return self.q.copy()
        acc = acc / acc_norm

        qw, qx, qy, qz = self.q

        # estimated gravity direction from quaternion
        vx = 2.0 * (qx * qz - qw * qy)
        vy = 2.0 * (qw * qx + qy * qz)
        vz = qw * qw - qx * qx - qy * qy + qz * qz

        # error = cross(acc, estimated_gravity)
        ex = ay * vz - az * vy
        ey = az * vx - ax * vz
        ez = ax * vy - ay * vx

        # integral feedback
        self._integral_fb[0] += self.ki * ex * self.dt
        self._integral_fb[1] += self.ki * ey * self.dt
        self._integral_fb[2] += self.ki * ez * self.dt

        # corrected gyro
        gx_c = gx_r + self.kp * ex + self._integral_fb[0]
        gy_c = gy_r + self.kp * ey + self._integral_fb[1]
        gz_c = gz_r + self.kp * ez + self._integral_fb[2]

        # quaternion derivative
        dq = 0.5 * np.array([
            -qx * gx_c - qy * gy_c - qz * gz_c,
             qw * gx_c + qy * gz_c - qz * gy_c,
             qw * gy_c - qx * gz_c + qz * gx_c,
             qw * gz_c + qx * gy_c - qy * gx_c,
        ])
        self.q += dq * self.dt
        self.q /= np.linalg.norm(self.q)

        return self.q.copy()

    def to_rpy(self):
        """Convert quaternion to roll, pitch, yaw in radians."""
        qw, qx, qy, qz = self.q
        roll = np.arctan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
        pitch = np.arcsin(2.0 * (qw * qy - qz * qx))
        yaw = np.arctan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        return roll, pitch, yaw

    def reset(self):
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self._integral_fb = np.zeros(3)
