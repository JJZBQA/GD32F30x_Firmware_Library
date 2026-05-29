"""
Madgwick filter — computationally efficient quaternion-based AHRS.

Reference: "An efficient orientation filter for inertial and inertial/magnetic
           sensor arrays" by Sebastian O.H. Madgwick (2010).

Output: quaternion [w, x, y, z]
"""

import numpy as np


class MadgwickFilter:
    def __init__(self, sample_rate=100, beta=0.1):
        self.beta = beta
        self.dt = 1.0 / sample_rate
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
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

        # gradient descent step (Madgwick's optimised formulation)
        f = np.array([
            2.0 * (qx * qz - qw * qy) - acc[0],
            2.0 * (qw * qx + qy * qz) - acc[1],
            2.0 * (0.5 - qx * qx - qy * qy) - acc[2],
        ])

        j = np.array([
            [-2.0 * qy,  2.0 * qz, -2.0 * qw,  2.0 * qx],
            [ 2.0 * qx,  2.0 * qw,  2.0 * qz,  2.0 * qy],
            [ 0.0,      -4.0 * qx, -4.0 * qy,  0.0],
        ])

        step = j.T @ f
        step /= np.linalg.norm(step) if np.linalg.norm(step) > 0 else 1.0

        # gyro quaternion derivative
        dq_gyro = 0.5 * np.array([
            -qx * gx_r - qy * gy_r - qz * gz_r,
             qw * gx_r + qy * gz_r - qz * gy_r,
             qw * gy_r - qx * gz_r + qz * gx_r,
             qw * gz_r + qx * gy_r - qy * gx_r,
        ])

        # fusion
        dq = dq_gyro - self.beta * step
        self.q += dq * self.dt
        self.q /= np.linalg.norm(self.q)

        return self.q.copy()

    def to_rpy(self):
        qw, qx, qy, qz = self.q
        roll = np.arctan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
        pitch = np.arcsin(2.0 * (qw * qy - qz * qx))
        yaw = np.arctan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        return roll, pitch, yaw

    def reset(self):
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
