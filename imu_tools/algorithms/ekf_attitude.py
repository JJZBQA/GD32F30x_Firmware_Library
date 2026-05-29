"""
Extended Kalman Filter for attitude estimation (quaternion-based).

State: [q0, q1, q2, q3] (unit quaternion)
Input: gyroscope (rad/s)
Measurement: accelerometer (gravity vector)

Uses standard EKK predict-update cycle with
- State transition from gyro integration
- Measurement model projecting gravity through quaternion
"""

import numpy as np


class EKfAttitude:
    def __init__(self, sample_rate=100, gyro_noise=1e-4, accel_noise=0.1):
        self.dt = 1.0 / sample_rate
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.p = np.eye(4) * 0.01
        self.q_process = np.eye(4) * gyro_noise
        self.r_measure = np.eye(3) * accel_noise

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
        omega = np.array([gx_r, gy_r, gz_r])

        # --- Predict ---
        # state transition: q_dot = 0.5 * Omega * q
        omega_mat = 0.5 * np.array([
            [ 0,     -omega[0], -omega[1], -omega[2]],
            [ omega[0],  0,     omega[2],  -omega[1]],
            [ omega[1], -omega[2],  0,      omega[0]],
            [ omega[2],  omega[1], -omega[0],  0    ],
        ])

        # simple Euler integration of quaternion
        self.q += omega_mat @ self.q * self.dt
        self.q /= np.linalg.norm(self.q)

        # Jacobian of state transition
        f_mat = np.eye(4) + omega_mat * self.dt
        self.p = f_mat @ self.p @ f_mat.T + self.q_process

        # --- Update (accelerometer) ---
        # measurement model: predicted gravity direction
        h = np.array([
            2.0 * (qx * qz - qw * qy),
            2.0 * (qw * qx + qy * qz),
            qw * qw - qx * qx - qy * qy + qz * qz,
        ])
        h /= np.linalg.norm(h) if np.linalg.norm(h) > 1e-6 else 1.0

        # measurement Jacobian (dh/dq)
        h_jac = 2.0 * np.array([
            [-qy,  qz, -qw,  qx],
            [ qx,  qw,  qz,  qy],
            [ qw, -qx, -qy,  qz],
        ])

        # Kalman gain
        s = h_jac @ self.p @ h_jac.T + self.r_measure
        k = self.p @ h_jac.T @ np.linalg.inv(s)

        # innovation
        innovation = acc - h
        self.q += k @ innovation
        self.q /= np.linalg.norm(self.q)

        # update covariance
        self.p = (np.eye(4) - k @ h_jac) @ self.p

        return self.q.copy()

    def to_rpy(self):
        qw, qx, qy, qz = self.q
        roll = np.arctan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
        pitch = np.arcsin(2.0 * (qw * qy - qz * qx))
        yaw = np.arctan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        return roll, pitch, yaw

    def reset(self):
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.p = np.eye(4) * 0.01
