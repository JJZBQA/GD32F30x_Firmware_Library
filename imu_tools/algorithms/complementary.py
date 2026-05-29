"""
Complementary filter — fuses accelerometer and gyroscope for roll/pitch.

    roll  = alpha * (roll + gyro_x * dt) + (1-alpha) * roll_acc
    pitch = alpha * (pitch + gyro_y * dt) + (1-alpha) * pitch_acc

Typical alpha: 0.98 (high trust in gyro, slow drift correction).
"""

import numpy as np


class ComplementaryFilter:
    def __init__(self, alpha=0.98):
        self.alpha = alpha
        self.roll = 0.0
        self.pitch = 0.0
        self._initialized = False

    def update(self, ax, ay, az, gx, gy, gz, dt):
        # accel-derived roll/pitch
        roll_acc = np.arctan2(ay, az)
        pitch_acc = np.arctan2(-ax, np.sqrt(ay * ay + az * az))

        if not self._initialized:
            self.roll = roll_acc
            self.pitch = pitch_acc
            self._initialized = True
            return self.roll, self.pitch, 0.0

        # gyro integration (rad/s → rad)
        gx_r = np.radians(gx)
        gy_r = np.radians(gy)
        gz_r = np.radians(gz)

        self.roll = self.alpha * (self.roll + gx_r * dt) + (1 - self.alpha) * roll_acc
        self.pitch = self.alpha * (self.pitch + gy_r * dt) + (1 - self.alpha) * pitch_acc

        return self.roll, self.pitch, 0.0  # roll, pitch, yaw (no yaw from accel)

    def reset(self):
        self.roll = 0.0
        self.pitch = 0.0
        self._initialized = False
