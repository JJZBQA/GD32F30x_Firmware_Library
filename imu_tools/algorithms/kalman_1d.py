"""
1D Kalman filter — for smoothing a single measurement stream
(e.g. altitude, or a single axis).

State: x (value)
Model: constant position with process noise
"""


class Kalman1D:
    def __init__(self, x0=0.0, q=0.001, r=1.0):
        self.x = x0          # state estimate
        self.p = 1.0         # estimate uncertainty
        self.q = q           # process noise covariance
        self.r = r           # measurement noise covariance
        self._initialized = True

    def update(self, z):
        # predict
        self.p += self.q

        # update
        k = self.p / (self.p + self.r)
        self.x += k * (z - self.x)
        self.p *= (1.0 - k)

        return self.x

    def reset(self, x0=0.0):
        self.x = x0
        self.p = 1.0
