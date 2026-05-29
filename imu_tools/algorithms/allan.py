"""
Allan variance analysis — evaluates gyroscope/accelerometer noise characteristics.

Collects samples then computes Allan deviation over increasing cluster times.
Useful for identifying: quantization noise, angle random walk, bias instability,
rate random walk, rate ramp.
"""

import numpy as np


class AllanVariance:
    def __init__(self, max_cluster_ratio=0.25):
        self.max_cluster_ratio = max_cluster_ratio
        self._data = []  # list of (timestamp_us, value)

    def push(self, ts_us, value):
        self._data.append((ts_us, value))

    def clear(self):
        self._data.clear()

    @property
    def count(self):
        return len(self._data)

    def compute(self, sample_rate=None):
        if len(self._data) < 100:
            return np.array([]), np.array([])

        values = np.array([v for _, v in self._data])
        ts = np.array([t for t, _ in self._data])
        dt = np.diff(ts).mean() / 1e6  # seconds

        if sample_rate is None and dt > 0:
            sample_rate = 1.0 / dt

        n = len(values)
        max_m = int(n * self.max_cluster_ratio)
        cluster_sizes = np.geomspace(2, max_m, num=50, dtype=int)
        cluster_sizes = np.unique(cluster_sizes)

        tau = cluster_sizes / sample_rate
        adev = np.zeros_like(tau, dtype=float)

        for i, m in enumerate(cluster_sizes):
            # overlapped Allan deviation
            diff = values[2 * m:] - 2 * values[m:-m] + values[:-2 * m]
            adev[i] = np.sqrt(np.mean(diff ** 2) / (2.0 * (m / sample_rate) ** 2))

        return tau, adev

    def analyze(self):
        """Compute and return noise parameters."""
        tau, adev = self.compute()
        if len(tau) < 2:
            return {}

        # Find minimum (bias instability)
        min_idx = np.argmin(adev)
        bias_instability = adev[min_idx]
        bias_tau = tau[min_idx]

        # Angle random walk (slope -1/2 in log-log)
        # Fit at short cluster times
        short_idx = tau < bias_tau * 0.1
        if np.sum(short_idx) > 3:
            log_tau = np.log10(tau[short_idx])
            log_adev = np.log10(adev[short_idx])
            coeffs = np.polyfit(log_tau, log_adev, 1)
            arw = 10 ** coeffs[1]  # value at tau=1
        else:
            arw = adev[0] if len(adev) > 0 else 0

        return {
            'bias_instability': bias_instability,
            'bias_tau': bias_tau,
            'angle_random_walk': arw,
            'cluster_times': tau,
            'allan_dev': adev,
        }
