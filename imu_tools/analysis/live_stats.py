"""
live_stats.py — Real-time signal statistics (rolling window).
"""

import numpy as np
from collections import deque


class LiveStats:
    def __init__(self, window=100):
        self.window = window
        self.buffers = {}

    def push(self, name, value):
        if name not in self.buffers:
            self.buffers[name] = deque(maxlen=self.window)
        self.buffers[name].append(value)

    def get(self, name):
        buf = self.buffers.get(name, [])
        if len(buf) < 2:
            return {}
        arr = np.array(buf)
        return {
            'mean': float(np.mean(arr)),
            'std': float(np.std(arr)),
            'min': float(np.min(arr)),
            'max': float(np.max(arr)),
            'rms': float(np.sqrt(np.mean(arr ** 2))),
        }

    def summary(self):
        lines = []
        for name in self.buffers:
            s = self.get(name)
            if s:
                lines.append(f"{name}: mean={s['mean']:.4f} std={s['std']:.4f} "
                             f"min={s['min']:.4f} max={s['max']:.4f}")
        return '\n'.join(lines)
