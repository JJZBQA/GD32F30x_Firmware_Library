"""
imu_viewer.py — 3D attitude viewer with real-time IMU data.

Usage:
    python imu_viewer.py --port COM8

Shows a 3D rotating aircraft model reflecting current attitude.
Filter: Madgwick (default) or select with --filter.
"""

import argparse
import time

import numpy as np
import os
from matplotlib import pyplot as plt
import matplotlib
matplotlib.use(os.environ.get('MPLBACKEND', 'TkAgg'))
from mpl_toolkits.mplot3d import Axes3D

from stream_realtime import StreamEngine
from algorithms.madgwick import MadgwickFilter


def rotation_matrix(q):
    """Quaternion [w,x,y,z] → 3x3 rotation matrix."""
    w, x, y, z = q
    return np.array([
        [1 - 2*y*y - 2*z*z,   2*x*y - 2*w*z,     2*x*z + 2*w*y],
        [2*x*y + 2*w*z,       1 - 2*x*x - 2*z*z, 2*y*z - 2*w*x],
        [2*x*z - 2*w*y,       2*y*z + 2*w*x,     1 - 2*x*x - 2*y*y],
    ])


class IMUViewer3D:
    def __init__(self, port, rate=100, baud=115200, filter_name='madgwick'):
        self.engine = StreamEngine(port, baud)
        self.rate = rate
        self.running = False
        self._prev_ts = None

        # Filter
        filters = {'madgwick': MadgwickFilter(rate, beta=0.1)}
        self.filter = filters.get(filter_name, MadgwickFilter(rate, beta=0.1))

        # Setup 3D plot
        self.fig = plt.figure(figsize=(8, 8))
        self.ax = self.fig.add_subplot(111, projection='3d')
        self.ax.set_xlim([-1.5, 1.5])
        self.ax.set_ylim([-1.5, 1.5])
        self.ax.set_zlim([-1.5, 1.5])
        self.ax.set_xlabel('X')
        self.ax.set_ylabel('Y')
        self.ax.set_zlabel('Z')
        self.ax.set_title('IMU Attitude Viewer')
        self.fig.canvas.mpl_connect('key_press_event', self._on_key)

        # aircraft shape (body frame: +X forward, +Y right, +Z down)
        self._init_aircraft()

        # status text
        self.status_text = self.ax.text2D(0.02, 0.95, '', transform=self.ax.transAxes, fontsize=10)

        self.engine.add_callback(self._on_data)
        plt.show(block=False)

    def _init_aircraft(self):
        # fuselage: a simple cross
        self.fuselage = np.array([
            [1, 0, 0],   # nose
            [0, 0, 0],   # center
            [-0.5, 0, 0],  # tail
        ])
        self.wings = np.array([
            [0, 0.6, 0],   # right wingtip
            [0, 0, 0],     # center
            [0, -0.6, 0],  # left wingtip
        ])
        self.tail = np.array([
            [-0.3, 0, 0.3],  # vertical stab top
            [-0.3, 0, 0],    # base
        ])
        self.wing_back = np.array([
            [-0.2, 0.4, 0],
            [-0.2, 0, 0],
            [-0.2, -0.4, 0],
        ])

        self.l_fuse, = self.ax.plot([], [], [], 'k-', lw=3)
        self.l_wings, = self.ax.plot([], [], [], 'r-', lw=3)
        self.l_tail, = self.ax.plot([], [], [], 'b-', lw=2)
        self.l_wing_b, = self.ax.plot([], [], [], 'r-', lw=2)

    def _on_key(self, event):
        if event.key == ' ':
            self._toggle_stream()
        elif event.key == 'q':
            self.engine.stop()
            plt.close()

    def _toggle_stream(self):
        if self.running:
            self.engine.send('STOP\n')
            self.running = False
        else:
            self.engine.send(f'STREAM {self.rate}\n')
            self.running = True
            self._prev_ts = None

    def _on_data(self, frame, ts_us, data, engine):
        if self._prev_ts is None:
            self._prev_ts = ts_us
            return
        dt = (ts_us - self._prev_ts) / 1e6
        self._prev_ts = ts_us
        self.filter.update(data['ax'], data['ay'], data['az'],
                           data['gx'], data['gy'], data['gz'], dt)

    def _update_view(self):
        q = self.filter.q
        r = rotation_matrix(q)

        def transform(points):
            return np.array([r @ p for p in points])

        fuse_t = transform(self.fuselage)
        wings_t = transform(self.wings)
        tail_t = transform(self.tail)
        wb_t = transform(self.wing_back)

        self.l_fuse.set_data(fuse_t[:, 0], fuse_t[:, 1])
        self.l_fuse.set_3d_properties(fuse_t[:, 2])

        self.l_wings.set_data(wings_t[:, 0], wings_t[:, 1])
        self.l_wings.set_3d_properties(wings_t[:, 2])

        self.l_tail.set_data(tail_t[:, 0], tail_t[:, 1])
        self.l_tail.set_3d_properties(tail_t[:, 2])

        self.l_wing_b.set_data(wb_t[:, 0], wb_t[:, 1])
        self.l_wing_b.set_3d_properties(wb_t[:, 2])

        roll, pitch, yaw = np.degrees(self.filter.to_rpy())
        self.status_text.set_text(f'R={roll:.1f}  P={pitch:.1f}  Y={yaw:.1f}  '
                                  f'frame={self.engine.frame_count}  drop={self.engine.drop_count}')

        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()

    def run(self):
        self.engine.start()
        print('[3D] press Space to start, q to quit')
        while plt.fignum_exists(self.fig.number):
            self._update_view()
            time.sleep(0.02)


def main():
    parser = argparse.ArgumentParser(description='IMU 3D Attitude Viewer')
    parser.add_argument('--port', default='COM8')
    parser.add_argument('--rate', type=int, default=100)
    parser.add_argument('--baud', type=int, default=115200)
    parser.add_argument('--filter', default='madgwick')
    args = parser.parse_args()

    viewer = IMUViewer3D(args.port, args.rate, args.baud, args.filter)
    try:
        viewer.run()
    except KeyboardInterrupt:
        viewer.engine.stop()


if __name__ == '__main__':
    main()
