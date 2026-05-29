"""
stream_plot.py — Real-time IMU data viewer with multi-filter attitude overlay.

Usage:
    # auto-detect serial port
    python stream_plot.py

    # specify port
    python stream_plot.py --port COM8 --rate 100

Shows 4 subplots:
1. Accelerometer XYZ (raw)
2. Gyroscope XYZ (raw)
3. Attitude RPY with all filters overlaid
4. Altitude (raw + Kalman filtered)

Keys:
    Space  —  start/stop stream
    r      —  reset filters
    q      —  quit
"""

import argparse
import sys
import time
from collections import deque

import numpy as np

import matplotlib
import os
backend = os.environ.get('MPLBACKEND', 'TkAgg')
matplotlib.use(backend)
import matplotlib.pyplot as plt

from stream_realtime import StreamEngine
from algorithms.complementary import ComplementaryFilter
from algorithms.mahony import MahonyFilter
from algorithms.madgwick import MadgwickFilter
from algorithms.kalman_1d import Kalman1D
from algorithms.ekf_attitude import EKfAttitude

# ------------------------------------------------------------------
#  Settings
# ------------------------------------------------------------------
WINDOW_SEC = 10       # rolling window in seconds
MAX_RATE = 200         # max plot refresh rate (Hz)

COLORS = {
    'comp': '#FF6B35',  # Complementary
    'mahony': '#00B4D8',  # Mahony
    'madgwick': '#06D6A0',  # Madgwick
    'ekf': '#9B5DE5',  # EKF
}

# ------------------------------------------------------------------
#  Main application
# ------------------------------------------------------------------
class IMUPlotApp:
    def __init__(self, port, rate, baud=115200):
        self.rate = rate
        self.engine = StreamEngine(port, baud)
        self.running = False
        self._last_plot = 0

        # data buffers (ring buffers)
        self.n_samples = WINDOW_SEC * rate
        self.t = deque(maxlen=self.n_samples)
        self.acc = {'x': deque(maxlen=self.n_samples), 'y': deque(maxlen=self.n_samples), 'z': deque(maxlen=self.n_samples)}
        self.gyro = {'x': deque(maxlen=self.n_samples), 'y': deque(maxlen=self.n_samples), 'z': deque(maxlen=self.n_samples)}
        self.rpy = {'comp': deque(maxlen=self.n_samples), 'mahony': deque(maxlen=self.n_samples),
                     'madgwick': deque(maxlen=self.n_samples), 'ekf': deque(maxlen=self.n_samples)}
        self.alt_raw = deque(maxlen=self.n_samples)
        self.alt_filt = deque(maxlen=self.n_samples)

        # filters
        self.filters = {
            'comp': ComplementaryFilter(alpha=0.98),
            'mahony': MahonyFilter(sample_rate=rate, kp=0.5, ki=0.0),
            'madgwick': MadgwickFilter(sample_rate=rate, beta=0.1),
            'ekf': EKfAttitude(sample_rate=rate, gyro_noise=1e-4, accel_noise=0.1),
        }
        self.kalman_alt = Kalman1D(q=0.0001, r=5.0)

        # state tracking
        self._prev_ts = None
        self._time_base = None

        # setup plot
        self._setup_plot()

        # register callback
        self.engine.add_callback(self._on_data)

    def _setup_plot(self):
        self.fig, axes = plt.subplots(4, 1, figsize=(14, 10), sharex=True)
        self.ax_acc, self.ax_gyro, self.ax_rpy, self.ax_alt = axes

        self.fig.suptitle('IMU Real-time Monitor', fontsize=14)
        self.fig.canvas.mpl_connect('key_press_event', self._on_key)

        # Accel
        self.ax_acc.set_ylabel('Acceleration (g)')
        self.ax_acc.legend(['X', 'Y', 'Z'])
        self.ax_acc.grid(True, alpha=0.3)
        self.l_acc_x, = self.ax_acc.plot([], [], 'r', lw=1, label='X')
        self.l_acc_y, = self.ax_acc.plot([], [], 'g', lw=1, label='Y')
        self.l_acc_z, = self.ax_acc.plot([], [], 'b', lw=1, label='Z')

        # Gyro
        self.ax_gyro.set_ylabel('Gyroscope (dps)')
        self.ax_gyro.grid(True, alpha=0.3)
        self.l_gyro_x, = self.ax_gyro.plot([], [], 'r', lw=1, label='X')
        self.l_gyro_y, = self.ax_gyro.plot([], [], 'g', lw=1, label='Y')
        self.l_gyro_z, = self.ax_gyro.plot([], [], 'b', lw=1, label='Z')

        # Attitude RPY (roll shown, can add pitch/yaw as needed)
        self.ax_rpy.set_ylabel('Roll (deg)')
        self.ax_rpy.grid(True, alpha=0.3)
        self.l_rpy_comp, = self.ax_rpy.plot([], [], color=COLORS['comp'], lw=1.5, label='Complementary')
        self.l_rpy_mahony, = self.ax_rpy.plot([], [], color=COLORS['mahony'], lw=1.5, label='Mahony')
        self.l_rpy_madg, = self.ax_rpy.plot([], [], color=COLORS['madgwick'], lw=1.5, label='Madgwick')
        self.l_rpy_ekf, = self.ax_rpy.plot([], [], color=COLORS['ekf'], lw=1.5, label='EKF')
        self.ax_rpy.legend(loc='upper right')

        # Altitude
        self.ax_alt.set_xlabel('Time (s)')
        self.ax_alt.set_ylabel('Altitude (m)')
        self.ax_alt.grid(True, alpha=0.3)
        self.l_alt_raw, = self.ax_alt.plot([], [], 'gray', lw=0.8, alpha=0.5, label='Raw')
        self.l_alt_filt, = self.ax_alt.plot([], [], 'blue', lw=1.5, label='Kalman')
        self.ax_alt.legend(loc='upper right')

        plt.tight_layout()
        plt.show(block=False)

    def _on_key(self, event):
        if event.key == ' ':
            self._toggle_stream()
        elif event.key == 'r':
            for f in self.filters.values():
                f.reset()
            self.kalman_alt.reset()
            print('[App] filters reset')
        elif event.key == 'q':
            self.engine.stop()
            plt.close()

    def _toggle_stream(self):
        if self.running:
            self.engine.send('STOP\n')
            self.running = False
            print('[App] stopped')
        else:
            self.engine.send(f'STREAM {self.rate}\n')
            self.running = True
            self._prev_ts = None
            self._time_base = None
            print(f'[App] STREAM {self.rate}')

    def _on_data(self, frame, ts_us, data, engine):
        # compute elapsed time
        if self._time_base is None:
            self._time_base = ts_us
            self._prev_ts = ts_us
        dt = (ts_us - self._prev_ts) / 1e6
        self._prev_ts = ts_us
        t_elapsed = (ts_us - self._time_base) / 1e6

        # store raw
        self.t.append(t_elapsed)
        self.acc['x'].append(data['ax'])
        self.acc['y'].append(data['ay'])
        self.acc['z'].append(data['az'])
        self.gyro['x'].append(data['gx'])
        self.gyro['y'].append(data['gy'])
        self.gyro['z'].append(data['gz'])

        # run all attitude filters
        for name, f in self.filters.items():
            q = f.update(data['ax'], data['ay'], data['az'],
                         data['gx'], data['gy'], data['gz'], dt)
            if hasattr(f, 'to_rpy'):
                roll, pitch, yaw = np.degrees(f.to_rpy())
                self.rpy[name].append(roll)
            else:
                self.rpy[name].append(0.0)

        # altitude Kalman
        alt = data['altitude']
        self.alt_raw.append(alt)
        self.alt_filt.append(self.kalman_alt.update(alt))

    def run(self):
        def _animate():
            while plt.fignum_exists(self.fig.number):
                now = time.time()
                if now - self._last_plot < 1.0 / MAX_RATE:
                    time.sleep(0.001)
                    continue
                self._last_plot = now
                self._update_plot()

        self.engine.start()
        print('[App] running — press Space to start stream, r to reset filters, q to quit')
        _animate()

    def _update_plot(self):
        if len(self.t) < 2:
            return

        t_arr = np.array(self.t)

        # Accel
        self.l_acc_x.set_data(t_arr, np.array(self.acc['x']))
        self.l_acc_y.set_data(t_arr, np.array(self.acc['y']))
        self.l_acc_z.set_data(t_arr, np.array(self.acc['z']))
        self.ax_acc.relim()
        self.ax_acc.autoscale_view(scalex=False)

        # Gyro
        self.l_gyro_x.set_data(t_arr, np.array(self.gyro['x']))
        self.l_gyro_y.set_data(t_arr, np.array(self.gyro['y']))
        self.l_gyro_z.set_data(t_arr, np.array(self.gyro['z']))
        self.ax_gyro.relim()
        self.ax_gyro.autoscale_view(scalex=False)

        # RPY
        for name, line in [('comp', self.l_rpy_comp), ('mahony', self.l_rpy_mahony),
                            ('madgwick', self.l_rpy_madg), ('ekf', self.l_rpy_ekf)]:
            if len(self.rpy[name]) > 0:
                line.set_data(t_arr, np.array(self.rpy[name]))
        self.ax_rpy.relim()
        self.ax_rpy.autoscale_view(scalex=False)

        # Altitude
        if len(self.alt_raw) > 0:
            self.l_alt_raw.set_data(t_arr, np.array(self.alt_raw))
            self.l_alt_filt.set_data(t_arr, np.array(self.alt_filt))
            self.ax_alt.relim()
            self.ax_alt.autoscale_view(scalex=False)

        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()


def main():
    parser = argparse.ArgumentParser(description='IMU Real-time Viewer')
    parser.add_argument('--port', default='COM8', help='Serial port')
    parser.add_argument('--rate', type=int, default=100, help='Stream rate (Hz)')
    parser.add_argument('--baud', type=int, default=115200, help='Baud rate')
    args = parser.parse_args()

    app = IMUPlotApp(args.port, args.rate, args.baud)
    try:
        app.run()
    except KeyboardInterrupt:
        app.engine.stop()


if __name__ == '__main__':
    main()
