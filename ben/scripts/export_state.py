#!/usr/bin/env python3
"""Per-scan car state CSV from a bag + its localised path (from lap_times.py). No ROS needed.

    python3 scripts/export_state.py <bagdir> <out.csv>

Columns (one row per lidar scan, ~40 Hz):
  t_s            seconds since the first row
  x_m, y_m       position on the map (map frame, metres)
  heading_deg    direction the car points on the map, 0 = map +x, counter-clockwise positive
  speed_mps      forward speed from the wheels (VESC odometry); negative = reversing
  accel_mps2     forward acceleration, d(speed)/dt smoothed over 0.2 s
  yaw_rate_dps   turning rate from the IMU gyro, deg/s, + = turning left
  lat_accel_mps2 sideways acceleration = speed x yaw rate (how hard it is cornering)
  cmd_speed_mps  speed the algorithm asked for (/drive)
  cmd_steer_deg  steering angle the algorithm asked for (/drive), + = left
  fit_err_m      how well the scan matched the map (under ~0.03 m is good)
"""
import sys, os, glob, sqlite3, math
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bag_to_csv_mac import Cdr, odom_msg, drive_msg

bag, out = sys.argv[1], sys.argv[2]
P = np.loadtxt(os.path.join(bag, 'localised_path.csv'), delimiter=',', skiprows=1)
con = sqlite3.connect(glob.glob(bag + '/*.db3')[0])
tid = {n: i for i, n in con.execute('select id,name from topics')}
q = lambda t: con.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tid[t],)).fetchall()
def imu_z(b):
    c = Cdr(b); c.header(); c.skip_f64(4); c.skip_f64(9); c.f64(); c.f64(); return c.f64()
od = np.array([(t / 1e9, *odom_msg(d)) for t, d in q('/odom')])
im = np.array([(t / 1e9, imu_z(d)) for t, d in q('/sensors/imu/raw')])
dr = np.array([(t / 1e9, *drive_msg(d)) for t, d in q('/drive')]) if '/drive' in tid else np.zeros((0, 3))

t = P[:, 0]
spd = np.interp(t, od[:, 0], od[:, 1])
# accel: derivative of wheel speed, smoothed over ~0.2 s
k = 9
sm = np.convolve(spd, np.ones(k) / k, mode='same')
acc = np.gradient(sm, t)
acc = np.convolve(acc, np.ones(k) / k, mode='same')
# IMU gyro z is deg/s; remove the bias measured while parked at the start
bias = np.median(im[im[:, 0] < od[0, 0] + 2.0, 1]) if (im[:, 0] < od[0, 0] + 2.0).sum() > 20 else 0.0
yr = np.interp(t, im[:, 0], im[:, 1] - bias)
lat = spd * np.radians(yr)
if len(dr):
    i = np.clip(np.searchsorted(dr[:, 0], t) - 1, 0, len(dr) - 1)
    has = t >= dr[0, 0]
    cs = np.where(has, dr[i, 1], 0.0); cst = np.where(has, np.degrees(dr[i, 2]), 0.0)
else:
    cs = cst = np.zeros_like(t)
head = (np.degrees(P[:, 3]) + 180.0) % 360.0 - 180.0
cols = np.c_[t - t[0], P[:, 1], P[:, 2], head, spd, acc, yr, lat, cs, cst, P[:, 4]]
hdr = 't_s,x_m,y_m,heading_deg,speed_mps,accel_mps2,yaw_rate_dps,lat_accel_mps2,cmd_speed_mps,cmd_steer_deg,fit_err_m'
np.savetxt(out, cols, delimiter=',', header=hdr, comments='', fmt='%.3f')
m = spd > 0.2
print(f'{os.path.basename(out)}: {len(t)} rows, {t[-1]-t[0]:.0f} s | speed max {spd.max():.2f} m/s | '
      f'accel {acc.min():.1f}..{acc.max():.1f} m/s^2 | lateral max {np.abs(lat[m]).max():.1f} m/s^2')
