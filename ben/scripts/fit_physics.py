#!/usr/bin/env python3
"""Fit the real car's physics from a recorded run, and print the sim parameters that match it.

Input is a CSV with columns: t, cmd_speed, cmd_steer, speed, yaw_rate
(cmd_* from /drive, speed and yaw_rate from /odom twist). Extract one with:

    python3 scripts/bag_to_csv.py <bagdir> run.csv

What it fits, and why each one matters:

1. Speed loop.  The VESC closes a speed loop, so the car does NOT accelerate at a fixed rate: it
   chases the commanded speed. Model  dv/dt = k * (v_cmd - v),  clipped at a_max / d_max.
   This is the big one. The gym applies a flat acceleration limit, which is why a brake_accel
   tuned in sim does not transfer.
2. Steering.  Kinematic bicycle says yaw_rate = v/L * tan(delta). Fitting L_eff against the real
   yaw rate absorbs tyre slip and steering calibration error in one number. L_eff > wheelbase
   means the car understeers, i.e. it turns less than commanded.
3. Grip.  The largest lateral acceleration actually achieved is a lower bound on mu*g.

Usage:  python3 scripts/fit_physics.py run.csv
        python3 scripts/fit_physics.py --selftest
"""
import sys

import numpy as np

WHEELBASE = 0.33
STEER_LIMIT = 0.4189      # rad, the servo's physical stop. Commands beyond this never reach the
                          # wheels, so fitting against them makes the car look like it understeers.


def _smooth(x, w=5):
    return np.convolve(x, np.ones(w) / w, mode='same')


def _rate_window(t, v, floor=0.08):
    """Differentiation step, in samples, matched to how fast the speed signal ACTUALLY changes.

    The VESC odometry is republished at ~49 Hz but only carries a new speed about 19 Hz of the
    time, so consecutive differences are mostly exactly zero with spikes in between. Differencing
    that directly turns quantisation into fake 10 m/s^2 accelerations."""
    step = float(np.median(np.diff(t)))
    changed = np.diff(v) != 0
    if changed.mean() > 0.02:
        gap = float(np.median(np.diff(t[np.flatnonzero(changed)])))
    else:
        gap = step
    return max(1, int(round(max(2.0 * gap, floor) / step)))


def _limit_from_events(t, cmd_v, v, w, up=True, settle=0.6):
    """Acceleration limit from command-step events, ignoring a car that is not responding."""
    vs = _smooth(v, 9)          # the raw signal's stale-sample holds differentiate into spikes
    step = float(np.median(np.diff(t)))
    nset = max(2, int(round(settle / step)))
    jump = np.diff(cmd_v)
    idx = np.flatnonzero((jump > 0.4) if up else (jump < -0.4))
    vals = []
    for i in idx:
        a, b = i + 1, min(len(t) - 1, i + 1 + nset)
        if b - a < w + 1:
            continue
        seg_v, seg_t = vs[a:b], t[a:b]
        # The car must actually be moving somewhere in the window, or this is a stalled command
        # (AEB holding it, or stopped at the line) and tells us nothing about the limit.
        if v[a:b].max() < 0.3:
            continue
        d = (seg_v[w:] - seg_v[:-w]) / (seg_t[w:] - seg_t[:-w])
        d = d[d > 0] if up else -d[d < 0]
        # Early in the event the loop is still saturated and the acceleration is flat; later it
        # tapers as the error closes. Take the median over the first half, which is the plateau.
        if d.size >= 4:
            vals.append(float(np.median(d[:max(2, d.size // 2)])))
    return float(np.median(vals)) if len(vals) >= 3 else float('nan')


def fit(t, cmd_v, cmd_d, v, yaw):
    out = {}
    w = _rate_window(t, v)
    out['diff_window_ms'] = float(np.median(np.diff(t)) * w * 1000)
    dt = t[w:] - t[:-w]
    good = dt > 1e-4
    # Noise in the regressor (the speed error) biases a least-squares slope toward zero, while
    # noise in the response does not. So denoise the error term, and leave dv/dt alone.
    vs = _smooth(v, 9)
    dv = ((v[w:] - v[:-w])[good]) / dt[good]
    dv_s = ((vs[w:] - vs[:-w])[good]) / dt[good]      # smoothed copy, only for finding saturation
    # dv/dt over [i, i+w] is the acceleration at the MIDDLE of that window, so pair it with the
    # error there. Pairing it with the error at i lags the regressor and biases the gain low.
    h = w // 2
    err = (cmd_v[h:len(cmd_v) - w + h] - vs[h:len(vs) - w + h])[good]

    # 1. Speed loop. Two things are tangled together: a proportional gain near the setpoint, and a
    #    hard acceleration limit once the error is large. Fit the limit first, then fit the gain
    #    using ONLY the unsaturated samples, or the saturated ones drag the slope down.
    out['has_cmd'] = bool(np.any(np.abs(cmd_v) > 0.05))
    for name, m in (('accel', err > 0.05), ('brake', err < -0.05)):
        m = m & out['has_cmd']
        if m.sum() < 20:
            out[f'k_{name}'] = out[f'{name}_max'] = float('nan')
            continue
        # Estimating the limit from "largest speed error" fails on race bags: the biggest errors
        # happen while the car sits still under AEB or at the line, where the error is huge and
        # the acceleration is zero. Use step-response EVENTS instead. Find each moment the command
        # jumps, measure the acceleration actually sustained just after, and take the median over
        # events. Median over events, not over samples, so one long stationary stretch cannot
        # outvote twenty real launches.
        lim = _limit_from_events(t, cmd_v, v, w, up=(name == 'accel'))
        if not (lim == lim and lim > 0.05):
            lim = float(np.percentile(np.abs(dv_s[m]), 95))
        e_m, dv_m = err[m], dv[m]
        ae = np.abs(e_m)
        # Pick the unsaturated samples by the ERROR, never by the measured acceleration: selecting
        # on a noisy response variable drags the fitted slope toward zero.
        k = float('nan')
        sel = (ae < np.percentile(ae, 40)) & (ae > 0.05)
        if sel.sum() >= 10:
            k0, *_ = np.linalg.lstsq(e_m[sel][:, None], dv_m[sel], rcond=None)
            k = abs(float(k0[0]))
            if k > 1e-6:                                  # refine using the implied saturation point
                sel2 = (ae < 0.7 * lim / k) & (ae > 0.05)
                if sel2.sum() >= 10:
                    k1, *_ = np.linalg.lstsq(e_m[sel2][:, None], dv_m[sel2], rcond=None)
                    k = abs(float(k1[0]))
        out[f'k_{name}'] = k
        out[f'{name}_max'] = lim

    # 2. Effective wheelbase from yaw rate.
    #    Only samples where the command was actually achievable: a planner happily asks for 70 deg
    #    of steering, the servo stops at 24, and the car cannot be blamed for the difference. On
    #    the V0 bags 61% of commands were past the stop, which alone faked a 3.2x understeer.
    d_sat = np.abs(cmd_d) > STEER_LIMIT
    out['steer_clipped'] = float(d_sat.mean())
    moving = (v > 0.5) & ~d_sat
    if moving.sum() > 50:
        pred = np.tan(cmd_d[moving]) * v[moving]
        L, *_ = np.linalg.lstsq(pred[:, None], yaw[moving], rcond=None)
        out['L_eff'] = float(1.0 / L[0]) if L[0] != 0 else float('nan')
        out['understeer'] = out['L_eff'] / WHEELBASE
    else:
        out['L_eff'] = out['understeer'] = float('nan')

    # 3. Grip. Peak lateral acceleration is a lower bound on mu*g.
    lat = np.abs(v * yaw)
    out['a_lat_max'] = float(np.percentile(lat, 99.5))
    out['mu_min'] = out['a_lat_max'] / 9.81
    out['v_max_seen'] = float(v.max())
    return out


def report(p):
    print("\n=== fitted from the run ===")
    print(f"  speed-up loop gain k      {p['k_accel']:.2f} 1/s     (dv/dt = k * (v_cmd - v))")
    print(f"  slow-down loop gain k     {p['k_brake']:.2f} 1/s")
    print(f"  acceleration reached      {p['accel_max']:.2f} m/s^2")
    print(f"  deceleration reached      {p['brake_max']:.2f} m/s^2")
    print(f"  effective wheelbase       {p['L_eff']:.3f} m  (geometric {WHEELBASE} m)")
    word = 'understeers' if p['understeer'] > 1 else 'turns harder than kinematic'
    print(f"  steering ratio            {p['understeer']:.2f}x  ({word})")
    if p.get('steer_clipped', 0) > 0.02:
        print(f"  steering commands past the servo stop  {p['steer_clipped']*100:.0f}%  (excluded from the fit)")
    print(f"  peak lateral accel        {p['a_lat_max']:.2f} m/s^2  -> mu at least {p['mu_min']:.2f}")
    print(f"  top speed seen            {p['v_max_seen']:.2f} m/s")
    print("\n=== put these in the sim (f1tenth_gym vehicle params) ===")
    print(f"  a_max:  {p['accel_max']:.2f}")
    print(f"  v_max:  {max(p['v_max_seen'], 1.0):.2f}")
    print(f"  mu:     {p['mu_min']:.2f}      # a floor, raise it only if you measured a real slide")
    print(f"  lf/lr:  keep geometric, and model the {p['understeer']:.2f}x understeer by scaling")
    print(f"          commanded steering by {1/p['understeer']:.2f} if the sim turns too sharply")
    print("\n=== for gap_v3 on the real car ===")
    tau = 1.0 / p['k_brake'] if p['k_brake'] > 0 else float('nan')
    print(f"  brake_accel: start at {p['brake_max']:.1f} (measured), not the sim-tuned 6.0")
    print(f"  the speed loop has a time constant of about {tau:.2f} s, so a speed command takes")
    print(f"  roughly {3*tau:.1f} s to actually take effect. Plan braking that far ahead.")


def selftest():
    """Simulate a car with KNOWN parameters, then check the fit recovers them."""
    rng = np.random.default_rng(0)
    dt, n = 0.02, 12000
    K_ACC, K_BRK, A_MAX, D_MAX, L_TRUE = 3.0, 2.0, 4.0, 2.5, 0.45
    t = np.arange(n) * dt
    cmd_v = 1.5 + 1.2 * np.sign(np.sin(t / 3.0))
    cmd_d = 0.25 * np.sin(t / 2.3)
    v = np.zeros(n); yaw = np.zeros(n)
    for i in range(1, n):
        e = cmd_v[i - 1] - v[i - 1]
        a = (K_ACC if e > 0 else K_BRK) * e
        a = np.clip(a, -D_MAX, A_MAX)
        v[i] = max(v[i - 1] + a * dt, 0.0)
        yaw[i] = v[i] / L_TRUE * np.tan(cmd_d[i])
    v += rng.normal(0, 0.01, n); yaw += rng.normal(0, 0.01, n)
    # The real VESC odometry republishes a stale speed about 60% of the time. Reproduce that here,
    # otherwise the self-test only ever sees clean data and cannot catch the bug it caused.
    hold = rng.random(n) < 0.6
    for i in range(1, n):
        if hold[i]:
            v[i] = v[i - 1]

    p = fit(t, cmd_v, cmd_d, v, yaw)
    print("self-test: simulate a car with known physics, then fit it back")
    print(f"  k_accel   true {K_ACC:.2f}  fitted {p['k_accel']:.2f}")
    print(f"  k_brake   true {K_BRK:.2f}  fitted {p['k_brake']:.2f}")
    print(f"  a_max     true {A_MAX:.2f}  fitted {p['accel_max']:.2f}")
    print(f"  d_max     true {D_MAX:.2f}  fitted {p['brake_max']:.2f}")
    print(f"  wheelbase true {L_TRUE:.3f} fitted {p['L_eff']:.3f}")
    ok = (abs(p['k_accel'] - K_ACC) < 0.6 and abs(p['k_brake'] - K_BRK) < 0.6
          and abs(p['L_eff'] - L_TRUE) < 0.02
          and abs(p['accel_max'] - A_MAX) < 0.5 and abs(p['brake_max'] - D_MAX) < 0.5)
    print("  PASS" if ok else "  FAIL")
    return 0 if ok else 1


if __name__ == '__main__':
    if '--selftest' in sys.argv:
        sys.exit(selftest())
    d = np.genfromtxt(sys.argv[1], delimiter=',', names=True)
    report(fit(d['t'], d['cmd_speed'], d['cmd_steer'], d['speed'], d['yaw_rate']))
