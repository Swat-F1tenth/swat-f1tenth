# gap_v4: running and tuning

Follow-the-gap with a speed law built from measured physics. Code:
`racer_algos/racer_algos/gap_v4.py`.

## Run
On the car (after `./scripts/car_profile.sh bringup`), in `~/f1tenth_ws`:
```bash
ros2 run racer_algos gap_v4 --ros-args -p odom_topic:=/odom            # defaults
ros2 run racer_algos gap_v4 --ros-args -p odom_topic:=/odom -p v_max:=3.0 -p a_lat:=3.5
```
Any setting below can be changed with `-p name:=value`, or live with `ros2 param set /gap_v4 name value`.
Build/update on the car: copy `racer_algos/` to `~/f1tenth_ws/src/` and
`colcon build --symlink-install --packages-select racer_algos` (not in `~/swat_ws`).

## How it decides
**Steering** (from gap_v3): extend every range "disparity" by half the car width + `safety_margin`,
aim at the middle of the deepest gap, stick with a gap briefly (`sticky_*`), smooth, then
rate-limit (`max_steer_step`) and divide by the measured `steer_gain`.

**Speed** = the lowest of:
| Limit | Formula | Setting(s) |
|---|---|---|
| top speed | `v_max` | `v_max` |
| braking | brake to corner speed by `turn_margin` before the wall: v^2 = v_c^2 + 2 a (d - margin), d measured along the **arc** being driven, minus reaction distance | `brake_accel`, `turn_margin`, `react_time` |
| grip now | v = sqrt(a_lat * L / tan(steer)) | `a_lat` |
| grip for the turn ahead | v = sqrt(a_lat / curvature to reach the chosen gap) | `a_lat` |
| straight-ahead guard | stop-able for anything in the straight lane within the reaction reach | `stop_margin`, `react_time` |
| body clearance | slows as anything nears the car's outline (sides, corners) | `side_clear`, `side_speed` |

then it may only **rise** at `accel_up` (drops instantly). Below `min_speed` it crawls if there is
room, else stops. If it is stopped (or has had no room) for `stuck_time`, it reverses for
`recover_time` with the wheels turned the other way, then for `prefer_time` only looks for gaps on the
side it was turning toward. No stuck detection for `start_grace` after launch.

## All settings
| Setting | Default | Unit | Notes |
|---|---|---|---|
| `v_max` | 4.5 | m/s | straight-line cap |
| `max_speed` | 5.0 | m/s | hard clip in `_base.drive()`; keep above v_max |
| `a_lat` | 4.0 | m/s^2 | grip. 4.0 ran clean on 2026-11-30. Lower if it slides |
| `brake_accel` | 2.2 | m/s^2 | measured 1.8-2.6 |
| `accel_up` | 3.0 | m/s^2 | measured |
| `turn_margin` | 1.2 | m | room needed to swing round a hairpin |
| `react_time` | 0.3 | s | steering + speed-loop lag |
| `stop_margin` | 0.5 | m | distance kept from walls when stopping |
| `steer_gain` | 0.925 | - | measured (actual/commanded) |
| `max_steer_step` | 0.05 | rad/scan | ~0.45 s full lock to full lock |
| `safety_margin` | 0.25 | m | 0.45 closed every gap under ~1.2 m |
| `car_width` | 0.33 | m | |
| `side_clear` / `side_speed` | 0.30 / 1.5 | m, m/s | body-clearance slow-down |
| `path_margin` | 0.08 | m | each side of the car in the arc check |
| `min_speed` | 0.5 | m/s | crawl |
| `max_lidar_dist` | 6.0 | m | look-ahead |
| `fov_deg` | 90 | deg | each side |
| `smoothing_alpha` | 0.80 | - | 1 = no smoothing |
| `disparity_threshold` | 0.35 | m | |
| `sticky_deg` / `sticky_release` / `sticky_timeout` / `sticky_min_depth` | 20 / 1.0 / 0.5 / 2.0 | deg, m, s, m | gap stickiness |
| `deadband_deg` | 2.0 | deg | |
| `start_grace` | 2.0 | s | |
| `stuck_time` / `recover_time` / `recover_speed` | 0.7 / 0.9 / 0.7 | s, s, m/s | recovery |
| `prefer_time` | 2.0 | s | after a recovery, only gaps on the turning side count (added after the session, not yet run on the car) |

## Settings used on 2026-11-30 and what happened
| Run | Settings | Result |
|---|---|---|
| gap_v3 | `v_max 1.2, max_speed 1.5, brake_accel 1.5, v_corner 0.8` | clean, 1.07 mean |
| gap_v3 | `v_max 1.6, max_speed 2.0, brake_accel 2.0, v_corner 0.9` | 1.39 mean; caught once by glass (fixed with cardboard) |
| gap_v3 | `v_max 2.0, max_speed 2.4, brake_accel 2.5, v_corner 1.0` | 1.72 mean, clean |
| gap_v3 | `v_max 2.4, max_speed 2.8, brake_accel 2.2, v_corner 1.1` | median lap 21.9 s, best 21.7; pinned at the pillar 3x (speed floor bug) |
| gap_v4 (first) | `v_max 3.0` then `3.5, a_lat 3.5` | hit the pillar at 2.8 m/s: braked too late |
| gap_v4 + early braking | `v_max 3.5` | pillar OK, slow corners (0.8 m/s at full lock) |
| gap_v4 + arc clearance | `v_max 3.5, a_lat 4.0` | **median lap 17.5 s, best 16.9 s** (11 clean laps); 2.40 mean, 3.52 top, 754 m |
| gap_v4, foam-block layout | `v_max 3.0, a_lat 4.0, safety_margin 0.25` | side-swiped blocks; fixed with rate limit + body clearance |
| gap_v4 final (defaults above) | defaults | ran once; bag still on the car, not yet analysed |

## Tuning order
1. Track clean at defaults? Raise `a_lat` by 0.5 until it slides or runs wide, then back off 0.5.
2. Raise `v_max` (only helps if `run_summary.py` shows it reaching the cap on straights).
3. Hitting things side-on: raise `side_clear`. Head-on: raise `turn_margin` or `react_time`.
4. Weaving between gaps: lower `max_steer_step`, or lower `smoothing_alpha` (more smoothing).
After every run: `python3 scripts/run_summary.py <bag>`.
