# Ben's workspace

Everything here is Ben's and lives only on the `ben` branch. Nothing in it edits the team's
`f1tenth_system` config or Sean's code: the car runs Ben's settings by passing
`profiles/ben/vesc.yaml` in at launch, and algorithms are built in a separate workspace
(`~/f1tenth_ws` on the car), not in `~/swat_ws`.

| Folder | What |
|---|---|
| [`CALIBRATION.md`](CALIBRATION.md) | Every measured number for the car (steering, IMU, braking, ...) and how it was measured |
| [`guides/`](guides/) | Step by step: [mapping](guides/mapping.md), [lap timing](guides/lap_timing.md), [gap_v5](guides/gap_v5.md), [gap_v4 settings and tuning](guides/gap_v4.md), [portable router](guides/portable_router.md), [system ID](guides/system_id.md), [lab checklist](guides/lab_checklist.md) |
| [`sessions/`](sessions/) | Lab session notes: what was run, results, open issues |
| [`profiles/ben/`](profiles/ben/) | Ben's VESC profile (wheelbase 0.324, servo_min 0.15) |
| [`racer_algos/`](racer_algos/) | ROS 2 package of driving algorithms (`gap_v5` is the current best) |
| [`scripts/`](scripts/) | Tools: driving, system ID, mapping, run analysis |
| [`tracks/`](tracks/) | Maps built with slam_toolbox |
| [`data/`](data/) | Zipped bags and localised paths, to rebuild maps or test in the sim |

## Latest results: real car, lab track (2026-12-03)

![Map with one gap_v5 lap](assets/map_2026-12-03.png)

![Every run on the map, one panel each](assets/localised_paths_2026-12-03.png)

New layout, mapped the same day; laps timed by locating the car on that map; ~50 m lap (51 m by the wheels).

- **gap_v4 -> gap_v5, same layout: best lap 24.9 s -> 18.4 s (-26%), median 32.2 s -> 19.0 s (-41%).**
- **Reverses 28 -> 0.** Zig-zag at speed 1.95 -> 0.56 steering flips per second; full lock 16% -> 2% of the time.
- Fixes found by replaying gap_v4's decisions on the recorded scans ([gap_v5](guides/gap_v5.md)).
- Map, sim-ready track and the raw bags are in the repo ([tracks/](tracks/), [data/](data/)), plus per-scan **position, heading, velocity and acceleration** CSVs for each run ([columns](data/README.md#state-csv-columns)).

![gap_v5 speed, acceleration and heading over one lap](assets/v5_lap_state_2026-12-03.png)

## Previous: real car, lab track (2026-11-30)

![Lap times](assets/laps_2026-11-30.png)

Laps timed by locating the car on the slam_toolbox map ([how](guides/lap_timing.md)); 41 m lap.

- **gap_v3 -> gap_v4, same track: median lap 21.9 s -> 17.5 s (-20%), best 21.7 s -> 16.9 s (-22%).**
- **Best lap 41.9 s -> 16.9 s (-60%)** over one session of data-driven changes.
- Top speed **2.43 -> 3.52 m/s (+45%)**; ~2.0 km and ~23 min of autonomous driving.
- Every speed limit in gap_v4 is a **measured** number (braking 1.8-2.6 m/s^2, acceleration ~3 m/s^2,
  steering gain 0.925), not a sim guess. See [CALIBRATION.md](CALIBRATION.md).
- **Clean slam_toolbox map** of the lab track; two independent passes agree ([tracks/](tracks/)).

The lab layout changes each session, so these times are for the 2026-11-30 layout only. Future
sessions map their own layout and compare gap_v3, gap_v4 and human laps back to back on it
([checklist](guides/lab_checklist.md)).

<details><summary>Mean speed per run, and the localised paths</summary>

![Mean speed per run](assets/speed_2026-11-30.png)
![Localised paths](assets/localised_paths_2026-11-30.png)
</details>

> [!NOTE]
> One day, one layout, small samples (n = 1 to 11 clean laps per configuration). gap_v4's laps
> spread wider than gap_v3's (16.9-23.5 s; its first two laps were slow). No human laps on this
> layout yet. Details: [sessions/2026-11-30.md](sessions/2026-11-30.md).

## Setup

```bash
cp car.env.example car.env     # fill in the car's address and username (never committed)
```

## Driving the car

| Task | Command (run from `ben/`) |
|---|---|
| Start the drivers with Ben's profile | `./scripts/car_profile.sh bringup` (`stop` to stop) |
| Check the team config is untouched | `./scripts/car_profile.sh check` |
| Hold-to-drive from a Mac terminal (W/A/S/D) | `python3 scripts/drive.py` (copy `scripts/teleop_rx.py` to `~/profiles/ben/` on the car first) |
| Move only the servo | `./scripts/servo.sh 0.57` |
| Run an algorithm | on the car, in `~/f1tenth_ws`: `ros2 run racer_algos gap_v4 --ros-args -p odom_topic:=/odom` |

Safety: the drive mux has no autonomous lock, so anything published on `/drive` moves the car.
`/teleop` (keyboard) outranks `/drive`. Stop an algorithm with Ctrl-C, or kill it over ssh.

## Algorithms (`racer_algos/racer_algos/`)

| File | What |
|---|---|
| `gap_v4.py` | **Current best.** Follow-the-gap with a speed law from measured physics (braking, grip, arc clearance, body clearance), steering-gain compensation, steering rate limit, stuck recovery and direction memory. Median lap 17.5 s vs gap_v3's 21.9 s on 2026-11-30. |
| `gap_v3.py` | Previous version. Has a speed floor that pins the car against walls; kept for comparison. |
| `gap_v2.py`, `follow_the_gap.py` | Earlier gap followers |
| `pursuit.py` | Pure pursuit on a waypoint file (not yet validated on the car) |
| `wall_follow.py`, `_template.py` | Wall follower; template for new algorithms |

Every `.py` not starting with `_` becomes `ros2 run racer_algos <name>`.

## Tools (`scripts/`)

| Script | What |
|---|---|
| `car_profile.sh`, `servo.sh` | Launch / stop / check the car with Ben's profile; move the servo |
| `drive.py` + `teleop_rx.py` | Hold-to-drive from a Mac terminal (reads real key state, three deadmen) |
| `kb_teleop.py` | Simpler keyboard driving run directly on the car over `ssh -t` |
| `sysid_drive.py` | Scripted speed steps and circles for system ID, with lidar safety stops |
| `bag_to_csv_mac.py`, `fit_physics.py` | Read ros2 bags on a Mac (no ROS), fit the speed and steering model |
| `run_summary.py` | One-screen summary of an algorithm run from its bag |
| `lap_times.py` | Locate the car on a map in a bag and time clean laps |
| `slam/run_slam.sh` | Offline slam_toolbox on a bag, in a ROS 2 Humble VM. Uses `imu_odom_tf.py` to replace the car's odometry heading (wrong wheelbase) with the IMU's |
| `bag_to_map.py` | Homemade scan-matching mapper. Works on slow corridor bags, not on the lab track; use slam_toolbox |

## Recording

```bash
ros2 bag record -o <name> /scan /odom /tf /tf_static /sensors/imu/raw /sensors/core /drive /teleop
```
The IMU gyro reports **degrees** per second; every tool here converts.
