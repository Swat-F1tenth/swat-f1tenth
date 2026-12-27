# Lab checklist

## Start
- [ ] Battery charged (3S: 12.6 V full; swap below ~11.4 V). Read it from `/sensors/core`.
- [ ] Mac on the same Wi-Fi as the car; `ssh <CAR_USER>@<CAR_HOST> echo ok` (USB: 192.168.55.1).
- [ ] `./scripts/car_profile.sh bringup`, then `./scripts/servo.sh 0.57`.
- [ ] Stop terminal open (Ctrl-C the algorithm, or `pkill -INT -f racer_algos` over ssh).
- [ ] Glass and low obstacles covered: the lidar plane is ~15-17 cm off the floor.

## Map the layout (every session, before any timed runs)
The track changes between sessions, so each session gets its own map and its own comparisons.
- [ ] Phone photo of the layout from above; note it in `sessions/<date>.md`.
- [ ] Record one slow lap each direction (`drive.py`, or gap_v4 capped at ~1.0 m/s).
- [ ] Build the map with slam_toolbox ([mapping.md](mapping.md)) into `tracks/<Name>` while the next runs start.

## Compare on this layout (back to back, same battery)
- [ ] gap_v3, gap_v4, and a few human laps (`drive.py`), each in its own bag.
- [ ] Time them all on this session's map ([lap_timing.md](lap_timing.md)).

## Every run
- [ ] Start a bag (topics in `../README.md`), then the algorithm.
- [ ] After: `python3 scripts/run_summary.py <bag>`; note settings + result in `sessions/<date>.md`.

## End
- [ ] Stop the algorithm and recording, copy bags off the car.
- [ ] `./scripts/car_profile.sh stop` and `./scripts/car_profile.sh check` (team config untouched).
- [ ] Commit notes and code to the `ben` branch.
