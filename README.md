# Fixed-wing path following in ArduPilot SITL

Outer-loop guidance for a fixed-wing UAV, flown against ArduPlane in software-in-the-loop simulation.

```
waypoints -> fillet path (lines + arcs) -> vector field (course cmd) -> course hold (bank cmd) -> ArduPlane (attitude, TECS)
```

- `guidance/paths.py`: flyable fillet paths through waypoints. The turn radius is sized for the design wind.
- `guidance/follower.py`: vector-field path following (Nelson et al. 2007; Beard & McLain ch. 10), plus course hold with coordinated-turn feedforward.
- `sitl/fly.py`: sends the bank command to ArduPlane in GUIDED mode (`SET_ATTITUDE_TARGET`, roll only). With `--mode auto`, it flies the same waypoints with ArduPlane's own L1 controller as a baseline.
- `analysis/report.py`: scores the simulator's **true** position against the planned path and draws the figures.

## Results (built-in SITL plane, 22 m/s, 2 laps, KU field 1,555 m)

| Case | Guidance RMS / max (m) | Straight legs RMS (m) | Max bank | L1 straight legs RMS (m) | L1 max bank |
|---|---|---|---|---|---|
| Calm | 2.2 / 4.3 | 0.8 | 29° | 5.7 | 60° |
| 8 m/s wind | 4.8 / 18.9 | 2.3 | 42° | 7.8 | 67° |
| Wind + 3 m/s turbulence | 5.0 / 24.5 | 2.5 | 42° | 3.8 | 67° |

L1 flies to each waypoint and then turns, so it does not follow a pre-planned curved path. At the corners it leaves this path's corridor by up to about 320 m.

![Wind case](docs/wind.png)

### Version 1 → version 2: sizing turns for the wind

Version 1 used a fixed 120 m turn radius. In an 8 m/s tailwind the groundspeed reaches 30 m/s, so that radius needs about 37° of bank, against a 40° limit. The turns saturated and ran wide: 17 m RMS, 59 m maximum (`docs/v1/`).

Version 2 sizes the radius as R = (V + W)² / (g·tan 30°) = 159 m, which keeps 10° of bank in reserve. In the same wind that cut the error to 4.8 m RMS and 18.9 m maximum.

## Run

```bash
python -m unittest tests.test_guidance          # offline kinematic checks
sitl/batch.sh                                   # 6 SITL flights + figures (needs ~/ardupilot built)
```

The Gazebo Zephyr launcher (`sitl/gazebo.sh`, `sitl/worlds/zephyr_runway_4ms.sdf`) is a work in progress. The 4 ms physics step makes Gazebo run at real time on this machine, where the 1 ms step ran at 0.13×. Video capture is not done yet.
