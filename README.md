# Fixed-wing path following in ArduPilot SITL

[![tests](https://github.com/Victor-Kagai/fixed-wing-path-following-sitl/actions/workflows/tests.yml/badge.svg)](https://github.com/Victor-Kagai/fixed-wing-path-following-sitl/actions/workflows/tests.yml)

Outer-loop guidance for a fixed-wing UAV, written in Python and flown against the real ArduPlane
autopilot in software-in-the-loop simulation. The guidance plans a flyable path through the
waypoints, steers the aircraft onto it with a vector field, and closes the course loop to a bank-angle
command. ArduPlane only has to hold that bank angle, the airspeed and the altitude.

![Zephyr flying the planned path in Gazebo](docs/gazebo-zephyr.gif)

*The Gazebo Zephyr flying wing following the planned path (blue line), with ArduPlane in the loop, at
8.5× speed. Over the lap it stayed 1.0 m RMS (3.3 m at most) from the path, by ArduPilot's own position
estimate. [Video (WebM)](docs/gazebo-zephyr.webm).*

```
waypoints ─► fillet path ─► vector field ─► course hold ─► SET_ATTITUDE_TARGET ─► ArduPlane
             lines + arcs    course command   bank command     (roll only, GUIDED)    attitude, TECS
```

## Results

Built-in ArduPlane SITL plane: 22 m/s cruise, two laps of a 4.2 km circuit with shallow, medium and
sharp turns, at the Kenyatta University field elevation (1,555 m). Error is the distance from the
simulator's **true** position to the planned path, so estimation error counts against the controller,
as it would in flight. The initial capture is excluded.

| Case | RMS error | Max error | Straight legs RMS | Max bank |
|---|---|---|---|---|
| Calm | **2.2 m** | 4.3 m | 0.8 m | 29° |
| Steady 8 m/s wind from the west | **4.8 m** | 18.9 m | 2.3 m | 42° |
| 8 m/s wind + 3 m/s turbulence | **5.0 m** | 24.5 m | 2.5 m | 42° |

![Wind case](docs/wind.png)

### Against ArduPlane's own L1 navigation

The same waypoints flown as an AUTO mission by ArduPlane's L1 controller (default SITL tuning):

| Case | Straight legs RMS, this guidance | Straight legs RMS, L1 | Max bank, this guidance | Max bank, L1 |
|---|---|---|---|---|
| Calm | 0.8 m | 5.7 m | 29° | 60° |
| Wind | 2.3 m | 7.8 m | 42° | 67° |
| Wind + turbulence | 2.5 m | 3.8 m | 42° | 67° |

L1 flies to each waypoint and then turns, so it does not follow a path planned in advance: at the
corners it leaves this path's corridor by up to 320 m. A planned, flyable path keeps the aircraft in
a known corridor, which matters for geofences, airspace and terrain.

### Version 1 → version 2: sizing turns for the wind

Version 1 planned every turn with a fixed 120 m radius. In an 8 m/s tailwind the groundspeed reaches
30 m/s, and holding a 120 m circle then takes about 37° of bank against a 40° limit. With no bank left
for corrections, the downwind turns saturated and ran wide: **17 m RMS, 59 m max**
([figures](docs/v1)).

Version 2 sizes the radius for the worst groundspeed the turns will see, and plans at 30° so the
course loop keeps 10° in reserve:

R = (V<sub>cruise</sub> + W<sub>design</sub>)² / (g tan φ<sub>plan</sub>) = 30² / (9.81 · tan 30°) = 159 m

In the same wind that brought the error down to **4.8 m RMS, 18.9 m max**.

The bank angle peaks at about 42°, slightly above the 40° the guidance commands. That is ArduPlane's
roll loop overshooting the command, not the guidance: the commanded bank is clipped at 40°, and the
aircraft stays well inside ArduPlane's own 65° limit.

## How it works

| File | What it does |
|---|---|
| [`guidance/paths.py`](guidance/paths.py) | Lines between waypoints joined by tangent arcs (fillets). Checks every leg is long enough for its turns, and sizes the radius from the design wind |
| [`guidance/follower.py`](guidance/follower.py) | Path manager (half-plane switching), vector fields for lines and orbits, course hold with coordinated-turn feedforward: φ = λ·atan(V<sub>g</sub>²/gR) + k<sub>χ</sub>(χ<sub>c</sub> − χ) |
| [`guidance/kinematic.py`](guidance/kinematic.py) | Small kinematic aircraft, used by the tests to check the guidance before any SITL run |
| [`sitl/fly.py`](sitl/fly.py) | MAVLink bridge: AUTO takeoff, then GUIDED with a roll-only `SET_ATTITUDE_TARGET` at 20 Hz. `--mode auto` flies the L1 baseline instead |
| [`sitl/run.sh`](sitl/run.sh), [`sitl/batch.sh`](sitl/batch.sh) | Start SITL and fly one case; fly all six cases and redraw the figures |
| [`sitl/gazebo.sh`](sitl/gazebo.sh) | The Gazebo Zephyr demo: draws the path in the world, flies it, records the chase-camera video |
| [`analysis/report.py`](analysis/report.py) | Scores the runs against the planned path and draws the figures |
| [`config/`](config) | One YAML file per aircraft, every value explained |

References: Nelson, Barber, McLain and Beard, *Vector field path following for miniature air
vehicles*, IEEE Transactions on Robotics 23(3), 2007. Beard and McLain, *Small Unmanned Aircraft:
Theory and Practice*, Princeton University Press, 2012, chapters 10 and 11.

## Run it

Tested on Ubuntu 24.04 with Python 3.12, ArduPilot 4.6 and Gazebo Harmonic (8.16).

**1. Guidance tests (no simulator needed)**

```bash
pip install -r requirements.txt
python -m unittest -v tests.test_guidance
```

**2. ArduPilot SITL flights.** Build ArduPlane SITL once, following ArduPilot's
[Linux setup guide](https://ardupilot.org/dev/docs/building-setup-linux.html):

```bash
cd ~/ardupilot && ./waf configure --board sitl && ./waf plane
```

Then, from this repo:

```bash
sitl/run.sh calm-guided guided                 # one flight with this guidance
sitl/run.sh wind-auto auto --wind 8,270        # one L1 baseline flight in wind
sitl/batch.sh                                  # all six flights + figures in docs/ (about 25 min)
```

`ARDUPILOT` (default `~/ardupilot`), `PYTHON` and `SPEEDUP` (default 5) can be set in the environment.

**3. Gazebo demo.** Needs [ardupilot_gazebo](https://github.com/ArduPilot/ardupilot_gazebo) built
(default `~/ardupilot_gazebo`, or set `ARDUPILOT_GAZEBO`), plus Gazebo's Python bindings, and OpenCV
and Pillow for the video:

```bash
sudo apt install python3-gz-transport13 python3-gz-msgs10 python3-opencv python3-pil
sitl/gazebo.sh                 # flies one lap and records docs/gazebo-zephyr.webm and .gif
GUI=1 sitl/gazebo.sh           # same, and opens the Gazebo window to watch
sitl/gazebo.sh --no-video      # just the flight and its log
```

The take-off and climb take about five minutes of simulated time before our guidance takes over over
the start of the path. The video comes from a chase camera that the Gazebo server renders itself, so
it needs no window and its frames are evenly spaced in simulated time.

Three changes from ardupilot_gazebo's `zephyr_runway.sdf` are in
[`sitl/worlds/zephyr_runway_4ms.sdf`](sitl/worlds/zephyr_runway_4ms.sdf):

- **4 ms physics step instead of 1 ms.** ArduPilot runs in lock-step with Gazebo, one network round
  trip per physics step. At 1 ms that ran at 0.13× real time on a laptop; at 4 ms it runs at real time.
- **The Zephyr spawns level.** The stock pose stands it nose-up at 88° pitch, and ArduPlane then
  refuses the takeoff ("Bad launch").
- **A chase camera** rides 4.5 m behind the Zephyr on a 10 mg link, too light to change its dynamics.

## Limitations and next steps

- Simulation only. The SITL plane model is not a specific airframe, so the numbers show the guidance
  working with a real autopilot in the loop, not flight-test performance.
- The design wind is fixed before flight. The next step is to size turns from ArduPlane's own wind
  estimate (the `WIND` message) and replan in flight.
- Altitude is held by ArduPlane's TECS. Adding a 3D path with climb segments is a natural extension.

## License

MIT. `sitl/worlds/zephyr_runway_4ms.sdf` is derived from ArduPilot/ardupilot_gazebo (LGPL-3.0).
