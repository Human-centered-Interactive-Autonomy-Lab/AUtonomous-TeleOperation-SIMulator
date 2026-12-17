# AUTOSIM - AUtonomous TeleOperation SIMulator

AUTOSIM is a (work in progress) open-source testbed for **remote-assistance (teleoperation)
experiments with automated vehicles**, built on the Python API of the
[CARLA](https://carla.org) driving simulator.

A participant acts as a **remote operator** (RO) supervising a self-driving
car. The car sometimes asks for help: *"Is the left lane open?"*, *"Heavy
pedestrian traffic, please advise"*. Other times something goes wrong: a
software fault, low battery, a carsick passenger. The operator answers
questions and gives high-level commands (pull over, emergency stop, call
emergency or fleet services, talk to the passenger), or drives slowly by hand.
AUTOSIM records what the operator did and when.

## Features

* **Operator interface**: five camera views (front, left, right, rear,
  top-down), speed, alerts, notification bell, decision prompts with answer
  buttons, vehicle status with detailed sensor view, map with route, GPS and
  routing tools (the map stays put while the car drives: drag it with the
  mouse to look around, roll the mouse wheel over it to zoom in and out about
  the point under the mouse, **Center** brings the car back into view; a car
  off the shown part is drawn at the edge, ringed), route progress, and
  action buttons (E-STOP, Pull Over,
  Manual Control, Resume AV, emergency and fleet services, talk to the
  passenger or to people outside, honk, hazard lights).
* **Reroute by clicking the map**: press **Reroute** (on the map) and click a
  road on the map to go by way of it -- one point is enough: the route from the
  car through it to where the trip ends (the waiting passenger, or the
  destination) is found by itself, the shortest way by road, and drawn in
  orange. More points (numbered in the order clicked) pin down more of the way.
  Nothing else covers the map: **Return** and **Go** appear right below
  Reroute. **Go** makes the car take the route; a click on a point takes it
  away at once; **Return**, Esc or Reroute again leaves without a new route.
  Dragging the map and the mouse wheel still move and zoom it meanwhile. The
  trip still ends where it did. A point that is not on a road, or that cannot
  be reached, is shown in red (the reason shows for a few seconds in the
  Actions corner), and Go waits. A car standing
  still turns around for a point behind it (when the road is wide enough and
  that is much shorter); a moving car goes on and round the block. While the
  operator drives manually, Go sets the route and Resume AV drives it.
* **Pop-up windows can be moved**: drag any of them (Detailed status, Who to
  contact? / 911, Fleet services, the call window, the
  notifications) by any part that is not a button, anywhere in the window.
  One opened from another (911 -> the call) opens where the last one was put;
  a new scenario starts with them back in their usual places.
* **Scenario batteries in a CSV file.** Each row is one scenario. Any value
  you leave out (battery %, tire pressure, weather, ...) gets a sensible,
  optionally random, default.
* **Scenes in JSON files.** Props, parked vehicles, police cars and
  pedestrians can be placed in map coordinates or relative to the car's
  route ("a cone 60 m ahead in the right lane"). A click-to-place
  **scene editor** is included.
* **Task logic without programming.** For example: stop at 55 m, ask a
  question, and change lanes on "Yes". Optional **Python task scripts**
  handle anything else, such as pedestrians crossing with timed gaps or a
  software fault.
* **Experiment control** from the command line: scenario order (in order,
  random with or without replacement), number of scenarios, and the time
  between scenarios (deterministic, uniform, normal, exponential or clipped
  exponential).
* **Simulated network link**: video delay, input (command) delay, video
  frame rate and its variability, and video resolution, each with a
  configurable distribution. The usual values are three lines at the top of
  `autosim/settings.py` (`INPUT_DELAY_SECONDS`, `VIDEO_DELAY_SECONDS`,
  `VIDEO_FPS`); the speed, mode and map read-outs are delayed with the video.
* **Data logging**: an event log of every action, answer, alert and
  collision with timestamps, plus a per-scenario summary CSV. The simulator
  records facts only. Which responses count as correct is decided by the
  experimenter.

## Installation

1. Install CARLA (tested with the packaged **CARLA 0.9.15**) and start it
   (`CarlaUE4.exe` or `./CarlaUE4.sh`).
2. Install Python 3.7 or newer and the dependencies:
   ```bash
   pip install -r requirements.txt
   pip install carla==0.9.15        # or the wheel in <CARLA>/PythonAPI/carla/dist/
   ```
   The CARLA client package must match the server version. For 0.9.15 on
   Windows, the wheel shipped with CARLA targets Python 3.7.

## Running

```bash
# Run the example battery (start CARLA first):
python -m autosim --scenarios scenarios/example_battery.csv --participant P001

# A randomized battery of 12 scenarios with exponential waits and degraded video:
python -m autosim --order random --count 12 \
    --wait-time 20 --wait-distribution exponential \
    --video-delay 0.3 --video-delay-distribution normal --video-delay-spread 0.05 \
    --video-fps 15 --input-delay 0.2

python -m autosim --help        # every option with its default
```

If CARLA cannot be reached, AUTOSIM prints a warning and opens the
interface anyway, with black camera views and inactive buttons, so the
layout can be inspected. Nothing is recorded in that case.

Each scenario ends when the operator presses **End supervision**. Close the
window (or press Shift+Esc) to stop early. Data is saved either way, in
`data/<participant>_<date>_<time>/`.

### Which version is running?

The window title ends with the date and commit of the code, e.g.
`AUTOSIM - Remote Operator Station  [2026-12-08 1a2b3c4]`, and the terminal
prints the same line at start. After `git pull`, check that it matches the
newest commit on GitHub. `+ local edits` means files in your copy were changed
by hand (see `git status`).

### Self-test in CARLA (no GUI)

`tools/carla_selftest.py` drives a scenario by itself for a few minutes,
presses Pull Over every 45 s, and reports collisions; for every pull-over,
whether it parallel parked or pulled in, how far from the curb and how
straight it ended, how close it came to moving and to parked cars, and how
long it stood in the street, how many seconds from the press to standing at
the curb, and whether the hazard lights came on at the press; lane changes
(and any in / next to intersections); whether every turn ended in the matching lane; how far each
pull-over went after Pull Over was pressed, how close to the waiting
passenger the AV stopped at each pickup (FAIL if more than 8 m) and whether
the passenger got to its door; every stop sign it drove through and whether it
came to a full stop there (under 1 mph); any time it stood over 3 s with
nothing near (no car within 20 m, no pedestrian within 15 m, no red light)
and the reason it gave; how often the AV braked for a pedestrian and how close any came to the
moving AV (and any pedestrian hit); a Reroute through a point on the map 60 s in (one
click on a road off the route, then Go: whether a route through it is found that still
ends where the trip ends, and whether the AV drives through the point); background cars that disappeared (or vanished or jumped while
the AV's cameras could see them), cars that stood still for over a minute and
why (a queue or a red light is fine; no visible reason is stuck traffic);
collisions between background cars (at most one per 10 minutes passes);
whether CARLA ran in lock-step (see below); and
how many of the map's parked cars were replaced by real parked vehicles. It
ends with PASS / FAIL lines and writes `selftest_report.txt`:

```bash
python tools/carla_selftest.py                                   # heavy traffic, 6 min
python tools/carla_selftest.py --battery scenarios/example_battery.csv --scenario blocked_lane --minutes 4
```

### Console log

Everything the terminal prints is also saved to
`logs/console_<date>_<time>.txt` in the repository folder (the newest 30 are
kept; `SAVE_CONSOLE_LOG` in `autosim/settings.py` turns it off). When the AV
does something odd, send that file: it has every curb scan, lane change,
reason for waiting and collision, with the moment it happened.

### How the AV pulls over and keeps its lane

* **Pull Over** scans the curb ahead right away (and again every half
  second): every parked car, obstacle, person and intersection along the
  right-hand curb for 150 m. It takes the nearest free place it can still
  reach, braking (up to about 3 m/s^2) while it moves over to the curb lane,
  as a driver does: at 20 mph, a space about 10 m ahead from the curb lane
  or 15 m ahead from the next lane. Never in or within about 10 m of an
  intersection, and not on a curve. Background traffic waiting in a queue or
  at a light does not count as an obstacle: it drives on, so the AV takes the
  free space past it and waits behind it like any driver. It keeps driving
  in its lane (with the right blinker) until it gets there, and never stops
  in the street to wait for a spot. The terminal prints the scan, e.g.
  `Curb scan (8.9 m/s, 1 lane(s) from the curb lane): 3-24 m parked car /
  obstacle; 25 m too close to stop for; FREE at 28 m (back into the space)`.
* **Quick, as in an emergency** (`QUICK_PULL_OVER`, on by default): pressing
  Pull Over turns the hazard lights on at once, and the AV brakes firmly (up
  to about 4.5 m/s^2) while it steers for the first free spot it can safely
  reach: a free stretch of curb it pulls into in a sharper S (from up to 15
  mph, 2.5 m/s^2 sideways), or -- with the curb lined with parked cars -- a
  single space it backs into (a little faster). It still never stops in a
  traffic lane, and the checks for cars, obstacles and people are the same.
  In the fake-traffic tests, from 25 mph it stands at the curb 5.3 s after
  the press from the curb lane (was 7.0 s) and 6.6 s from the next lane out
  (was 7.6 s); backing into a single space 60 m ahead takes 21 s (was 24 s).
  The hazard lights it switched on go off once it is back in its lane after
  Resume (ones the operator switched on stay on). The end of a trip (pickup,
  drop-off) stays the careful pull-over: there it stops beside a particular
  person. `QUICK_PULL_OVER = False` makes every pull-over the careful one.
* **Free curb right beside it**: when the AV is already in the curb lane and
  the curb is free just ahead, it starts moving over at once -- in the same
  moment it starts braking -- in one flatter S-curve (sideways acceleration
  at most `PULL_IN_LATERAL_ACCEL_MPS2` = 1.5 m/s^2, 2.5 with the quick Pull
  Over), instead of first braking to walking pace in its lane. At 25 mph it
  stops at the curb about 24 m on. If a car ahead in its lane is close to the
  curb, it slows down first, as before.
* **Heavy traffic in the curb lane**: the AV picks a gap in it (preferably
  the one just behind, as it is slowing down anyway), eases off to that
  lane's speed and merges in behind a car -- it no longer drives along beside
  a slow queue for hundreds of metres. In the fake-traffic tests it parks
  within 40-80 m of pressing Pull Over with the curb lane full of traffic
  (at 3-8 m/s, cars 18-30 m apart).
* A long free stretch: it steers in and stops about 1 ft (0.2-0.3 m) from
  the curb, straight, in one smooth move of about 5 s. A car passing in the
  lane beside it does not stop it half-way in (that would leave its back end
  in the lane); only something it would get closer to does. A single space
  between parked cars (from about 7.5 m, 1.6 car lengths): it stops beside
  the car in front and **backs in** (parallel parks), waiting first if a car
  is coming up behind.
* If the spot gets taken on the way, it goes on to the next one. On resume
  it pulls back out (backing up first if the space is tight) when traffic
  leaves a gap. If it cannot get out, it asks for Manual Control.
* The terminal explains each step ("Free curb spot 35 m ahead: parallel
  parking...", "Pulled over 0.27 m (0.9 ft) from the curb, 1 deg off
  straight").
* **Lanes**: the AV stays in the lane it is in, through turns as well: a
  right turn from the right lane ends in the right lane, a left turn from the
  left lane in the left lane (where the map lets a lane turn into either
  lane, it takes the matching one). It changes lanes only to get around
  something blocking its lane (left lane blocked: it moves right, and the
  other way round), when a turn can only be made from another lane, or to
  reach the curb lane for a pull-over spot. It never changes lanes in, within
  15 m before, or within 10 m after an intersection. `KEEP_RIGHT = True` in
  `autosim/settings.py` brings back "always return to the rightmost lane".

### Testing in heavy traffic

`scenarios/heavy_traffic_battery.csv` drives an 800 m route (then keeps picking
up passengers) through 60 background cars and 40 pedestrians, in daylight,
rain and at night (scene: `scenarios/scenes/heavy_traffic.json`):

```bash
python -m autosim --scenarios scenarios/heavy_traffic_battery.csv --participant TRAFFIC --wait-time 0
```

Leave the car in AV mode for a few minutes per scenario, then press End
supervision. Every collision shows a "Collision detected" alert, and is
recorded in the session folder `data/TRAFFIC_<date>_<time>/`:

* `scenarios.csv`, column `collisions`: the count per scenario (0 = none).
* `events.csv`, rows with event `collision`: when, where, and what was hit
  (`details` -> `other`), plus the AV's mode and speed at that moment. A
  collision while the AV is stopped (speed 0) usually means another car ran
  into it.

**Routes never pass their own end.** A route given as a length (`"route":
{"length_m": 800}`) and every pickup / drop-off trip follows the road,
straight on at junctions -- but never drives the same street twice: where
going straight on would lead back onto a street already driven, the last
junction before that takes another way. (Town10's outer ring is about 600 m
around, so the 800 m heavy-traffic route used to lap it: it drove past the
blue circle and round the block again to reach it.) If no route that long
exists from the start, the terminal says so and the route is as long as it
can be (`Route: 640 m instead of 800 m ...`). The self-test checks it
("no route passes its own end before getting there").

**Pickups**: each next pickup is planned 150-300 m on, and the trip ends at
the free curb spot nearest that point (within 40 m: not beside parked cars,
in an intersection or on a curve, and preferably not just after an
intersection, where the AV could not get to the curb in time). The passenger
waits on the sidewalk there, and the AV pulls over at the free spot nearest
them -- before or after, whichever is closer. If that spot is taken by the
time it gets there and it stops further on, the passenger walks over to it
along the sidewalk (as a person does when their ride stops a little further
on). For the last 150 m before the pickup (`TRIP_END_CURB_LANE_METERS`,
from the last intersection before it) the AV gets into the curb lane and stays
behind slow traffic there instead of passing it, like a driver about to stop
for someone at the curb -- it used to stay in the next lane, could not get over
in time and stopped at a free spot far past the passenger, who then appeared
at the car. If the curb lane is still full near the passenger, it slows down
with the blinker before their spot and merges into the first gap; only after
waiting 20 s (`TRIP_END_MERGE_WAIT_SECONDS`) does it go on to the next free
spot. A passenger who walks to the car and gets stuck (a curb, a pole) steps
round it; they are no longer moved to the car in one jump. In the fake-traffic
tests the AV now stops within about 1 m of the passenger even with the curb
lane full of cars 18 m apart (it used to stop 17-314 m past them). If the
route changes on the way (a detour, or the way its lane goes when
it could not get over for a turn), the AV takes that way through the next
intersection and then the shortest way back round to the passenger: the trip
still ends where they wait, and they stay there. (Only if no road leads back
does the trip end elsewhere, with the same passenger waiting there.) The map
draws the route to the passenger (the circle is where they
wait), not the road the curb search looked at beyond it.

**Pedestrians**: the AV watches where every pedestrian near its path is
walking, not only those already in its lane. Someone who will be in its path
when it gets there (stepping off the curb, crossing at a crosswalk, standing
in the road) makes it brake to stop about 3 m short of them -- a full stop if
they step out close in front, a gentle slow-down if they are further on -- and
it waits until they are out of its path. Someone who will be across before it
gets there, or who walks along the sidewalk, does not make it brake. Someone
who stays in the road for 30 s makes it ask the operator.

**Intersections**: as it comes up to an intersection the terminal says what
it sees there and what it will do, once per intersection, e.g.
`Intersection 42 m ahead: stop sign (stopping at the line); turning right.`
(or `traffic lights`, `no stop sign for us, the other roads have them`,
`no signs or lights (giving way to the right)`). At a **stop sign** it comes to
a full stop 1.5 m before the intersection, stands 2 s
(`STOP_SIGN_WAIT_SECONDS`), then goes when it is its turn. It now brakes for
the stop sign itself, starting early enough at any speed (CARLA's driving agent
brakes only gently and used to roll through it from 35 mph); if it still gets
over the line, it stops up to 3 m in (`STOP_SIGN_LATE_STOP_METERS`) and says
so (`Could not stop at the stop sign in time`). A traffic light near the
intersection but for another road no longer hides the AV's own stop sign. If
the AV stops at an intersection with nothing coming, note the reason in the
mode label (`AV mode - <reason>`) and send the console log: it shows what the AV
saw and what it waited for.

For even more traffic, raise the numbers in the scene's `"traffic"` line
(Town10 has about 150 spawn points for cars).

The terminal reports how much traffic was spawned ("Background traffic: 60
of 60 cars, 40 of 40 pedestrians"). Background cars are ordinary cars and vans
(no trucks, buses or emergency vehicles) driven by CARLA's Traffic Manager:
they obey every light and sign, keep their lane and give the AV its turn at
intersections. AUTOSIM keeps them moving like drivers would, and complete:

* **Lock-step with CARLA** (`CARLA_SYNCHRONOUS_MODE = True`): AUTOSIM now
  steps the CARLA world itself, once per frame, the way CARLA's own
  `generate_traffic.py` does. CARLA's documentation says the Traffic Manager
  is made for this mode and is unreliable without it (cars brake late and
  bump into each other), and that pedestrians only walk while the client
  steps the world. The step is matched to the measured frame rate, so the
  simulation still runs in real time; on a slow computer (under 10 fps) it
  runs in slow motion rather than in big jumps, and the terminal says so.
  `CARLA_SYNCHRONOUS_MODE = False` brings back the old free-running mode.
  If AUTOSIM is closed hard, CARLA may stay in lock-step and look frozen:
  start AUTOSIM again (or the scene editor), or restart CARLA.
* A car waiting for a red light, in a queue, for a pedestrian, for cross
  traffic or for the AV's turn is left alone -- queued cars never change
  lanes or get moved.
* **A car that crashed or stands for good** (no visible reason for 20 s, or
  8 s after a collision): the cars behind it go around it, one at a time,
  like around a scenario obstacle (`NPC_GO_AROUND_STUCK_CARS`), so one
  crashed car no longer blocks a lane forever. If it is tangled up with
  another car, the two may drive through each other for up to 8 s to get
  apart (never through the AV, nor with a pedestrian in front).
* **Collisions between background cars** are reported in the terminal, e.g.
  `Background traffic: a car collided with a car 85 m from the AV`
  (`NPC_COLLISION_SENSORS`). With lock-step there should be next to none.
* Cars are added or moved only where no traffic is coming up within 30 m
  (`NPC_SPAWN_CLEAR_METERS`), so they never appear right in front of a moving
  car.
* A car standing for 20 s for no such reason (e.g. a Traffic Manager deadlock)
  is re-planned, then changes lanes if one is free. Only if it is still stuck
  and out of the cameras' sight (120 m away with a building in between, or
  250 m away) is it moved to a free spot that is out of sight too. Cars are
  never removed or moved where the operator could see it happen.
* Scenario obstacles (cones, barriers, debris, a parked truck): CARLA's cars
  do not see props and never drive around anything. AUTOSIM steers them past
  an obstacle that leaves room in their lane, changes lanes when one is free,
  or lets them wait behind it and go around through the next lane (the
  oncoming one too) once it is clear, one car at a time -- no gridlock behind
  a closed lane. A cone at the curb does not stop them at all.
* Idle pedestrians walk on; a car or pedestrian that CARLA removes (e.g. it
  fell through the map) or a pedestrian knocked down is reported and replaced
  out of sight. CARLA's
  Traffic Manager normally *deletes* any of its cars that stands still for
  90 s; AUTOSIM's background cars are exempt (role "hero").

The terminal says when a car goes around an obstacle, is moved, or stands
still in sight with no visible reason. Scenes without a `"traffic"` entry get
everyday traffic (`DEFAULT_TRAFFIC_VEHICLES` / `DEFAULT_TRAFFIC_WALKERS`;
`"traffic": {"vehicles": 0, "walkers": 0}` turns it off). The map's own parked
cars that stand in a driving lane are removed for the scenario; those at the
curb stay, and the AV's checks see them. Settings: `NPC_*` in
`autosim/settings.py`.

## Writing your own experiment

| You want to...                               | Read                                           |
|----------------------------------------------|------------------------------------------------|
| define scenarios (CSV columns, defaults)      | [docs/SCENARIOS.md](docs/SCENARIOS.md)         |
| place objects in the world (scene files)      | [docs/SCENES.md](docs/SCENES.md)               |
| add custom task behaviour in Python           | [docs/TASK_SCRIPTS.md](docs/TASK_SCRIPTS.md)   |
| change buttons, panels, colors, defaults      | [docs/CUSTOMIZING.md](docs/CUSTOMIZING.md)     |
| understand the data files                     | [docs/DATA.md](docs/DATA.md)                   |
| understand how the code fits together         | [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)   |

The `scenarios/` folder has a working example of each piece:
`example_battery.csv` (13 scenarios covering the task types below),
`scenes/*.json`, `scripts/*.py` and `audio/`.

### Example task types included

| Scenario                  | What happens                                                               |
|---------------------------|----------------------------------------------------------------------------|
| `construction_closed/open`| Construction ahead; the AV asks whether the road is closed (go / no-go)     |
| `police_blockage`         | Police cars block the road; drive through, detour or wait                  |
| `blocked_lane`            | Parked van; "Is the left lane open?" (lane change)                          |
| `debris_unclear`          | Unclear object on the road; continue, go around or wait                     |
| `pedestrian_gap`          | Pedestrians cross with 3 s / 6 s gaps; operator says when it is clear      |
| `software_fault`          | Software fault mid-drive; pull over, then restart                           |
| `low_battery`, `low_tire` | Maintenance alerts; fleet services                                          |
| `passenger_discomfort`    | Passenger asks to talk ("I feel carsick")                                    |
| `weather_sensors`         | Storm, degraded sensors; continue or pull over                              |
| `lane_markings`           | Night, unreadable markings; "How many lanes?"                               |
| `angry_bystander`         | Upset pedestrian next to the stopped car                                    |

## Project layout

```
autosim/                 the program
  experiment.py          command line, scenario order, main loop    (start here)
  settings.py            every default value, grouped and commented
  scenario.py, scene.py  reading scenario CSV and scene JSON files
  session.py             runs one scenario (alerts, decisions, logging)
  tasks.py               question tasks and the task-script API
  interface.py           the operator window (pygame)
  actions.py             all buttons and dialogs (add yours here)
  link.py                simulated video/input delay and frame rate
  simulation.py          the simulator interface ...
  simulation_carla.py    ... implemented with CARLA
  datalog.py, audio.py, messages.py, distributions.py
scenarios/               example battery, scenes, task scripts, audio
tools/scene_editor.py    click-to-place scene editor (needs CARLA)
tests/                   tests of the file formats and timing logic (pytest)
docs/                    documentation
```

## Tests

```bash
pip install pytest
python -m pytest
```

The tests cover the parts that do not need the simulator: reading
scenario files, distributions, scenario order, and the simulated video and
input delays.

## Status and limitations

AUTOSIM is under active development. Known limitations:

* The autonomous driving uses CARLA's `BasicAgent`. It follows the route,
  stops for vehicles and red lights, and AUTOSIM adds stop signs, right of
  way at intersections, and stops for props and for pedestrians in or walking
  into its path. It is not a production-grade
  planner.
* Hazard lights use CARLA's left and right blinker lights.
* "Talk to passenger / externally" is a toggle (click to start, click again
  to stop) with scripted replies (text and/or pre-recorded audio). There is
  no live voice link.

## License

MIT. See [LICENSE](LICENSE). `autosim/third_party/carla_agents` contains
CARLA's MIT-licensed navigation agents (see its README).
