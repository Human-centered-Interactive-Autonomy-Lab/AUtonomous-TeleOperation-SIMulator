"""
settings.py -- every tunable default in AUTOSIM, in one place.

How to use this file
--------------------
* Change a value here and it takes effect everywhere.
* Values that a researcher typically changes per session (scenario file,
  wait times, video delay, ...) can ALSO be overridden from the command line
  (see ``python -m autosim --help``); the values below are then only the
  defaults shown by ``--help``.
* Values that change per scenario (battery %, weather, ...) can be
  overridden by columns in the scenario CSV file (see docs/SCENARIOS.md).
  The values below are used when a column is missing or a cell is blank.
* Anywhere a *distribution* is expected you may write a fixed number
  (``31.0``) or a distribution spec string such as ``"uniform:30,34"``.
  See autosim/distributions.py for the full syntax.

Sections
--------
  0. QUICK SETTINGS: remote-driving delay and frame rate  <-- start here
  1. CARLA connection
  2. Files and folders
  3. Experiment flow (order, count, waiting time)
  4. Simulated communication link (video delay, input delay, frame rate)
  5. Default vehicle status shown to the operator
  6. Environment presets (sun, weather, lights)
  7. Ego vehicle and autonomous driving
  8. Manual control (operator teleoperation)
  9. Cameras
 10. Operator interface: window, layout, colors, fonts, timing
 11. Audio
"""

from typing import Dict, List, Tuple

# =============================================================================
# 0. QUICK SETTINGS: REMOTE-DRIVING DELAY AND FRAME RATE
# =============================================================================
# In real remote driving nothing is immediate: commands take time to reach
# the car, and its video takes time to reach the operator, at a limited
# frame rate.  Change these three numbers to set that for every scenario.
#
#   press a button --INPUT_DELAY--> the car reacts --VIDEO_DELAY--> you see it
#
# So the time from pressing a button to seeing the result on screen is
# INPUT_DELAY_SECONDS + VIDEO_DELAY_SECONDS.  0 / 0 / 20 = an ideal link.
# (Random delays, frame-rate jitter and per-scenario values: section 4.)

INPUT_DELAY_SECONDS: float = 0.0    # button press -> the car carries it out
VIDEO_DELAY_SECONDS: float = 0.0    # the car's cameras -> the operator's screen
VIDEO_FPS: float = 20.0             # camera frames per second on the operator's screen (at most 30)

# The speed, driving mode, map and route progress shown to the operator come
# over the same link as the video, so they are delayed and updated like it.
# False shows them without delay (only the cameras are delayed).
TELEMETRY_FOLLOWS_VIDEO: bool = True


# =============================================================================
# 1. CARLA CONNECTION
# =============================================================================

CARLA_HOST: str = "127.0.0.1"          # machine running the CARLA server
CARLA_PORT: int = 2000                 # CARLA's default RPC port
CARLA_TIMEOUT_SECONDS: float = 30.0    # give up on a server call after this

# Lock-step (CARLA's "synchronous mode") while a scenario runs: AUTOSIM advances
# the world one step per frame, and CARLA's Traffic Manager plans every
# background car for every step.  CARLA's documentation: the Traffic Manager "is
# designed to work in synchronous mode ... Using TM in asynchronous mode can lead
# to unexpected and undesirable results" -- background cars braking too late,
# bumping into each other and the queues that follow.  Lock-step also keeps the
# background pedestrians walking (CARLA moves them only when a client steps or
# waits for the world).  The step follows the measured frame time, so simulated
# time keeps pace with real time; a server slower than CARLA_STEP_MAX_SECONDS
# per frame runs in slight slow motion instead of jerky steps.  If the server
# stops answering steps, AUTOSIM goes back to the free-running mode by itself.
# False: the free-running (asynchronous) mode of earlier versions.
CARLA_SYNCHRONOUS_MODE: bool = True
CARLA_STEP_MIN_SECONDS: float = 1.0 / 30.0
CARLA_STEP_MAX_SECONDS: float = 0.1

# Path to the CARLA "PythonAPI/carla" folder that contains the ``agents``
# package (BasicAgent, route planner).  Leave empty to use the CARLA_ROOT
# environment variable or the copy bundled in autosim/third_party.
CARLA_AGENTS_PATH: str = ""


# =============================================================================
# 2. FILES AND FOLDERS
# =============================================================================

# Scenario battery used when --scenarios is not given (relative to the
# current working directory or to the repository root).
DEFAULT_SCENARIO_FILE: str = "scenarios/example_battery.csv"

# Folder where session data (event log, scenario summary) is written.
DEFAULT_OUTPUT_FOLDER: str = "data"
# Everything printed to the console is also saved to logs/console_<date>_<time>.txt
# (in the repository folder), newest CONSOLE_LOG_KEEP files kept: send it along when
# reporting what the AV did.
SAVE_CONSOLE_LOG: bool = True
CONSOLE_LOG_FOLDER: str = "logs"
CONSOLE_LOG_KEEP: int = 30

# Participant identifier used in output folder names when none is given.
DEFAULT_PARTICIPANT_ID: str = "P000"


# =============================================================================
# 3. EXPERIMENT FLOW
# =============================================================================

# "in_order"  -> rows in file order
# "random"    -> shuffled (see DEFAULT_WITH_REPLACEMENT)
DEFAULT_SCENARIO_ORDER: str = "in_order"

# Only used when the order is "random".  False = each scenario at most once
# per pass through the file; True = every pick is independent.
DEFAULT_WITH_REPLACEMENT: bool = False

# Number of scenarios to run.  0 = run every row once.  A number larger than
# the number of rows loops through the file again.
DEFAULT_SCENARIO_COUNT: int = 0

# Waiting time between the end of one scenario ("End supervision") and the
# start of the next.  Kinds: deterministic, uniform, normal, exponential,
# clipped_exponential.  For uniform, SPREAD is the half-width; for normal,
# SPREAD is the standard deviation.  MIN/MAX are used by clipped_exponential
# (and clip every other kind as well).
DEFAULT_WAIT_SECONDS: float = 5.0
DEFAULT_WAIT_DISTRIBUTION: str = "deterministic"
DEFAULT_WAIT_SPREAD_SECONDS: float = 0.0
DEFAULT_WAIT_MIN_SECONDS: float = 0.0
DEFAULT_WAIT_MAX_SECONDS: float = 600.0



# =============================================================================
# 4. SIMULATED COMMUNICATION LINK
# =============================================================================
# The operator sees the world through a (simulated) network link.  The usual
# values are the QUICK SETTINGS at the top of this file.  Here: random delays
# (a distribution and its spread, drawn for every frame / every command, with
# the same kinds as the waiting time above) and frame-rate jitter.  The
# command line (--input-delay, --video-delay, --video-fps, ...) and the
# scenario columns video_delay / input_delay override these.

DEFAULT_VIDEO_DELAY_SECONDS: float = VIDEO_DELAY_SECONDS
DEFAULT_VIDEO_DELAY_DISTRIBUTION: str = "deterministic"
DEFAULT_VIDEO_DELAY_SPREAD_SECONDS: float = 0.0

DEFAULT_INPUT_DELAY_SECONDS: float = INPUT_DELAY_SECONDS
DEFAULT_INPUT_DELAY_DISTRIBUTION: str = "deterministic"
DEFAULT_INPUT_DELAY_SPREAD_SECONDS: float = 0.0

# The emergency stop is delayed like every other command (realistic).  Set to
# True to let it bypass the simulated input delay.
EMERGENCY_STOP_IGNORES_INPUT_DELAY: bool = False

# Frames per second delivered to the operator, and the standard deviation of
# the frame rate (frames per second) to simulate an unsteady stream.
DEFAULT_VIDEO_FPS: float = VIDEO_FPS
DEFAULT_VIDEO_FPS_VARIABILITY: float = 0.0

# Camera image resolution as a fraction of the on-screen panel size.
# 1.0 = sharp; 0.5 = half resolution (looks blurry when scaled up).
DEFAULT_VIDEO_RESOLUTION_SCALE: float = 1.0


# =============================================================================
# 5. DEFAULT VEHICLE STATUS SHOWN TO THE OPERATOR
# =============================================================================
# Used for every value a scenario does not set.  Numbers may be fixed values
# or distribution specs; strings are shown as-is.  Typical EV values were
# chosen (tire pressures per the lab notes; temperatures from common EV
# operating ranges).  The column name in the scenario CSV is the key.

DEFAULT_VEHICLE_STATUS: Dict[str, object] = {
    # --- powertrain ---------------------------------------------------------
    "battery_percent":        "uniform:40,95",
    "battery_temp_f":         "uniform:70,95",
    "motor_temp_f":           "uniform:120,170",
    "efficiency_percent":     "uniform:80,95",
    # --- tires (psi): front-left, front-right, rear-left, rear-right ----------
    "tire_fl_psi":            "uniform:30,34",
    "tire_fr_psi":            "uniform:30,34",
    "tire_rl_psi":            "uniform:30,34",
    "tire_rr_psi":            "uniform:30,34",
    # --- climate ------------------------------------------------------------
    "cabin_temp_f":           "uniform:68,74",
    "outdoor_temp_f":         "uniform:40,80",
    # --- body ---------------------------------------------------------------
    "windows":                "All up",
    "seatbelts":              "All fastened",
    "passengers":             "1",
    # --- subsystems and sensors ---------------------------------------------
    "software_status":        "Good",
    "detection_status":       "Good",
    "route_planner_status":   "Good",
    "control_module_status":  "Good",
    "camera_front_status":    "Good",
    "camera_rear_status":     "Good",
    "camera_left_status":     "Good",
    "camera_right_status":    "Good",
    "lidar_status":           "Good",
    "radar_status":           "Good",
    "gps_status":             "Good",
    "connection_status":      "Good",
}

# Values outside these ranges are highlighted in the Status panel.
# (minimum, maximum); None means "no limit on that side".
STATUS_NORMAL_RANGES: Dict[str, Tuple[object, object]] = {
    "battery_percent": (20, None),
    "battery_temp_f":  (None, 110),
    "motor_temp_f":    (None, 190),
    "tire_fl_psi":     (29, 36),
    "tire_fr_psi":     (29, 36),
    "tire_rl_psi":     (29, 36),
    "tire_rr_psi":     (29, 36),
}

# Status strings treated as "fine".  Anything else is highlighted.
STATUS_GOOD_WORDS: List[str] = ["good", "ok", "normal", "online", "all up", "all fastened"]


# =============================================================================
# 6. ENVIRONMENT PRESETS
# =============================================================================
# Names used in the scenario CSV columns ``time_of_day``, ``weather`` and
# ``lights``.  Add a preset here and it can be used immediately.

DEFAULT_TIME_OF_DAY: str = "day"
DEFAULT_WEATHER: str = "clear"
DEFAULT_LIGHTS: str = "auto"      # "auto" = street lights on only at night

# Sun position: (altitude in degrees, azimuth in degrees).
SUN_PRESETS: Dict[str, Tuple[float, float]] = {
    "day":    (45.0, 0.0),
    "sunset": (2.0, 270.0),
    "night":  (-90.0, 0.0),
}

# Weather: any subset of carla.WeatherParameters attribute names.
WEATHER_PRESETS: Dict[str, Dict[str, float]] = {
    "clear":     {"cloudiness": 10, "precipitation": 0, "precipitation_deposits": 0,
                  "wind_intensity": 5, "fog_density": 0, "wetness": 0},
    "overcast":  {"cloudiness": 80, "precipitation": 0, "precipitation_deposits": 0,
                  "wind_intensity": 50, "fog_density": 2, "wetness": 10},
    "rain":      {"cloudiness": 100, "precipitation": 80, "precipitation_deposits": 90,
                  "wind_intensity": 100, "fog_density": 7, "wetness": 100},
    "storm":     {"cloudiness": 100, "precipitation": 100, "precipitation_deposits": 100,
                  "wind_intensity": 100, "fog_density": 20, "wetness": 100},
    "heavy_fog": {"cloudiness": 90, "precipitation": 0, "precipitation_deposits": 0,
                  "wind_intensity": 0, "fog_density": 100, "fog_distance": 10,
                  "fog_falloff": 0.7, "wetness": 0},
    "dust_storm": {"cloudiness": 10, "precipitation": 0, "wind_intensity": 5,
                   "fog_density": 0, "wetness": 0, "dust_storm": 100},
}

# Street-light presets: (lights on?, intensity in lumens or None for default).
LIGHT_PRESETS: Dict[str, Tuple[bool, object]] = {
    "off":  (False, None),
    "low":  (True, 20000),
    "high": (True, 100000),
}


# =============================================================================
# 7. EGO VEHICLE AND AUTONOMOUS DRIVING
# =============================================================================

DEFAULT_EGO_BLUEPRINT: str = "vehicle.tesla.model3"
EGO_ROLE_NAME: str = "hero"

# Cruising speed of the automated vehicle.
AUTONOMOUS_TARGET_SPEED_MPH: float = 20.0

# Default route length when a scene gives neither destination nor length.
DEFAULT_ROUTE_LENGTH_METERS: float = 400.0

# Stop for static props (cones, barriers, boxes) in the ego lane that are
# closer than this.  CARLA's BasicAgent only stops for vehicles by itself.
OBSTACLE_DETECTION_DISTANCE_METERS: float = 12.0
OBSTACLE_LANE_HALF_WIDTH_METERS: float = 1.6

# Pedestrians (AV mode): one in the car's path ahead -- or walking into it, who would be
# there when the car gets there -- makes it brake to stop short of them (as hard as it
# must: a person stepping out close in front gets a full stop) until they are across.
PEDESTRIAN_LOOKAHEAD_SECONDS: float = 4.0     # how far ahead in time a crossing is foreseen
PEDESTRIAN_CLEARANCE_METERS: float = 0.8      # room kept beside the car's sides
PEDESTRIAN_TIME_MARGIN_SECONDS: float = 1.0   # before they step in / after they are across
PEDESTRIAN_STOP_SHORT_METERS: float = 3.0     # stop this far from them
AV_FULL_BRAKE_DECEL_MPS2: float = 6.0         # a firm stop (CARLA's cars manage ~8 at full brake)

# Reroute: the operator clicks points on the map (one is enough); the route goes through
# them, in order, by the shortest roads, to where the trip ends (shown first; Go uses it).
REROUTE_MAX_POINTS: int = 8
REROUTE_TURN_AROUND_SAVES_METERS: float = 150.0   # a stopped car turns around for a point behind it
                                                  # if that is this much shorter than going on
REROUTE_SNAP_PIXELS: int = 14                     # a click this close to a road is on it
REROUTE_REPLAN_SECONDS: float = 2.0               # the shown route is planned again from the car this often

# When the operator tells a stopped AV to continue, obstacles within this
# distance ahead count as "checked by the operator" and are no longer avoided.
RESUME_CLEARS_OBSTACLES_WITHIN_METERS: float = 30.0

# A detour (reroute) is only taken if no placed obstacle lies on its first
# stretch; otherwise the other turn, then straight on, is tried.
DETOUR_CHECK_METERS: float = 80.0

# Traffic rules in AV mode.  CARLA's BasicAgent stops at red lights and for
# vehicles directly ahead; AUTOSIM adds the rest.  Each can be switched off,
# e.g. for a study in which the AV breaks a rule on purpose.
OBEY_SPEED_LIMITS: bool = True             # never faster than the road's limit
OBEY_STOP_SIGNS: bool = True               # full stop at the line, then wait
YIELD_AT_INTERSECTIONS: bool = True        # right of way at intersections (who goes first)

STOP_SIGN_WAIT_SECONDS: float = 2.0        # standing still at the stop line before going on
STOP_SIGN_DECELERATION_MPS2: float = 2.0   # gentle approach to the stop line
STOP_LINE_SETBACK_METERS: float = 1.5      # stop this far before the intersection begins
STOP_SIGN_LATE_STOP_METERS: float = 3.0    # over the line before standing still: stop up to this far in
INTERSECTION_LOOKAHEAD_METERS: float = 35.0
CURVE_LATERAL_ACCEL_MPS2: float = 2.0    # turns / bends: at most this sideways (a 90-degree city turn ~9 mph)
CURVE_DECEL_MPS2: float = 1.5           # slow down for a bend this gently
INTERSECTION_APPROACH_SPEED_MPH: float = 12.0   # into intersections without lights
YIELD_GAP_SECONDS: float = 2.0             # time to spare between us and another car where our paths cross
YIELD_WATCH_METERS: float = 90.0           # look this far up the other roads (fast cross traffic)
RIGHT_ON_RED: bool = True                  # after a full stop, turn right on red when the way is clear
WAVE_THROUGH_SECONDS: float = 4.0          # a car whose turn it is but that does not go: then go
YIELD_MAX_WAIT_SECONDS: float = 15.0       # then stop and ask the operator (Resume AV crosses)

# Lane changes (pulling over, passing, operator requests) are made only when
# safe: the gap in the other lane is free and the car is not in, or within
# this distance of, an intersection (it keeps its lane through intersections).
LANE_CHANGE_CLEAR_OF_INTERSECTION_METERS: float = 15.0
# ... and not until the car is this far out of one (it settles in the lane it
# turned into first), unless the turn just ahead needs another lane right away.
LANE_CHANGE_CLEAR_AFTER_INTERSECTION_METERS: float = 10.0
LANE_CHANGE_GAP_AHEAD_METERS: float = 8.0      # plus 1 m per m/s of our speed
LANE_CHANGE_GAP_BEHIND_METERS: float = 10.0    # at least; more for faster cars closing in
LANE_CHANGE_TIME_GAP_SECONDS: float = 3.0      # time a car behind needs to catch up

# The AV stays in the lane it is in.  It changes lanes only to get around
# something blocking its lane (a stopped car, a parked car, an obstacle: into
# the free lane going its way, left or right), when a turn ahead cannot be made
# from its lane, or to reach the curb when pulling over -- never in or near an
# intersection (above).  After going around something it stays in the new lane.
# Behind a stopped car (not a queue at a light) for OVERTAKE_AFTER_SECONDS: pass it.
KEEP_RIGHT: bool = False                 # True: always move back to the rightmost lane (old behaviour)
OVERTAKE_STOPPED_VEHICLES: bool = True
OVERTAKE_AFTER_SECONDS: float = 3.0
TURN_LANE_WAIT_SECONDS: float = 15.0     # cannot get into a turn's lane: take this lane's way instead
# Following traffic (AV mode): smooth, like a careful driver -- no brake-and-go.
FOLLOW_TIME_GAP_SECONDS: float = 1.6     # time gap to the car ahead
FOLLOW_MIN_GAP_METERS: float = 3.0       # bumper to bumper when stopped behind it
FOLLOW_PASS_GAP_METERS: float = 8.0      # ... behind a parked / broken-down car (room to pass)
FOLLOW_COMFORT_DECEL_MPS2: float = 2.0   # slow down for it no harder than this

# Pulling over (Pull Over, and at the end of the route): the AV drives on in its
# lane, by all the rules, until the nearest stretch of curb where it fits -- not in
# or next to an intersection, not taken by a parked car, obstacle or person -- then
# steers itself in: forward into a long enough gap, or a parallel park (reversing)
# into a single space between parked cars.  It never stops in the street to wait.
CURB_SPOT_SEARCH_METERS: float = 150.0         # look this far ahead for a free spot (again as it drives)
CURB_SPOT_MARGIN_METERS: float = 2.0           # (operator lane changes: room kept to a standing car)
CURB_SPOT_MAX_BEND_DEG: float = 10.0           # no parking on a bend sharper than this
CURB_SEARCH_SPEED_MPH: float = 12.0           # driving on in the lane, looking for a free spot
CURB_CLEAR_BEFORE_INTERSECTION_METERS: float = 10.0   # no stopping this close before one (~30 ft)
CURB_CLEAR_AFTER_INTERSECTION_METERS: float = 6.0     # ... or after one (~20 ft)
PARALLEL_PARKING: bool = True                  # back into single spaces between parked cars
PARK_MAX_WHEEL_ANGLE_DEG: float = 35.0         # steering lock used while parking (like a real car)
PARKING_MAX_SECONDS: float = 45.0              # straightening up in the spot: at most this long ...
PARKING_MAX_MOVES: int = 8                     # ... and this many forward / back moves
PULL_OVER_DECEL_MPS2: float = 3.0              # slowing down for the spot (while moving over)
PULL_OVER_FIRM_DECEL_MPS2: float = 4.5         # ... braking harder to still make a spot already chosen
PULL_IN_SPEED_MPH: float = 10.0               # steering into a free stretch starts at up to this speed
# ... or faster, steering gently toward the curb while still braking (like a
# driver) -- the car heads for the curb at once; this much sideways acceleration
# at most where the S-bend is sharpest.
PULL_IN_LATERAL_ACCEL_MPS2: float = 1.5
# Pull Over pressed by the operator: a quick, emergency pull-over.  Hazard lights on
# at once; it brakes firmly and steers for the curb together, into the first free
# spot it can reach (a stretch it drives straight into, or a single space between
# parked cars that it backs into -- it never stops in a traffic lane).  Stopping at
# a trip's end (pickup, drop-off) stays careful: it stops beside a particular person.
# (The hazard lights Pull Over switches on go off again once the car is back in its
# lane after Resume; ones the operator switched on stay on.)
QUICK_PULL_OVER: bool = True
QUICK_PULL_OVER_DECEL_MPS2: float = 4.5         # braking from the press (a firm stop, not a slam)
QUICK_PULL_IN_SPEED_MPH: float = 15.0           # steering into a free stretch starts at up to this speed
QUICK_PULL_IN_LATERAL_ACCEL_MPS2: float = 2.5   # sideways, where the S toward the curb is sharpest
QUICK_PULL_IN_STOP_DECEL_MPS2: float = 3.0      # the last metres into the spot
QUICK_REVERSE_SPEED_MPS: float = 1.0            # backing into a single space
PULL_OVER_FOLLOW_GAP_METERS: float = 10.0      # looking for a spot: stop this far behind standing traffic
CLEAR_LEFTOVER_ACTORS_AT_START: bool = True    # remove cars / people / sensors left by killed runs
REPLACE_MAP_PARKED_CARS: bool = False         # map parked cars -> spawned parked vehicles (experimental)
REMOVE_PARKED_CARS_IN_DRIVING_LANES: bool = True   # map parked cars standing in a lane are removed
START_CLEARANCE_METERS: float = 3.0           # the AV starts at least this far from a parked car

# Background traffic (CARLA's Traffic Manager and walker AI).
DEFAULT_TRAFFIC_VEHICLES: int = 20           # scenes without a "traffic" entry get this much
DEFAULT_TRAFFIC_WALKERS: int = 15
NPC_FOLLOW_DISTANCE_METERS: float = 4.0       # gap background cars keep to the car ahead
NPC_SPEED_BELOW_LIMIT_PERCENT: float = 20.0   # how far below the speed limit they drive
NPC_LANE_CHANGES: bool = False               # their own overtaking (could cut into the AV)
NPC_YIELD_TO_AV: bool = True                 # background cars wait at intersections when it is the AV's turn
NPC_YIELD_MAX_SECONDS: float = 20.0          # never held longer than this
# A background car standing still this long for no reason a driver would wait
# for (a red light, its place in a queue, the AV's turn, cross traffic passing)
# is helped on: the Traffic Manager re-plans it, it changes lanes if one is
# free; still stuck and out of the cameras' sight, it is moved elsewhere.
# Cars waiting in a queue are never moved or made to change lanes.
NPC_STUCK_SECONDS: float = 20.0
# A car is out of the cameras' sight when it is this far from the AV and a
# building (or the ground) stands between them -- or NPC_OUT_OF_SIGHT_METERS
# away.  Stuck cars are only moved, and lost cars only replaced, out of sight.
NPC_RELOCATE_MIN_DISTANCE_METERS: float = 120.0
NPC_OUT_OF_SIGHT_METERS: float = 250.0
NPC_PEDESTRIAN_IDLE_SECONDS: float = 10.0        # then a background pedestrian walks somewhere new
# A background car standing still NPC_STUCK_SECONDS for no reason (after a
# bump, or two cars waiting for each other) is treated like a broken-down car:
# the cars behind it change lanes or drive around it (as around a scene
# obstacle) instead of queuing behind it for good.  If its own way is clear, it
# is first let go of the cars right around it for a few seconds so it can drive
# off (the Traffic Manager can stay locked on a car it touched).
NPC_GO_AROUND_STUCK_CARS: bool = True
# Background cars (and the cars and pedestrians they hit) are reported in the
# console when they collide; tools/carla_selftest.py counts them.
NPC_COLLISION_SENSORS: bool = True
# Cars added or moved during a scenario go only where no vehicle is this close
# (none can run into a car that appears standing in its lane).
NPC_SPAWN_CLEAR_METERS: float = 30.0
# Scene obstacles (cones, barriers, debris, a parked truck): CARLA's background
# cars never drive around anything.  AUTOSIM steers them past an obstacle that
# leaves room in their lane, changes lanes when one is free, or -- like a
# driver at a double-parked truck -- waits behind it and goes around through
# the next lane (also the oncoming one) once it is clear well past it.
NPC_GO_AROUND_OBSTACLES: bool = True
NPC_OBSTACLE_CLEARANCE_METERS: float = 0.5     # room kept to an obstacle when driving past it
NPC_GO_AROUND_SPEED_KMH: float = 15.0
NPC_GO_AROUND_WAIT_SECONDS: float = 3.0        # stopped behind it this long first (looking)
NPC_GO_AROUND_CLEAR_METERS: float = 60.0       # the lane used must be free this far past the obstacle

# Held in AV mode by a stopped vehicle or a pedestrian ahead for this long: the
# AV stops and asks the operator for help.  Red lights and queues (the car
# ahead is itself waiting at a light or behind another car) are waited out.
AV_BLOCKED_ASK_SECONDS: float = 30.0
AV_QUEUE_ASK_SECONDS: float = 90.0     # queued in traffic that does not move: then ask too

# Controlled ("soft") stop used by task logic, and the emergency stop.
SOFT_STOP_BRAKE: float = 0.5
EMERGENCY_STOP_BRAKE: float = 1.0

# Pull over: the speed for the last metres into the spot, and the gap left to the
# curb (about a foot, like a driver parking at the curb).
PULL_OVER_SPEED_MPH: float = 6.0
PULL_OVER_EDGE_MARGIN_METERS: float = 0.3    # pulled over: gap kept to the curb (road edge)

# End of the route: start pulling over this far before the end (but only
# after the last junction), so the car reaches the curb of the rightmost lane
# and stops there.  Routes are extended so that their last stretch is at
# least this far clear of junctions, leaving room to slow down and pull over.
ROUTE_END_PULL_OVER_START_METERS: float = 40.0
ROUTE_END_CLEAR_OF_JUNCTION_METERS: float = 20.0
ROUTE_END_MAX_EXTENSION_METERS: float = 60.0
ROUTE_END_SPOT_WINDOW_METERS: float = 30.0   # the route-end curb spot: from this far before the end
TRIP_END_SPOT_WINDOW_METERS: float = 40.0    # a new trip ends at the free curb spot nearest its planned end, within this
# Routes that follow the road (a "length_m" route, a pickup or drop-off trip) never
# drive the same street twice, so they never pass their own end and come back to it:
# where going straight on would lead back onto a street already driven, the last
# junction before that takes another way.  The search looks at no more than this many
# 2 m steps of road (a fraction of a second); then it takes the longest route found.
ROUTE_SEARCH_MAX_STEPS: int = 6000
TRIP_ROOM_AFTER_END_METERS: float = 100.0    # ... and the road past a trip's end, where a curb spot is looked for
# A trip's end (where the next passenger waits) is put at a free curb spot at least
# this far past the intersection before it, where there is one: the car starts pulling
# over for it only once past that intersection, and needs room to slow down and move
# over to the curb.  (Right after an intersection it was often too close to stop at:
# the car drove past the passenger to the next free spot.)
TRIP_END_AFTER_INTERSECTION_METERS: float = 45.0
# The last stretch before a trip ends (past the last intersection before it): the AV
# gets into the curb lane and stays behind slow traffic there, like a driver about to
# stop for someone waiting at the curb (it used to be in the next lane and drive past them).
TRIP_END_CURB_LANE_METERS: float = 150.0
# Still not in the curb lane near the waiting passenger (traffic there): it slows down
# and waits with the blinker before their spot for a gap -- this long at most, then it
# takes the next free spot on and they walk over to it.
TRIP_END_MERGE_WAIT_SECONDS: float = 20.0

# At the end of the route a passenger gets out on the curb side, walks to the
# sidewalk and away, and disappears.  The route is complete once they are gone.
DROP_OFF_PASSENGER_AT_ROUTE_END: bool = True
PASSENGER_WALK_SPEED_MPS: float = 1.3
PASSENGER_HURRY_SPEED_MPS: float = 1.8   # walking to their ride where it stops (away from where they waited)
PASSENGER_MEETS_CAR_METERS: float = 10.0   # the car stops further than this from the waiting passenger: they walk to it
PASSENGER_WALK_AWAY_METERS: float = 15.0
PASSENGER_MAX_SIDEWALK_DISTANCE_METERS: float = 6.0   # farther than this: walk straight out instead
PASSENGER_DOOR_OPEN_SECONDS: float = 3.0              # cars without opening doors skip this
PASSENGER_DROPOFF_TIMEOUT_SECONDS: float = 20.0       # remove the passenger after this, wherever they are

# A scripted pedestrian (passenger, scene or task walker) that has not moved
# for this long is blocked: the passenger skips ahead on their path, others
# stop where they are instead of walking into the obstacle forever.
WALKER_STUCK_SECONDS: float = 2.0

# A passenger getting out or in who gets no closer to where they are going for
# this long (a curb, a pole, the open door) first jumps, then steps up onto
# the point, instead of walking against it.
WALKER_NO_PROGRESS_SECONDS: float = 1.5
WALKER_MAX_STEP_UP_METERS: float = 2.5   # stuck this close to where they go: a step up there; further: round it

# Time budget for a commanded lane change (seconds driving in the old lane
# first, then the maneuver).
LANE_CHANGE_SAME_LANE_SECONDS: float = 0.5
LANE_CHANGE_DURATION_SECONDS: float = 2.0

# Speed below which the vehicle is considered stopped.
STOPPED_SPEED_MPH: float = 0.5

# After a drop-off the AV picks up the next passenger: it waits a moment,
# drives on for a random distance, pulls over where a pedestrian is waiting
# beside the road, the passenger gets in, and it drives them to their
# destination, where they are dropped off and the cycle repeats.  With "Pull
# over and wait for fleet assistance after this job" on, the AV instead stays
# pulled over (hazard lights on) after the drop-off.
PICK_UP_NEXT_PASSENGER: bool = True
NEXT_PICKUP_DELAY_SECONDS: float = 5.0          # parked after the drop-off before driving on
NEXT_PICKUP_MIN_METERS: float = 150.0           # drive this far (random between min and max)
NEXT_PICKUP_MAX_METERS: float = 300.0           #   before reaching the waiting passenger
NEXT_TRIP_LENGTH_METERS: float = 400.0          # pickup to drop-off
PASSENGER_BOARDING_TIMEOUT_SECONDS: float = 15.0   # passenger is in the car after this at the latest

# Alerts shown while a passenger gets out / in, and while waiting for the fleet.
PASSENGER_DROPOFF_ALERT_TEXT: str = "Passenger is getting out"
PASSENGER_PICKUP_ALERT_TEXT: str = "Passenger is getting in"
FLEET_ASSISTANCE_ALERT_TEXT: str = "Pulled over, waiting for fleet assistance"

# Text shown in the Route panel after the route is completed, and on the way
# to the next pickup.
ROUTE_COMPLETE_NEXT_CUSTOMER_TEXT: str = "Route complete. Picking up next passenger."
ROUTE_COMPLETE_FLEET_TEXT: str = "Route complete. Waiting for fleet assistance."
ROUTE_COMPLETE_TEXT: str = "Route complete."     # PICK_UP_NEXT_PASSENGER off
ROUTE_TO_PICKUP_TEXT: str = "Driving to pick up the next passenger."


# =============================================================================
# 8. MANUAL CONTROL (TELEOPERATION)
# =============================================================================

# Manual control can only be taken below this speed.
MANUAL_CONTROL_MAX_ENTRY_SPEED_MPH: float = 5.0

# "Inching": throttle and steering limits while driving manually.
MANUAL_MAX_THROTTLE: float = 0.30
MANUAL_MAX_STEER: float = 0.50
MANUAL_COAST_BRAKE: float = 0.35       # applied when no throttle key is held
MANUAL_SPEED_LIMIT_MPH: float = 10.0   # throttle is cut above this speed


# =============================================================================
# 9. CAMERAS
# =============================================================================
# Mount pose relative to the vehicle centre (metres / degrees, CARLA axes:
# x forward, y right, z up) and horizontal field of view.  The image size is
# computed from the on-screen panel size (times the resolution scale) so the
# picture is never stretched.

CAMERA_MOUNTS: Dict[str, Dict[str, float]] = {
    "front":    {"x": 1.5,  "y": 0.0,  "z": 1.6, "pitch": -5.0, "yaw": 0.0,   "fov": 100.0},
    "left":     {"x": 0.5,  "y": -0.9, "z": 1.4, "pitch": -5.0, "yaw": -90.0, "fov": 90.0},
    "right":    {"x": 0.5,  "y": 0.9,  "z": 1.4, "pitch": -5.0, "yaw": 90.0,  "fov": 90.0},
    "rear":     {"x": -2.2, "y": 0.0,  "z": 1.4, "pitch": -8.0, "yaw": 180.0, "fov": 100.0},
    # Low "reconstructed surround view" rather than a satellite view.
    "top_down": {"x": 0.0,  "y": 0.0,  "z": 14.0, "pitch": -90.0, "yaw": 0.0, "fov": 90.0},
}

# Upper limit on camera image width (pixels) to protect GPU memory.
CAMERA_MAX_IMAGE_WIDTH: int = 1600


# =============================================================================
# 10. OPERATOR INTERFACE
# =============================================================================

WINDOW_TITLE: str = "AUTOSIM - Remote Operator Station"
DEFAULT_WINDOW_SIZE: Tuple[int, int] = (1600, 900)
GUI_FRAMES_PER_SECOND: int = 30

# --- Layout ------------------------------------------------------------------
# Panel rectangles as fractions of the window: (left, top, width, height).
# Move or resize a panel by editing its numbers.  Remove a panel by deleting
# its line.  Based on the lab's interface mockup.
PANEL_LAYOUT: Dict[str, Tuple[float, float, float, float]] = {
    "alerts":         (0.004, 0.008, 0.325, 0.215),
    "decision":       (0.004, 0.231, 0.325, 0.137),
    "speed":          (0.337, 0.008, 0.326, 0.080),
    "camera_top_down": (0.337, 0.096, 0.326, 0.272),
    "status":         (0.671, 0.008, 0.325, 0.360),
    "camera_left":    (0.004, 0.376, 0.253, 0.240),
    "camera_front":   (0.261, 0.376, 0.478, 0.240),
    "camera_right":   (0.743, 0.376, 0.253, 0.240),
    "map":            (0.004, 0.624, 0.325, 0.368),
    "camera_rear":    (0.337, 0.624, 0.326, 0.210),
    "route":          (0.337, 0.842, 0.326, 0.150),
    "actions":        (0.671, 0.624, 0.325, 0.368),
}

# Panel titles (shown in each panel's header).
PANEL_TITLES: Dict[str, str] = {
    "alerts": "Alerts",
    "decision": "Decision",
    "status": "Status",
    "map": "Map",
    "route": "Route Progress",
    "actions": "Actions",
    "camera_front": "Front",
    "camera_left": "Left",
    "camera_right": "Right",
    "camera_rear": "Rear",
    "camera_top_down": "Surround (top-down)",
}

# --- Colors (R, G, B) -------------------------------------------------------
_COMMON_COLORS: Dict[str, Tuple[int, int, int]] = {
    # Deep shades, so white text on them passes WCAG AA (4.5:1) for every operator.
    "text_on_color":     (255, 255, 255),   # on badges, red/orange/green/blue buttons and video
    "button_toggled":    (29, 78, 216),     # a switched-on drive button (Manual Control)
    "button_danger":     (185, 28, 28),
    "button_danger_hover": (153, 27, 27),
    "button_primary":    (194, 65, 12),
    "button_primary_hover": (154, 52, 18),
    "button_yes":        (21, 128, 61),
    "button_no":         (185, 28, 28),
    "accent":            (29, 78, 216),
    "switch_knob":       (255, 255, 255),
    "badge_normal":      (29, 78, 216),
    "badge_warning":     (180, 83, 9),
    "badge_critical":    (185, 28, 28),
    "badge_neutral":     (75, 85, 99),
    "banner":            (253, 224, 71),
    "banner_text":       (17, 24, 39),
    "overlay_shade":     (0, 0, 0),
}

# Color themes; pick one with THEME.  "blue" (default) follows the lab's
# mockup; "high_contrast" is dark text on white.  Every theme lets every
# operator see every button and read every label: text and controls meet the
# WCAG AA contrast levels (checked by tests/test_colors.py), and on/off states
# are also written out, not shown by color alone.
THEME: str = "blue"      # "high_contrast", "blue", "light" or "dark"

_THEMES: Dict[str, Dict[str, Tuple[int, int, int]]] = {
    "high_contrast": {
        "switch_on":         (29, 78, 216),
        "progress_fill":     (21, 128, 61),
        "severity_info":     (29, 78, 216),
        "severity_warning":  (180, 83, 9),
        "severity_critical": (185, 28, 28),
        "background":        (209, 213, 219),
        "panel":             (255, 255, 255),
        "panel_border":      (107, 114, 128),
        "panel_title":       (17, 24, 39),
        "row_hover":         (243, 244, 246),
        "dialog":            (255, 255, 255),
        "camera_placeholder": (229, 231, 235),
        "text":              (17, 24, 39),
        "text_dim":          (55, 65, 81),
        "text_warning":      (154, 52, 18),
        "text_critical":     (185, 28, 28),
        "waiting_text":      (31, 41, 55),
        "button":            (255, 255, 255),
        "button_hover":      (219, 234, 254),
        "button_border":     (55, 65, 81),
        "button_text":       (17, 24, 39),
        "button_disabled":   (229, 231, 235),
        "switch_off":        (107, 114, 128),
        "progress_back":     (229, 231, 235),
        "map_background":    (243, 244, 246),
        "map_road":          (107, 114, 128),
        "map_route":         (29, 78, 216),
        "map_ego":           (194, 65, 12),
        "map_hazard":        (185, 28, 28),
        "map_preview":       (217, 119, 6),     # Reroute: the route through the operator's points
        "toast":             (17, 24, 39),
        "toast_text":        (255, 255, 255),
    },
    "blue": {
        "switch_on":         (96, 205, 255),
        "progress_fill":     (74, 222, 128),
        "severity_info":     (125, 180, 255),
        "severity_warning":  (251, 191, 36),
        "severity_critical": (255, 150, 150),
        "background":        (22, 40, 66),
        "panel":             (40, 74, 122),
        "panel_border":      (120, 156, 204),
        "panel_title":       (255, 255, 255),
        "row_hover":         (50, 88, 140),
        "dialog":            (36, 66, 110),
        "camera_placeholder": (28, 48, 78),
        "text":              (255, 255, 255),
        "text_dim":          (210, 224, 242),
        "text_warning":      (255, 214, 102),
        "text_critical":     (255, 160, 150),
        "waiting_text":      (220, 230, 242),
        "button":            (28, 54, 92),
        "button_hover":      (44, 80, 130),
        "button_border":     (170, 196, 230),
        "button_text":       (255, 255, 255),
        "button_disabled":   (52, 78, 112),
        "switch_off":        (150, 170, 196),
        "progress_back":     (26, 48, 80),
        "map_background":    (28, 48, 78),
        "map_road":          (140, 164, 196),
        "map_route":         (96, 205, 255),
        "map_ego":           (250, 204, 21),
        "map_hazard":        (255, 140, 130),
        "map_preview":       (255, 170, 60),
        "toast":             (20, 36, 60),
        "toast_text":        (255, 214, 102),
    },
    "light": {
        "switch_on":         (29, 78, 216),
        "progress_fill":     (21, 128, 61),
        "severity_info":     (29, 78, 216),
        "severity_warning":  (180, 83, 9),
        "severity_critical": (185, 28, 28),
        "background":        (226, 232, 240),
        "panel":             (255, 255, 255),
        "panel_border":      (148, 163, 184),
        "panel_title":       (15, 23, 42),
        "row_hover":         (241, 245, 249),
        "dialog":            (255, 255, 255),
        "camera_placeholder": (203, 213, 225),
        "text":              (15, 23, 42),
        "text_dim":          (71, 85, 105),
        "text_warning":      (154, 52, 18),
        "text_critical":     (185, 28, 28),
        "waiting_text":      (51, 65, 85),
        "button":            (241, 245, 249),
        "button_hover":      (219, 234, 254),
        "button_border":     (100, 116, 139),
        "button_text":       (15, 23, 42),
        "button_disabled":   (226, 232, 240),
        "switch_off":        (100, 116, 139),
        "progress_back":     (226, 232, 240),
        "map_background":    (241, 245, 249),
        "map_road":          (100, 116, 139),
        "map_route":         (29, 78, 216),
        "map_ego":           (194, 65, 12),
        "map_hazard":        (185, 28, 28),
        "map_preview":       (217, 119, 6),     # Reroute: the route through the operator's points
        "toast":             (15, 23, 42),
        "toast_text":        (255, 255, 255),
    },
    "dark": {
        "switch_on":         (96, 205, 255),
        "progress_fill":     (74, 222, 128),
        "severity_info":     (125, 180, 255),
        "severity_warning":  (251, 191, 36),
        "severity_critical": (252, 129, 129),
        "background":        (14, 17, 23),
        "panel":             (27, 32, 42),
        "panel_border":      (100, 112, 132),
        "panel_title":       (241, 245, 249),
        "row_hover":         (38, 45, 58),
        "dialog":            (32, 38, 50),
        "camera_placeholder": (22, 26, 34),
        "text":              (241, 245, 249),
        "text_dim":          (180, 190, 205),
        "text_warning":      (250, 190, 70),
        "text_critical":     (252, 150, 150),
        "waiting_text":      (200, 210, 225),
        "button":            (40, 47, 61),
        "button_hover":      (58, 68, 88),
        "button_border":     (148, 160, 178),
        "button_text":       (241, 245, 249),
        "button_disabled":   (40, 46, 58),
        "switch_off":        (120, 132, 150),
        "progress_back":     (51, 60, 77),
        "map_background":    (19, 24, 32),
        "map_road":          (110, 122, 142),
        "map_route":         (96, 205, 255),
        "map_ego":           (250, 204, 21),
        "map_hazard":        (252, 140, 140),
        "map_preview":       (251, 191, 36),
        "toast":             (32, 38, 50),
        "toast_text":        (250, 190, 70),
    },
}
COLORS: Dict[str, Tuple[int, int, int]] = dict(_COMMON_COLORS, **_THEMES[THEME])

# --- Fonts (as a fraction of window height, so text scales) -----------------
# The first installed family is used (Segoe UI on Windows); pygame's built-in
# font if none is installed.
FONT_FAMILIES: str = "segoeui,inter,helveticaneue,helvetica,arial,dejavusans"
FONT_BOLD: Tuple[str, ...] = ("title", "big")
CORNER_RADIUS: int = 8          # panels and buttons
BUTTON_BORDER_WIDTH: int = 2    # outline of command and normal buttons (so every button stands out)
FONT_SCALE: Dict[str, float] = {
    "small":  0.018,
    "normal": 0.022,
    "title":  0.025,
    "big":    0.060,     # speed read-out
}

# --- Timing -----------------------------------------------------------------
NOTIFICATION_BANNER_SECONDS: float = 4.0     # 3-5 s per requirements
ACTION_FEEDBACK_SECONDS: float = 3.0         # fading message (top-right of the Actions panel)
MAP_DEFAULT_METERS_ACROSS: float = 300.0     # initial map zoom
MAP_ZOOM_STEP: float = 1.5                   # factor per zoom click
MAP_WHEEL_ZOOM_STEP: float = 1.2             # factor per notch of the mouse wheel (over the map)
MAP_MIN_METERS_ACROSS: float = 40.0
MAP_MAX_METERS_ACROSS: float = 3000.0

# Fixed sizes of the GPS read-out (decimal places).
GPS_DECIMALS: int = 4


# =============================================================================
# 11. AUDIO
# =============================================================================

AUDIO_ENABLED: bool = True
AUDIO_SAMPLE_RATE: int = 44100
HORN_DURATION_SECONDS: float = 0.6
HORN_FREQUENCIES_HZ: Tuple[float, float] = (420.0, 500.0)   # dual-tone car horn
CHIME_FREQUENCIES_HZ: Tuple[float, float] = (880.0, 1320.0)
AUDIO_VOLUME: float = 0.5
# Name of the folder (next to the scenario CSV) holding pre-recorded messages.
# Also searched relative to the working directory.
AUDIO_FOLDER: str = "audio"
AUDIO_FILE_EXTENSIONS = (".wav", ".ogg", ".mp3", ".flac")

