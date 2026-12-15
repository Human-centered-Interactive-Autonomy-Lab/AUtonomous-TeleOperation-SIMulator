"""
simulation.py -- what the rest of AUTOSIM may ask of the simulator.

The operator interface, the experiment runner and task scripts never call
CARLA directly.  They use a ``Simulation`` object:

  CarlaSimulation    (simulation_carla.py)  -- the real thing.
  OfflineSimulation  (below)                -- used when CARLA cannot be
                     reached: the window still opens, with black cameras and
                     inactive buttons, so the layout can be inspected.

To support another simulator, write a class with these methods.
"""

from typing import Any, Dict, List, Optional, Sequence, Tuple

from autosim.scene import Placement, Scene


class DrivingMode:
    """What is currently controlling the ego vehicle.  (Plain strings so they
    print nicely and can be written straight into the data files.)"""

    AUTONOMOUS = "autonomous"          # following the route
    STOPPING = "stopping"              # soft stop requested (task / obstacle)
    HOLDING = "holding"                # stopped and waiting
    EMERGENCY_STOP = "emergency_stop"  # E-STOP pressed
    PULLING_OVER = "pulling_over"
    PULLED_OVER = "pulled_over"
    DROPPING_OFF = "dropping_off"      # stopped at the route end, passenger getting out
    PICKING_UP = "picking_up"          # stopped at a pickup point, passenger getting in
    MANUAL = "manual"                  # operator drives with the keyboard
    ROUTE_COMPLETE = "route_complete"
    OFFLINE = "offline"                # no connection to the simulator

    # Text shown under the speed read-out.
    LABELS = {
        AUTONOMOUS: "AV mode",
        STOPPING: "Stopping",
        HOLDING: "Stopped - awaiting operator",
        EMERGENCY_STOP: "EMERGENCY STOP",
        PULLING_OVER: "Pulling over...",
        PULLED_OVER: "Pulled over",
        DROPPING_OFF: "Passenger exiting",
        PICKING_UP: "Passenger boarding",
        MANUAL: "Manual control",
        ROUTE_COMPLETE: "Route complete",
        OFFLINE: "NOT CONNECTED TO CARLA",
    }


class VehicleState:
    """Snapshot of the ego vehicle, refreshed every frame by ``Simulation.tick``."""

    def __init__(self) -> None:
        self.speed_mps: float = 0.0
        self.x: float = 0.0
        self.y: float = 0.0
        self.z: float = 0.0
        self.yaw_degrees: float = 0.0
        self.latitude: float = 0.0
        self.longitude: float = 0.0
        self.mode: str = DrivingMode.HOLDING
        self.route_traveled_m: float = 0.0       # distance driven along the route
        self.route_length_m: float = 0.0
        self.hazard_lights_on: bool = False
        self.collision_count: int = 0
        self.last_collision_with: str = ""       # type of the actor hit last
        self.lane_id: int = 0
        self.waiting_for: str = ""               # why the AV stands still in AV mode: "stop sign", "cross
                                                 # traffic", "red light", "vehicle ahead", "pedestrian"
        self.stop_reason: str = ""               # why the AV stopped by itself, if it did
        self.trip_leg: str = "destination"       # "destination" (passenger on board) or "pickup"

    @property
    def speed_mph(self) -> float:
        return self.speed_mps * 2.23694

    def as_log_fields(self) -> Dict[str, Any]:
        """Fields added to every event-log row."""
        return {
            "speed_mph": round(self.speed_mph, 2),
            "x": round(self.x, 2),
            "y": round(self.y, 2),
            "mode": self.mode,
            "route_traveled_m": round(self.route_traveled_m, 1),
        }


class RoutePlan:
    """A route the operator is drawing on the map (Reroute, then points on the map, then
    Go): from the car through their points, in order, to the trip's end -- by road, the
    shortest way between them.  Shown on the map before it is used."""

    def __init__(self, ok: bool, polyline: Sequence[Tuple[float, float]] = (),
                 points: Sequence[Tuple[float, float]] = (), length_m: float = 0.0, message: str = "",
                 turn_around: bool = False) -> None:
        self.ok = ok                          # it can be driven (else ``message`` says why not)
        self.polyline = list(polyline)        # the route, car to the trip's end (map x, y)
        self.points = list(points)            # the operator's points, moved onto the road
        self.length_m = length_m
        self.message = message
        self.turn_around = turn_around        # the car turns around first

    def __repr__(self) -> str:
        return "RoutePlan(ok={}, {:.0f} m, {!r})".format(self.ok, self.length_m, self.message)


class CameraRequest:
    """Which camera to create and how big its images should be."""

    def __init__(self, name: str, width: int, height: int) -> None:
        self.name = name
        self.width = max(16, int(width))
        self.height = max(16, int(height))

    def __repr__(self) -> str:
        return "CameraRequest({}, {}x{})".format(self.name, self.width, self.height)


class Simulation:
    """Interface every simulation backend implements.

    Coordinates are map metres.  Rotation is degrees.  "route_m" means
    distance along the ego vehicle's route from its starting point.
    """

    # ----------------------------------------------------------- lifecycle

    def connect(self) -> None:
        """Connect to the simulator.  Raise RuntimeError with a helpful message on failure."""
        raise NotImplementedError

    def missing_maps(self, map_names: Sequence[str]) -> List[str]:
        """Which of these map names the simulator does not have (checked at startup)."""
        return []

    def load_scenario(self, scene: Scene, time_of_day: str, weather: str, lights: str,
                      cameras: Sequence[CameraRequest], target_speed_mph: float,
                      start_stopped: bool) -> None:
        """Build the world for one scenario: map, environment, actors, ego, cameras."""
        raise NotImplementedError

    def cleanup_scenario(self) -> None:
        """Destroy everything ``load_scenario`` (and task scripts) spawned."""
        raise NotImplementedError

    def close(self) -> None:
        """Clean up and disconnect."""
        raise NotImplementedError

    # --------------------------------------------------------------- per frame

    def tick(self, dt: float) -> VehicleState:
        """Advance driving logic by one GUI frame and return the vehicle state."""
        raise NotImplementedError

    def camera_frames(self) -> Dict[str, Tuple[float, Any]]:
        """Newest frame per camera: name -> (capture time, HxWx3 uint8 numpy array).

        Capture times use the same clock as ``time.monotonic()``.
        """
        raise NotImplementedError

    # --------------------------------------------------------- vehicle commands
    # Called by the interface (after the simulated input delay) and by tasks.

    def resume_autonomy(self, obstacles_checked: bool = True) -> None:
        """Hand control back to the automated driver, continuing the route.  With
        ``obstacles_checked`` the obstacles it stopped for count as checked by the
        operator and are passed; without (after a detour) they are still avoided."""
        raise NotImplementedError

    def soft_stop(self, reason: str = "") -> None:
        """Brake gently to a stop and hold (used by tasks: 'the AV asks for help')."""
        raise NotImplementedError

    def emergency_stop(self) -> None:
        """Full brake immediately; hold until resumed or manual control."""
        raise NotImplementedError

    def pull_over(self) -> None:
        """Slow down, move to the road edge, stop, hazard lights on."""
        raise NotImplementedError

    def change_lane(self, direction: str) -> bool:
        """'left' or 'right'.  Returns False if there is no lane that way."""
        raise NotImplementedError

    def reroute(self, alternate_index: int) -> bool:
        """Detour: the scene's alternate route (0-based; without any, 0 = next left, 1 = next
        right turn); -1 = turn around.  False if it is not possible."""
        raise NotImplementedError

    def plan_route_via(self, points: Sequence[Tuple[float, float]], snap_m: float = 8.0) -> RoutePlan:
        """The route from the car through ``points`` (map x, y, in order; each on a road,
        within ``snap_m``) to where the trip ends -- not used yet (see reroute_via)."""
        return RoutePlan(False, message="Rerouting is not available.")

    def reroute_via(self, points: Sequence[Tuple[float, float]], snap_m: float = 8.0) -> bool:
        """Follow the route through ``points`` to where the trip ends (planned again from
        where the car is now).  False if there is no such route."""
        return False

    def start_next_trip(self, pickup_after_m: float, trip_length_m: float) -> bool:
        """After the route is complete: drive on ``pickup_after_m``, pick up a
        waiting passenger, then drive them ``trip_length_m`` to their drop-off.
        False if the vehicle cannot start a trip now."""
        raise NotImplementedError

    def set_manual_control(self, enabled: bool) -> None:
        """Enter/leave manual (keyboard) driving."""
        raise NotImplementedError

    def apply_manual_input(self, throttle: float, steer: float, brake: float, reverse: bool) -> None:
        """One frame of manual driving input (already limited by the caller)."""
        raise NotImplementedError

    def set_hazard_lights(self, on: bool) -> None:
        raise NotImplementedError

    def set_target_speed(self, mph: float) -> None:
        raise NotImplementedError

    # ---------------------------------------------------- world (for tasks)

    def spawn_actor(self, blueprint: str, at: Placement, name: str = "") -> Optional[Any]:
        """Spawn an extra actor during a scenario.  Returns a handle or None."""
        raise NotImplementedError

    def spawn_walker(self, at: Placement, walk_to: Placement, speed_mps: float = 1.4,
                     blueprint: str = "") -> Optional[Any]:
        """Spawn a pedestrian that walks from ``at`` to ``walk_to``."""
        raise NotImplementedError

    def destroy_actor(self, handle: Any) -> None:
        raise NotImplementedError

    def distance_to_route_point(self, route_m: float) -> float:
        """Distance (metres along the route) from the ego to ``route_m`` (negative = passed)."""
        raise NotImplementedError

    def trigger_route_m(self, scene: Scene, trigger_name: str) -> Optional[float]:
        """Route distance of a named scene trigger (None if unknown)."""
        trigger = scene.triggers.get(trigger_name)
        if trigger is None:
            return None
        if trigger.is_route_relative:
            return trigger.route_m
        return self.project_to_route(trigger.x, trigger.y)

    def project_to_route(self, x: float, y: float) -> float:
        """Route distance of the route point closest to (x, y)."""
        raise NotImplementedError

    # -------------------------------------------------------------- the map

    def road_polylines(self) -> List[List[Tuple[float, float]]]:
        """Road centre lines for the map panel (computed once per map)."""
        raise NotImplementedError

    def route_polyline(self) -> List[Tuple[float, float]]:
        """The ego vehicle's planned route as (x, y) points."""
        raise NotImplementedError

    def hazard_points(self) -> List[Tuple[float, float]]:
        """Positions of placed props/vehicles, drawn as markers on the map."""
        return []

    @property
    def is_offline(self) -> bool:
        return False


class OfflineSimulation(Simulation):
    """Stands in when CARLA is not reachable.  Nothing moves, cameras stay
    black, and every command does nothing."""

    def __init__(self) -> None:
        self.state = VehicleState()
        self.state.mode = DrivingMode.OFFLINE

    @property
    def is_offline(self) -> bool:
        return True

    def connect(self) -> None:
        pass

    def load_scenario(self, *arguments: Any, **keywords: Any) -> None:
        pass

    def cleanup_scenario(self) -> None:
        pass

    def close(self) -> None:
        pass

    def tick(self, dt: float) -> VehicleState:
        return self.state

    def camera_frames(self) -> Dict[str, Tuple[float, Any]]:
        return {}

    def resume_autonomy(self, obstacles_checked: bool = True) -> None:
        pass

    def soft_stop(self, reason: str = "") -> None:
        pass

    def emergency_stop(self) -> None:
        pass

    def pull_over(self) -> None:
        pass

    def change_lane(self, direction: str) -> bool:
        return False

    def reroute(self, alternate_index: int) -> bool:
        return False

    def plan_route_via(self, points: Sequence[Tuple[float, float]], snap_m: float = 8.0) -> RoutePlan:
        return RoutePlan(False, message="No simulator: the route cannot be changed.")

    def start_next_trip(self, pickup_after_m: float, trip_length_m: float) -> bool:
        return False

    def set_manual_control(self, enabled: bool) -> None:
        pass

    def apply_manual_input(self, throttle: float, steer: float, brake: float, reverse: bool) -> None:
        pass

    def set_hazard_lights(self, on: bool) -> None:
        pass

    def set_target_speed(self, mph: float) -> None:
        pass

    def spawn_actor(self, blueprint: str, at: Placement, name: str = "") -> Optional[Any]:
        return None

    def spawn_walker(self, at: Placement, walk_to: Placement, speed_mps: float = 1.4,
                     blueprint: str = "") -> Optional[Any]:
        return None

    def destroy_actor(self, handle: Any) -> None:
        pass

    def distance_to_route_point(self, route_m: float) -> float:
        return float("inf")

    def trigger_route_m(self, scene: Scene, trigger_name: str) -> Optional[float]:
        return None

    def project_to_route(self, x: float, y: float) -> float:
        return 0.0

    def road_polylines(self) -> List[List[Tuple[float, float]]]:
        return []

    def route_polyline(self) -> List[Tuple[float, float]]:
        return []
