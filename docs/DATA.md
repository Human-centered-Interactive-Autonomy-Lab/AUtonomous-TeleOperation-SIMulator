# Data files

Each session writes a folder `data/<participant>_<YYYYmmdd_HHMMSS>/`
(change it with `--output` and `--participant`, or disable it with
`--no-record`).

| File                 | Content                                                        |
|----------------------|----------------------------------------------------------------|
| `events.csv`         | every event, one per row, written as it happens               |
| `scenarios.csv`      | one row per scenario                                           |
| `run_settings.json`  | the command-line options and the scenario order                |
| `<scenario file>.csv`| a copy of the scenario file that was run                       |

AUTOSIM records **what happened and when**. It does not grade responses.
Use the `correct_responses` / `incorrect_responses` columns (copied into
`scenarios.csv`) to score the data however your study requires.

## events.csv

| Column                          | Meaning                                                    |
|---------------------------------|------------------------------------------------------------|
| `wall_time`                     | clock time (ISO format, milliseconds)                       |
| `session_time_s`                | seconds since the session started                           |
| `scenario_index`, `scenario_id` | which scenario                                              |
| `scenario_time_s`               | seconds since the scenario started                          |
| `event`                         | event type (below)                                          |
| `details`                       | JSON with event-specific values                             |
| `speed_mph`, `x`, `y`, `mode`, `route_traveled_m` | vehicle state at that moment              |

Event types include: `scenario_start` (with every status value shown),
`wait_before_scenario`, `operator_action` (every button and answer, with
details such as call partner or fleet request), `command_executed` (when a
delayed command actually reached the vehicle), `decision_shown`,
`alert_shown`, `notification`, `notification_opened`, `mode_change`,
`task_triggered`, `speech`, `talk_start`/`talk_end`, `collision` (`other` says what was hit, where it was -- ahead / behind / beside, left / right --, both speeds and what the AV was doing),
`manual_control_refused`, `map_zoom`, `status_changed`,
`passenger_dropoff_started`/`passenger_dropoff_complete` (the passenger
getting out at the end of a trip), `route_complete`, `driving_to_pickup`
(the AV drives on to the next passenger), `passenger_pickup_started`/
`passenger_picked_up` (the next passenger getting in); these carry a
`trip` number (1 = the scenario's own route),
`outcome_not_applied` (an answer given while the operator was driving manually;
the AV does not act on it), `task_error`, `scenario_end`, plus anything task scripts log.

Traffic rules in AV mode log `av_waiting` when a rule holds the car and
`av_waiting_end` when it lets go; `reason` is `stop sign`, `cross traffic`,
`red light`, `traffic` (queued behind a waiting car), `vehicle ahead`, `pedestrian`,
`space after intersection` (no room to clear the intersection, so the car waits at its line)
`lane change` (waiting for a gap to get into the lane it needs for a turn, or to pass
a parked car) `obstacle` (braking for something solid right ahead that is not a vehicle), `turning around`
or `gap to turn around` (a reroute's three-point turn, waiting for traffic to pass).
Rerouting on the map logs operator actions `reroute_menu` (Reroute pressed),
`reroute_point` (`number`, `x`, `y`: a click on the map), `reroute_remove`
(`number`, `x`, `y`, `points` left: a click on a point), `reroute_cancel` (`points`,
`by`: `return`, `esc` or `reroute`: left without a new route) and, on Go,
`reroute` with `via` (the points, in order), `length_m` (the route's length to
the trip's end) and `turn_around`; if no route
through the points exists any more when the command reaches the car,
`reroute_failed`.
`cross traffic` means the AV is giving way to a vehicle whose path it would cross at
about the same time and that has the right of way (or is already in the intersection,
or is running its stop sign / red light); at an all-way stop also a car that stopped first
(or at the same time, on the right). Turning right on red (`RIGHT_ON_RED`) follows a full stop.

## scenarios.csv

| Column                                   | Meaning                                               |
|------------------------------------------|-------------------------------------------------------|
| `scenario_index`, `order_index`, `scenario_id`, `group`, `scene` | identification               |
| `wait_drawn_s`, `wait_actual_s`          | inter-scenario wait before this scenario              |
| `duration_s`                             | start to "End supervision"                            |
| `first_action`, `time_to_first_action_s` | the operator's first action                           |
| `action_sequence`                        | every action as `id@seconds`, in order                |
| `decision_prompt`, `decision_shown_at_s` | the first question asked                              |
| `decision_answer`                        | the answer, or `(unanswered)`                         |
| `decision_latency_s`                     | time from question to answer                          |
| `decisions_total`, `decisions_unanswered`|                                                       |
| `commands_total`, `emergency_stops`, `pull_overs`, `manual_control_s` |                          |
| `collisions`, `route_complete`, `final_mode`, `ended_by` |                                         |
| `trips_completed`, `passengers_picked_up` | passengers dropped off / picked up during the scenario |
| `video_delay`, `input_delay`             | the link settings used                                |
| `correct_responses`, `incorrect_responses` | copied from the scenario file                       |
| `shown_<status>`                         | every status value the participant saw                |
| *(task script columns)*                  | anything recorded with `ctx.record(...)`              |
