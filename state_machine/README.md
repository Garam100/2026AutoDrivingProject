# State Machine

This node implements a state machine to effectively incorparate both `time_trials_launch.xml` behaviors as well as `head_to_head_launch.xml`. 
**TODO:** reintegrate state_indicator

## Description
The main node of the state machine is implemented in [`state_machine.py`](./state_machine/state_machine.py) file. This node is responsible for subscribing/publishing to the necessary topics, and computing the conditions necessary for the state transitions.

The state transistions are implemented in the [`transitions.py`](./state_machine/transitions.py) file, what happens in the states (how the local waypoints are generated for the controller) is implemented in the [`states.py`](./state_machine/states.py) file. 

A simplified version of the state machine is shown in the figure below.
![State Machine](./misc/state_machine.png)

## Parameters
- `lateral_width_gb_m`: Width in meters of the area considered around the global raceline for computing if it is free of obstacles.
- `lateral_width_ot_m`: Width in meters of the area considered around the local raceline for computing if it is free of obstacles.
- `splini_hyst_timer_sec`: Time that overtake state is blocked when switching side for overtaking
- `splini_ttl`: Tim to live in seconds for a cached overtaking trajectory
- `emergency_break_horizon`: Distance to obstacle at which emergency break flag is triggered in meters. NOTE: no emergency break behaviour is currently implemented.
- `ftg_speed_mps`: Treshold speed below which the Follow-the-gap counter is incremented.
- `ftg_timer_sec`: Treshold time above which the Follow-the-gap state is enforced. 
- `ftg_active`: Flag to force the Follow-the-gap state.
- `force_GBTRACK`: Flag to force the GBTRACK state.
- `volt_threshold`: Voltage threshold for the battery, below which the `low_bat` flag is triggered.

## Input/Output topic signature
The node subscribes to:
- `/car_state/pose`: Car's pose in the map frame, Cartesian coordinates.
- `/car_state/frenet/odom`: Car's state in the frenet frame.
- `/global_waypoints`: Global waypoints.
- `/global_waypoints_scaled`: Scaled global waypoints.
- `/global_waypoints/overtaking`: Global waypoints for overtaking.
- `/perception/obstacles`: Obstacle array.
- `/planner/avoidance/otwpnts`: Splined waypoints, from the spliner node.
- `/vesc/sensors/core`: (Only on the physical platform) Core sensor data, used to read the battery voltage.

The node publishes to:
- `local_waypoints`: Local waypoints used by the controller.
- `local_waypoints/markers`: Local waypoints markers for RVIZ visualization.
- `state_machine`: State, as a string, for informing every other node of the current state.
- `/state_marker`: State marker for RVIZ visualization.
- `/emergency_marker`: Emergency marker for low battery status, for RVIZ visualization.
- `/state_machine/latency`: Latency of the state machine node. (only if measuring is enabled)

## 2026-10-27 configured vehicle body identity
The original installed SIM parameters and actual Gym use length0.58m,width0.2032m (SHA761f1f31...), whereas the planning model defaulted to0.31m width. Scorer merely counts original Gym collision transitions; the simulator and score criteria are not modified. Saved seed2028sixth-lap scene fails at0.31m but produces an exact body/wall-clear path at configured0.2032m; its maximum curvature0.503 is below the original low-speed steering bound1.348. This is offline geometry evidence, not closed-loop completion.
FootprintChecker now has per-instance positive finite dimensions; legacy0.58x0.31 defaults remain. Planner/state use fixed startup vehicle_length/vehicle_width parameters and the same geometry for corners/radius/admission. Parameters are read-only; malformed startup values fail before movement. The explicit trial --match-sim-body verifies source/installed physics bytes, passes actual dimensions to both nodes at startup and reads both values back before controller launch. Viewer rectangle also matches. Physical params, scan/TTC scorer, steering/steering-rate, obstacles and all clearance values remain unchanged.175functional Python and28harness tests pass. Fresh10lap mean12/zero-hit runs and independent repeats are still required. Earlier prose calling0.31m the actual configured simulator width was inaccurate; new reports must distinguish the legacy planning model from actual0.2032m.


## 2026-10-27 opt-in sensor-fitted static squares and passing patterns
The optional perception executable known_square_fitter subscribes only to /scan, /perception/obstacles, /global_waypoints_scaled and own /tf,/tf_static. It fits the declared0.30m simulation square using TF at the exact fresh scan stamp, never obstacle truth. Multiple compatible independent scan/viewpoint observations, unique contiguous tracked ROIs and bounded fitting support are required. Nominal geometric fit alone does not establish association. The schema1 std_msgs/String topic /perception/fitted_static_shapes carries original measurement/support stamps, known side, nominal corners, empirical uncertainty envelope and explicit invalidations. Republishing does not renew source age; consumers expire a fit after2s and reject inconsistent IDs/geometry. Pose allowance0.005m is explicit for this GT simulation and not a physical localization guarantee.
Planner/state startup readonly use_fitted_shapes defaultsFalse,known_square_side defaults0.30. Both use the same validated cache/snapshot algorithm and complete-envelope footprint checks. Complete fitted envelopes resolve hidden extent; unmatched raw boxes retain12cm extra depth.10cm obstacle clearance plus3cm geometry uncertainty and3cm wall clearance remain additive. Conflicting current detections cannot be re-enabled by old retained members; distinct IDs cannot be hidden by a fitted polygon merge.
When uniform passing sides fail, at most16per-obstacle patterns for at most4fully fitted central boxes are considered. Candidates retain five-field unpacking plus explicit topology metadata. A supported connected S path can change current side after the first blocking object passes without a false reversal/hysteresis event; its whole pattern persists through revalidation. Exact current/future body checks and fitted_path_curvature_limit remain authoritative. The readonly default curvature limit1.3484367771rad/m matches originalSIM steering0.4189rad andlf+lr0.3302m; the experiment launcher must verify it against original physics before movement.
Candidate203ROS/Python regressions and20native gate/topology regressions passed before installation. Saved lap8 sensor-derived envelope/S-path checks are offline software evidence; closed-loop ten-lap mean12s zero-hit/repeatability is still UNVERIFIED. This is simulation-only work; no physical outputs/limits changed. Explicit trial opt-in/startup/lifecycle provenance must precede fresh actual verification.
