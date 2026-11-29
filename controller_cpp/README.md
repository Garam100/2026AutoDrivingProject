

<!-- ADP_PP_FINAL_20261025 -->

PP simulation experiment: selected local polyline distance is used for lateral tracking error; global Frenet d is not treated as an error during an intentional evasion. Actual target chord length remains the steering geometry denominator. Functional tests are stored with the pp_final_20261025 experiment. Real-vehicle use is UNVERIFIED.

<!-- ADP_PP_MULTISEED_20261025 -->

ADP simulation PP: the carrot is the first forward lookahead-circle/polyline intersection, with segment interpolation and no fixed 10cm Cartesian-spacing assumption. Nominal steering uses the actual target chord. Selected local-path projection determines tracking error. Tests cover nonuniform spacing, curved targets, repeated points, yaw transforms and actual local error. Existing physical actuator limits and command gates are retained. Real-car use is UNVERIFIED.

<!-- ADP_PP_ADMISSION_20261025 -->

Blind trailing minimum speed cannot exceed the selected local-reference speed. Regression tests explicitly verify reference0.0 and0.2m/s despite blind speed0.5m/s. This prevents a geometry-rejected zero-speed path from being overridden.

<!-- ADP_PP_EXACT_BODY_20261025 -->

PP simulation experiments can set existing acc_scaler_for_steer and dec_scaler_for_steer to0.8 to compensate the inherited1.25 velocity multiplier at speeds>=2.5m/s. These are recorded per-trial tuning values, not changed physical actuator limits or default real-car settings. m_l1/q_l1, global scale, avoidance cap and acceleration limits are also explicit in trial status/parameter-service records.

<!-- ADP_PP_ACTUATOR_20261025 -->

ADP simulation actuator consistency: original PP allowed0.42rad command change per update and stored angles beyond the simulator limit. At40Hz that differs from sv_max3.2rad/s. The manager now reads original sim YAML limits only under sim_ and PP clamps after all gains. It stores the bounded command; physical YAML is unchanged. Limits default to infinity outside this explicit simulator setup. Five C++ test binaries total25 cases. Avoidance reference now uses RPP-inspired wall-reserve speed scaling before the existing backward braking envelope; lower reference/stop values are never raised.

<!-- ADP_PP_INTERIOR_20261025 -->

PP lookahead tuning is screened offline using the actual C++ PP source and original F110 single-track dynamics, original steering delay and timestep. These static-path runs are model screening only, never official race results. Final performance requires actual ROS runs for each seed and an independent restart under identical component hashes and parameters. No claim of success follows from a single fast lap.


<!-- ADP_PP_EXTENT_UNION_20261025 -->

Final PP retains the original global/avoidance lookahead formula with tuned m/q, geometric circle/polyline intersection and actual carrot chord, selected-path tracking error, bounded trailing reference, and simulation-only steering angle/rate consistency. A separate0.70 avoidance-lookahead experiment failed actual execution and was rolled back; it is archived with its matching sources, not enabled in the final candidate. Current production C++ suite is five binaries/25 cases. No physical-car validation.

<!-- ADP_PP_DEADLINE_FINAL_20261025 -->

Latest configuration supersedes earlier experimental notes. Production retains the original20Hz planner timer,40Hz controller and original GT/PF Frenet gateway input depth10. Planner state/obstacle subscriptions retain their earlier KEEP_LAST1 change. Previous-reference persistence, post-solve idle scheduling, input-triggered scheduling, GT-gateway depth1 and velocity-steering-boost removal passed some isolated tests but failed actual driving criteria; all were rolled back and archived with failure data. No score, physics, obstacle placement or map was changed.

Repeated waypoint-status INFO messages in StateMachine and repetitive no-corridor/side text in the planner now use DEBUG. Complete rejection evidence remains on the diagnostic topic and in trial traces. Profiling the same3 rejection replays measured0.718s before and0.269s after this logging-only change;0.406s of the original total was ROS caller/source inspection. This is a replay calculation result, not a claimed lap-time percentage. Existing speed-zero and collision gates are unchanged.

The variable QP uses linearized corners of the conservative0.58x0.31m rectangle against the supplied road widths, retaining the original0.25m center reserve. Its accepted path is independently checked against the complete Cartesian border line segments: rectangle-edge crossings, contained segments and minimum distance>=0.03m. This replaces an enclosing-circle approximation in the variable wall band; it does not shrink the rectangle or the obstacle clearance. The same oriented band feeds proximity-speed regulation. Constant-apex search retains its conservative circle bounds. Border geometry is the polyline derived from global-waypoint widths, not a new occupancy-map model.

Obstacle polygon checking remains10cm clearance+3cm geometric uncertainty and12cm unobserved depth padding at each end. Original physical YAML width0.2032m is distinct from the wider conservative checker width0.31m. New analytic straight-wall tests compare100 poses and include rotated-body, wall-crossing and invalid-input rejection. The narrow passage must return positive reference speeds, not just nonempty coordinates. Earlier replay assertions requiring an enclosing circle were replaced by rectangle/wall validation. The separate100-pose independent convex-distance obstacle oracle remains unchanged.

Actual both-seed runs and independent GT observation determine performance. Functional success does not prove all laps<=15s or no sustained stop; use the dated result table. This validation is simulation-only and does not establish real-car readiness.

<!-- ADP_PP_REPEATABILITY_20261025 -->

PP current_profile_speed projects the car onto the nearest finite local segment and interpolates that segment's velocity using actual metric length. The preview speed is capped by this current value before trailing/other reductions, preventing preview from jumping a nearby low-speed/zero-speed interval. Six C++ binaries/30 cases include nonuniform spacing, rigid transforms, current-profile low/zero speed and original geometry/braking/actuator cases. No simulator or real-car actuator capability is changed.

<!-- ADP_PP_REPEATABILITY_SELECTED_20261025 -->

Later PP tracking-error regulation (opt-in default0/off) uses the unclipped metric distance to the selected local polyline, not global Frenet offset. pp_tracking_error_gain is DOUBLE0..20,step0.1; with gain>0 the already profile/curvature-bounded speed is multiplied by exp(-gain*max(error-0.05,0)). The cap precedes TRAILING, so its blind floor cannot override the cap. Explicit zeros/lower bounds remain; invalid gain/error fails closed. A14-case actual-main-loop regression reproduces legacy6m/s versus the requested2.439m/s straight-offset cap and covers intentional offset, nonuniform projection, raw unclipped error, default-off, zeros and invalid gain. New-path reanchoring can reset observed error; this is not a recovery or a closed-loop collision proof.
The initial regulated95_video failure used different classification/render conditions. Later profiles re-enable curvature6.5 with min_nb_meas3, UDP-only middleware and actual live ROS2D capture. Existing neutral steering tuning uses downscale_factor0.20/start0/end2.5; lookahead m0.15 failed both seeds and is rejected in favor of0.20/q0.25. Exact code/parameters/failed attempts and finite actual repeat results are in D-backed pp_multiseed_20261025 status/audit manifests; no success is inferred from unit tests. Parameter services are accepted after initial controller output but before the evaluated full laps, and internal gain INFO must precede scorer evaluation.


## Collision-free completion profile (2026-10-26)

The user removed the lap-time target. The current simulator experiment prioritizes five complete laps without obstacle/wall hits, and records final scorer totals after normal termination as well as the evaluated-lap totals. Exact selected runs and results belong to the exported manifests; this document does not establish a universal success claim.

`spline_planner` now exposes `planning_rate_hz`: double5–20Hz, default20Hz. Startup overrides and single-key parameter changes update the actual ROS timer. Unchanged requests do not reset/postpone its next call. This is optional scheduling control, not a change to the obstacle or vehicle geometry. A10Hz experiment gives expensive planning callbacks more scheduling space, but nominal plan intervals become100ms instead of50ms; at2.5m/s this can add0.125m before the next plan. Source-age traces and real driving must be checked together. No physical-car validation was performed.

The stability candidate uses global_limit0.55, avoidance cap2.5m/s, nominal lateral/braking limits3.5, PP tracking-error gain8.0, and planning10Hz. All original hard body/wall checks remain. The C++ KeepLast1 input experiment was rejected after failed driving; the C++ input queues are restored to their earlier depth10. Python latest-state behavior from the previous change remains.

Subsequent PP configuration inspection found the SIM minimum lookahead `t_clip_min:1` clamps the intended `q_l1=.25 + m_l1=.20*speed` at avoidance speeds. The latest completion-only experiment explicitly sets t_clip_min=.35, global_limit=.35, avoidance/blind caps1.0m/s. This shortens the carrot on tight evasions while reducing speed; steering angle/rate and all collision margins are unchanged. The experiment records and applies the override through the existing controller parameter service. Exact exported selected conditions supersede any earlier candidate values here.

`pp_tracking_error_deadband` is an optional PP regulation parameter in meters: default0.05 retains previous behavior, descriptor0–0.5 with0.001 step. The existing gain defaults0(off). When gain is active, a negative/nonfinite deadband requests speed0; intentional zero/other speed upper bounds remain unchanged. The next simulator-only candidate selects gain12/deadband0.01 so modest tracking error starts slowing before a narrow reserve is consumed. Existing default cases and six new functional cases were checked. This adds no collision-gate bypass and no physical-car validation. Exact outcomes must come from the selected actual runs; neither this setting nor the exponential feedback is a formal safety guarantee.

An accepted reference now remembers a deep copy of the obstacle model used to construct it. At least15mm cumulative outward growth requests an early normal QP refresh, at most2Hz. A replacement must pass the same hard checks. If refreshing fails, only the separately revalidated old reference may remain; a blocked reference is never revived. Unchanged observations retain the reference to preserve meaningful tracking error. New regression cases cover early refresh, safe retention after refresh failure, blocked-reference rejection, and gradual cumulative growth. This addresses hard-only reuse consuming its soft8cm reserve as partial boxes grow; increasing comfort weight alone did not explain the observed failure. The selected simulation also uses the opt-in0.30m square-size prior; partial midpoint estimation remains a limitation. Disabling the prior and slowing avoidance to1m/s alone both failed completion in recorded trials.

The simulation harness ends physics first while control/scorer/GT/recording still exist, verifies owned bridge termination, drains scorer callbacks and requires normal scorer exit before reading the final raw JSON. It injects no drive override into evaluated laps. This terminates the simulation; it is not a physical braking/parking test. Earlier5-lap snapshots with0hits but a later shutdown wall hit are preserved and excluded from clean-session success.


## Optional tracking-reserve preference (2026-10-26)

`corridor_tracking_reserve` exposes the existing QP soft interior-band preference: default0.08m, allowed0–0.3m, step0.005m. The simulator candidate selects0.15m to leave room for observed partial-box extent growth up to about0.10m plus tracking error. It is clipped to half the available band and therefore is a target, not a guaranteed clearance. Original13cm obstacle-polygon distance and exact wall checks are unchanged; no zero-stop bypass or GT obstacle control is added. A changed value invalidates the old reference preference for a normal replan; an identical repeated value preserves its tracking target. Startup overrides, dynamic update, atomic invalid rejection and a real-polygon clearance regression are covered in the135-case functional suite. Existing C++ functional cases plus the optional deadband cases total60.

The candidate uses t_clip_min0.35m, global_limit0.35, avoidance/blind reference caps1m/s, tracking gain12/deadband0.01m and planning10Hz. Trial timeout900s permits slow completion; it is not a lap-time target. Exact selected conditions and actual pass/failure results belong to the exported run manifests. Previous candidates sometimes completed both seeds once but stalled on repetition, and are not a universal success claim. No physical-car validation was performed.


## Whole-corridor soft reserve (2026-10-26)

The first15cm-reserve profile completed both seeds once, but seed2028 repeated run stalled after3full laps. Real s5.65 center-wall reserve was9.8mm and later s6.09 exceeded the original hard band by12mm. The prior soft preference applied only inside obstacle masks; a narrow wall approach before the box could still hug its hard boundary.

The QP now adds one nonnegative slack per sample and a squared penalty for leaving the inner band over the full approach. Bounds d-slack<=high-margin and -d-slack<=-low-margin are soft. Original d,d',d'', transition, endpoint,13cm obstacle-polygon,25cm center-wall and3cm exact wall checks remain hard. The reserve target is clipped to half of the available band; it is not a guaranteed distance and does not rescue an already invalid pose. Reserve0 retains the original QP dimensions. Default numerical reserve remains0.08m, but its scope now also covers wall approaches; this intentionally changes those paths. Candidate0.15m/other settings are unchanged. The extra variables may increase numerical workload; real driving must be checked again.

A measured pre-stop pose/cache geometry fixture with nearest yaw receipt offset23ms shows old fresh-plan minimum5.39cm versus new6.78cm over s5.65..6.3. This is a geometry regression, not an exact dynamic replay or proof of eliminating all stalls. The already-outside-hard-band pose still returns no path. The updated functional suite passes137cases. Actual repeat evidence must use this new source cohort, without mixing earlier successes. No physical-car validation was performed.


## Capture provenance and clock audit (2026-10-26)

Observed ROS source-header and x11grab DTS wall-clock steps of about1.1s shortened an old recording (282s MP4 versus about293s monotonic capture window). This is observed clock behavior, not a proved attribution to a particular host service. Strict old timing-audit failures are preserved. It does not turn official full-lap/zero-collision records into continuous motion evidence.

The experimental runner now uses `monotonic_recorder.py`: actual XCB PNG screen captures at nominal5Hz, original images and SHA256, monotonic acquisition interval endpoints and midpoint timestamps. Trial startup waits for its first actual capture. After simulation cleanup, the runner encodes5fps by holding the latest captured midpoint and saves the exact per-output-frame capture index and hold age. Midpoint timing has the disclosed half-acquisition-interval uncertainty; no exact pixel-instant causal synchronization is claimed. No trajectory reconstruction or driving/scoring change is introduced. PNG writing can affect runtime load, so this capture cohort requires fresh driving trials.

Auditv6 separates official5full-lap/final-zero-collision completion, source-PNG/video provenance, and strict presentation-time/GT quality. Original source-clock backwards counts, receive gaps and strict failed flags remain public. A capture-time match cannot upgrade the strict presentation-time result. Status/ready/capture/encoding source hashes and origins, output frame mapping/count/rate, actual capture-end coverage and PNG hashes are crosschecked. Original PNGs, manifests and recorder source accompany exported evidence. A40s explicitly NON_DRIVING smoke test preserved40.0s video versus39.968s monotonic span despite one1.247s real-time discrepancy.3capture/encoding and24evidence boundary regressions passed. No physical-car validation was performed.


2026-10-28 SIM PP command curvature: after issued angle/rate limits, enabled lateral acceleration regulation also caps linear command with sqrt(a_lat/abs(tan(issued_steering)/wheelbase)). This complements the existing path-profile/braking bounds and cannot raise any previous speed or explicit stop. Zero lateral_accel_limit retains legacy behavior. Soft exponential tracking-error and legacy error coefficients remain configurable; the next SIM experiment sets both to0 while keeping this command-curvature cap and original body/clearance/steering/physics/scorer. This is an adaptation of RPP command-curvature regulation using a physical lateral-acceleration formula, not a full Nav2 reproduction. It bounds velocity commands, not instantaneous measured acceleration under actuator lag. Actual driving and physical-car readiness remain UNVERIFIED.10 standalone C++ suites passed, including8 new cases.

### 2026-11-06 PP 실험 파라미터 (기본값 = 기존 동작, 시뮬레이션 전용 검증)

- `pp_speed_steer_gain` (DOUBLE 0..0.1, 기본 0.1 = 기존 `steer *= clip(1+v/10,1,1.25)`): `PP_Controller::calc_steering_angle`. 0이면 속도 비례 조향 증폭을 끈다. 상향은 불가(상한이 기존값). 시뮬레이션 1회에서 조향 부호 변경률이 약 1.4/s에서 0.68/s로 줄었으나 완주 검증은 없다. 실차 검증 없음(UNVERIFIED).
- 이 파라미터는 `/drive_raw` remap, stop override, drive gate, 충돌 footprint/TTC/벽 여유를 변경하지 않는다.
