

<!-- ADP_PP_REPEATABILITY_SELECTED_20261025 -->

SpeedScaler deep-copies the received WpntArray before scaling. The old list copy aliased mutable waypoint messages, changing the stored original and previously published outputs on each timer tick. Repeated calls now yield the same scaled profile, preserve original values and explicit zeros, and isolate output mutation. Topic, parameter, timer, map and vehicle dynamics are unchanged. Two actual-function regressions reproduce the old mutation and verify the fix.
