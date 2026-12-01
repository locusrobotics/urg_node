urg_node
===================

ROS wrapper for the Hokuyo urg_c library.

URG driver parameters are defined in `params/urg_node.yaml`. The `error_limit`,
`get_detailed_status`, `frame_id`, `time_offset`, and `range_offset`
parameters can be updated while the node is running. Scan settings take
effect on the next scan started after an update and are retained across
reconnections.
`get_detailed_status` affects the next status request; disabling it does not
clear previously published or diagnostic status. All other parameters are
read-only after startup. Invalid parameter types and out-of-range values are
rejected. `time_offset` must be between -5 and 5 seconds, inclusive;
`range_offset` must be between -5 and 5 meters, inclusive.

UAM driver parameters are defined in `params/uam_driver.yaml`. The
`time_offset`, `range_offset`, `configure_attempts`,
`lidar_power_cycle_interval`, and `discard_startup_data_s` parameters can be
updated while the node is running. Offsets take effect on the next scan
processed after an update and must be between -5 and 5, inclusive, in seconds
and meters respectively. The reset parameters affect subsequent reset
decisions; `discard_startup_data_s` applies at the next connection. All other
UAM driver parameters remain read-only.

Status aggregator parameters are defined in `params/uam_status_aggregator.yaml`
and remain read-only. Invalid ports, safety-area types, and durations are
rejected.