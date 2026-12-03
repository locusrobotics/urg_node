urg_node
========

ROS 2 drivers for Hokuyo 2D lidars. The package contains two independent
drivers and a status aggregator:

* **URG driver** (`urg_node::UrgNode`, executable `urg_node`) -- driver for
  SCIP-protocol Hokuyo lidars (serial or Ethernet), based on the `urg_c`
  library. Publishes single-echo (`scan`) or multi-echo (`echoes`) scans,
  laser status (`laser_status`), and frequency/status diagnostics. Provides
  the `update_laser_status` trigger service.
* **UAM driver** (`uam::UamROS`, executable `uam_driver_ros_node`) -- driver
  for the UAM-05LP safety lidar, using its native TCP protocol. Publishes
  scans (`scan`), status on request and on change (`laser_status`,
  `laser_status_update`), the configured safety areas (latched, under
  `safety_area/`), and points violating the reference safety area
  (`points_in_safety_area` and `points_in_safety_area_markers`). Optionally
  provides an `update_laser_status` trigger service and calls an external
  lidar power-cycle service (`restart_lidars` by default) when the sensor
  stops responding.
* **Status aggregator** (`uam_status_aggregator_node`) -- subscribes to a
  configurable list of laser status topics and republishes them as a single
  `lidar_sensors_status` array.

Composition
-----------

Both drivers are registered as rclcpp components (`urg_node::UrgNode` and
`uam::UamROS`) and can be loaded into a component container. The UAM driver
must run under a multi-threaded executor (its lidar hard-reset path blocks a
timer callback while waiting for a service response), so use
`component_container_mt`; the generated standalone executable already embeds
one. Multiple driver instances can share one container if each is given a
unique node name or namespace.

Launch files
------------

* `urg_lidar.launch.xml` / `urg_lidar_composed.launch.xml` -- URG driver,
  standalone or composed.
* `uam_lidar.launch.xml` / `uam_lidar_composed.launch.xml` -- UAM driver,
  standalone or composed.

Parameters
----------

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

Tools
-----

* `getID` -- prints the device ID of a URG lidar (serial or Ethernet);
  does not require a running ROS graph.
* `uam_get_configuration_id` -- connects directly to a UAM lidar over TCP and
  prints its model, serial number, firmware version, safety configuration ID,
  and safety-area CRC as JSON. Do not run it against a lidar that a driver
  node is actively using.
* `scripts/set_urg_ip.py` -- configures the IP address of an
  Ethernet-attached URG lidar.
