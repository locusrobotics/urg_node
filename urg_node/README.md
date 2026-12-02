urg_node
===================

ROS wrapper for the Hokuyo urg_c library.

URG driver parameters are defined in `params/urg_node.yaml`. They are
read-only after startup; configure them using parameter overrides when
launching the node. Invalid parameter types and out-of-range values are
rejected during initialization.

UAM driver and status aggregator parameters are defined in
`params/uam_driver.yaml` and `params/uam_status_aggregator.yaml`. They are
also read-only after startup and are configured using startup overrides.
Invalid ports, safety-area types, and durations are rejected at startup.