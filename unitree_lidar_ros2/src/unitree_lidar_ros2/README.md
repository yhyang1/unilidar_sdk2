This is a ROS2 package for Unitree Lidar L2.

## Timestamp model

The node preserves the raw lidar clock and normalizes timestamps in the ROS
layer. `timestamp_mode` selects the published `header.stamp`:

- `host` (default): IMU uses the host parse time. A stitched cloud uses the
  estimated start of its first scan packet. This is the recommended mode for
  fusion with sensors attached to the same host.
- `device_affine`: estimates `host = scale * device + offset` from a robust
sliding window. Until locked, it falls back to `host`.
- `device_raw`: publishes the raw lidar clock for troubleshooting only.

For a cloud, `header.stamp` is the cloud start and every point timestamp is
`header.stamp + point.time`.

The node publishes standard observability topics:

- `unilidar/imu/time_reference` (`sensor_msgs/TimeReference`)
- `unilidar/cloud/time_reference` (`sensor_msgs/TimeReference`)
- `unilidar/timing_diagnostics` (`diagnostic_msgs/DiagnosticArray`)

The diagnostics include the affine scale and residuals, stream rates,
sequence gaps, timestamp ages, cloud duration, clock jumps, and the number of
IMU samples covering the latest cloud.

`timing_sample_stride` defaults to 2 so the clock estimator does not add
latency to the single-threaded packet parser. It does not change IMU publishing
frequency.
