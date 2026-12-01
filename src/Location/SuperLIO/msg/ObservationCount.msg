# One sample per ESKF increment computation, after assembling the measurement.
# The header stamp is the scan end time; frame_id is the frontend world frame.
std_msgs/Header header
# Monotonic within this frontend instance, starting at 1. Empty scans may leave gaps.
uint64 scan_id
# One-based iteration within this scan; early convergence reduces the sample count.
uint32 iteration
# Number of downsampled scan points supplied to Observe().
uint64 input_points
# Scalar point-to-plane residuals actually accumulated into H^T V^-1 H and H^T V^-1 r.
# This excludes the IMU prior, rejected points and merely successful KNN queries.
uint64 observation_count
