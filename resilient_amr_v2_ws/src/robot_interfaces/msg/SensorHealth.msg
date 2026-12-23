# Per-subsystem diagnostic classification distinguishing failure modes.

uint8 CONDITION_OK = 0
uint8 CONDITION_STOPPED = 1                # No messages received within timeout
uint8 CONDITION_STALE = 2                  # Publishing, but timestamps are stale/delayed
uint8 CONDITION_INVALID = 3                # NaN/Inf, out-of-range, or frozen constant values
uint8 CONDITION_PLAUSIBLE_UNRELIABLE = 4   # Valid format/rate, but cross-check/covariance/slip failed
uint8 CONDITION_WARNING = 5                # Degraded threshold (e.g. battery warning, reduced rate)

string name                # Subsystem identifier ("lidar", "wheel_odom", "imu", "localization", "battery", "nav2")
uint8 condition            # One of CONDITION_*
float32 measured_rate_hz   # Observed publish rate
float32 stamp_delay_sec    # Current header-to-now delay in sim seconds
float32 trust_score        # Normalized confidence [0.0, 1.0]
string detail              # Human-readable diagnostic note
