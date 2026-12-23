# Centralized Robot Health Monitor operational classification.
# Derived solely from observed sensor, localization, power, and node health signals.

uint8 STATE_HEALTHY = 0
uint8 STATE_DEGRADED = 1
uint8 STATE_CRITICAL = 2
uint8 STATE_RECOVERING = 3

std_msgs/Header header
uint8 operational_state            # One of STATE_*
string state_name                  # "HEALTHY", "DEGRADED", "CRITICAL", "RECOVERING"
string[] active_fault_reasons      # Detected diagnostic fault codes
SensorHealth[] subsystems          # Per-subsystem health breakdown
float32 battery_voltage            # Volts
float32 battery_percentage         # [0.0, 100.0]
float32 localization_uncertainty_m # Position std-dev derived from AMCL/EKF covariance
float32 odom_imu_yaw_discrepancy   # |omega_odom - omega_imu| in rad/s
float32 recovery_stability_sec     # Continuous healthy duration while in STATE_RECOVERING
bool nav_healthy                   # True if Nav2 / critical lifecycle nodes are healthy
bool safety_stop_recommended       # True if continued motion is unsafe
