# Fault-response directive emitted by robot_recovery_manager to safety_supervisor and mission_manager.

uint8 MODE_NOMINAL = 0
uint8 MODE_DEGRADED_SPEED = 1
uint8 MODE_FALLBACK_LOCALIZATION = 2
uint8 MODE_RETURN_TO_DOCK = 3
uint8 MODE_SAFE_STOP = 4
uint8 MODE_MISSION_ABORT = 5
uint8 MODE_VERIFYING_RECOVERY = 6

std_msgs/Header header
uint8 recovery_mode                # One of MODE_*
string mode_name                   # Human-readable mode name
string active_policy               # Policy rule identifier and justification
float32 max_linear_vel             # Permitted max linear speed (m/s)
float32 max_angular_vel            # Permitted max angular speed (rad/s)
bool estop_engage                  # True -> engage twist_mux E-stop lock immediately
bool allow_navigation              # False -> pause/cancel autonomous navigation
bool allow_docking                 # True only when battery reserve & localization support docking
bool use_ekf_fallback              # True when operating under bounded EKF dead-reckoning
float32 max_fallback_distance_m    # Maximum safe travel distance during dead-reckoning fallback
string[] disabled_behaviors        # Behaviors disabled under current degraded mode
