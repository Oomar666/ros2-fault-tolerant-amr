# Specification of a single injectable hardware, sensor, or communication fault.

# Supported fault domains
string DOMAIN_LIDAR = "lidar"
string DOMAIN_ENCODER = "encoder"
string DOMAIN_WHEEL_SLIP = "wheel_slip"
string DOMAIN_IMU = "imu"
string DOMAIN_BATTERY = "battery"
string DOMAIN_COMM = "comm"

# Supported fault modes
string MODE_DROPOUT = "dropout"
string MODE_DELAY = "delay"
string MODE_INTERMITTENT = "intermittent"
string MODE_NOISE = "noise"
string MODE_SPIKE = "spike"
string MODE_FROZEN = "frozen"
string MODE_INCONSISTENT = "inconsistent"
string MODE_SLIP = "slip"
string MODE_STALE = "stale"
string MODE_GRADUAL_DRAIN = "gradual_drain"
string MODE_VOLTAGE_DROP = "voltage_drop"
string MODE_CRITICAL_BATTERY = "critical_battery"
string MODE_PACKET_LOSS = "packet_loss"

string fault_id                    # Unique ID (auto-assigned if empty on injection)
string domain                      # One of DOMAIN_*
string mode                        # One of MODE_*
string target_topic                # Explicit affected topic (e.g., "/sensors/scan")
float32 severity                   # Normalized severity [0.0, 1.0] (or mode-specific scale)
float32 duration_sec               # 0.0 = persistent until cleared
builtin_interfaces/Time start_time # Sim time when fault became active
string description                 # Human-readable fault summary
