# Transparent broadcast of all currently active injected faults.
# Ensures production/monitoring topics are never silently corrupted without visibility.

std_msgs/Header header
bool injection_active
uint32 active_count
int64 random_seed
string scenario_name
FaultSpec[] faults
