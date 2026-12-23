# Operational status of the autonomous patrol & charging-dock mission manager.

uint8 MISSION_IDLE = 0
uint8 MISSION_PATROLLING = 1
uint8 MISSION_DEGRADED_PATROL = 2
uint8 MISSION_RETURNING_TO_DOCK = 3
uint8 MISSION_DOCKED = 4
uint8 MISSION_PAUSED_SAFE_STOP = 5
uint8 MISSION_ABORTED = 6
uint8 MISSION_RECOVERING = 7

std_msgs/Header header
uint8 state
string state_name
uint32 current_waypoint_index
uint32 total_waypoints
uint32 completed_laps
float32 distance_to_dock_m
bool estimated_can_complete_mission
bool estimated_can_reach_dock
string status_message
