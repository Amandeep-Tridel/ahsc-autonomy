std_msgs/Header header

uint8 STATE_STANDBY=0
uint8 STATE_TRANSIT=1
uint8 STATE_SURVEY=2
uint8 STATE_AVOIDING=3
uint8 STATE_RETURNING=4
uint8 STATE_STATION_KEEP=5
uint8 STATE_EMERGENCY=6

uint8 state
string state_name
float32 progress
float64 distance_traveled
float64 survey_area_coverage
uint32 waypoints_completed
uint32 waypoints_total
float64 current_speed
string current_behavior
string[] active_tasks
