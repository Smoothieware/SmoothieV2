string<=32 id
sensor_msgs/Temperature sample
bool sample_valid
uint16 sensor_fault
uint32 age_ms
float64 target_celsius
float64 output_fraction
bool heater_present
bool read_only
float64 min_celsius
float64 max_celsius
uint8 controller_state
uint8 runaway_state
uint8 tune_state
# PID gains in M301 units (P, I, D); 0 for a sensor without a heater.
float32 kp
float32 ki
float32 kd
