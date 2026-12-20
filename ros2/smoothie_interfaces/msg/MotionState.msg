SampleStamp stamp
string<=32[<=6] axis_names
# Positions are metres for linear axes and radians for rotary axes.
float64[<=6] requested_positions
float64[<=6] step_positions
uint16 queued_blocks
uint16 queued_capacity
uint16 active_blocks
uint64 accepted_fence
uint64 completed_fence
float64 linear_feedrate
float64 angular_feedrate
bool held
bool stopping
uint8 position_known_mask
string<=32 motion_mode
string<=32 compensation_frame
# Percent of the programmed feed applied to G-code lines (M220); 0 when unknown.
float64 feed_override_percent
