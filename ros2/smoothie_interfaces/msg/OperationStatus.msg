uint8 PENDING=0
uint8 RUNNING=1
uint8 CANCEL_REQUESTED=2
uint8 SUCCEEDED=3
uint8 FAILED=4
uint8 ABORTED=5
uint8 CANCELLED=6
OperationId operation
RequestKey request
string<=32 family
string<=32 resource_id
uint8 state
# Progress is meaningful only when progress_known is true.
float32 progress
bool progress_known
Result result
uint64 started_monotonic_ms
uint64 ended_monotonic_ms
uint8 cancelled_by
uint64 completed_fence
bool position_known
NamedValue[<=8] details
# Optional G-code diagnostic tail; true means earlier output was omitted.
string<=256 output_tail
bool output_truncated
