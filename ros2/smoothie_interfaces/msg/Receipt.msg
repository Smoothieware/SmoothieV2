# An ingress receipt is not an admission decision or operation completion.
uint8 QUEUED=0
uint8 DUPLICATE=1
uint8 REJECTED=2
uint8 ingress
uint16 status
RequestKey request
string<=96 detail
