# All mutating requests carry a current boot identity, generation and request key.
uint16 interface_major
uint8[16] expected_boot_id
uint32 registry_generation
RequestKey request
LeaseRef lease
# Deadline starts at ingress and is rechecked before side effects.
uint32 valid_for_ms
