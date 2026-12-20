#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

// Plain types shared by the command path. No ROS headers: the ROS task maps
// the generated messages to these, and the board side static_asserts that
// Status matches smoothie_interfaces/msg/Status.
namespace SmoothieCommand {

enum class Status : uint16_t {
    Ok = 0, Pending = 1, Invalid = 2, NotConfigured = 3, Unsupported = 4,
    NotImplemented = 5, Disabled = 6, NotOwner = 7, Busy = 8, Faulted = 9,
    Expired = 10, Capacity = 11, Conflict = 12, StaleGeneration = 13,
    BootChanged = 14, HistoryExpired = 15, IoError = 16, Cancelled = 17,
    Aborted = 18, Timeout = 19, LocalResetRequired = 20, PositionUnknown = 21,
    NotReady = 22,
};

constexpr size_t id_bytes = 16;

struct RequestKey {
    uint8_t session[id_bytes];
    uint64_t sequence;
};

struct LeaseRef {
    uint8_t boot_id[id_bytes];
    uint64_t lease_id;
    uint32_t epoch;
};

inline bool same_id(const uint8_t *a, const uint8_t *b) { return std::memcmp(a, b, id_bytes) == 0; }

inline bool zero_id(const uint8_t *a)
{
    for (size_t i = 0; i < id_bytes; ++i) if (a[i]) return false;
    return true;
}

// Opcode = (1-based service index in the endpoint manifest) << 8 | the
// request's operation byte (0 for services without one). RequestOutcome
// reports it so a client can tell which fields are meaningful.
constexpr uint16_t opcode(unsigned service_index, uint8_t operation)
{
    return static_cast<uint16_t>(((service_index + 1) << 8) | operation);
}

// Control operations (Control.srv constants).
constexpr uint8_t control_acquire = 1, control_renew = 2, control_release = 3;

// Receipt.ingress values.
enum class Ingress : uint8_t { Queued = 0, Duplicate = 1, Rejected = 2 };

// RequestOutcome.admission values.
enum class Admission : uint8_t { Pending = 0, Accepted = 1, Rejected = 2 };

// 64-bit FNV-1a over canonical payload fields (callers feed fields one by
// one, never raw structs with padding or unused capacity).
struct PayloadHash {
    uint64_t value{1469598103934665603ULL};
    void bytes(const void *data, size_t size)
    {
        const uint8_t *p = static_cast<const uint8_t *>(data);
        for (size_t i = 0; i < size; ++i) {
            value ^= p[i];
            value *= 1099511628211ULL;
        }
    }
    template <typename T> void scalar(T v) { bytes(&v, sizeof v); }
};

}  // namespace SmoothieCommand
