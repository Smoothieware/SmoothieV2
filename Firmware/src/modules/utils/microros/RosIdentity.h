#pragma once

#include <cstdint>

// Per-boot nonce reported as info.boot_id. Drawn once per boot from the
// hardware RNG and kept for every later session reconnect. Never derived from
// the device UID or time. A failed draw leaves an all-zero id; startup then
// admits read-only operation only (RosAdmission).
class RosIdentity {
public:
    enum class Status : uint8_t { Ok, SourceError, HealthFailure, AlreadyInitialized };
    // Returns false on a hardware error (seed or clock error, timeout).
    using ReadWord = bool (*)(void *context, uint32_t *word);

    // First call per boot draws the id; later calls change nothing.
    Status initialize(ReadWord read, void *context);
    bool valid() const { return valid_; }
    const uint8_t *boot_id() const { return id_; }

private:
    uint8_t id_[16]{};
    bool attempted_{false}, valid_{false};
};
