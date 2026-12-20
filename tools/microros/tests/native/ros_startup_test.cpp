// T03 startup cases: admission after configuration, boot identity and snapshots.
#include "MachineSnapshot.h"
#include "RosAdmission.h"
#include "RosConfiguration.h"
#include "RosIdentity.h"
#include <atomic>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <new>
#include <sstream>
#include <string>
#include <thread>

static std::atomic<bool> track_allocations{false};
static std::atomic<size_t> allocation_count{0};
void *operator new(size_t bytes)
{
    if (track_allocations) ++allocation_count;
    if (void *memory = std::malloc(bytes ? bytes : 1)) return memory;
    throw std::bad_alloc();
}
void operator delete(void *memory) noexcept { std::free(memory); }
void operator delete(void *memory, size_t) noexcept { std::free(memory); }

static const char *enabled_config =
    "[micro-ros]\nenable = true\nallow_control = true\nallow_motion = true\n"
    "device_name = prime_one\nagent_address = 192.0.2.10\nclient_key = 0x1234\n";

static RosAdmissionInput healthy(const RosConfigurationResult &config)
{
    RosAdmissionInput in = RosAdmissionInput::from_configuration(config);
    in.network_configured = true;
    in.machine_configured = true;
    in.discovery_ok = true;
    in.identity_ok = true;
    return in;
}

static int config_missing_disabled()
{
    std::istringstream text("[network]\nenable = true\n");
    auto config = RosConfiguration::parse(text, true);
    if (!config.valid || config.configuration.enabled || config.configuration.allow_control) return 1;
    auto decision = RosAdmission::decide(healthy(config));
    if (decision.mode != RosMode::Off) return 2;
    return 0;
}

static int config_invalid_no_control()
{
    // Control flags in an invalid section never survive: settings are disabled.
    std::istringstream text(std::string(enabled_config) + "agent_port = 70000\n");
    auto config = RosConfiguration::parse(text, true);
    const auto &s = config.configuration;
    if (config.valid || s.enabled || s.allow_control || s.allow_motion || s.allow_heaters || s.allow_outputs ||
        s.allow_tools || s.allow_jobs || s.allow_gcode) return 1;
    auto decision = RosAdmission::decide(healthy(config));
    if (decision.mode != RosMode::Unavailable || !std::strstr(decision.reason, "configuration")) return 2;
    return 0;
}

static int config_failure_diagnostics_bootstrap()
{
    std::istringstream text(enabled_config);
    auto config = RosConfiguration::parse(text, true);
    if (!config.valid || !config.configuration.allow_control) return 1;
    auto in = healthy(config);
    if (RosAdmission::decide(in).mode != RosMode::Control) return 2;
    // Machine configuration failed: discovery never ran, diagnostics only.
    in.machine_configured = false;
    in.discovery_ok = false;
    auto decision = RosAdmission::decide(in);
    if (decision.mode != RosMode::Diagnostics || !std::strstr(decision.reason, "machine configuration")) return 3;
    in = healthy(config);
    in.config_errors_reported = true;
    if (RosAdmission::decide(in).mode != RosMode::Diagnostics) return 4;
    in = healthy(config);
    in.firmware_update_failed = true;
    if (RosAdmission::decide(in).mode != RosMode::Diagnostics) return 5;
    in = healthy(config);
    in.discovery_ok = false;
    if (RosAdmission::decide(in).mode != RosMode::Diagnostics) return 6;
    in = healthy(config);
    in.identity_ok = false;
    decision = RosAdmission::decide(in);
    if (decision.mode != RosMode::ReadOnly || !std::strstr(decision.reason, "boot id")) return 7;
    in = healthy(config);
    in.allow_control = false;
    if (RosAdmission::decide(in).mode != RosMode::ReadOnly) return 8;
    in = healthy(config);
    in.network_configured = false;
    if (RosAdmission::decide(in).mode != RosMode::Unavailable) return 9;
    return 0;
}

struct Words {
    const uint32_t *words;
    size_t count, next;
    bool fail_at_end;
};
static bool read_word(void *context, uint32_t *word)
{
    auto *w = static_cast<Words *>(context);
    if (w->next >= w->count) return false;
    *word = w->words[w->next++];
    return true;
}

static int boot_id_cases()
{
    const uint32_t first[] = {0x11111111u, 0x9e3779b9u, 0x7f4a7c15u, 0x6a09e667u, 0xbb67ae85u};
    const uint32_t second[] = {0x22222222u, 0x3c6ef372u, 0xa54ff53au, 0x510e527fu, 0x9b05688cu};
    Words a{first, 5, 0, false}, b{second, 5, 0, false};
    RosIdentity one, two;
    if (one.initialize(read_word, &a) != RosIdentity::Status::Ok || !one.valid()) return 1;
    if (two.initialize(read_word, &b) != RosIdentity::Status::Ok) return 2;
    // Different resets give different nonces; the warm-up word is discarded.
    if (!std::memcmp(one.boot_id(), two.boot_id(), 16)) return 3;
    if (!std::memcmp(one.boot_id(), first, 4)) return 4;
    // Same boot: a session reconnect keeps the nonce and never redraws it.
    uint8_t before[16];
    std::memcpy(before, one.boot_id(), 16);
    Words c{second, 5, 0, false};
    if (one.initialize(read_word, &c) != RosIdentity::Status::AlreadyInitialized) return 5;
    if (std::memcmp(before, one.boot_id(), 16) || c.next) return 6;
    // Source error, repeated word (continuous test) and stuck words fail.
    const uint32_t repeated[] = {0x11111111u, 0x9e3779b9u, 0x9e3779b9u, 0x6a09e667u, 0xbb67ae85u};
    const uint32_t stuck[] = {0x11111111u, 0x00000000u, 0x7f4a7c15u, 0x6a09e667u, 0xbb67ae85u};
    const uint32_t ones[] = {0x11111111u, 0x9e3779b9u, 0xffffffffu, 0x6a09e667u, 0xbb67ae85u};
    Words short_source{first, 3, 0, false}, rep{repeated, 5, 0, false}, zero{stuck, 5, 0, false}, full{ones, 5, 0, false};
    RosIdentity f1, f2, f3, f4;
    if (f1.initialize(read_word, &short_source) != RosIdentity::Status::SourceError || f1.valid()) return 7;
    if (f2.initialize(read_word, &rep) != RosIdentity::Status::HealthFailure || f2.valid()) return 8;
    if (f3.initialize(read_word, &zero) != RosIdentity::Status::HealthFailure) return 9;
    if (f4.initialize(read_word, &full) != RosIdentity::Status::HealthFailure) return 10;
    // A failed identity exposes an all-zero id and is never retried this boot.
    static const uint8_t zeros[16] = {};
    if (std::memcmp(f2.boot_id(), zeros, 16)) return 11;
    Words good{first, 5, 0, false};
    if (f2.initialize(read_word, &good) != RosIdentity::Status::AlreadyInitialized || f2.valid()) return 12;
    if (one.initialize(nullptr, nullptr) != RosIdentity::Status::AlreadyInitialized) return 13;
    RosIdentity none;
    if (none.initialize(nullptr, nullptr) != RosIdentity::Status::SourceError) return 14;
    return 0;
}

struct MutexLock {
    static std::mutex mutex;
    MutexLock() { mutex.lock(); }
    ~MutexLock() { mutex.unlock(); }
};
std::mutex MutexLock::mutex;

static int snapshot_cases()
{
    MachineSnapshot<MutexLock> snapshot;
    MachineState state{};
    if (snapshot.copy_latest(state).status != SnapshotStatus::Empty) return 1;
    std::atomic<bool> stop{false};
    std::thread writer([&] {
        MachineState w{};
        for (uint32_t k = 1; !stop; ++k) {
            w.stamp_ms = k;
            w.axis_count = 3;
            for (size_t i = 0; i < MachineState::max_axes; ++i) {
                w.requested[i] = static_cast<float>(k);
                w.current[i] = static_cast<float>(k) + 0.5f;
                w.current_provenance[i] = FeedbackProvenance::StepEstimate;
            }
            w.requested_valid = w.current_valid = true;
            snapshot.publish(w);
        }
    });
    track_allocations = true;
    uint32_t last = 0;
    for (int n = 0; n < 200000; ++n) {
        auto result = snapshot.copy_latest(state);
        if (result.status == SnapshotStatus::Empty) continue;
        if (result.sequence < last || result.sequence != state.sequence) { stop = true; writer.join(); return 2; }
        last = result.sequence;
        for (size_t i = 0; i < MachineState::max_axes; ++i) {
            // Requested and current positions stay distinct and from one publish.
            if (state.requested[i] != static_cast<float>(state.stamp_ms) ||
                state.current[i] != static_cast<float>(state.stamp_ms) + 0.5f ||
                state.current_provenance[i] != FeedbackProvenance::StepEstimate) { stop = true; writer.join(); return 3; }
        }
    }
    track_allocations = false;
    stop = true;
    writer.join();
    if (!last) return 4;
    if (allocation_count) return 5;
    return 0;
}

int main(int argc, char **argv)
{
    if (argc != 2) return 99;
    const std::string c = argv[1];
    if (c == "config_missing_disabled") return config_missing_disabled();
    if (c == "config_invalid_no_control") return config_invalid_no_control();
    if (c == "config_failure_diagnostics_bootstrap") return config_failure_diagnostics_bootstrap();
    if (c == "boot_id") return boot_id_cases();
    if (c == "snapshot") return snapshot_cases();
    return 98;
}
