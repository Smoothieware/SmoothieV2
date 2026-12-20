#pragma once

#include <cstddef>
#include <cstdint>

#include "CommandContracts.h"
#include "MotionCore.h"
#include "OperationState.h"

// ROS probing and leveling (T10), free of firmware types so it is tested
// natively. A request is validated and accepted at once; the next step()
// runs it (blocking, like G30/G32) through the Hardware binding, which stops
// the move when the cancel flag or the deadline is seen.
namespace ProbeCore {
using SmoothieCommand::Status;
using MotionCore::Op;

constexpr unsigned op_capacity = 4;
constexpr uint8_t probe = 1, level_measure = 2, level_apply = 3, level_calibrate = 4;  // Request.operation
constexpr uint32_t min_timeout_ms = 1000, max_timeout_ms = 600000, default_timeout_ms = 120000;

// Op.detail values (reported as OperationStatus.result.detail text).
enum Detail : uint8_t { detail_none, detail_contact, detail_no_contact, detail_halted, detail_cancelled,
                        detail_timeout, detail_triggered, detail_retract_failed, detail_strategy_failed };

// How a probe move or a strategy run ended. Contact: the probe triggered
// (a strategy: completed); NoContact: travel used up (a strategy: failed).
enum class End : uint8_t { Contact, NoContact, Halted, Cancelled, Timeout };

struct Info {
    bool present;           // a probe is configured
    bool calibration;       // a leveling or calibration strategy is configured
    float max_travel_mm;    // configured probe max_travel
    float max_speed_mm_s;   // fastest allowed probe speed
};

class Hardware {
public:
    virtual const Info &info() const = 0;
    virtual bool triggered() const = 0;
    virtual bool halted() const = 0;
    virtual bool position_known() const = 0;
    // Moves the axis toward the probe until contact, travel, cancel or
    // deadline; moved_mm is the distance travelled (step-derived).
    virtual End probe(uint8_t axis, bool reverse, float speed, float travel, uint32_t timeout_ms,
                      const volatile bool &cancel, float &moved_mm) = 0;
    virtual bool retract() = 0;  // back to the start of the last probe move
    virtual End calibrate(uint32_t timeout_ms, const volatile bool &cancel) = 0;  // configured strategy

protected:
    ~Hardware() = default;
};

struct Request {
    uint8_t operation;
    uint8_t axis;          // 0 X, 1 Y, 2 Z
    bool reverse;
    double speed_mm_s;
    double travel_mm;      // 0: configured max_travel
    uint32_t timeout_ms;   // 0: default
};

class Core {
public:
    explicit Core(Hardware &hw) : hw_(hw) {}
    Status apply(const Request &r, uint64_t &next_op, uint64_t now_ms, uint64_t &op_id);
    void step(uint64_t now_ms);  // runs an accepted probe or strategy (blocking)
    Status cancel(uint64_t op_id, uint64_t now_ms);
    const Op *find(uint64_t op_id) const;
    const Op *history() const { return ops_; }  // op_capacity entries
    bool active() const;  // a probe or strategy is accepted or running

private:
    Op *slot(uint64_t op_id);
    Op &record(uint64_t id, MotionCore::Family f, uint8_t axis, uint64_t now_ms);
    void run(Op &op, uint64_t now_ms);
    void end(Op &op, OperationState::Event e, Status result, uint8_t detail, uint64_t now_ms);
    Hardware &hw_;
    Op ops_[op_capacity]{};
    unsigned next_slot_{0};
    uint64_t pending_{0};
    Request request_{};
    volatile bool cancel_{false};
};
}  // namespace ProbeCore
