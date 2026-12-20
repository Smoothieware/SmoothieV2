#pragma once

#include <cstddef>
#include <cstdint>

#include "CommandContracts.h"
#include "MotionCore.h"
#include "OperationState.h"

// Opt-in compatibility G-code (T14, gcode/send), free of firmware types.
// One line of at most 120 bytes, checked against an allowlist, dispatched on
// the command thread like a console line. The operation means "the command
// was handled", never "the motion it queued has finished". Console output is
// kept in a firmware-owned tail (OperationStatus.output_tail), with the
// total byte count and a truncation flag; nothing parses it.
namespace GcodeCore {
using SmoothieCommand::Status;
using MotionCore::Op;

constexpr size_t max_line = 120;
constexpr size_t tail_bytes = 256;  // OperationStatus.output_tail bound
constexpr unsigned op_capacity = 4;

// Structural check at ingress: 1..120 bytes, printable ASCII only (no CR,
// LF, NUL, tab or other control byte, so no multi-line injection).
bool well_formed(const char *line, size_t size);
// Allowlist: G-code words only; every G and M code on the line must be
// allowed. Shell commands, '$' and realtime characters, file and job codes,
// configuration save, firmware update, M999 and blocking waits are refused.
bool allowed(const char *line);

class Hardware {
public:
    virtual bool halted() const = 0;
    virtual bool busy() const = 0;               // a ROS operation or job runs
    virtual bool dispatch(const char *line) = 0; // command thread; output goes to capture()
protected:
    ~Hardware() = default;
};

struct Output {
    uint64_t op_id;
    char tail[tail_bytes + 1];
    uint32_t bytes;   // total bytes the command wrote
    bool truncated;   // bytes > tail_bytes: only the last tail_bytes are kept
};

struct Request {
    char line[max_line + 1];
    uint8_t size;
};

class Core {
public:
    explicit Core(Hardware &hw) : hw_(hw) {}
    // Runs the line; the operation ends before apply() returns.
    Status apply(const Request &r, uint64_t &next_op, uint64_t now_ms, uint64_t &op_id);
    void capture(const char *data, size_t n);  // output of the running line
    const Op *find(uint64_t op_id) const;
    const Op *history() const { return ops_; }        // op_capacity entries
    const Output *outputs() const { return outputs_; } // same order as history()

private:
    Hardware &hw_;
    Op ops_[op_capacity]{};
    Output outputs_[op_capacity]{};
    unsigned next_slot_{0};
    Output *current_{nullptr};
};
}  // namespace GcodeCore
