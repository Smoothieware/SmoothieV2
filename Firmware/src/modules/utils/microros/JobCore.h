#pragma once

#include <cstddef>
#include <cstdint>

#include "CommandContracts.h"
#include "MotionCore.h"
#include "OperationState.h"

// ROS local jobs (T13), free of firmware types so it is tested natively.
// Player owns the file, its reader thread and the suspend/resume behaviour;
// this core only starts, holds, resumes and cancels it, and reports a job
// complete once the file is closed AND every line it sent has executed.
namespace JobCore {
using SmoothieCommand::Status;
using MotionCore::Op;

constexpr size_t max_path = 96;
constexpr unsigned op_capacity = 4, max_inventory = 32;
constexpr uint32_t max_timeout_ms = 7u * 24u * 3600u * 1000u;
// JobControl.operation
constexpr uint8_t run = 1, hold = 2, resume = 3, cancel = 4;
// JobState.state
constexpr uint8_t state_none = 0, state_running = 1, state_held = 2, state_complete = 3, state_failed = 4,
                  state_cancelled = 5;
enum Detail : uint8_t { detail_none, detail_done, detail_halted, detail_cancelled, detail_timeout };

// "/sd/<name>.<ext>": the SD root only, [A-Za-z0-9_-] plus single dots, an
// approved G-code extension, no hidden or config file, at most max_path bytes.
bool path_valid(const char *path);

// Approved job files: the valid names found in the SD root, sorted.
class Inventory {
public:
    // One table, built in place: the list is empty between begin() and end(),
    // so only the thread that scans may read it (the command thread; the ROS
    // task reads a mirror). All fields start at zero so the object is .bss.
    void begin() { count_ = 0; }
    bool add(const char *path);  // false: invalid or full (ignored)
    void end();                  // generation changes if the list differs from the previous one
    unsigned count() const { return count_; }
    const char *at(unsigned i) const { return i < count_ ? paths_[i] : ""; }
    bool contains(const char *path) const;
    uint32_t generation() const { return changes_ + 1; }

private:
    uint64_t fingerprint() const;  // FNV-1a over the paths; 0 for an empty list
    char paths_[max_inventory][max_path + 1]{};
    unsigned count_{0};
    uint32_t changes_{0};
    uint64_t published_fingerprint_{0};
};

class Hardware {
public:
    virtual bool sd_present() const = 0;
    virtual bool start(const char *path, uint64_t &size) = 0;  // Player opens and plays it
    virtual bool playing() const = 0;      // the file is open (read or suspended)
    virtual bool suspended() const = 0;    // Player's suspend completed
    virtual bool suspend() = 0;
    virtual bool resume() = 0;
    virtual void abort() = 0;
    virtual bool aborting() const = 0;     // abort still flushing
    virtual bool fence() const = 0;        // command queue empty and planner idle
    virtual uint64_t bytes_played() const = 0;
    virtual bool halted() const = 0;
    virtual bool other_busy() const = 0;   // another ROS operation runs

protected:
    ~Hardware() = default;
};

struct Request {
    uint8_t operation;
    char path[max_path + 1];
    uint64_t op_id;        // HOLD/RESUME/CANCEL: the job's operation
    uint32_t timeout_ms;   // RUN; 0: none
};

struct Snapshot {
    uint64_t op_id;
    char path[max_path + 1];
    uint64_t bytes, total;
    bool progress_known;
    uint8_t state;         // state_*
    bool fence_complete;
};

class Core {
public:
    Core(Hardware &hw, const Inventory &inventory) : hw_(hw), inventory_(inventory) {}
    Status apply(const Request &r, uint64_t &next_op, uint64_t now_ms, uint64_t &op_id);
    void step(uint64_t now_ms);
    Status cancel(uint64_t op_id, uint64_t now_ms);
    const Op *find(uint64_t op_id) const;
    const Op *history() const { return ops_; }  // op_capacity entries
    bool active() const { return running_ != 0; }
    bool owns_lines() const { return running_ != 0; }  // Player lines belong to a ROS job
    void snapshot(Snapshot &out) const;

private:
    Op *slot(uint64_t op_id);
    void end(Op &op, OperationState::Event e, Status result, uint8_t detail, uint64_t now_ms);
    Hardware &hw_;
    const Inventory &inventory_;
    Op ops_[op_capacity]{};
    unsigned next_slot_{0};
    uint64_t running_{0}, last_{0};
    uint64_t deadline_ms_{0};
    uint8_t stopping_{0};  // 1 cancel, 2 timeout
    char path_[max_path + 1]{};
    uint64_t total_{0}, bytes_{0};
};
}  // namespace JobCore
