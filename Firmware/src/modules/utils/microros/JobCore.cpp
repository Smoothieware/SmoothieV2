#include "JobCore.h"

#include <cctype>
#include <cstring>

namespace JobCore {
using OperationState::Event;
using OperationState::State;

namespace {
bool ends_with(const char *s, size_t n, const char *ext)
{
    const size_t e = std::strlen(ext);
    if (n <= e) return false;
    for (size_t i = 0; i < e; ++i)
        if (std::tolower(static_cast<unsigned char>(s[n - e + i])) != ext[i]) return false;
    return true;
}
}  // namespace

bool path_valid(const char *path)
{
    if (path == nullptr || std::strncmp(path, "/sd/", 4) != 0) return false;
    const size_t n = std::strlen(path);
    if (n > max_path || n <= 4) return false;
    const char *name = path + 4;
    if (name[0] == '.' || name[0] == '-') return false;  // hidden file or option-like name
    for (const char *c = name; *c != '\0'; ++c) {
        const bool ok = std::isalnum(static_cast<unsigned char>(*c)) || *c == '_' || *c == '-' || *c == '.';
        if (!ok) return false;                               // also rejects '/', spaces, wildcards
        if (*c == '.' && c[1] == '.') return false;
    }
    static const char *const exts[] = {".g", ".gc", ".gcode", ".nc", ".ngc", ".tap"};
    for (const char *e : exts)
        if (ends_with(path, n, e)) return true;
    return false;
}

bool Inventory::add(const char *path)
{
    if (!path_valid(path) || count_ >= max_inventory) return false;
    // Insertion sort; duplicates ignored.
    unsigned at = 0;
    while (at < count_ && std::strcmp(paths_[at], path) < 0) ++at;
    if (at < count_ && std::strcmp(paths_[at], path) == 0) return true;
    for (unsigned i = count_; i > at; --i) std::memcpy(paths_[i], paths_[i - 1], sizeof paths_[i]);
    std::strncpy(paths_[at], path, max_path);
    paths_[at][max_path] = '\0';
    ++count_;
    return true;
}

uint64_t Inventory::fingerprint() const
{
    if (count_ == 0) return 0;
    uint64_t hash = 14695981039346656037ull;
    for (unsigned i = 0; i < count_; ++i) {
        for (const char *c = paths_[i]; *c != '\0'; ++c) hash = (hash ^ static_cast<uint8_t>(*c)) * 1099511628211ull;
        hash = (hash ^ 0xffu) * 1099511628211ull;  // separator, so "ab","c" differs from "a","bc"
    }
    return hash;
}

void Inventory::end()
{
    const uint64_t now = fingerprint();
    if (now == published_fingerprint_) return;
    published_fingerprint_ = now;
    ++changes_;
}

bool Inventory::contains(const char *path) const
{
    for (unsigned i = 0; i < count_; ++i)
        if (std::strcmp(paths_[i], path) == 0) return true;
    return false;
}

Status Core::apply(const Request &r, uint64_t &next_op, uint64_t now_ms, uint64_t &op_id)
{
    op_id = 0;
    if (r.operation == JobCore::cancel) return this->cancel(r.op_id, now_ms);
    if (r.operation == hold || r.operation == resume) {
        Op *op = slot(r.op_id);
        if (op == nullptr) return Status::HistoryExpired;
        if (op->id != running_) return Status::Conflict;
        if (hw_.halted()) return Status::Faulted;
        if (r.operation == hold) {
            if (op->state != State::Running || stopping_ != 0 || !hw_.playing()) return Status::Conflict;
            if (!hw_.suspend()) return Status::Busy;
            (void)OperationState::apply(op->state, Event::HoldRequested);
            return Status::Ok;
        }
        if (op->state != State::Held) return Status::Conflict;
        if (!hw_.resume()) return Status::Busy;
        (void)OperationState::apply(op->state, Event::Resume);
        return Status::Ok;
    }
    if (r.operation != run) return Status::Invalid;
    char path[max_path + 1];
    std::memcpy(path, r.path, sizeof path);
    path[max_path] = '\0';
    if (!path_valid(path)) return Status::Invalid;
    if (r.timeout_ms != 0 && (r.timeout_ms < 1000 || r.timeout_ms > max_timeout_ms)) return Status::Invalid;
    if (!hw_.sd_present()) return Status::IoError;
    if (!inventory_.contains(path)) return Status::NotConfigured;  // only approved files run
    if (hw_.halted()) return Status::Faulted;
    if (running_ != 0 || hw_.playing() || hw_.aborting() || hw_.other_busy() || !hw_.fence()) return Status::Busy;
    uint64_t size = 0;
    if (!hw_.start(path, size)) return Status::IoError;

    unsigned at = next_slot_;
    for (unsigned n = 0; n < op_capacity; ++n, at = (at + 1) % op_capacity)
        if (ops_[at].id == 0 || OperationState::terminal(ops_[at].state)) break;
    next_slot_ = (at + 1) % op_capacity;
    Op &op = ops_[at];
    op = Op{};
    op.id = next_op++;
    op.family = MotionCore::Family::Job;
    op.state = State::Accepted;
    op.result = Status::Pending;
    op.started_ms = now_ms;
    (void)OperationState::apply(op.state, Event::Start);
    running_ = last_ = op.id;
    deadline_ms_ = r.timeout_ms == 0 ? 0 : now_ms + r.timeout_ms;
    stopping_ = 0;
    std::memcpy(path_, path, sizeof path_);
    total_ = size;
    bytes_ = 0;
    op_id = op.id;
    return Status::Ok;
}

void Core::step(uint64_t now_ms)
{
    Op *op = slot(running_);
    if (op == nullptr) return;
    if (hw_.playing()) bytes_ = hw_.bytes_played();
    if (hw_.halted()) {  // Player aborts its own file on halt
        stopping_ = 0;
        end(*op, Event::SafetyAbort, Status::Aborted, detail_halted, now_ms);
        return;
    }
    const bool drained = !hw_.playing() && !hw_.aborting() && hw_.fence();
    if (stopping_ != 0) {
        if (!drained) return;
        if (stopping_ == 1) end(*op, Event::CancelDone, Status::Cancelled, detail_cancelled, now_ms);
        else end(*op, Event::Failed, Status::Timeout, detail_timeout, now_ms);
        stopping_ = 0;
        return;
    }
    if (op->state == State::Holding && hw_.suspended()) (void)OperationState::apply(op->state, Event::HoldReached);
    if (op->state == State::Held || op->state == State::Holding) return;
    if (deadline_ms_ != 0 && now_ms > deadline_ms_) {
        stopping_ = 2;
        hw_.abort();
        return;
    }
    if (drained) {  // EOF alone is not success: every sent line has executed
        bytes_ = total_;
        end(*op, Event::Completed, Status::Ok, detail_done, now_ms);
    }
}

Status Core::cancel(uint64_t op_id, uint64_t now_ms)
{
    Op *op = slot(op_id);
    if (op == nullptr) return Status::HistoryExpired;
    if (OperationState::terminal(op->state)) return Status::Conflict;
    if (stopping_ == 0) {
        (void)OperationState::apply(op->state, Event::CancelRequested);
        stopping_ = 1;
        hw_.abort();  // Player closes its file and flushes its queued lines
    }
    step(now_ms);
    return Status::Ok;
}

const Op *Core::find(uint64_t op_id) const { return const_cast<Core *>(this)->slot(op_id); }

void Core::snapshot(Snapshot &out) const
{
    out = Snapshot{};
    const Op *op = find(last_);
    if (op == nullptr) return;
    out.op_id = op->id;
    std::memcpy(out.path, path_, sizeof out.path);
    out.total = total_;
    out.bytes = bytes_;
    out.progress_known = total_ > 0;
    switch (op->state) {
    case State::Held: out.state = state_held; break;
    case State::Succeeded: out.state = state_complete; break;
    case State::Cancelled: out.state = state_cancelled; break;
    case State::Failed:
    case State::Aborted:
    case State::Indeterminate: out.state = state_failed; break;
    default: out.state = state_running; break;
    }
    out.fence_complete = op->state == State::Succeeded;
}

Op *Core::slot(uint64_t op_id)
{
    if (op_id == 0) return nullptr;
    for (Op &op : ops_)
        if (op.id == op_id) return &op;
    return nullptr;
}

void Core::end(Op &op, Event e, Status result, uint8_t detail, uint64_t now_ms)
{
    if (e == Event::CancelDone) (void)OperationState::apply(op.state, Event::CancelRequested);
    if (!OperationState::apply(op.state, e)) return;
    op.result = result;
    op.detail = detail;
    op.ended_ms = now_ms;
    if (op.id == running_) running_ = 0;
}
}  // namespace JobCore
