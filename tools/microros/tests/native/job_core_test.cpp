// T13: local jobs through Player (native, fake Player/planner).
#include <cstdio>
#include <cstring>
#include <string>

#include "JobCore.h"

namespace {
int failures = 0;
#define CHECK(c)                                                         \
    do {                                                                 \
        if (!(c)) {                                                      \
            std::printf("FAIL %s:%d %s\n", __func__, __LINE__, #c);      \
            ++failures;                                                  \
        }                                                                \
    } while (0)

using JobCore::Status;
using State = OperationState::State;

struct Fake : JobCore::Hardware {
    bool sd = true, open_ok = true, is_playing = false, is_suspended = false, abort_pending = false;
    bool idle = true, halt = false, busy = false;
    uint64_t size = 1000, played = 0;
    int aborts = 0, suspends = 0, resumes = 0, starts = 0;
    std::string started;
    bool sd_present() const override { return sd; }
    bool start(const char *path, uint64_t &s) override
    {
        ++starts;
        if (!open_ok) return false;
        started = path;
        is_playing = true;
        idle = false;
        s = size;
        return true;
    }
    bool playing() const override { return is_playing; }
    bool suspended() const override { return is_suspended; }
    bool suspend() override { ++suspends; return true; }
    bool resume() override { ++resumes; is_suspended = false; return true; }
    void abort() override { ++aborts; abort_pending = true; }
    bool aborting() const override { return abort_pending; }
    bool fence() const override { return idle; }
    uint64_t bytes_played() const override { return played; }
    bool halted() const override { return halt; }
    bool other_busy() const override { return busy; }
    // Player finished reading (EOF) or closed the file after an abort.
    void close_file() { is_playing = false; is_suspended = false; }
};

JobCore::Request run(const char *path, uint32_t timeout = 0)
{
    JobCore::Request r{};
    r.operation = JobCore::run;
    std::strncpy(r.path, path, JobCore::max_path);
    r.timeout_ms = timeout;
    return r;
}

JobCore::Request op(uint8_t operation, uint64_t id)
{
    JobCore::Request r{};
    r.operation = operation;
    r.op_id = id;
    return r;
}

void paths()
{
    CHECK(JobCore::path_valid("/sd/part.gcode"));
    CHECK(JobCore::path_valid("/sd/Part-2_v1.GCODE"));
    CHECK(JobCore::path_valid("/sd/a.nc"));
    CHECK(!JobCore::path_valid(nullptr));
    CHECK(!JobCore::path_valid("/sd/../etc.g"));
    CHECK(!JobCore::path_valid("/sd/sub/part.g"));     // root only
    CHECK(!JobCore::path_valid("/sd/sub\\part.g"));
    CHECK(!JobCore::path_valid("/sd/.hidden.g"));
    CHECK(!JobCore::path_valid("/sd/-v.g"));
    CHECK(!JobCore::path_valid("/sd/config.ini"));     // not a G-code extension
    CHECK(!JobCore::path_valid("/sd/flashme.bin"));
    CHECK(!JobCore::path_valid("/sdx/part.g"));
    CHECK(!JobCore::path_valid("sd/part.g"));
    CHECK(!JobCore::path_valid("/sd/a b.g"));
    CHECK(!JobCore::path_valid("/sd/a*.g"));
    CHECK(!JobCore::path_valid("/sd/a..g"));
    CHECK(!JobCore::path_valid("/sd/.g"));
    CHECK(!JobCore::path_valid("/sd/"));
    std::string longest = "/sd/" + std::string(JobCore::max_path - 4 - 2, 'a') + ".g";
    CHECK(longest.size() == JobCore::max_path && JobCore::path_valid(longest.c_str()));
    std::string too_long = "/sd/" + std::string(JobCore::max_path - 4 - 1, 'a') + ".g";
    CHECK(!JobCore::path_valid(too_long.c_str()));
}

void inventory()
{
    JobCore::Inventory inv;
    const uint32_t g0 = inv.generation();
    inv.begin();
    CHECK(inv.add("/sd/b.g"));
    CHECK(inv.add("/sd/a.gcode"));
    CHECK(!inv.add("/sd/config.ini"));
    CHECK(!inv.add("/sd/../x.g"));
    CHECK(inv.add("/sd/a.gcode"));  // duplicate ignored
    inv.end();
    CHECK(inv.count() == 2);
    CHECK(std::strcmp(inv.at(0), "/sd/a.gcode") == 0 && std::strcmp(inv.at(1), "/sd/b.g") == 0);
    CHECK(inv.generation() == g0 + 1);
    inv.begin();
    inv.add("/sd/b.g");
    inv.add("/sd/a.gcode");
    inv.end();
    CHECK(inv.generation() == g0 + 1);  // same list, same generation
    inv.begin();
    char name[32];
    for (unsigned i = 0; i < JobCore::max_inventory + 5; ++i) {
        std::snprintf(name, sizeof name, "/sd/f%03u.g", i);
        CHECK(inv.add(name) == (i < JobCore::max_inventory));
    }
    inv.end();
    CHECK(inv.count() == JobCore::max_inventory);
    CHECK(inv.generation() == g0 + 2);
    CHECK(std::strcmp(inv.at(JobCore::max_inventory), "") == 0);
}

// RAM budget: one path table plus a few words; the list is built in place and
// the object is zero-initialised so it lands in .bss, not .data.
static_assert(sizeof(JobCore::Inventory) <= JobCore::max_inventory * (JobCore::max_path + 1) + 64,
              "job inventory must hold a single path table");

void inventory_change_detection()
{
    JobCore::Inventory inv;
    const uint32_t g0 = inv.generation();
    CHECK(inv.count() == 0);
    inv.begin();
    inv.end();
    CHECK(inv.generation() == g0);  // empty stays empty
    inv.begin();
    inv.add("/sd/a.g");
    inv.add("/sd/b.g");
    inv.end();
    CHECK(inv.generation() == g0 + 1);
    inv.begin();
    inv.add("/sd/a.g");
    inv.add("/sd/c.g");  // same count, one name differs
    inv.end();
    CHECK(inv.generation() == g0 + 2);
    CHECK(inv.contains("/sd/c.g") && !inv.contains("/sd/b.g") && inv.count() == 2);
    inv.begin();
    inv.end();
    CHECK(inv.count() == 0 && inv.generation() == g0 + 3);  // emptied
}

void refusals()
{
    Fake hw;
    JobCore::Inventory inv;
    inv.begin();
    inv.add("/sd/part.g");
    inv.end();
    JobCore::Core core(hw, inv);
    uint64_t next = 10, id = 0;
    CHECK(core.apply(run("/sd/../part.g"), next, 0, id) == Status::Invalid);
    CHECK(core.apply(run("/sd/other.g"), next, 0, id) == Status::NotConfigured);
    CHECK(core.apply(run("/sd/part.g", 10), next, 0, id) == Status::Invalid);  // timeout too short
    hw.sd = false;
    CHECK(core.apply(run("/sd/part.g"), next, 0, id) == Status::IoError);      // missing SD
    hw.sd = true;
    hw.halt = true;
    CHECK(core.apply(run("/sd/part.g"), next, 0, id) == Status::Faulted);
    hw.halt = false;
    hw.busy = true;
    CHECK(core.apply(run("/sd/part.g"), next, 0, id) == Status::Busy);
    hw.busy = false;
    hw.is_playing = true;  // a legacy play is running
    CHECK(core.apply(run("/sd/part.g"), next, 0, id) == Status::Busy);
    hw.is_playing = false;
    hw.idle = false;       // console motion still queued
    CHECK(core.apply(run("/sd/part.g"), next, 0, id) == Status::Busy);
    hw.idle = true;
    hw.open_ok = false;    // file vanished between listing and opening
    CHECK(core.apply(run("/sd/part.g"), next, 0, id) == Status::IoError);
    CHECK(!core.active() && next == 10 && id == 0);
    CHECK(core.apply(op(9, 1), next, 0, id) == Status::Invalid);
    CHECK(core.apply(op(JobCore::hold, 77), next, 0, id) == Status::HistoryExpired);
    CHECK(hw.starts == 1);
}

void eof_before_fence()
{
    Fake hw;
    JobCore::Inventory inv;
    inv.begin();
    inv.add("/sd/part.g");
    inv.end();
    JobCore::Core core(hw, inv);
    uint64_t next = 10, id = 0;
    CHECK(core.apply(run("/sd/part.g"), next, 0, id) == Status::Ok);
    CHECK(id == 10 && next == 11 && hw.started == "/sd/part.g" && core.active());
    CHECK(core.apply(run("/sd/part.g"), next, 0, id) == Status::Busy);  // one job at a time
    hw.played = 400;
    core.step(10);
    JobCore::Snapshot s;
    core.snapshot(s);
    CHECK(s.op_id == 10 && s.state == JobCore::state_running && s.bytes == 400 && s.total == 1000);
    CHECK(s.progress_known && !s.fence_complete && std::strcmp(s.path, "/sd/part.g") == 0);
    hw.played = 1000;
    hw.close_file();  // EOF: last lines still queued and moving
    core.step(20);
    CHECK(core.find(10)->state == State::Running);
    core.snapshot(s);
    CHECK(s.state == JobCore::state_running && !s.fence_complete);
    hw.idle = true;   // every line executed
    core.step(30);
    CHECK(core.find(10)->state == State::Succeeded && core.find(10)->result == Status::Ok);
    core.snapshot(s);
    CHECK(s.state == JobCore::state_complete && s.fence_complete && s.bytes == 1000);
    CHECK(!core.active());
}

void hold_resume()
{
    Fake hw;
    JobCore::Inventory inv;
    inv.begin();
    inv.add("/sd/part.g");
    inv.end();
    JobCore::Core core(hw, inv);
    uint64_t next = 1, id = 0;
    core.apply(run("/sd/part.g"), next, 0, id);
    uint64_t ignored = 0;
    CHECK(core.apply(op(JobCore::resume, id), next, 1, ignored) == Status::Conflict);  // not held
    CHECK(core.apply(op(JobCore::hold, id), next, 1, ignored) == Status::Ok);
    CHECK(hw.suspends == 1 && core.find(id)->state == State::Holding);
    CHECK(core.apply(op(JobCore::hold, id), next, 1, ignored) == Status::Conflict);
    core.step(2);
    CHECK(core.find(id)->state == State::Holding);
    hw.is_suspended = true;
    hw.idle = true;
    core.step(3);
    CHECK(core.find(id)->state == State::Held);
    JobCore::Snapshot s;
    core.snapshot(s);
    CHECK(s.state == JobCore::state_held);
    core.step(4);
    CHECK(core.find(id)->state == State::Held);  // held is not complete although idle
    CHECK(core.apply(op(JobCore::resume, id), next, 5, ignored) == Status::Ok);
    CHECK(hw.resumes == 1 && core.find(id)->state == State::Running);
    hw.idle = false;
    hw.close_file();
    core.step(6);
    hw.idle = true;
    core.step(7);
    CHECK(core.find(id)->state == State::Succeeded);
    CHECK(core.apply(op(JobCore::hold, id), next, 8, ignored) == Status::Conflict);  // finished
}

void cancel_closes_file()
{
    Fake hw;
    JobCore::Inventory inv;
    inv.begin();
    inv.add("/sd/part.g");
    inv.end();
    JobCore::Core core(hw, inv);
    uint64_t next = 1, id = 0, ignored = 0;
    core.apply(run("/sd/part.g"), next, 0, id);
    CHECK(core.apply(op(JobCore::cancel, id), next, 1, ignored) == Status::Ok);
    CHECK(hw.aborts == 1 && core.find(id)->state == State::Cancelling);
    CHECK(core.cancel(id, 2) == Status::Ok && hw.aborts == 1);  // idempotent
    CHECK(core.apply(run("/sd/part.g"), next, 2, ignored) == Status::Busy);
    hw.close_file();      // Player thread closed the file
    core.step(3);
    CHECK(core.find(id)->state == State::Cancelling);  // still flushing queued lines
    hw.abort_pending = false;
    hw.idle = true;
    core.step(4);
    CHECK(core.find(id)->state == State::Cancelled && core.find(id)->result == Status::Cancelled);
    JobCore::Snapshot s;
    core.snapshot(s);
    CHECK(s.state == JobCore::state_cancelled && !s.fence_complete);
    CHECK(core.cancel(id, 5) == Status::Conflict);
    CHECK(core.apply(run("/sd/part.g"), next, 6, ignored) == Status::Ok);  // free again
}

void timeout_and_halt()
{
    Fake hw;
    JobCore::Inventory inv;
    inv.begin();
    inv.add("/sd/part.g");
    inv.end();
    JobCore::Core core(hw, inv);
    uint64_t next = 1, id = 0;
    core.apply(run("/sd/part.g", 1000), next, 0, id);
    core.step(900);
    CHECK(hw.aborts == 0);
    core.step(1001);
    CHECK(hw.aborts == 1 && core.find(id)->state == State::Running);
    hw.close_file();
    hw.abort_pending = false;
    hw.idle = true;
    core.step(1002);
    CHECK(core.find(id)->state == State::Failed && core.find(id)->result == Status::Timeout);
    JobCore::Snapshot s;
    core.snapshot(s);
    CHECK(s.state == JobCore::state_failed);

    uint64_t second = 0;
    CHECK(core.apply(run("/sd/part.g"), next, 2000, second) == Status::Ok);
    hw.halt = true;
    core.step(2001);
    CHECK(core.find(second)->state == State::Aborted && core.find(second)->result == Status::Aborted);
    CHECK(!core.active());
}

void history()
{
    Fake hw;
    JobCore::Inventory inv;
    inv.begin();
    inv.add("/sd/part.g");
    inv.end();
    JobCore::Core core(hw, inv);
    uint64_t next = 1, first = 0, id = 0;
    for (unsigned n = 0; n < JobCore::op_capacity + 1; ++n) {
        core.apply(run("/sd/part.g"), next, n, id);
        if (n == 0) first = id;
        hw.close_file();
        hw.idle = true;
        core.step(n);
        CHECK(core.find(id)->state == State::Succeeded);
    }
    CHECK(core.find(first) == nullptr);
    CHECK(core.cancel(first, 9) == Status::HistoryExpired);
}
}  // namespace

int main()
{
    paths();
    inventory();
    inventory_change_detection();
    refusals();
    eof_before_fence();
    hold_resume();
    cancel_closes_file();
    timeout_and_halt();
    history();
    std::printf("job core: %d failed checks\n", failures);
    return failures == 0 ? 0 : 1;
}
