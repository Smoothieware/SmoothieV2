// T14 compatibility G-code: line bounds, allowlist, output tail, operations.
#include "GcodeCore.h"

#include <cstdio>
#include <cstring>
#include <string>

namespace {
int failures = 0;
#define CHECK(c) do { if (!(c)) { std::fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #c); ++failures; } } while (0)
using GcodeCore::Status;

struct Fake : GcodeCore::Hardware {
    bool is_halted = false, is_busy = false, handles = true;
    std::string output;   // what the "command" prints
    std::string last;
    unsigned dispatched = 0;
    GcodeCore::Core *core = nullptr;
    bool halted() const override { return is_halted; }
    bool busy() const override { return is_busy; }
    bool dispatch(const char *line) override
    {
        ++dispatched;
        last = line;
        // Written in small pieces, as OutputStream does.
        for (size_t i = 0; i < output.size(); i += 7)
            core->capture(output.data() + i, output.size() - i < 7 ? output.size() - i : 7);
        return handles;
    }
};

GcodeCore::Request req(const char *line)
{
    GcodeCore::Request r{};
    std::strncpy(r.line, line, sizeof r.line - 1);
    r.size = static_cast<uint8_t>(std::strlen(r.line));
    return r;
}

void bounds()
{
    std::string ok(120, 'X');
    ok[0] = 'G'; ok[1] = '1'; ok[2] = ' ';
    CHECK(GcodeCore::well_formed(ok.data(), 120));
    CHECK(!GcodeCore::well_formed(ok.data(), 121));  // 121 bytes
    CHECK(!GcodeCore::well_formed("", 0));
    CHECK(!GcodeCore::well_formed("G1 X1\nM112", 10));  // embedded LF
    CHECK(!GcodeCore::well_formed("G1 X1\rM5", 8));     // embedded CR
    CHECK(!GcodeCore::well_formed("G1 X1\0M5", 8));     // embedded NUL
    CHECK(!GcodeCore::well_formed("G1\tX1", 5));        // tab
    CHECK(!GcodeCore::well_formed("G1 X1\x7f", 6));
    CHECK(!GcodeCore::well_formed("G1 X\xc3\xa9", 6));  // non-ASCII
}

void allowlist()
{
    struct Case { const char *line; bool ok; };
    const Case cases[] = {
        {"G1 X10 F600", true}, {"g1 x10", true}, {"G0 X1 Y2 Z3", true}, {"G92 E0", true}, {"G92.1", true},
        {"M104 S200", true}, {"M106 S128", true}, {"M3 S1000", true}, {"T1", true}, {"N10 G1 X1*45", true},
        {"G90 G1 X1 ; move", true}, {"M114", true}, {"M112", true}, {"G1 X1 (comment) Y2", true},
        // shell words and realtime characters
        {"get pos", false}, {"md5sum /sd/a.g", false}, {"rm /sd/config.ini", false}, {"flash", false},
        {"reset", false}, {"dfu", false}, {"config-set sd a b", false}, {"mem", false}, {"$H", false},
        {"$X", false}, {"!", false}, {"~", false}, {"?", false}, {"X10", false}, {"", false}, {"; only", false},
        {"G1 X1 ! ", false},
        // file, job, configuration, update and halt-recovery codes
        {"M20", false}, {"M23 a.g", false}, {"M24", false}, {"M28 a.g", false}, {"M29", false},
        {"M30 a.g", false}, {"M32 a.g", false}, {"M500", false}, {"M501", false}, {"M502", false},
        {"M503", false}, {"M997", false}, {"M999", false}, {"M600", false}, {"M601", false},
        // blocking waits and typed-only families
        {"G4 P1000", false}, {"M109 S200", false}, {"M190 S60", false}, {"M400", false}, {"G30", false},
        {"G38.2 Z-5", false}, {"G32", false}, {"G33 K1", false},
        // one forbidden code anywhere refuses the whole line
        {"G1 X1 M500", false}, {"M105M999", false}, {"G1 X1 (ok) M28 a", false}, {"G1 X1 (unclosed", false},
        {"T12", false}, {"G1 M", false}, {"G99999999999 X1", false},
    };
    for (const Case &c : cases)
        if (GcodeCore::allowed(c.line) != c.ok) {
            std::fprintf(stderr, "'%s' expected %s\n", c.line, c.ok ? "allowed" : "refused");
            ++failures;
        }
}

void operations()
{
    Fake hw;
    GcodeCore::Core core(hw);
    hw.core = &core;
    uint64_t next = 40, id = 0;

    hw.output = "ok\n";
    CHECK(core.apply(req("G1 X10"), next, 5, id) == Status::Ok);
    CHECK(id == 40 && next == 41 && hw.last == "G1 X10");
    const GcodeCore::Op *op = core.find(40);
    CHECK(op != nullptr && op->family == MotionCore::Family::Gcode);
    CHECK(op->state == OperationState::State::Succeeded && op->result == Status::Ok);
    CHECK(std::strcmp(core.outputs()[0].tail, "ok\n") == 0 && core.outputs()[0].bytes == 3);
    CHECK(!core.outputs()[0].truncated && core.outputs()[0].op_id == 40);

    // Refusals start no operation and never dispatch.
    const unsigned before = hw.dispatched;
    CHECK(core.apply(req("M500"), next, 6, id) == Status::Unsupported && id == 0);
    GcodeCore::Request bad = req("G1 X1");
    bad.line[2] = '\n';
    CHECK(core.apply(bad, next, 6, id) == Status::Invalid);
    bad = req("G1 X1");
    bad.size = 3;  // size disagrees with the text (embedded NUL / truncation)
    CHECK(core.apply(bad, next, 6, id) == Status::Invalid);
    hw.is_busy = true;
    CHECK(core.apply(req("G1 X2"), next, 6, id) == Status::Busy);
    hw.is_busy = false;
    hw.is_halted = true;
    CHECK(core.apply(req("G1 X2"), next, 6, id) == Status::Faulted);
    hw.is_halted = false;
    CHECK(hw.dispatched == before && next == 41);

    // Long output: only the tail is kept, flagged, with the full count.
    hw.output.clear();
    for (int i = 0; i < 40; ++i) hw.output += "line " + std::to_string(i) + "\n";
    CHECK(core.apply(req("M115"), next, 7, id) == Status::Ok && id == 41);
    const GcodeCore::Output &o = core.outputs()[1];
    CHECK(o.truncated && o.bytes == hw.output.size());
    CHECK(std::strlen(o.tail) == GcodeCore::tail_bytes);
    CHECK(hw.output.compare(hw.output.size() - GcodeCore::tail_bytes, GcodeCore::tail_bytes, o.tail) == 0);

    // Exactly tail_bytes is not truncated; one more is.
    hw.output.assign(GcodeCore::tail_bytes, 'a');
    CHECK(core.apply(req("M114"), next, 8, id) == Status::Ok && !core.outputs()[2].truncated);
    hw.output.assign(GcodeCore::tail_bytes + 1, 'b');
    CHECK(core.apply(req("M114"), next, 8, id) == Status::Ok && core.outputs()[3].truncated);

    // Not handled by any module: the operation fails Unsupported.
    hw.handles = false;
    hw.output = "";
    CHECK(core.apply(req("M107"), next, 9, id) == Status::Ok && id == 44);
    op = core.find(44);
    CHECK(op != nullptr && op->state == OperationState::State::Failed && op->result == Status::Unsupported);
    // History holds four; the oldest (40) is gone, its output slot reused.
    CHECK(core.find(40) == nullptr && core.find(41) != nullptr);
    CHECK(core.outputs()[0].op_id == 44 && core.outputs()[0].bytes == 0);

    // Output outside a running line is ignored.
    core.capture("stray", 5);
    CHECK(core.outputs()[0].bytes == 0);
}
}  // namespace

int main()
{
    bounds();
    allowlist();
    operations();
    std::printf("gcode core: %d failed checks\n", failures);
    return failures == 0 ? 0 : 1;
}
