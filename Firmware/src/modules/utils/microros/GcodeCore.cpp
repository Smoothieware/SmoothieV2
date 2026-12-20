#include "GcodeCore.h"

#include <cstring>

namespace GcodeCore {
using OperationState::Event;
using OperationState::State;

namespace {
bool digit(char c) { return c >= '0' && c <= '9'; }
char upper(char c) { return c >= 'a' && c <= 'z' ? static_cast<char>(c - 'a' + 'A') : c; }

// Motion and state codes a console client normally sends. Probing, lathe,
// homing variants with switches are typed services; blocking waits (G4,
// M109, M190, M400) would hold the command thread, so use heaters/wait.
bool g_allowed(unsigned code)
{
    switch (code) {
    case 0: case 1: case 2: case 3:            // moves
    case 10:                                   // work offsets (RAM)
    case 17: case 18: case 19: case 20: case 21:
    case 28:                                   // home / park, as on the console
    case 53: case 54: case 55: case 56: case 57: case 58: case 59:
    case 90: case 91: case 92:
        return true;
    default:
        return false;
    }
}

bool m_allowed(unsigned code)
{
    switch (code) {
    case 3: case 4: case 5:                    // spindle / laser
    case 7: case 8: case 9:                    // coolant switches
    case 17: case 18: case 84:                 // motor enable / disable
    case 82: case 83:
    case 104: case 105: case 106: case 107: case 114: case 115: case 119: case 140:
    case 112:                                  // halt (always permitted)
    case 204: case 205: case 220: case 221:   // live tuning, not saved
        return true;
    default:
        return false;
    }
}
}  // namespace

bool well_formed(const char *line, size_t size)
{
    if (line == nullptr || size == 0 || size > max_line) return false;
    for (size_t i = 0; i < size; ++i) {
        const unsigned char c = static_cast<unsigned char>(line[i]);
        if (c < 0x20 || c > 0x7e) return false;
    }
    return true;
}

bool allowed(const char *line)
{
    const char *p = line;
    while (*p == ' ') ++p;
    // A G-code line starts with N, G, M or T and a digit; shell words
    // ("get", "md5sum", "mv"), '$', '!', '~', '?' and bare axis words do not.
    const char first = upper(*p);
    if ((first != 'G' && first != 'M' && first != 'T' && first != 'N') || !digit(p[1])) return false;
    bool any = false;
    for (; *p; ++p) {
        if (*p == ';') break;
        if (*p == '(') {
            while (*p && *p != ')') ++p;
            if (!*p) return false;  // unclosed comment: fail closed
            continue;
        }
        const char letter = upper(*p);
        if (letter == '$' || letter == '!' || letter == '~' || letter == '?') return false;
        if (letter != 'G' && letter != 'M' && letter != 'T') continue;
        if (!digit(p[1])) return false;
        unsigned code = 0;
        const char *q = p + 1;
        while (digit(*q) && code < 100000) code = code * 10 + static_cast<unsigned>(*q++ - '0');
        if (letter == 'G' && !g_allowed(code)) return false;
        if (letter == 'M' && !m_allowed(code)) return false;
        if (letter == 'T' && code > 9) return false;
        any = true;
        p = q - 1;
    }
    return any;
}

void Core::capture(const char *data, size_t n)
{
    Output *o = current_;
    if (o == nullptr || data == nullptr) return;
    o->bytes += static_cast<uint32_t>(n);
    if (n >= tail_bytes) {
        std::memcpy(o->tail, data + (n - tail_bytes), tail_bytes);
        o->tail[tail_bytes] = '\0';
        o->truncated = o->bytes > tail_bytes;
        return;
    }
    const size_t have = std::strlen(o->tail);
    const size_t keep = have + n > tail_bytes ? tail_bytes - n : have;
    if (keep < have) std::memmove(o->tail, o->tail + (have - keep), keep);
    o->truncated = o->bytes > tail_bytes;
    std::memcpy(o->tail + keep, data, n);
    o->tail[keep + n] = '\0';
}

Status Core::apply(const Request &r, uint64_t &next_op, uint64_t now_ms, uint64_t &op_id)
{
    op_id = 0;
    if (r.size > max_line || r.line[r.size] != '\0' || std::strlen(r.line) != r.size || !well_formed(r.line, r.size))
        return Status::Invalid;
    if (!allowed(r.line)) return Status::Unsupported;
    if (hw_.halted()) return Status::Faulted;
    if (hw_.busy()) return Status::Busy;

    const unsigned at = next_slot_;
    next_slot_ = (at + 1) % op_capacity;
    Op &op = ops_[at];
    op = Op{};
    op.id = next_op++;
    op.family = MotionCore::Family::Gcode;
    op.state = State::Accepted;
    op.result = Status::Pending;
    op.started_ms = now_ms;
    (void)OperationState::apply(op.state, Event::Start);
    Output &out = outputs_[at];
    out = Output{};
    out.op_id = op.id;
    op_id = op.id;

    current_ = &out;
    const bool handled = hw_.dispatch(r.line);
    current_ = nullptr;

    op.ended_ms = now_ms;
    op.result = handled ? Status::Ok : Status::Unsupported;
    (void)OperationState::apply(op.state, handled ? Event::Completed : Event::Failed);
    return Status::Ok;  // the request ran; the operation result says how
}

const Op *Core::find(uint64_t op_id) const
{
    if (op_id == 0) return nullptr;
    for (const Op &op : ops_)
        if (op.id == op_id) return &op;
    return nullptr;
}
}  // namespace GcodeCore
