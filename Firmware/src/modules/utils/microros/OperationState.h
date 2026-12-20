#pragma once

#include <cstdint>

// Operation lifecycle (T06). A terminal result is immutable. There is no
// event for a client timeout or a lost response: neither cancels anything.
namespace OperationState {

enum class State : uint8_t {
    Accepted, Running, Holding, Held, Cancelling,
    Succeeded, Cancelled, Failed, Aborted, Indeterminate
};

enum class Event : uint8_t {
    Start,          // first block or step began
    HoldRequested,  // controlled deceleration started
    HoldReached,    // stopped with the remaining plan kept
    Resume,         // same lease, same plan
    CancelRequested,
    CancelDone,     // cancellation finished with its documented effects
    Completed,      // family completion predicate passed
    Failed,         // known failure
    SafetyAbort     // local protection, fault halt or authority loss
};

inline bool terminal(State s)
{
    return s == State::Succeeded || s == State::Cancelled || s == State::Failed || s == State::Aborted ||
           s == State::Indeterminate;
}

// Applies an event; returns false (state unchanged) when it is not allowed.
inline bool apply(State &s, Event e)
{
    if (terminal(s)) return false;
    State next = s;
    switch (e) {
    case Event::SafetyAbort: next = State::Aborted; break;  // always wins over a pending cancel
    case Event::Failed: next = State::Failed; break;
    case Event::Start:
        if (s != State::Accepted) return false;
        next = State::Running;
        break;
    case Event::HoldRequested:
        if (s != State::Running) return false;
        next = State::Holding;
        break;
    case Event::HoldReached:
        if (s != State::Holding) return false;
        next = State::Held;
        break;
    case Event::Resume:
        if (s != State::Held) return false;
        next = State::Running;
        break;
    case Event::CancelRequested:
        if (s == State::Cancelling) return true;  // idempotent
        next = State::Cancelling;
        break;
    case Event::CancelDone:
        if (s != State::Cancelling) return false;
        next = State::Cancelled;
        break;
    case Event::Completed:
        if (s != State::Running) return false;  // a cancel in progress is not reported as success
        next = State::Succeeded;
        break;
    }
    s = next;
    return true;
}

}  // namespace OperationState
