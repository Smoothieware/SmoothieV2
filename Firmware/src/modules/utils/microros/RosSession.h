#pragma once

#include <cstdint>

#include "RosReconnectSchedule.h"

// One micro-ROS session, driven by the ROS task with step(now_ms). Stack is
// injected so that native tests can run every path; on the board it wraps
// Network::snapshot_state(), the Agent pings, RosContext, RosEntities and
// RosWaitSet. Required members:
//   bool link_up();          link and address present (network snapshot)
//   bool ping_agent();       reachability check before any session exists
//   bool ping_session();     liveness of the open session, same transport
//   bool start_context(), start_entities(), start_wait_set();
//   bool stop_wait_set(), stop_entities(bool session_lost), stop_context();
// stop_entities(true) must shorten the middleware destroy timeout first: with
// a lost Agent, each entity would otherwise block for its full timeout.
// A stop that fails leaves objects that may still use the arena, so the
// session is quarantined and never restarted until reboot.
template <typename Stack>
class RosSession {
public:
    enum class State : uint8_t { WaitingLink, WaitingAgent, Active, Quarantined };
    static constexpr uint32_t ping_interval_ms = 1000;

    RosSession(Stack &stack, uint32_t client_key) : stack_(stack), schedule_(client_key) {}
    RosSession(const RosSession &) = delete;
    RosSession &operator=(const RosSession &) = delete;

    void step(uint64_t now_ms)
    {
        if (state_ == State::Quarantined) return;
        if (state_ == State::Active) {
            if (!stack_.link_up()) {
                lose(now_ms);
                return;
            }
            if (now_ms - last_ping_ms_ >= ping_interval_ms) {
                last_ping_ms_ = now_ms;
                if (!stack_.ping_session()) lose(now_ms);
            }
            return;
        }
        if (!stack_.link_up()) {
            state_ = State::WaitingLink;
            return;
        }
        state_ = State::WaitingAgent;
        if (!schedule_.ready(now_ms)) return;
        if (!stack_.ping_agent()) {
            schedule_.failed(now_ms);
            return;
        }
        if (!start()) {
            if (state_ != State::Quarantined) schedule_.failed(now_ms);
            return;
        }
        state_ = State::Active;
        last_ping_ms_ = now_ms;
        ++sessions_;
        schedule_.connected(now_ms);
    }

    State state() const { return state_; }
    uint32_t sessions() const { return sessions_; }

private:
    // Starts in order; on failure stops only what started, in reverse.
    bool start()
    {
        if (!stack_.start_context()) return false;
        if (!stack_.start_entities()) {
            if (!stack_.stop_context()) state_ = State::Quarantined;
            return false;
        }
        if (!stack_.start_wait_set()) {
            unwind(false, false);
            return false;
        }
        return true;
    }

    // Reverse teardown; stops at the first failure so that nothing below a
    // still-live object is released.
    bool unwind(bool wait_set_live, bool session_lost)
    {
        if ((wait_set_live && !stack_.stop_wait_set()) ||
            !stack_.stop_entities(session_lost) || !stack_.stop_context()) {
            state_ = State::Quarantined;
            return false;
        }
        return true;
    }

    void lose(uint64_t now_ms)
    {
        if (!unwind(true, true)) return;
        schedule_.disconnected(now_ms);
        state_ = stack_.link_up() ? State::WaitingAgent : State::WaitingLink;
    }

    Stack &stack_;
    RosReconnectSchedule schedule_;
    State state_{State::WaitingLink};
    uint64_t last_ping_ms_{0};
    uint32_t sessions_{0};
};
