#pragma once
#ifdef SMOOTHIE_MICROROS
#include "RosAllocator.h"
#include <rcl/context.h>
#include <rcl/init_options.h>
#include <rcl/node.h>
#include <rcl/time.h>
#include <rmw_microros/custom_transport.h>

class RosMemory;

// ROS-task-only ownership of the middleware context, steady clock and node.
// The session owns the pool, transport and all endpoint/executor objects. It
// installs the pool's default allocator while middleware is quiescent, keeps
// transport args alive through acknowledged socket closure, and finalizes
// endpoints/executor before stop(). This class never resets the pool.
class RosContext {
public:
    struct Configuration {
        uint32_t domain_id, client_key;
        const char *node_name, *node_namespace;
        void *transport_args;
        open_custom_func open;
        close_custom_func close;
        write_custom_func write;
        read_custom_func read;
    };
    enum class Result { Ready, Stopped, InvalidConfiguration, AllocatorMismatch,
                        Busy, InitializationFailed, CleanupFailed };
    enum class Stage { None, Options, Configuration, Context, Clock, Node, Cleanup };

    explicit RosContext(RosMemory &memory) noexcept;
    RosContext(const RosContext &) = delete;
    RosContext &operator=(const RosContext &) = delete;
    Result start(const Configuration &configuration);
    Result stop();
    bool ready() const noexcept { return ready_; }
    bool default_allocator_matches() const;
    Stage failure_stage() const noexcept { return failure_stage_; }
    // Raw rcl or rmw return code, interpreted using the recorded stage.
    int status() const noexcept { return status_; }
    rcl_node_t *node() noexcept { return ready_ ? &node_ : nullptr; }
    rcl_context_t *context() noexcept { return ready_ ? &context_ : nullptr; }
    rcl_clock_t *clock() noexcept { return ready_ ? &clock_ : nullptr; }
    // Stable address for executor/timer APIs that retain an allocator pointer.
    rcl_allocator_t *allocator() noexcept { return &allocator_; }

private:
    Result fail(Stage stage, int status);
    Result cleanup_failed(int status);
    rcl_allocator_t allocator_;
    rcl_init_options_t options_;
    rcl_context_t context_;
    rcl_clock_t clock_{};
    rcl_node_t node_;
    bool options_live_{false}, context_live_{false}, clock_live_{false}, node_live_{false};
    bool ready_{false}, quarantined_{false};
    Stage failure_stage_{Stage::None};
    int status_{0};
};
#endif
