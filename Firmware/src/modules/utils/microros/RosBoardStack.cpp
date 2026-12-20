#include "RosBoardStack.h"

#ifdef SMOOTHIE_MICROROS
#include "NetworkState.h"
#include "RosCustomTransport.h"
#include "RosTrace.h"

#include "FreeRTOS.h"
#include "task.h"

#include <rcl/context.h>
#include <rcl/error_handling.h>
#include <rcl/publisher.h>
#include <rmw_microros/custom_transport.h>
#include <rmw_microros/ping.h>
#include <rmw_microros/timing.h>

#include <cstddef>

// Generated in the build folder (Rakefile): typed storage and the NOT_READY
// replies in the entity table's service order.
#include "RosServiceReplies.inc"

namespace {
// One short attempt per ping: the session's own backoff spaces retries, and
// the ROS task must stay responsive to link loss and admission changes.
constexpr int ping_timeout_ms = 100;
constexpr uint8_t ping_attempts = 1;
// One request, response or topic sample at a time; sized for the largest
// storage type of either.
constexpr size_t shared_buffer_bytes = reply_buffer_bytes > publisher_buffer_bytes ? reply_buffer_bytes
                                                                                    : publisher_buffer_bytes;
alignas(std::max_align_t) unsigned char reply_buffer[shared_buffer_bytes] __attribute__((section(".dtcm_bss")));  // outside the heap region
constexpr size_t reply_count = sizeof(reply_not_ready_table) / sizeof(reply_not_ready_table[0]);
static_assert(ros_service_count <= RosBoardStack::max_services, "handler table too small");
}

RosBoardStack::RosBoardStack(RosMemory &memory, const Settings &settings)
    : context_(memory), settings_(settings) {}

void RosBoardStack::bind_owner()
{
    owner_task_ = xTaskGetCurrentTaskHandle();
    // Default transport for the pre-session Agent ping. A probe's close only
    // releases its claim (FreeRtosUdpTransport::close), so the bound socket
    // stays for the session that follows.
    (void)rmw_uros_set_custom_transport(false, &transport_, RosCustomTransport::open,
                                        RosCustomTransport::close, RosCustomTransport::write,
                                        RosCustomTransport::read);
}

bool RosBoardStack::owner()
{
    if (owner_task_ != nullptr && xTaskGetCurrentTaskHandle() == owner_task_) return true;
    ++foreign_calls_;
    return false;
}

bool RosBoardStack::link_up()
{
    if (!owner()) return false;
    const SmoothieNetwork::Snapshot snapshot = SmoothieNetwork::current_snapshot();
    transport_.observe_network(snapshot.up, snapshot.generation);
    return snapshot.up;
}

bool RosBoardStack::socket_ready()
{
    (void)transport_.begin(settings_.agent_address, settings_.agent_port);  // only from Closed
    switch (transport_.poll_open()) {
    case FreeRtosUdpTransport::OpenResult::Ready: return true;
    case FreeRtosUdpTransport::OpenResult::Pending: return false;
    default:
        (void)transport_.close();  // drives a pending or failed close towards Closed
        return false;
    }
}

bool RosBoardStack::ping_agent()
{
    ros_trace().step = 20;
    const bool ok = owner() && socket_ready() && rmw_uros_ping_agent(ping_timeout_ms, ping_attempts) == RMW_RET_OK;
    if (ok) ++ros_trace().pings_ok; else ++ros_trace().pings_failed;
    return ok;
}

bool RosBoardStack::ping_session()
{
    return owner() && rmw_uros_ping_agent(ping_timeout_ms, ping_attempts) == RMW_RET_OK;
}

bool RosBoardStack::start_context()
{
    ros_trace().step = 30;
    if (!owner()) { ros_trace().step = 31; return false; }
    if (!socket_ready()) { ros_trace().step = 32; return false; }
    ros_trace().step = 33;
    const RosContext::Configuration configuration{
        settings_.domain_id, settings_.client_key, settings_.node_name, "/", &transport_,
        RosCustomTransport::open, RosCustomTransport::close, RosCustomTransport::write,
        RosCustomTransport::read};
    return context_.start(configuration) == RosContext::Result::Ready;
}

bool RosBoardStack::start_entities()
{
    ros_trace().step = 40;
    const bool ok = owner() && entities_.start(context_) == RosEntities::Result::Ready;
    ros_trace().step = ok ? 41 : 140;
    return ok;
}

bool RosBoardStack::start_wait_set()
{
    ros_trace().step = 50;
    const bool ok = owner() && wait_set_.start(context_, entities_) == RosWaitSet::Result::Ready;
    ros_trace().step = ok ? 51 : 150;
    return ok;
}

bool RosBoardStack::stop_wait_set()
{
    return owner() && wait_set_.stop() == RosWaitSet::Result::Stopped;
}

bool RosBoardStack::stop_entities(bool session_lost)
{
    if (!owner()) return false;
    if (session_lost && context_.context() != nullptr) {
        // With the Agent gone, each destroy would wait its full timeout
        // (RMW_UXRCE_ENTITY_DESTROY_TIMEOUT, 1000 ms in the pinned build).
        (void)rmw_uros_set_context_entity_destroy_session_timeout(
            rcl_context_get_rmw_context(context_.context()), 0);
    }
    return entities_.stop() == RosEntities::Result::Stopped;
}

bool RosBoardStack::stop_context()
{
    return owner() && context_.stop() == RosContext::Result::Stopped;
}

RosWaitSet::Result RosBoardStack::serve(uint32_t timeout_ms)
{
    if (!owner()) return RosWaitSet::Result::Busy;
    const RosWaitSet::Result result = wait_set_.wait(timeout_ms);
    if (result != RosWaitSet::Result::ReadyServices) return result;
    for (size_t i = 0; i < entities_.service_count() && i < reply_count; ++i) {
        if (!wait_set_.service_ready(i)) continue;
        // Drain what the service holds (its keep-last depth is at most
        // request_input_depth), so a queued request is never left behind.
        for (size_t take = 0; take < RosEntities::request_input_depth; ++take) {
            const bool answered = i < max_services && handlers_[i].function != nullptr
                                      ? handlers_[i].function(handlers_[i].context, entities_.service(i), reply_buffer)
                                      : reply_not_ready_table[i](entities_.service(i), reply_buffer);
            if (!answered) break;
        }
    }
    return result;
}

void RosBoardStack::set_service_handler(size_t index, ServiceHandler handler, void *context)
{
    if (!owner() || index >= max_services) return;
    handlers_[index] = Handler{handler, context};
}

void RosBoardStack::set_topic_handler(TopicHandler handler, void *context)
{
    if (!owner()) return;
    topic_handler_ = handler;
    topic_context_ = context;
}

void RosBoardStack::publish_topics(uint64_t now_ms)
{
    if (!owner() || topic_handler_ == nullptr) return;
    topic_handler_(topic_context_, *this, reply_buffer, now_ms);
}

bool RosBoardStack::publish(size_t index, const void *message)
{
    if (!owner()) return false;
    rcl_publisher_t *publisher = entities_.publisher(index);
    if (publisher == nullptr || rcl_publish(publisher, message, nullptr) != RCL_RET_OK) {
        rcl_reset_error();
        return false;
    }
    return true;
}
#endif
