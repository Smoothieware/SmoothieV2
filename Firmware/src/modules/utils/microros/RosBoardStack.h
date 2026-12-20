#pragma once

#ifdef SMOOTHIE_MICROROS
#include <cstdint>

#include "FreeRtosUdpTransport.h"
#include "RosContext.h"
#include "RosEntities.h"
#include "RosMemory.h"
#include "RosWaitSet.h"

// The RosSession stack on the board. Every member must run on the ROS task:
// rcutils' 64-bit atomic fallback (spin locks, used by rcl time and timer
// code) and its error state are only safe with a single calling task, so each
// call from any other task is refused (returns false) and counted.
class RosBoardStack {
public:
    struct Settings {
        uint32_t agent_address;  // network order
        uint16_t agent_port;     // host order
        uint32_t domain_id, client_key;
        const char *node_name;
    };

    RosBoardStack(RosMemory &memory, const Settings &settings);
    RosBoardStack(const RosBoardStack &) = delete;
    RosBoardStack &operator=(const RosBoardStack &) = delete;

    // Binds the calling task as the only owner; call first, on the ROS task.
    void bind_owner();
    uint32_t foreign_calls() const { return foreign_calls_; }

    bool link_up();
    bool ping_agent();
    bool ping_session();
    bool start_context();
    bool start_entities();
    bool start_wait_set();
    bool stop_wait_set();
    bool stop_entities(bool session_lost);
    bool stop_context();
    // Waits for service requests and answers each one (Active state only).
    // A service without a handler answers NOT_READY.
    RosWaitSet::Result serve(uint32_t timeout_ms);

    // Takes one request on `service` and sends its reply. `buffer` holds
    // service_buffer_bytes, aligned, shared by request and response.
    using ServiceHandler = bool (*)(void *context, rcl_service_t *service, unsigned char *buffer);
    static constexpr size_t max_services = 26;
    // Call before the session starts, on the ROS task.
    void set_service_handler(size_t index, ServiceHandler handler, void *context);

    // Periodic state topics: the handler runs after each serve() in the
    // Active state, with the buffer the service replies use (both run on the
    // ROS task, one after the other).
    using TopicHandler = void (*)(void *context, RosBoardStack &stack, unsigned char *buffer, uint64_t now_ms);
    void set_topic_handler(TopicHandler handler, void *context);
    void publish_topics(uint64_t now_ms);
    // Publishes one message on publisher `index` (entity table order).
    bool publish(size_t index, const void *message);

private:
    bool owner();
    bool socket_ready();

    RosContext context_;
    RosEntities entities_;
    RosWaitSet wait_set_;
    FreeRtosUdpTransport transport_;
    Settings settings_;
    struct Handler {
        ServiceHandler function;
        void *context;
    };
    Handler handlers_[max_services]{};
    TopicHandler topic_handler_{nullptr};
    void *topic_context_{nullptr};
    void *owner_task_{nullptr};
    uint32_t foreign_calls_{0};
};
#endif
