#pragma once
#ifdef SMOOTHIE_MICROROS
#include <cstddef>
#include <cstdint>
#include <FreeRTOS_UdpLifecycle.h>

// One ROS-task owner. Keep the object alive until close() acknowledges Closed;
// never destroy or reset it merely because a lifecycle deadline expired.
// Network observations are copied here by that same task, not by an IP hook.
class FreeRtosUdpTransport {
public:
    // Match the candidate custom XRCE packet profile. FreeRTOS+TCP's configured
    // 1500-byte network MTU leaves 1472 bytes for UDP payloads.
    static constexpr size_t mtu = 1024;
    // Foreign datagrams discarded per read call before it reports Foreign.
    // Bounded, so a continuous flood cannot hold the ROS task in one call.
    static constexpr unsigned foreign_drain_limit = 8;
    enum class OpenResult : uint8_t { Pending, Ready, Failed };
    enum class Error : uint8_t { None, NotReady, Invalid, Io, Foreign, Oversize, Timeout, Empty };
    FreeRtosUdpTransport() = default;
    FreeRtosUdpTransport(const FreeRtosUdpTransport &) = delete;
    FreeRtosUdpTransport &operator=(const FreeRtosUdpTransport &) = delete;

    void observe_network(bool up, uint32_t generation);
    // Address is in network order; Agent port is in host order. begin never
    // waits for bind. Call poll_open from the ROS task, then claim once ready.
    bool begin(uint32_t address, uint16_t port);
    OpenResult poll_open();
    // Middleware's transport identity prevents a temporary probe from taking
    // or closing a live session's context. A null owner is reserved for the
    // ROS task's explicit lifecycle cleanup, including failed initialization.
    // close(owner) only releases that owner's claim; close() tears the socket
    // down (asynchronously: call again until it returns true).
    bool claim(const void *owner);
    bool close(const void *owner = nullptr);
    size_t write(const void *owner, const uint8_t *buffer, size_t length, uint8_t *error);
    size_t read(const void *owner, uint8_t *buffer, size_t capacity, int timeout_ms, uint8_t *error);

private:
    enum class State : uint8_t { Closed, Created, Binding, Ready, CloseRetry, Closing };
    bool usable(const void *owner) const;
    bool same_network() const;
    State state_{State::Closed};
    Socket_t socket_{nullptr};
    UdpCloseRequest_t close_request_{};
    struct freertos_sockaddr agent_{};
    uint32_t network_generation_{0}, socket_generation_{0};
    bool network_up_{false}, network_invalidated_{false};
    const void *owner_{nullptr};
    uint8_t receive_buffer_[mtu + 1]{};
};
#endif
