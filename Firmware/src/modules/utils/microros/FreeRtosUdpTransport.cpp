#include "FreeRtosUdpTransport.h"
#ifdef SMOOTHIE_MICROROS
#include <FreeRTOS_IP.h>
#include <cstring>
#include "RosTrace.h"

void FreeRtosUdpTransport::observe_network(bool up, uint32_t generation)
{
    if (state_ != State::Closed && (!up || generation != socket_generation_)) network_invalidated_ = true;
    network_up_ = up;
    network_generation_ = generation;
}

bool FreeRtosUdpTransport::same_network() const
{
    return !network_invalidated_ && network_up_ && network_generation_ != 0 && network_generation_ == socket_generation_;
}

bool FreeRtosUdpTransport::begin(uint32_t address, uint16_t port)
{
    if (state_ != State::Closed || !network_up_ || network_generation_ == 0 ||
        address == 0 || address == UINT32_MAX || port == 0) return false;
    socket_ = FreeRTOS_socket(FREERTOS_AF_INET, FREERTOS_SOCK_DGRAM, FREERTOS_IPPROTO_UDP);
    ++ros_trace().sockets;
    if (socket_ == nullptr || socket_ == FREERTOS_INVALID_SOCKET) {
        socket_ = nullptr;
        return false;
    }
    state_ = State::Created;
    agent_ = {};
    agent_.sin_addr = address;
    agent_.sin_port = FreeRTOS_htons(port);
    socket_generation_ = network_generation_;
    network_invalidated_ = false;
    const TickType_t zero = 0;
    if (FreeRTOS_udp_set_receive_limit(socket_, 4) != 0 ||
        FreeRTOS_setsockopt(socket_, 0, FREERTOS_SO_SNDTIMEO, &zero, sizeof(zero)) != 0 ||
        FreeRTOS_setsockopt(socket_, 0, FREERTOS_SO_RCVTIMEO, &zero, sizeof(zero)) != 0) {
        (void)close();
        return false;
    }
    return true;
}

FreeRtosUdpTransport::OpenResult FreeRtosUdpTransport::poll_open()
{
    if (state_ == State::Closed || state_ == State::CloseRetry || state_ == State::Closing)
        return OpenResult::Failed;
    if (!same_network()) {
        (void)close();
        return OpenResult::Failed;
    }
    if (state_ == State::Ready) return OpenResult::Ready;
    if (state_ == State::Created) {
        const BaseType_t result = FreeRTOS_udp_bind_start(socket_, nullptr);
        if (result == -pdFREERTOS_ERRNO_EAGAIN) return OpenResult::Pending;
        if (result != 0) {
            (void)close();
            return OpenResult::Failed;
        }
        state_ = State::Binding;
        return OpenResult::Pending;
    }
    const BaseType_t result = FreeRTOS_udp_bind_poll(socket_);
    if (result == -pdFREERTOS_ERRNO_EINPROGRESS) return OpenResult::Pending;
    if (result != 0) {
        (void)close();
        return OpenResult::Failed;
    }
    state_ = State::Ready;
    return OpenResult::Ready;
}

bool FreeRtosUdpTransport::claim(const void *owner)
{
    if (!owner || owner_ || state_ != State::Ready || !same_network()) return false;
    owner_ = owner;
    return true;
}

bool FreeRtosUdpTransport::close(const void *owner)
{
    ++ros_trace().closes;
    if (state_ == State::Closed) return true;
    if (owner) {
        // Middleware close: release the claim, keep the bound socket so that a
        // pre-session probe does not close the socket the session needs.
        if (owner != owner_) return false;
        owner_ = nullptr;
        return true;
    }
    if (state_ == State::Closing) {
        if (!FreeRTOS_udp_close_complete(&close_request_)) return false;
        socket_ = nullptr;
        owner_ = nullptr;
        state_ = State::Closed;
        return true;
    }
    // The IP event queue orders an already-posted bind before this close.
    // Queue saturation leaves ownership here, including after partial init.
    state_ = State::CloseRetry;
    if (FreeRTOS_udp_close_start(socket_, &close_request_) == 0) state_ = State::Closing;
    return false;
}

bool FreeRtosUdpTransport::usable(const void *owner) const
{
    return owner && owner == owner_ && state_ == State::Ready && same_network();
}

size_t FreeRtosUdpTransport::write(const void *owner, const uint8_t *buffer, size_t length, uint8_t *error)
{
    if (!error) return 0;
    *error = static_cast<uint8_t>(Error::NotReady);
    if (!usable(owner)) return 0;
    *error = static_cast<uint8_t>(Error::Invalid);
    if (!buffer || length == 0 || length > mtu) return 0;
    const int32_t written = FreeRTOS_sendto(socket_, buffer, length, FREERTOS_MSG_DONTWAIT,
                                           &agent_, sizeof(agent_));
    *error = static_cast<uint8_t>(Error::Io);
    if (written != static_cast<int32_t>(length)) { ros_trace().last_error = 1000 + static_cast<uint32_t>(written < 0 ? -written : 0); return 0; }
    *error = static_cast<uint8_t>(Error::None);
    ++ros_trace().writes;
    ros_trace().dst_addr = agent_.sin_addr;
    ros_trace().dst_port = agent_.sin_port;
    ros_trace().write_bytes += static_cast<uint32_t>(length);
    return length;
}

size_t FreeRtosUdpTransport::read(const void *owner, uint8_t *buffer, size_t capacity,
                                 int timeout_ms, uint8_t *error)
{
    if (!error) return 0;
    *error = static_cast<uint8_t>(Error::NotReady);
    if (!usable(owner)) return 0;
    *error = static_cast<uint8_t>(Error::Invalid);
    if (!buffer || capacity == 0 || timeout_ms < 0 || timeout_ms > 2000) return 0;
    const TickType_t ticks = static_cast<TickType_t>((static_cast<uint64_t>(timeout_ms) * configTICK_RATE_HZ + 999) / 1000);
    *error = static_cast<uint8_t>(Error::Io);
    if (FreeRTOS_setsockopt(socket_, 0, FREERTOS_SO_RCVTIMEO, &ticks, sizeof(ticks)) != 0) return 0;
    struct freertos_sockaddr source{};
    int32_t received = 0;
    // Only the first receive waits; foreign datagrams queued behind it are
    // drained without waiting, up to foreign_drain_limit per call.
    for (unsigned attempt = 0; attempt < foreign_drain_limit; ++attempt) {
        socklen_t address_size = sizeof(source);
        received = FreeRTOS_recvfrom(socket_, receive_buffer_, sizeof(receive_buffer_),
                                     ticks == 0 || attempt ? FREERTOS_MSG_DONTWAIT : 0, &source, &address_size);
        if (received == -pdFREERTOS_ERRNO_EWOULDBLOCK) {
            ++ros_trace().read_errors;
            *error = static_cast<uint8_t>(attempt ? Error::Foreign : Error::Timeout);
            return 0;
        }
        if (received < 0) {
            *error = static_cast<uint8_t>(Error::Io);
            return 0;
        }
        *error = static_cast<uint8_t>(Error::Empty);
        if (received == 0) return 0;
        *error = static_cast<uint8_t>(Error::Foreign);
        if (source.sin_addr == agent_.sin_addr && source.sin_port == agent_.sin_port) break;
    }
    if (*error == static_cast<uint8_t>(Error::Foreign) &&
        (source.sin_addr != agent_.sin_addr || source.sin_port != agent_.sin_port)) return 0;
    *error = static_cast<uint8_t>(Error::Oversize);
    if (static_cast<size_t>(received) > mtu || static_cast<size_t>(received) > capacity) return 0;
    std::memcpy(buffer, receive_buffer_, static_cast<size_t>(received));
    *error = static_cast<uint8_t>(Error::None);
    ++ros_trace().reads;
    ros_trace().read_bytes += static_cast<uint32_t>(received);
    return static_cast<size_t>(received);
}
#endif
