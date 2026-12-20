#pragma once
#include "FreeRtosUdpTransport.h"
#include <algorithm>
#include <cstring>
#include <cstdlib>

static xSOCKET socket_storage{};
static bool create_fails, option_fails, queue_full, bound, closing, acknowledged;
static unsigned created, bind_posts, close_posts, reads, writes;
static TickType_t receive_ticks;
static int32_t incoming = -pdFREERTOS_ERRNO_EWOULDBLOCK, outgoing = -1;
static uint32_t sender = 0x01020304;
static uint16_t sender_port;
static unsigned foreign_queued;  // foreign datagrams queued ahead of the configured sender
extern "C" Socket_t FreeRTOS_socket(BaseType_t domain, BaseType_t type, BaseType_t protocol)
{
    if (domain != FREERTOS_AF_INET || type != FREERTOS_SOCK_DGRAM || protocol != FREERTOS_IPPROTO_UDP) std::abort();
    ++created;
    return create_fails ? FREERTOS_INVALID_SOCKET : &socket_storage;
}
extern "C" BaseType_t FreeRTOS_setsockopt(Socket_t socket, BaseType_t, BaseType_t option, const void *value, size_t size)
{
    if (socket != &socket_storage || size != sizeof(TickType_t)) std::abort();
    if (option == FREERTOS_SO_RCVTIMEO) receive_ticks = *static_cast<const TickType_t *>(value);
    return option_fails ? -pdFREERTOS_ERRNO_EINVAL : 0;
}
extern "C" BaseType_t FreeRTOS_udp_set_receive_limit(Socket_t socket, UBaseType_t limit)
{ if (socket != &socket_storage || limit != 4) std::abort(); return 0; }
extern "C" BaseType_t FreeRTOS_udp_bind_start(Socket_t socket, const freertos_sockaddr *)
{ if (socket != &socket_storage) std::abort(); if (queue_full) return -pdFREERTOS_ERRNO_EAGAIN; ++bind_posts; return 0; }
extern "C" BaseType_t FreeRTOS_udp_bind_poll(Socket_t socket)
{ if (socket != &socket_storage) std::abort(); return bound ? 0 : -pdFREERTOS_ERRNO_EINPROGRESS; }
extern "C" BaseType_t FreeRTOS_udp_close_start(Socket_t socket, UdpCloseRequest_t *)
{ if (socket != &socket_storage || closing) std::abort(); if (queue_full) return -pdFREERTOS_ERRNO_EAGAIN; closing = true; ++close_posts; return 0; }
extern "C" BaseType_t FreeRTOS_udp_close_complete(const UdpCloseRequest_t *) { return acknowledged; }
extern "C" int32_t FreeRTOS_sendto(Socket_t, const void *, size_t length, BaseType_t flags,
                                    const freertos_sockaddr *destination, socklen_t)
{
    if (!bound || flags != FREERTOS_MSG_DONTWAIT || destination->sin_addr != 0x01020304 ||
        destination->sin_port != FreeRTOS_htons(8888)) std::abort();
    ++writes;
    return outgoing < 0 ? static_cast<int32_t>(length) : outgoing;
}
extern "C" int32_t FreeRTOS_recvfrom(Socket_t, void *buffer, size_t length, BaseType_t flags,
                                      freertos_sockaddr *source, socklen_t *)
{
    if (!bound || (length == 0 || length > 1025) || (receive_ticks == 0 && flags != FREERTOS_MSG_DONTWAIT)) std::abort();
    ++reads;
    source->sin_addr = sender; source->sin_port = sender_port;
    if (foreign_queued) { --foreign_queued; source->sin_addr = 0x99999999; }
    if (incoming < 0) return incoming;
    const size_t copied = std::min(length, static_cast<size_t>(incoming));
    std::memset(buffer, 0x5a, copied);
    return static_cast<int32_t>(copied); // Real stack copy-mode truncation.
}
