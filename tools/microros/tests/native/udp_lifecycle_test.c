#include "FreeRTOS_UdpLifecycle.h"
#include "FreeRTOS_IP_Private.h"
#include <stdlib.h>

static BaseType_t queue_full, ip_context;
static IPStackEvent_t queued;
static unsigned posted, freed;
static UdpCloseRequest_t *closing;
BaseType_t xIsCallingFromIPTask(void) { return ip_context; }
BaseType_t xSendEventStructToIPTask(const IPStackEvent_t *event, TickType_t timeout)
{
    if (timeout != 0) exit(90);
    if (queue_full) return pdFAIL;
    queued = *event;
    ++posted;
    return pdPASS;
}
EventBits_t xEventGroupWaitBits(EventGroupHandle_t events, EventBits_t bits,
                               BaseType_t clear, BaseType_t all, TickType_t timeout)
{
    if (timeout != 0 || !clear || all) exit(91);
    EventBits_t previous = events->bits;
    events->bits &= ~bits;
    return previous;
}
EventBits_t xEventGroupClearBits(EventGroupHandle_t events, EventBits_t bits)
{
    EventBits_t previous = events->bits;
    events->bits &= ~bits;
    return previous;
}
void *vSocketClose(FreeRTOS_Socket_t *socket)
{
    if (!socket || !ip_context || FreeRTOS_udp_close_complete(closing)) exit(92);
    // A concurrent retry must reject the pending request before socket access.
    if (FreeRTOS_udp_close_start(FREERTOS_INVALID_SOCKET, closing) != -pdFREERTOS_ERRNO_EBUSY) exit(93);
    ++freed;
    return NULL;
}

int main(void)
{
    struct FakeEvents events = {0};
    struct xSOCKET socket = {.ucProtocol = FREERTOS_IPPROTO_UDP, .xEventGroup = &events};
    const struct freertos_sockaddr address = {0x3412, 0};
    socket.u.xUDP.xWaitingPacketsList = 64;
    if (!xUdpReceiveQueueHasCapacity(&socket)) return 17; // Legacy default remains unlimited.
    if (FreeRTOS_udp_set_receive_limit(&socket, 0) != -pdFREERTOS_ERRNO_EINVAL ||
        FreeRTOS_udp_set_receive_limit(&socket, 9) != -pdFREERTOS_ERRNO_EINVAL) return 18;
    if (FreeRTOS_udp_set_receive_limit(&socket, 4)) return 19;
    socket.u.xUDP.xWaitingPacketsList = 3;
    if (!xUdpReceiveQueueHasCapacity(&socket)) return 20;
    socket.u.xUDP.xWaitingPacketsList = 4;
    if (xUdpReceiveQueueHasCapacity(&socket)) return 21;
    socket.xBoundSocketListItem = &socket;
    if (FreeRTOS_udp_set_receive_limit(&socket, 2) != -pdFREERTOS_ERRNO_EINVAL) return 22;
    socket.xBoundSocketListItem = NULL;
    queue_full = pdTRUE;
    if (FreeRTOS_udp_bind_start(&socket, &address) != -pdFREERTOS_ERRNO_EAGAIN || posted || socket.usLocalPort) return 1;
    queue_full = pdFALSE;
    if (FreeRTOS_udp_bind_start(&socket, &address) || posted != 1 || queued.eEventType != eSocketBindEvent ||
        queued.pvData != &socket || socket.usLocalPort != 0x1234) return 2;
    if (FreeRTOS_udp_bind_poll(&socket) != -pdFREERTOS_ERRNO_EINPROGRESS || freed) return 3;
    socket.xBoundSocketListItem = &socket;
    events.bits = eSOCKET_BOUND;
    if (FreeRTOS_udp_bind_poll(&socket)) return 4;
    if (FreeRTOS_udp_bind_start(&socket, &address) != -pdFREERTOS_ERRNO_EINVAL || posted != 1) return 5;
    socket.xBoundSocketListItem = NULL;
    events.bits = eSOCKET_BOUND;
    if (FreeRTOS_udp_bind_poll(&socket) != -pdFREERTOS_ERRNO_EINVAL) return 6;

    UdpCloseRequest_t request = {0};
    closing = &request;
    queue_full = pdTRUE;
    if (FreeRTOS_udp_close_start(&socket, &request) != -pdFREERTOS_ERRNO_EAGAIN ||
        FreeRTOS_udp_close_complete(&request) || freed) return 7;
    queue_full = pdFALSE;
    if (FreeRTOS_udp_close_start(&socket, &request) || FreeRTOS_udp_close_complete(&request) ||
        queued.eEventType != eSocketCloseRequestEvent || queued.pvData != &request || posted != 2) return 8;
    if (FreeRTOS_udp_close_start(&socket, &request) != -pdFREERTOS_ERRNO_EBUSY || posted != 2 || freed) return 9;
    ip_context = pdTRUE;
    vUdpCloseRequest(queued.pvData);
    ip_context = pdFALSE;
    if (!FreeRTOS_udp_close_complete(&request) || freed != 1) return 10;
    if (FreeRTOS_udp_close_start(&socket, NULL) != -pdFREERTOS_ERRNO_EINVAL) return 11;
    if (FreeRTOS_udp_bind_start(FREERTOS_INVALID_SOCKET, &address) != -pdFREERTOS_ERRNO_EINVAL) return 12;
    if (FreeRTOS_udp_bind_poll(NULL) != -pdFREERTOS_ERRNO_EINVAL || FreeRTOS_udp_close_complete(NULL)) return 13;
    struct xSOCKET second = {.ucProtocol = FREERTOS_IPPROTO_UDP, .xEventGroup = &events};
    if (FreeRTOS_udp_close_start(&second, &request) || FreeRTOS_udp_close_complete(&request) || posted != 3) return 14;
    ip_context = pdTRUE;
    vUdpCloseRequest(queued.pvData);
    ip_context = pdFALSE;
    if (!FreeRTOS_udp_close_complete(&request) || freed != 2) return 15;
    second.ucProtocol = 6;
    if (FreeRTOS_udp_close_start(&second, &request) != -pdFREERTOS_ERRNO_EINVAL || posted != 3) return 16;
    return 0;
}
