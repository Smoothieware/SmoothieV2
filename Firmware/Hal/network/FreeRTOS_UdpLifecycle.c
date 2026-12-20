/* Optional nonblocking lifecycle adapter for the bundled FreeRTOS+TCP stack.
 * Existing legacy socket APIs and event values remain unchanged. */
#ifdef SMOOTHIE_MICROROS
#include "FreeRTOS_IP.h"
#include "FreeRTOS_UdpLifecycle.h"
#include "FreeRTOS_IP_Private.h"

enum { udpCLOSE_IDLE = 0, udpCLOSE_PENDING = 1, udpCLOSE_COMPLETE = 2 };

static BaseType_t prvValidUdpSocket(Socket_t xSocket)
{
    if ((xSocket == NULL) || (xSocket == FREERTOS_INVALID_SOCKET)) return pdFALSE;
    return ((FreeRTOS_Socket_t *)xSocket)->ucProtocol == FREERTOS_IPPROTO_UDP;
}

BaseType_t FreeRTOS_udp_set_receive_limit(Socket_t xSocket, UBaseType_t uxLimit)
{
    if (xIsCallingFromIPTask() || !prvValidUdpSocket(xSocket) || uxLimit == 0 || uxLimit > 8)
        return -pdFREERTOS_ERRNO_EINVAL;
    FreeRTOS_Socket_t *pxSocket = (FreeRTOS_Socket_t *)xSocket;
    if (listLIST_ITEM_CONTAINER(&pxSocket->xBoundSocketListItem) != NULL)
        return -pdFREERTOS_ERRNO_EINVAL;
    pxSocket->u.xUDP.uxMaxPackets = uxLimit;
    return 0;
}

/* The IP task alone appends to the receive list. The limit is set before bind
 * exposes the socket to incoming packets; consumers can only remove entries. */
BaseType_t xUdpReceiveQueueHasCapacity(const FreeRTOS_Socket_t *pxSocket)
{
    #if ( ipconfigUDP_MAX_RX_PACKETS == 0 )
        if (pxSocket->u.xUDP.uxMaxPackets == 0) return pdTRUE;
    #endif
    return listCURRENT_LIST_LENGTH(&pxSocket->u.xUDP.xWaitingPacketsList) < pxSocket->u.xUDP.uxMaxPackets;
}

BaseType_t FreeRTOS_udp_bind_start(Socket_t xSocket, const struct freertos_sockaddr *pxAddress)
{
    if (xIsCallingFromIPTask() || !prvValidUdpSocket(xSocket)) return -pdFREERTOS_ERRNO_EINVAL;
    FreeRTOS_Socket_t *pxSocket = (FreeRTOS_Socket_t *)xSocket;
    if (listLIST_ITEM_CONTAINER(&pxSocket->xBoundSocketListItem) != NULL) return -pdFREERTOS_ERRNO_EINVAL;
    const uint16_t usPreviousPort = pxSocket->usLocalPort;
    (void)xEventGroupClearBits(pxSocket->xEventGroup, eSOCKET_BOUND);
    pxSocket->usLocalPort = pxAddress ? FreeRTOS_ntohs(pxAddress->sin_port) : 0;
    IPStackEvent_t xEvent = {eSocketBindEvent, xSocket};
    if (xSendEventStructToIPTask(&xEvent, 0) == pdFAIL) {
        pxSocket->usLocalPort = usPreviousPort;
        return -pdFREERTOS_ERRNO_EAGAIN;
    }
    return 0;
}

BaseType_t FreeRTOS_udp_bind_poll(Socket_t xSocket)
{
    if (xIsCallingFromIPTask() || !prvValidUdpSocket(xSocket)) return -pdFREERTOS_ERRNO_EINVAL;
    FreeRTOS_Socket_t *pxSocket = (FreeRTOS_Socket_t *)xSocket;
    const EventBits_t uxBits = xEventGroupWaitBits(pxSocket->xEventGroup, eSOCKET_BOUND, pdTRUE, pdFALSE, 0);
    if (!(uxBits & eSOCKET_BOUND)) return -pdFREERTOS_ERRNO_EINPROGRESS;
    return listLIST_ITEM_CONTAINER(&pxSocket->xBoundSocketListItem) != NULL ? 0 : -pdFREERTOS_ERRNO_EINVAL;
}

BaseType_t FreeRTOS_udp_close_start(Socket_t xSocket, UdpCloseRequest_t *pxRequest)
{
    if (pxRequest == NULL) return -pdFREERTOS_ERRNO_EINVAL;
    // Check pending state before touching a socket that may already be freeing.
    if (__atomic_load_n(&pxRequest->ulState, __ATOMIC_ACQUIRE) == udpCLOSE_PENDING) return -pdFREERTOS_ERRNO_EBUSY;
    if (xIsCallingFromIPTask() || !prvValidUdpSocket(xSocket)) return -pdFREERTOS_ERRNO_EINVAL;
    pxRequest->xSocket = xSocket;
    __atomic_store_n(&pxRequest->ulState, udpCLOSE_PENDING, __ATOMIC_RELEASE);
    IPStackEvent_t xEvent = {eSocketCloseRequestEvent, pxRequest};
    if (xSendEventStructToIPTask(&xEvent, 0) == pdFAIL) {
        pxRequest->xSocket = NULL;
        __atomic_store_n(&pxRequest->ulState, udpCLOSE_IDLE, __ATOMIC_RELEASE);
        return -pdFREERTOS_ERRNO_EAGAIN;
    }
    return 0;
}

BaseType_t FreeRTOS_udp_close_complete(const UdpCloseRequest_t *pxRequest)
{
    return pxRequest && (__atomic_load_n(&pxRequest->ulState, __ATOMIC_ACQUIRE) == udpCLOSE_COMPLETE);
}

/* Called only by the IP task for the single successfully queued close event. */
void vUdpCloseRequest(void *pvRequest)
{
    UdpCloseRequest_t *pxRequest = (UdpCloseRequest_t *)pvRequest;
    (void)vSocketClose((FreeRTOS_Socket_t *)pxRequest->xSocket);
    pxRequest->xSocket = NULL;
    __atomic_store_n(&pxRequest->ulState, udpCLOSE_COMPLETE, __ATOMIC_RELEASE);
}
#endif /* SMOOTHIE_MICROROS */
