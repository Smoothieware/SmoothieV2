#ifndef FREERTOS_UDP_LIFECYCLE_H
#define FREERTOS_UDP_LIFECYCLE_H

#ifdef SMOOTHIE_MICROROS
#include <stdint.h>
#include <FreeRTOS.h>
/* Unset means 0 in FreeRTOS_Sockets.h; say so explicitly for -Wundef. */
#ifndef ipconfigUDP_MAX_RX_PACKETS
#define ipconfigUDP_MAX_RX_PACKETS 0
#endif
#include <FreeRTOS_Sockets.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Zero-initialize once. Keep this object alive and unchanged while close is
 * pending. Only the completion accessor may read it from the requesting task.
 * The IP task acknowledges after vSocketClose has released all socket storage.
 * All start/poll operations have one requesting-task owner. */
typedef struct UdpCloseRequest {
    Socket_t xSocket;
    uint32_t ulState;
} UdpCloseRequest_t;

/* Configure an unbound, exclusively owned socket before posting bind. Limits
 * 1..8 reserve shared buffers for other services. Existing UDP sockets retain
 * ipconfigUDP_MAX_RX_PACKETS semantics unless explicitly configured here. */
BaseType_t FreeRTOS_udp_set_receive_limit(Socket_t xSocket, UBaseType_t uxLimit);

/* Post one bind at most, then poll. A pending socket must not be freed, rebound
 * or used for sendto (which could otherwise trigger an implicit blocking bind).
 * A NULL address selects an ephemeral port. Queue saturation returns EAGAIN. */
BaseType_t FreeRTOS_udp_bind_start(Socket_t xSocket, const struct freertos_sockaddr *pxAddress);
BaseType_t FreeRTOS_udp_bind_poll(Socket_t xSocket);

/* Return zero when the close event is queued. EAGAIN leaves socket ownership
 * with the caller for retry. EBUSY means this request is already pending.
 * After queueing, do not access the socket or reuse the request until complete.
 * A timeout does not revoke the queued event's ownership. */
BaseType_t FreeRTOS_udp_close_start(Socket_t xSocket, UdpCloseRequest_t *pxRequest);
BaseType_t FreeRTOS_udp_close_complete(const UdpCloseRequest_t *pxRequest);

#ifdef __cplusplus
}
#endif
#endif /* SMOOTHIE_MICROROS */
#endif /* FREERTOS_UDP_LIFECYCLE_H */
