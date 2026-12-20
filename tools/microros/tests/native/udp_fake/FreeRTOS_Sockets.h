#pragma once
#include "FreeRTOS.h"
struct xSOCKET {
    uint8_t ucProtocol;
    uint16_t usLocalPort;
    EventGroupHandle_t xEventGroup;
    void *xBoundSocketListItem;
    union { struct { UBaseType_t xWaitingPacketsList; UBaseType_t uxMaxPackets; } xUDP; } u;
};
typedef struct xSOCKET FreeRTOS_Socket_t;
typedef struct xSOCKET *Socket_t;
struct freertos_sockaddr { uint16_t sin_port; uint32_t sin_addr; };
#define FREERTOS_INVALID_SOCKET ((Socket_t)(intptr_t)-1)
#define FREERTOS_IPPROTO_UDP 17
static inline uint16_t FreeRTOS_ntohs(uint16_t port) { return (uint16_t)((port >> 8) | (port << 8)); }
static inline uint16_t FreeRTOS_htons(uint16_t port) { return FreeRTOS_ntohs(port); }
typedef uint32_t socklen_t;
#define FREERTOS_AF_INET 2
#define FREERTOS_SOCK_DGRAM 2
#define FREERTOS_MSG_DONTWAIT 16
#define FREERTOS_SO_RCVTIMEO 0
#define FREERTOS_SO_SNDTIMEO 1
#ifdef __cplusplus
extern "C" {
#endif
Socket_t FreeRTOS_socket(BaseType_t, BaseType_t, BaseType_t);
BaseType_t FreeRTOS_setsockopt(Socket_t, BaseType_t, BaseType_t, const void *, size_t);
int32_t FreeRTOS_sendto(Socket_t, const void *, size_t, BaseType_t, const struct freertos_sockaddr *, socklen_t);
int32_t FreeRTOS_recvfrom(Socket_t, void *, size_t, BaseType_t, struct freertos_sockaddr *, socklen_t *);
#ifdef __cplusplus
}
#endif
