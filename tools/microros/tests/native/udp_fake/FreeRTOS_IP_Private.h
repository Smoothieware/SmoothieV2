#pragma once
#include "FreeRTOS_Sockets.h"
typedef enum { eSocketBindEvent = 1001, eSocketCloseRequestEvent = 1002 } eIPEvent_t;
typedef struct { eIPEvent_t eEventType; void *pvData; } IPStackEvent_t;
#define eSOCKET_BOUND 0x40U
#define listLIST_ITEM_CONTAINER(item) (*(item))
#define listCURRENT_LIST_LENGTH(list) (*(list))
BaseType_t xUdpReceiveQueueHasCapacity(const FreeRTOS_Socket_t *);
BaseType_t xIsCallingFromIPTask(void);
BaseType_t xSendEventStructToIPTask(const IPStackEvent_t *, TickType_t);
EventBits_t xEventGroupWaitBits(EventGroupHandle_t, EventBits_t, BaseType_t, BaseType_t, TickType_t);
EventBits_t xEventGroupClearBits(EventGroupHandle_t, EventBits_t);
void *vSocketClose(FreeRTOS_Socket_t *);
void vUdpCloseRequest(void *);
