/* Real packet admission and list operations; only scheduler, ARP and socket
 * lookup boundaries are replaced. No Ethernet driver or board is simulated. */
#include "FreeRTOS.h"
#include "task.h"
#include "FreeRTOS_IP.h"
#include "FreeRTOS_Sockets.h"
#include "FreeRTOS_IP_Private.h"
#include "FreeRTOS_ARP.h"
#include "FreeRTOS_DHCP.h"
#include "FreeRTOS_UdpLifecycle.h"

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss;
static FreeRTOS_Socket_t socket;
static NetworkBufferDescriptor_t buffers[7];
static UDPPacket_t packets[7];
static unsigned suspended, critical;
static void finish(unsigned result)
{
    unsigned args[2] = {0x20026, result};
    register unsigned reason __asm__("r0") = 0x20;
    register unsigned *argument __asm__("r1") = args;
    __asm__ volatile("bkpt 0xab" : : "r"(reason), "r"(argument) : "memory");
    for (;;) {}
}
void vAssertCalled(const char *file, uint32_t line) { (void)file; (void)line; finish(90); }
void vTaskSuspendAll(void) { ++suspended; }
BaseType_t xTaskResumeAll(void) { if (!suspended) finish(91); --suspended; return pdFALSE; }
void vPortEnterCritical(void) { ++critical; }
void vPortExitCritical(void) { if (!critical) finish(92); --critical; }
BaseType_t xIsCallingFromIPTask(void) { return pdFALSE; }
FreeRTOS_Socket_t *pxUDPSocketLookup(UBaseType_t port) { return port == 8888 ? &socket : NULL; }
void vARPRefreshCacheEntry(const MACAddress_t *mac, uint32_t address) { (void)mac; (void)address; }
EventBits_t xEventGroupSetBits(EventGroupHandle_t group, EventBits_t bits)
{ (void)group; (void)bits; finish(93); return 0; }
BaseType_t xIsDHCPSocket(Socket_t candidate) { (void)candidate; return pdFALSE; }
BaseType_t xSendDHCPEvent(void) { finish(94); return pdFAIL; }
/* Same pointer-only cast as FreeRTOS_IP.c; linking that whole task would also
 * supply the scheduler-facing boundaries deliberately isolated above. */
ipDECL_CAST_CONST_PTR_FUNC_FOR_TYPE(UDPPacket_t)
{ return (const UDPPacket_t *)pvArgument; }

static void run(void)
{
    socket.ucProtocol = FREERTOS_IPPROTO_UDP;
    vListInitialise(&socket.u.xUDP.xWaitingPacketsList);
    vListInitialiseItem(&socket.xBoundSocketListItem);
    for (unsigned i = 0; i < 7; ++i) {
        vListInitialiseItem(&buffers[i].xBufferListItem);
        buffers[i].pucEthernetBuffer = (uint8_t *)&packets[i];
        buffers[i].xDataLength = sizeof(UDPPacket_t);
    }
    // An existing socket's zero default must still admit more than four packets.
    for (unsigned i = 0; i < 6; ++i)
        if (xProcessReceivedUDPPacket(&buffers[i], 8888) != pdPASS) finish(1);
    if (listCURRENT_LIST_LENGTH(&socket.u.xUDP.xWaitingPacketsList) != 6) finish(2);
    for (unsigned i = 0; i < 6; ++i) (void)uxListRemove(&buffers[i].xBufferListItem);
    if (FreeRTOS_udp_set_receive_limit(&socket, 4)) finish(3);
    for (unsigned i = 0; i < 4; ++i)
        if (xProcessReceivedUDPPacket(&buffers[i], 8888) != pdPASS) finish(4);
    if (xProcessReceivedUDPPacket(&buffers[4], 8888) != pdFAIL ||
        listCURRENT_LIST_LENGTH(&socket.u.xUDP.xWaitingPacketsList) != 4 ||
        listLIST_ITEM_CONTAINER(&buffers[4].xBufferListItem) != NULL) finish(5);
    (void)uxListRemove(&buffers[0].xBufferListItem);
    if (xProcessReceivedUDPPacket(&buffers[4], 8888) != pdPASS ||
        listCURRENT_LIST_LENGTH(&socket.u.xUDP.xWaitingPacketsList) != 4) finish(6);
    if (critical || suspended) finish(7);
    finish(0);
}
void reset(void)
{
    uint32_t *source = &_sidata;
    for (uint32_t *dest = &_sdata; dest < &_edata;) *dest++ = *source++;
    for (uint32_t *dest = &_sbss; dest < &_ebss;) *dest++ = 0;
    run();
}
__attribute__((section(".vectors"),used))
void (* const vectors[])(void) = {(void (*)(void))0x20010000, reset};
