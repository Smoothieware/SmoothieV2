#include "RosCustomTransport.h"
#ifdef SMOOTHIE_MICROROS
#include "FreeRtosUdpTransport.h"
#include <uxr/client/profile/transport/custom/custom_transport.h>

static_assert(UXR_CONFIG_CUSTOM_TRANSPORT_MTU == FreeRtosUdpTransport::mtu,
              "XRCE and Smoothieware transport MTUs must agree");

namespace RosCustomTransport {
void configure(uxrCustomTransport &transport)
{
    uxr_set_custom_transport_callbacks(&transport, false, open, close, write, read);
}

bool open(uxrCustomTransport *transport)
{
    if (!transport || !transport->args) return false;
    return static_cast<FreeRtosUdpTransport *>(transport->args)->claim(transport);
}

bool close(uxrCustomTransport *transport)
{
    if (!transport || !transport->args) return false;
    return static_cast<FreeRtosUdpTransport *>(transport->args)->close(transport);
}

size_t write(uxrCustomTransport *transport, const uint8_t *buffer, size_t length, uint8_t *error)
{
    if (!error) return 0;
    *error = static_cast<uint8_t>(FreeRtosUdpTransport::Error::NotReady);
    if (!transport || !transport->args) return 0;
    return static_cast<FreeRtosUdpTransport *>(transport->args)->write(transport, buffer, length, error);
}

size_t read(uxrCustomTransport *transport, uint8_t *buffer, size_t capacity, int timeout_ms, uint8_t *error)
{
    if (!error) return 0;
    *error = static_cast<uint8_t>(FreeRtosUdpTransport::Error::NotReady);
    if (!transport || !transport->args) return 0;
    return static_cast<FreeRtosUdpTransport *>(transport->args)->read(transport, buffer, capacity, timeout_ms, error);
}
}
#endif
