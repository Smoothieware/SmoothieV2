#include "udp_transport_model.h"
#include "RosCustomTransport.h"
#include <uxr/client/profile/transport/custom/custom_transport.h>

int main()
{
    FreeRtosUdpTransport context;
    uxrCustomTransport session{}, probe{};
    RosCustomTransport::configure(session);
    RosCustomTransport::configure(probe);
    if (uxr_init_custom_transport(&session, &context) || created) return 1;
    context.observe_network(true, 1);
    if (!context.begin(0x01020304, 8888) ||
        context.poll_open() != FreeRtosUdpTransport::OpenResult::Pending) return 2;
    bound = true;
    if (context.poll_open() != FreeRtosUdpTransport::OpenResult::Ready ||
        !uxr_init_custom_transport(&session, &context) || session.framing || session.comm.mtu != 1024) return 3;
    if (uxr_init_custom_transport(&probe, &context) || uxr_close_custom_transport(&probe) || close_posts) return 4;
    uint8_t bytes[1024]{};
    if (!session.comm.send_msg(session.comm.instance, bytes, sizeof(bytes)) || writes != 1) return 5;
    outgoing = 10;
    if (session.comm.send_msg(session.comm.instance, bytes, sizeof(bytes)) || writes != 2 ||
        session.comm.comm_error() != static_cast<uint8_t>(FreeRtosUdpTransport::Error::Io)) return 6;
    incoming = 1024; sender_port = FreeRTOS_htons(8888);
    uint8_t *received = nullptr;
    size_t length = 0;
    if (!session.comm.recv_msg(session.comm.instance, &received, &length, 1) ||
        !received || length != 1024 || received[1023] != 0x5a || receive_ticks != 1) return 7;
    incoming = 1025;
    if (session.comm.recv_msg(session.comm.instance, &received, &length, 0) ||
        session.comm.comm_error() != static_cast<uint8_t>(FreeRtosUdpTransport::Error::Oversize)) return 8;
    incoming = -pdFREERTOS_ERRNO_EWOULDBLOCK;
    if (session.comm.recv_msg(session.comm.instance, &received, &length, 0) ||
        session.comm.comm_error() != static_cast<uint8_t>(FreeRtosUdpTransport::Error::Timeout)) return 9;
    uint8_t error = 0xff;
    if (RosCustomTransport::read(nullptr, bytes, 1, 0, &error) || error == 0xff || !error ||
        RosCustomTransport::write(nullptr, bytes, 1, &error) || !error ||
        RosCustomTransport::open(nullptr) || RosCustomTransport::close(nullptr)) return 10;
    if (uxr_close_custom_transport(&session) || close_posts != 1 ||
        uxr_close_custom_transport(&session) || close_posts != 1) return 11;
    acknowledged = true;
    if (!context.close() || !uxr_close_custom_transport(&session)) return 12;
    closing = false; acknowledged = false;
    if (!context.begin(0x01020304, 8888) ||
        context.poll_open() != FreeRtosUdpTransport::OpenResult::Pending ||
        context.poll_open() != FreeRtosUdpTransport::OpenResult::Ready ||
        !uxr_init_custom_transport(&probe, &context)) return 13;
    if (uxr_close_custom_transport(&probe) || close_posts != 2) return 14;
    acknowledged = true;
    if (!uxr_close_custom_transport(&probe)) return 15;
    return 0;
}
