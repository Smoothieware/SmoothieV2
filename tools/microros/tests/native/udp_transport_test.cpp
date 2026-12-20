#include "udp_transport_model.h"

#include <cstring>

// Exit codes of the sequence case are named in test_udp_transport.py.
static int lifecycle_sequence()
{
    FreeRtosUdpTransport transport;
    int owner, stranger;
    uint8_t bytes[1026]{}, error = 0xff;
    if (transport.begin(0x01020304, 8888) || created) return 1;
    transport.observe_network(true, 1);
    create_fails = true;
    if (transport.begin(0x01020304, 8888)) return 2;
    create_fails = false; queue_full = true;
    if (!transport.begin(0x01020304, 8888) || transport.claim(&owner)) return 3;
    if (transport.poll_open() != FreeRtosUdpTransport::OpenResult::Pending || bind_posts) return 4;
    queue_full = false;
    if (transport.poll_open() != FreeRtosUdpTransport::OpenResult::Pending || bind_posts != 1) return 5;
    if (transport.poll_open() != FreeRtosUdpTransport::OpenResult::Pending || bind_posts != 1) return 6;
    bound = true;
    if (transport.poll_open() != FreeRtosUdpTransport::OpenResult::Ready || !transport.claim(&owner) ||
        transport.claim(&stranger) || transport.begin(0x01020304, 8888)) return 7;
    sender_port = FreeRTOS_htons(8888);
    incoming = 1024;
    if (transport.read(&owner, bytes, 1024, 1, &error) != 1024 || error || receive_ticks != 1 || bytes[1023] != 0x5a) return 8;
    incoming = 9000;
    if (transport.read(&owner, bytes, 1024, 0, &error) || !error || receive_ticks) return 9;
    incoming = 1024;
    std::memset(bytes, 0x33, sizeof(bytes));
    if (transport.read(&owner, bytes, 16, 0, &error) || !error || bytes[0] != 0x33 || bytes[16] != 0x33) return 10;
    sender = 0x99999999;
    unsigned before = reads;
    if (transport.read(&owner, bytes, 1024, 2000, &error) || !error ||
        reads != before + FreeRtosUdpTransport::foreign_drain_limit || receive_ticks != 200) return 11;
    sender = 0x01020304;
    incoming = -pdFREERTOS_ERRNO_EWOULDBLOCK;
    if (transport.read(&owner, bytes, 1024, 0, &error) ||
        error != static_cast<uint8_t>(FreeRtosUdpTransport::Error::Timeout)) return 12;
    before = reads;
    if (transport.read(&owner, bytes, 1024, -1, &error) || !error || reads != before ||
        transport.read(&owner, bytes, 1024, 2001, &error) || !error || reads != before) return 13;
    if (transport.write(&owner, bytes, 1024, &error) != 1024 || error || writes != 1) return 14;
    outgoing = 128;
    if (transport.write(&owner, bytes, 1024, &error) || !error || writes != 2) return 15;
    if (transport.write(&owner, bytes, 1025, &error) || !error || writes != 2 ||
        transport.write(&stranger, bytes, 1, &error) || !error || writes != 2) return 16;
    if (transport.close(&stranger) || close_posts) return 17;
    queue_full = true;
    // A middleware close releases the claim and keeps the socket; only the
    // ROS task's owner-less close tears it down (retried while the queue is full).
    if (!transport.close(&owner) || close_posts || !transport.claim(&stranger) ||
        !transport.close(&stranger) || transport.close() || close_posts) return 18;
    queue_full = false;
    if (transport.close() || close_posts != 1 || transport.close() || close_posts != 1) return 19;
    if (transport.begin(0x01020304, 8888)) return 20;
    acknowledged = true;
    if (!transport.close() || !transport.close() || close_posts != 1) return 21;
    closing = false; acknowledged = false;
    if (!transport.begin(0x01020304, 8888)) return 22;
    if (transport.poll_open() != FreeRtosUdpTransport::OpenResult::Pending || bind_posts != 2) return 26;
    transport.observe_network(true, 2);
    if (transport.poll_open() != FreeRtosUdpTransport::OpenResult::Failed || transport.claim(&owner)) return 23;
    before = reads;
    if (transport.read(&owner, bytes, 1024, 0, &error) || !error || reads != before) return 24;
    acknowledged = true;
    if (!transport.close()) return 25;
    closing = false; acknowledged = false; option_fails = true;
    const unsigned closes_before_failure = close_posts;
    if (transport.begin(0x01020304, 8888) || close_posts != closes_before_failure + 1 ||
        transport.begin(0x01020304, 8888) || transport.close()) return 27;
    acknowledged = true;
    if (!transport.close()) return 28;
    closing = false; acknowledged = false; option_fails = false;
    if (!transport.begin(0x01020304, 8888) ||
        transport.poll_open() != FreeRtosUdpTransport::OpenResult::Pending ||
        transport.poll_open() != FreeRtosUdpTransport::OpenResult::Ready || !transport.claim(&owner)) return 29;
    incoming = 0;
    if (transport.read(&owner, bytes, 1024, 0, &error) ||
        error != static_cast<uint8_t>(FreeRtosUdpTransport::Error::Empty)) return 30;
    incoming = -pdFREERTOS_ERRNO_EINVAL;
    if (transport.read(&owner, bytes, 1024, 0, &error) ||
        error != static_cast<uint8_t>(FreeRtosUdpTransport::Error::Io)) return 31;
    before = reads;
    if (transport.read(&owner, bytes, 1024, 0, nullptr) || reads != before ||
        transport.read(&owner, nullptr, 1024, 0, &error) || !error || reads != before) return 32;
    before = writes;
    if (transport.write(&owner, bytes, 0, &error) || !error || writes != before ||
        transport.write(&owner, bytes, 1, nullptr) || writes != before) return 33;
    incoming = 1; sender_port = FreeRTOS_htons(9999);
    if (transport.read(&owner, bytes, 1024, 0, &error) ||
        error != static_cast<uint8_t>(FreeRtosUdpTransport::Error::Foreign)) return 34;
    transport.observe_network(false, 2);
    before = writes;
    if (transport.write(&owner, bytes, 1, &error) || !error || writes != before) return 35;
    // Link recovery must not resurrect an old socket even if a caller repeats
    // the old generation. A complete close and new bind are still required.
    transport.observe_network(true, 2);
    if (transport.write(&owner, bytes, 1, &error) || !error || writes != before) return 38;
    if (transport.close()) return 36;
    acknowledged = true;
    if (!transport.close()) return 37;
    return 0;
}

static bool open(FreeRtosUdpTransport &transport, int *owner)
{
    transport.observe_network(true, 1);
    if (!transport.begin(0x01020304, 8888) ||
        transport.poll_open() != FreeRtosUdpTransport::OpenResult::Pending) return false;
    bound = true;
    return transport.poll_open() == FreeRtosUdpTransport::OpenResult::Ready && transport.claim(owner);
}

// A burst of foreign datagrams ahead of an Agent datagram is drained in one
// call (the socket keeps only a few datagrams, so returning per foreign
// datagram lets a flood push Agent traffic out); a continuous flood still
// returns after a fixed number of discards.
static int foreign_flood_drains()
{
    FreeRtosUdpTransport transport;
    int owner;
    uint8_t bytes[1024]{}, error = 0xff;
    if (!open(transport, &owner)) return 1;
    sender_port = FreeRTOS_htons(8888);
    incoming = 64;
    foreign_queued = FreeRtosUdpTransport::foreign_drain_limit - 1;
    unsigned before = reads;
    if (transport.read(&owner, bytes, 1024, 0, &error) != 64 || error ||
        reads != before + FreeRtosUdpTransport::foreign_drain_limit) return 2;
    sender = 0x99999999;
    before = reads;
    if (transport.read(&owner, bytes, 1024, 0, &error) ||
        error != static_cast<uint8_t>(FreeRtosUdpTransport::Error::Foreign) ||
        reads != before + FreeRtosUdpTransport::foreign_drain_limit) return 3;
    return 0;
}

// A temporary probe (the pre-session Agent ping) opens and closes the
// transport; the bound socket must survive for the session that follows.
static int release_keeps_socket()
{
    FreeRtosUdpTransport transport;
    int probe, session;
    uint8_t bytes[64]{}, error = 0xff;
    if (!open(transport, &probe)) return 1;
    if (!transport.close(&probe) || close_posts) return 2;
    if (transport.poll_open() != FreeRtosUdpTransport::OpenResult::Ready || !transport.claim(&session)) return 3;
    if (transport.write(&session, bytes, 64, &error) != 64 || error) return 4;
    if (transport.close(&probe)) return 5;  // a released owner cannot close the new one
    if (transport.close() || close_posts != 1) return 6;
    return 0;
}

int main(int argc, char **argv)
{
    if (argc != 2) return 90;
    if (std::strcmp(argv[1], "lifecycle_sequence") == 0) return lifecycle_sequence();
    if (std::strcmp(argv[1], "foreign_flood_drains") == 0) return foreign_flood_drains();
    if (std::strcmp(argv[1], "release_keeps_socket") == 0) return release_keeps_socket();
    return 91;
}
