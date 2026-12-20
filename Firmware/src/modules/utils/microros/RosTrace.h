#pragma once
#include <cstdint>

// Progress of the ROS task, printed by the console command `ros`. Written by
// the ROS task only (plain counters, 40 bytes of .bss), read by the console
// without a lock: a torn value is harmless, it is a diagnostic. Added during
// the first board run, when a stalled connection could not otherwise be
// located (no debug UART is attached to the board).
struct RosTraceData {
    volatile uint32_t step;          // last stage entered (see the numbers in RosContext.cpp and RosBoardStack.cpp)
    volatile uint32_t pings_ok;      // Agent pings answered
    volatile uint32_t pings_failed;  // Agent pings without an answer
    volatile uint32_t writes;        // datagrams the transport sent
    volatile uint32_t write_bytes;
    volatile uint32_t reads;         // datagrams the transport received
    volatile uint32_t read_bytes;
    volatile uint32_t read_errors;   // receive calls that returned nothing (timeout, foreign, error)
    volatile int32_t last_status;    // rcl or rmw code of the last failed context stage
    volatile uint32_t dst_addr;      // destination of the last datagram sent
    volatile uint32_t dst_port;      // network byte order as stored by the IP stack
    volatile uint32_t sockets;       // sockets created
    volatile uint32_t closes;        // close attempts
    volatile uint32_t last_error;    // FreeRtosUdpTransport::Error of the last failed write or read
};

inline RosTraceData &ros_trace()
{
    static RosTraceData data{};
    return data;
}
