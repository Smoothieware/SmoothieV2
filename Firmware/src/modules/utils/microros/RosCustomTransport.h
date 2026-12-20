#pragma once
#ifdef SMOOTHIE_MICROROS
#include <cstddef>
#include <cstdint>
struct uxrCustomTransport;

// Adapter for the pinned XRCE custom callback ABI. Configure an uninitialized
// middleware transport, then initialize it with a prepared FreeRtosUdpTransport
// as args. The context outlives middleware teardown and pending socket cleanup.
namespace RosCustomTransport {
void configure(uxrCustomTransport &transport);
bool open(uxrCustomTransport *transport);
bool close(uxrCustomTransport *transport);
size_t write(uxrCustomTransport *transport, const uint8_t *buffer, size_t length, uint8_t *error);
size_t read(uxrCustomTransport *transport, uint8_t *buffer, size_t capacity, int timeout_ms, uint8_t *error);
}
#endif
