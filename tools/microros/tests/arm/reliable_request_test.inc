/* Synthetic XRCE peer packets exercise the real client's input history and
 * service callback. This is not independent Agent interoperability evidence. */
#include <uxr/client/client.h>
static uint8_t request_packets[2][1024], request_payload[1449];
static size_t request_lengths[2];
static unsigned captured_requests, delivered_requests, request_callbacks;
static const unsigned *delivery_order;
static unsigned delivery_count;
static bool capture_request(void *instance, const uint8_t *bytes, size_t length)
{
    (void)instance;
    if (length < 8 || length > 1024) finish(130);
    if (bytes[4] != 13) return true;
    if (captured_requests >= 2) finish(131);
    memcpy(request_packets[captured_requests], bytes, length);
    request_lengths[captured_requests] = length;
    if (!captured_requests) {
        if (request_packets[0][8] != 7) finish(132);
        // Same service DATA layout; convert peer WRITE_DATA into Agent DATA.
        request_packets[0][8] = 9;
    }
    ++captured_requests;
    return true;
}
static bool ignore_control(void *instance, const uint8_t *bytes, size_t length)
{ (void)instance; (void)bytes; (void)length; return true; }
static bool receive_request(void *instance, uint8_t **bytes, size_t *length, int timeout)
{
    (void)instance; (void)timeout;
    if (delivered_requests == delivery_count) return false;
    unsigned index = delivery_order[delivered_requests++];
    *bytes = request_packets[index];
    *length = request_lengths[index];
    return true;
}
static void consume_request(uxrSession *session, uxrObjectId object, uint16_t request,
                            SampleIdentity *identity, ucdrBuffer *input, uint16_t length, void *args)
{
    (void)session; (void)request; (void)identity; (void)args;
    if (object.type != UXR_REPLIER_ID || length != 1449) finish(133);
    for (size_t i = 0; i < sizeof(request_payload); ++i) {
        uint8_t byte;
        if (!ucdr_deserialize_uint8_t(input, &byte) || byte != request_payload[i]) finish(134);
    }
    ++request_callbacks;
}
static void run_reliable_request(void)
{
    static uxrSession peer, receiver;
    // Production input history is 2 (colcon.meta): the 2-fragment request must fit.
    static uint8_t outgoing[4 * 1024], incoming[2 * 1024];
    uxrCommunication peer_communication = {0}, receiver_communication = {0};
    peer_communication.send_msg = capture_request;
    peer_communication.mtu = receiver_communication.mtu = 1024;
    receiver_communication.send_msg = ignore_control;
    receiver_communication.recv_msg = receive_request;
    uxr_init_session(&peer, &peer_communication, 0x12345678);
    uxrStreamId output = uxr_create_output_reliable_stream(&peer, outgoing, sizeof(outgoing), 4);
    SampleIdentity identity = {0};
    for (size_t i = 0; i < sizeof(request_payload); ++i) request_payload[i] = (uint8_t)(i * 19 + 7);
    if (uxr_buffer_reply(&peer, output, uxr_object_id(1, UXR_REPLIER_ID), &identity,
                         request_payload, sizeof(request_payload)) == UXR_INVALID_REQUEST_ID) finish(135);
    uxr_flash_output_streams(&peer);
    if (captured_requests != 2) finish(136);
    const unsigned orders[4][4] = {{0, 1}, {1, 0}, {0, 0, 1, 1}, {1, 1, 0, 0}};
    const unsigned counts[4] = {2, 2, 4, 4};
    for (unsigned scenario = 0; scenario < 4; ++scenario) {
        delivered_requests = request_callbacks = 0;
        delivery_order = orders[scenario]; delivery_count = counts[scenario];
        uxr_init_session(&receiver, &receiver_communication, 0x12345678);
        uxr_create_input_reliable_stream(&receiver, incoming, sizeof(incoming), 2);
        uxr_set_request_callback(&receiver, consume_request, NULL);
        uxr_run_session_time(&receiver, 0);
        if (delivered_requests != delivery_count || request_callbacks != 1) {
            printf("{\"type\":\"error\",\"scenario\":%u,\"callbacks\":%u}\n", scenario, request_callbacks);
            fflush(stdout); finish(137);
        }
    }
    printf("{\"type\":\"result\",\"message_type\":\"reliable_request\",\"roundtrips\":0,\"payload_bytes\":1449,\"fragments\":2,\"delivery_scenarios\":4}\n");
}
