/* Characterize the actual pinned client at our packet boundary. This is an
 * emulator transport sink, not a network or Agent acceptance test. */
#include <uxr/client/client.h>
static unsigned packet_count;
static size_t packet_length;
static bool capture_packet(void *instance, const uint8_t *bytes, size_t length)
{
    (void)instance;
    if (!bytes || length > 1024) finish(110);
    ++packet_count;
    packet_length = length;
    return true;
}
static void run_packet_reservation(void)
{
    static uxrSession session;
    static uint8_t buffer[1024];
    uxrCommunication communication = {0};
    communication.send_msg = capture_packet;
    communication.mtu = 1024;
    uxr_init_session(&session, &communication, 0x12345678);
    uxrStreamId stream = uxr_create_output_best_effort_stream(&session, buffer, sizeof(buffer));
    uxrObjectId writer = uxr_object_id(1, UXR_DATAWRITER_ID);
    ucdrBuffer output;
    const unsigned payloads[] = {607, 1000, 1012};
    // Four-byte session, four-byte subheader, four-byte WRITE_DATA header,
    // and padding of the payload to a four-byte boundary.
    const unsigned packet_sizes[] = {620, 1012, 1024};
    for (unsigned i = 0; i < 3; ++i) {
        if (uxr_prepare_output_stream(&session, stream, writer, &output, payloads[i]) == UXR_INVALID_REQUEST_ID)
            finish(111 + i);
        for (unsigned byte = 0; byte < payloads[i]; ++byte)
            if (!ucdr_serialize_uint8_t(&output, 0x5a)) finish(114);
        uxr_flash_output_streams(&session);
        if (packet_count != i + 1 || packet_length != packet_sizes[i]) {
            printf("{\"type\":\"error\",\"payload_bytes\":%u,\"packets\":%u,\"packet_bytes\":%lu}\n",
                   payloads[i], packet_count, (unsigned long)packet_length);
            fflush(stdout);
            finish(115);
        }
    }
    if (uxr_prepare_output_stream(&session, stream, writer, &output, 1013) != UXR_INVALID_REQUEST_ID)
        finish(116);
    uxr_flash_output_streams(&session);
    if (packet_count != 3) finish(117);
    printf("{\"type\":\"result\",\"message_type\":\"packet_reservation\",\"roundtrips\":0,\"packets\":3,\"maximum_payload_bytes\":1012,\"maximum_packet_bytes\":1024}\n");
}
