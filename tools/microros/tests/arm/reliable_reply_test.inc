/* Real pinned XRCE service-reply fragmentation, with a bounded synthetic sink.
 * No acknowledgement, Agent, network driver or hardware is simulated here. */
#include <uxr/client/client.h>
static uint8_t reply_payload[13633], assembled_reply[16384];
static unsigned reply_packets, final_fragments;
static size_t assembled_length, largest_reply_packet;
static bool acknowledgement_ready;
static bool receive_reply_ack(void *instance, uint8_t **bytes, size_t *length, int timeout)
{
    (void)instance; (void)timeout;
    // Session without client key; ACKNACK with first-unacked sequence 14,
    // no negative bits, reliable stream zero. XRCE fields are little endian.
    static uint8_t acknowledgement[] = {0x81, 0, 0, 0, 10, 1, 5, 0, 14, 0, 0, 0, 0x80};
    if (!acknowledgement_ready) return false;
    acknowledgement_ready = false;
    *bytes = acknowledgement; *length = sizeof(acknowledgement);
    return true;
}
static bool capture_reply(void *instance, const uint8_t *bytes, size_t length)
{
    (void)instance;
    if (!bytes || length < 8 || length > 1024) finish(120);
    if (length > largest_reply_packet) largest_reply_packet = length;
    // XRCE session without client key: four-byte header, then submessage.
    if (bytes[4] != 13) return true; // Ignore heartbeat control traffic.
    size_t fragment_length = bytes[6] | ((size_t)bytes[7] << 8);
    if (fragment_length != length - 8 || assembled_length + fragment_length > sizeof(assembled_reply)) finish(121);
    memcpy(assembled_reply + assembled_length, bytes + 8, fragment_length);
    assembled_length += fragment_length;
    ++reply_packets;
    if (bytes[5] & 2) ++final_fragments;
    return true;
}
static void run_reliable_reply(void)
{
    static uxrSession session;
    static uint8_t output_history[16 * 1024];
    uxrCommunication communication = {0};
    communication.send_msg = capture_reply;
    communication.recv_msg = receive_reply_ack;
    communication.mtu = 1024;
    uxr_init_session(&session, &communication, 0x12345678);
    uxrStreamId stream = uxr_create_output_reliable_stream(&session, output_history, sizeof(output_history), 16);
    SampleIdentity identity = {0};
    for (size_t i = 0; i < sizeof(reply_payload); ++i) reply_payload[i] = (uint8_t)(i * 37 + 11);
    if (uxr_buffer_reply(&session, stream, uxr_object_id(1, UXR_REPLIER_ID), &identity,
                         reply_payload, sizeof(reply_payload)) == UXR_INVALID_REQUEST_ID) finish(122);
    uxr_flash_output_streams(&session);
    // Inner WRITE_DATA subheader (4), request/object (4), sample identity (24).
    if (reply_packets != 14 || final_fragments != 1 || assembled_length != 13668 ||
        memcmp(assembled_reply + 32, reply_payload, sizeof(reply_payload))) {
        printf("{\"type\":\"error\",\"packets\":%u,\"last_fragments\":%u,\"assembled_bytes\":%lu}\n",
               reply_packets, final_fragments, (unsigned long)assembled_length);
        fflush(stdout); finish(123);
    }
    // Fourteen unacknowledged fragments leave insufficient history for another
    // maximum reply. Reject it rather than overwrite the first reply.
    if (uxr_buffer_reply(&session, stream, uxr_object_id(1, UXR_REPLIER_ID), &identity,
                         reply_payload, sizeof(reply_payload)) != UXR_INVALID_REQUEST_ID) finish(124);
    uxr_flash_output_streams(&session);
    if (reply_packets != 14) finish(125);
    acknowledgement_ready = true;
    if (!uxr_run_session_time(&session, 0) || acknowledgement_ready) finish(126);
    reply_packets = final_fragments = 0;
    assembled_length = 0;
    if (uxr_buffer_reply(&session, stream, uxr_object_id(1, UXR_REPLIER_ID), &identity,
                         reply_payload, sizeof(reply_payload)) == UXR_INVALID_REQUEST_ID) finish(127);
    uxr_flash_output_streams(&session);
    if (reply_packets != 14 || final_fragments != 1 || assembled_length != 13668 ||
        memcmp(assembled_reply + 32, reply_payload, sizeof(reply_payload))) finish(128);
    printf("{\"type\":\"result\",\"message_type\":\"reliable_reply\",\"roundtrips\":0,\"payload_bytes\":13633,\"fragments\":14,\"largest_packet_bytes\":%lu}\n",
           (unsigned long)largest_reply_packet);
}
