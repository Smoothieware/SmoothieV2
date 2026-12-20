/* A complete incoming payload must fit the RMW-owned destination. */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <rmw_microros_internal/callbacks.h>
#include <rmw_microros_internal/types.h>

int64_t uxr_nanos(void) { return 1; }
int64_t rmw_uros_epoch_nanos(void) { return 1; }

int main(void)
{
  static struct {
    rmw_uxrce_static_input_buffer_t slot;
    uint8_t guard[512];
  } storage;
  static uint8_t payload[RMW_UXRCE_MAX_INPUT_BUFFER_SIZE + 256];
  rmw_uxrce_subscription_t subscription = {0};
  ucdrBuffer reader;
  memset(payload, 0xa5, sizeof payload);
  memset(storage.guard, 0x5a, sizeof storage.guard);
  subscription.datareader_id.id = 1;
  subscription.datareader_id.type = 2;
  subscription.qos.history = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
  subscription.mem.data = &subscription;
  subscription_memory.allocateditems = &subscription.mem;
  storage.slot.mem.data = &storage.slot;
  static_buffer_memory.freeitems = &storage.slot.mem;
  ucdr_init_buffer(&reader, payload, sizeof payload);
  on_topic(NULL, subscription.datareader_id, 0, (uxrStreamId){0}, &reader,
           sizeof payload, NULL);
  for (size_t i = 0; i < sizeof storage.guard; ++i) {
    if (storage.guard[i] != 0x5a) {
      fputs("oversized received payload wrote beyond the RMW buffer\n", stderr);
      return 1;
    }
  }
  if (static_buffer_memory.allocateditems != NULL) {
    fputs("oversized received payload was accepted\n", stderr);
    return 1;
  }
  /* The exact bound is valid; a later oversized arrival must not evict it. */
  ucdr_init_buffer(&reader, payload, sizeof payload);
  on_topic(NULL, subscription.datareader_id, 0, (uxrStreamId){0}, &reader,
           RMW_UXRCE_MAX_INPUT_BUFFER_SIZE, NULL);
  if (static_buffer_memory.allocateditems != &storage.slot.mem ||
      storage.slot.buffer[RMW_UXRCE_MAX_INPUT_BUFFER_SIZE - 1] != 0xa5) {
    fputs("valid maximum-size message was not received\n", stderr);
    return 1;
  }
  subscription.qos.depth = 1;
  ucdr_init_buffer(&reader, payload, sizeof payload);
  on_topic(NULL, subscription.datareader_id, 0, (uxrStreamId){0}, &reader,
           sizeof payload, NULL);
  if (static_buffer_memory.allocateditems != &storage.slot.mem ||
      storage.slot.length != RMW_UXRCE_MAX_INPUT_BUFFER_SIZE) {
    fputs("oversized message replaced a valid queued message\n", stderr);
    return 1;
  }

  rmw_uxrce_service_t service = {0};
  rmw_uxrce_client_t client = {0};
  SampleIdentity sample = {0};
  service.service_data_resquest = 9;
  service.mem.data = &service;
  service_memory.allocateditems = &service.mem;
  client.client_data_request = 11;
  client.mem.data = &client;
  client_memory.allocateditems = &client.mem;
  memset(&static_buffer_memory, 0, sizeof static_buffer_memory);
  memset(&storage.slot, 0, sizeof storage.slot);
  storage.slot.mem.data = &storage.slot;
  static_buffer_memory.freeitems = &storage.slot.mem;
  ucdr_init_buffer(&reader, payload, sizeof payload);
  on_request(NULL, (uxrObjectId){0}, 9, &sample, &reader, sizeof payload, NULL);
  ucdr_init_buffer(&reader, payload, sizeof payload);
  on_reply(NULL, (uxrObjectId){0}, 11, 12, &reader, sizeof payload, NULL);
  if (static_buffer_memory.allocateditems != NULL) {
    fputs("oversized request or reply was accepted\n", stderr);
    return 1;
  }
  for (size_t i = 0; i < sizeof storage.guard; ++i) {
    if (storage.guard[i] != 0x5a) {
      fputs("oversized request or reply wrote beyond the RMW buffer\n", stderr);
      return 1;
    }
  }
  return 0;
}
