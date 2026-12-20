/* Exercise actual RMW receive and expiry code with independent fake clocks. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <rmw_microros_internal/callbacks.h>
#include <rmw_microros_internal/types.h>

static int64_t monotonic_ns = 1000000000LL;
static int64_t epoch_offset_ns = 100000000000LL;

int64_t uxr_nanos(void) { return monotonic_ns; }
int64_t rmw_uros_epoch_nanos(void) { return monotonic_ns + epoch_offset_ns; }

static void test_request_and_reply_expiry(void)
{
  rmw_uxrce_service_t service = {0};
  rmw_uxrce_client_t client = {0};
  rmw_uxrce_static_input_buffer_t slot = {0};
  SampleIdentity sample = {0};
  uint8_t input[] = {7};
  ucdrBuffer reader;
  service.service_data_resquest = 9;
  service.qos.history = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
  service.qos.lifespan = (rmw_time_t){30, 0};
  service.mem.data = &service;
  service_memory.allocateditems = &service.mem;
  memset(&static_buffer_memory, 0, sizeof static_buffer_memory);
  slot.mem.data = &slot;
  static_buffer_memory.freeitems = &slot.mem;
  monotonic_ns = 1000000000LL;
  epoch_offset_ns = 100000000000LL;
  ucdr_init_buffer(&reader, input, sizeof input);
  on_request(NULL, (uxrObjectId){0}, 9, &sample, &reader, 1, NULL);
  assert(static_buffer_memory.allocateditems == &slot.mem);
  epoch_offset_ns += 60000000000LL;
  ++monotonic_ns;
  rmw_uxrce_clean_expired_static_input_buffer();
  assert(static_buffer_memory.allocateditems == &slot.mem);

  memset(&slot, 0, sizeof slot);
  memset(&static_buffer_memory, 0, sizeof static_buffer_memory);
  slot.mem.data = &slot;
  static_buffer_memory.freeitems = &slot.mem;
  client.client_data_request = 11;
  client.qos = service.qos;
  client.mem.data = &client;
  client_memory.allocateditems = &client.mem;
  ucdr_init_buffer(&reader, input, sizeof input);
  on_reply(NULL, (uxrObjectId){0}, 11, 12, &reader, 1, NULL);
  assert(static_buffer_memory.allocateditems == &slot.mem);
  assert(slot.related.reply_id == 12);
  epoch_offset_ns -= 120000000000LL;
  ++monotonic_ns;
  rmw_uxrce_clean_expired_static_input_buffer();
  assert(static_buffer_memory.allocateditems == &slot.mem);
}

int main(void)
{
  rmw_uxrce_subscription_t subscription = {0};
  rmw_uxrce_static_input_buffer_t buffer = {0};
  uint8_t input[] = {42};
  ucdrBuffer reader;
  subscription.datareader_id.id = 1;
  subscription.datareader_id.type = 2;
  subscription.qos.history = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
  subscription.qos.depth = 1;
  subscription.qos.lifespan = (rmw_time_t){30, 0};
  subscription.mem.data = &subscription;
  subscription_memory.allocateditems = &subscription.mem;
  buffer.mem.data = &buffer;
  static_buffer_memory.freeitems = &buffer.mem;
  ucdr_init_buffer(&reader, input, sizeof input);
  on_topic(NULL, subscription.datareader_id, 0, (uxrStreamId){0}, &reader, 1, NULL);
  assert(static_buffer_memory.allocateditems == &buffer.mem);
  assert(buffer.buffer[0] == 42);
  monotonic_ns += 1000000000LL;
  epoch_offset_ns += 60000000000LL;
  rmw_uxrce_clean_expired_static_input_buffer();
  if (static_buffer_memory.allocateditems != &buffer.mem) {
    fputs("message expired after epoch jumped despite only one second elapsed\n", stderr);
    return 1;
  }
  epoch_offset_ns -= 120000000000LL;
  rmw_uxrce_clean_expired_static_input_buffer();
  if (static_buffer_memory.allocateditems != &buffer.mem) {
    fputs("message expired after epoch moved backwards\n", stderr);
    return 1;
  }
  monotonic_ns = 31000000000LL;
  rmw_uxrce_clean_expired_static_input_buffer();
  assert(static_buffer_memory.allocateditems == &buffer.mem); /* exact expiry */
  ++monotonic_ns;
  rmw_uxrce_clean_expired_static_input_buffer();
  assert(static_buffer_memory.allocateditems == NULL);

  /* A very large lifetime must not overflow when added to a timestamp. */
  subscription.qos.lifespan = (rmw_time_t){INT64_MAX / 1000000000LL, 0};
  monotonic_ns = 1000000000000LL;
  ucdr_init_buffer(&reader, input, sizeof input);
  on_topic(NULL, subscription.datareader_id, 0, (uxrStreamId){0}, &reader, 1, NULL);
  assert(static_buffer_memory.allocateditems == &buffer.mem);
  ++monotonic_ns;
  rmw_uxrce_clean_expired_static_input_buffer();
  if (static_buffer_memory.allocateditems != &buffer.mem) {
    fputs("message expired because its lifetime overflowed\n", stderr);
    return 1;
  }

  /* Two arrivals remain ordered when the epoch changes between them. */
  rmw_uxrce_static_input_buffer_t second = {0};
  second.mem.data = &second;
  static_buffer_memory.freeitems = &second.mem;
  subscription.qos.depth = 2;
  epoch_offset_ns = -2000000000000LL;
  ++monotonic_ns;
  input[0] = 43;
  ucdr_init_buffer(&reader, input, sizeof input);
  on_topic(NULL, subscription.datareader_id, 0, (uxrStreamId){0}, &reader, 1, NULL);
  assert(second.buffer[0] == 43);
  if (rmw_uxrce_find_static_input_buffer_by_owner(&subscription) != &buffer.mem) {
    fputs("epoch jump changed receive order\n", stderr);
    return 1;
  }
  test_request_and_reply_expiry();
  return 0;
}
