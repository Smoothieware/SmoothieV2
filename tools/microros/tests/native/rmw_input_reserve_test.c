/* Lease renewals must reach the Control service even when every other service
 * has a request waiting: the shared static input pool keeps buffers back for
 * Control (rmw-reserve-control-input.patch). Requests arrive through the real
 * on_request callback; the pool and services are set up by hand. */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <rmw_microros_internal/callbacks.h>
#include <rmw_microros_internal/types.h>

/* Weak stand-in so the unpatched library links for the red run; the
 * patched types.c definition replaces it. */
void rmw_uxrce_reserve_static_input_buffers(const void *entity, size_t count);
__attribute__((weak)) void rmw_uxrce_reserve_static_input_buffers(const void *entity, size_t count)
{
  (void)entity;
  (void)count;
}

static int64_t clock_ns;
int64_t uxr_nanos(void) { return ++clock_ns; }
int64_t rmw_uros_epoch_nanos(void) { return ++clock_ns; }

enum { pool_size = 4, others = 4, control_depth = 2 };

static rmw_uxrce_static_input_buffer_t pool[pool_size];
static rmw_uxrce_service_t services[others + 1];  /* last one is Control */
static rmw_uxrce_node_t node;
static int failures;

static void check(int ok, const char *what)
{
  if (!ok) {
    fprintf(stderr, "%s\n", what);
    ++failures;
  }
}

static void reset(void)
{
  memset(pool, 0, sizeof pool);
  memset(&static_buffer_memory, 0, sizeof static_buffer_memory);
  for (int i = 0; i < pool_size; ++i) {
    pool[i].mem.data = &pool[i];
    pool[i].mem.next = i + 1 < pool_size ? &pool[i + 1].mem : NULL;
    pool[i].mem.prev = i > 0 ? &pool[i - 1].mem : NULL;
  }
  static_buffer_memory.freeitems = &pool[0].mem;
  static_buffer_memory.is_initialized = true;
  memset(services, 0, sizeof services);
  for (int i = 0; i <= others; ++i) {
    services[i].service_data_resquest = (uint16_t)(10 + i);
    services[i].qos.history = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
    services[i].qos.depth = i == others ? control_depth : 1;
    services[i].owner_node = &node;
    services[i].mem.data = &services[i];
    services[i].mem.next = i < others ? &services[i + 1].mem : NULL;
  }
  service_memory.allocateditems = &services[0].mem;
  rmw_uxrce_reserve_static_input_buffers(&services[others], control_depth);
}

/* One request whose first payload byte identifies it. */
static void deliver(int service, uint8_t marker)
{
  uint8_t payload[16];
  memset(payload, marker, sizeof payload);
  ucdrBuffer reader;
  ucdr_init_buffer(&reader, payload, sizeof payload);
  SampleIdentity sample = {0};
  on_request(NULL, (uxrObjectId){0}, services[service].service_data_resquest, &sample, &reader,
             sizeof payload, NULL);
}

static int held_marker(int service, uint8_t marker)
{
  for (int i = 0; i < pool_size; ++i)
    if (pool[i].owner == &services[service] && pool[i].buffer[0] == marker) return 1;
  return 0;
}

int main(void)
{
  /* Every other service has a request waiting, then the owner renews. */
  reset();
  for (int i = 0; i < others; ++i) deliver(i, (uint8_t)(0x20 + i));
  deliver(others, 0xA1);
  check(held_marker(others, 0xA1), "owner renewal dropped: other services took the reserved input buffers");
  check(held_marker(0, 0x20) && held_marker(1, 0x21), "other services lost their unreserved buffers");

  /* The reservation never starves Control of its depth; a renewal survives
   * fewer than control_depth later Control requests between drains. */
  reset();
  deliver(others, 0xA2);
  deliver(others, 0xB0);  /* a stranger's Control request */
  for (int i = 0; i < others; ++i) deliver(i, (uint8_t)(0x30 + i));
  check(held_marker(others, 0xA2) && held_marker(others, 0xB0), "Control depth not kept");
  deliver(others, 0xB1);
  check(!held_marker(others, 0xA2), "documented residual changed: keep-last should replace the oldest Control request");

  /* With no reservation the pool is shared as before. */
  reset();
  rmw_uxrce_reserve_static_input_buffers(NULL, 0);
  for (int i = 0; i < others; ++i) deliver(i, (uint8_t)(0x40 + i));
  check(held_marker(3, 0x43), "unreserved pool no longer shared");
  return failures;
}
