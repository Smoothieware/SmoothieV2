#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <rmw_microros_internal/callbacks.h>
#include <rmw_microros_internal/types.h>

int64_t uxr_nanos(void) { return 1; }
int64_t rmw_uros_epoch_nanos(void) { return 1; }

int main(void)
{
  static rmw_context_impl_t context;
  static uint8_t payload[RMW_UXRCE_MAX_INPUT_BUFFER_SIZE + 1];
  ucdrBuffer reader;
  memset(payload, 0x91, sizeof payload);
  context.graph_info.datareader_id.id = 1;
  context.graph_info.datareader_id.type = 2;
  ucdr_init_buffer(&reader, payload, sizeof payload);
  on_topic(NULL, context.graph_info.datareader_id, 0, (uxrStreamId){0}, &reader,
           sizeof payload, &context);
  if (context.graph_info.initialized || context.graph_info.has_changed) {
    fputs("oversized graph payload was accepted\n", stderr);
    return 1;
  }
  ucdr_init_buffer(&reader, payload, sizeof payload);
  on_topic(NULL, context.graph_info.datareader_id, 0, (uxrStreamId){0}, &reader,
           RMW_UXRCE_MAX_INPUT_BUFFER_SIZE, &context);
  if (!context.graph_info.initialized || !context.graph_info.has_changed ||
      context.graph_info.micro_buffer_length != RMW_UXRCE_MAX_INPUT_BUFFER_SIZE ||
      context.graph_info.micro_buffer[RMW_UXRCE_MAX_INPUT_BUFFER_SIZE - 1] != 0x91) {
    fputs("valid maximum-size graph payload was not accepted\n", stderr);
    return 1;
  }
  return 0;
}
