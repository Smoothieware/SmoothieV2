// micro-ROS session pieces (T04 link spike). Compiled only in MICROROS=1
// unit-test builds. Links the memory arena, context, entity table, wait set and
// UDP transport into the firmware test image so that flash, RAM placement and
// helper calls can be measured. Running it needs a board.

#include "FreeRtosUdpTransport.h"
#include "RosBoardStack.h"
#include "NetworkState.h"
#include "RosContext.h"
#include "RosCustomTransport.h"
#include "RosEntities.h"
#include "RosMemory.h"
#include "RosWaitSet.h"


#include "../Unity/src/unity.h"
#include "TestRegistry.h"

// Unit-test images leave out the network module: the link is always down.
SmoothieNetwork::Snapshot SmoothieNetwork::current_snapshot() { return {}; }

namespace {
// Provisional arena size for the spike; the real size comes from measured
// high-water marks (T04/T17).
alignas(RosMemory::alignment) unsigned char arena[32 * 1024];
RosMemory memory(arena, sizeof arena);
RosContext context(memory);
RosEntities entities;
RosWaitSet wait_set;
FreeRtosUdpTransport transport;
// Never set: keeps the start paths reachable for the linker without running
// them, because a real start needs a network and an Agent.
volatile bool run_start_paths = false;
}

REGISTER_TEST(MicroRosSession, fresh_objects_stop_cleanly)
{
    TEST_ASSERT_TRUE(memory.ready());
    TEST_ASSERT_EQUAL_INT((int)RosWaitSet::Result::Stopped, (int)wait_set.stop());
    TEST_ASSERT_EQUAL_INT((int)RosEntities::Result::Stopped, (int)entities.stop());
    TEST_ASSERT_EQUAL_INT((int)RosContext::Result::Stopped, (int)context.stop());
    TEST_ASSERT_TRUE(transport.close());
    if (run_start_paths) {
        RosContext::Configuration configuration{0, 1, "smoothie", "", &transport,
                                                RosCustomTransport::open, RosCustomTransport::close,
                                                RosCustomTransport::write, RosCustomTransport::read};
        if (context.start(configuration) == RosContext::Result::Ready &&
            entities.start(context) == RosEntities::Result::Ready &&
            wait_set.start(context, entities) == RosWaitSet::Result::Ready) {
            (void)wait_set.wait(10);
        }
    }
}

// Only the bound ROS task may drive the stack; here no task is bound, so every
// call is refused and counted (rcutils' 64-bit atomics and error state assume
// a single calling task).
REGISTER_TEST(MicroRosSession, stack_refuses_unbound_caller)
{
    alignas(RosMemory::alignment) static unsigned char storage[1024];
    static RosMemory stack_memory(storage, sizeof storage);
    static RosBoardStack stack(stack_memory, {0x0100007f, 8888, 0, 1, "smoothie"});
    TEST_ASSERT_FALSE(stack.link_up());
    TEST_ASSERT_FALSE(stack.ping_agent());
    TEST_ASSERT_FALSE(stack.start_context());
    TEST_ASSERT_FALSE(stack.stop_entities(true));
    TEST_ASSERT_EQUAL_UINT32(4, stack.foreign_calls());
}
