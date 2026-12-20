// micro-ROS startup (T03). Compiled only in MICROROS=1 unit-test builds, which
// add the startup sources (see the Rakefile). Links the startup glue
// (discovery, admission, boot identity) into the firmware test image; running
// it needs a board.

#include "MachineDiscovery.h"
#include "MicroRosModule.h"
#include "RosAdmission.h"

#include "../Unity/src/unity.h"
#include "TestRegistry.h"

REGISTER_TEST(MicroRosStartup, discovery_of_fixed_inventory)
{
    const MachineDiscovery::Motor motors[] = {{0, 0, false}, {1, 1, false}, {2, 2, false}};
    const MachineDiscovery::Instance instances[] = {{"temperature control", "hotend", false, 0}};
    static MachineDiscovery discovery;
    static ResourceRegistry registry;
    auto result = discovery.discover({motors, 3, instances, 1, nullptr, 0}, registry);
    TEST_ASSERT_EQUAL_INT((int)MachineDiscovery::Status::Ok, (int)result.status);
    TEST_ASSERT_EQUAL_INT(7, (int)result.count);
}

REGISTER_TEST(MicroRosStartup, admission_before_startup_is_off)
{
    MicroRosModule &module = MicroRosModule::instance();
    TEST_ASSERT_EQUAL_INT((int)RosMode::Off, (int)module.mode());
    RosAdmissionInput input;
    TEST_ASSERT_EQUAL_INT((int)RosMode::Unavailable, (int)RosAdmission::decide(input).mode);
}
