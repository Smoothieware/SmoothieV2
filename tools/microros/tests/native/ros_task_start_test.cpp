#include "RosTaskStart.h"

#include <cstring>

static int creates;
static bool create_ok(void *) { ++creates; return true; }
static bool create_fails(void *) { ++creates; return false; }

// Below read-only nothing starts; creation happens once; a failed creation is
// reported, never marked started and never retried (the heap will not grow).
static int task_start_once()
{
    creates = 0;
    RosTaskStart start;
    if (start.start(RosMode::Diagnostics, create_ok, nullptr) != RosTaskStart::Result::NotAdmitted || creates) return 1;
    if (start.start(RosMode::ReadOnly, create_ok, nullptr) != RosTaskStart::Result::Started || !start.started()) return 2;
    if (start.start(RosMode::Control, create_ok, nullptr) != RosTaskStart::Result::AlreadyStarted || creates != 1) return 3;
    return 0;
}

static int task_creation_failure()
{
    creates = 0;
    RosTaskStart start;
    if (start.start(RosMode::Control, create_fails, nullptr) != RosTaskStart::Result::CreateFailed || start.started()) return 1;
    if (start.start(RosMode::Control, create_ok, nullptr) != RosTaskStart::Result::CreateFailed || creates != 1) return 2;
    return 0;
}

int main(int argc, char **argv)
{
    if (argc != 2) return 90;
    if (std::strcmp(argv[1], "task_start_once") == 0) return task_start_once();
    if (std::strcmp(argv[1], "task_creation_failure") == 0) return task_creation_failure();
    return 91;
}
