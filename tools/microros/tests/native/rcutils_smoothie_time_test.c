#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <rcutils/time.h>

static bool monotonic_available = true, epoch_available = false;
static int64_t steady_value = 123000000, epoch_value = 1700000000000000000LL;
static int errors = 0;
bool smoothie_ros_clock_steady_ns(int64_t *value) { *value = steady_value; return monotonic_available; }
bool smoothie_ros_clock_epoch_ns(int64_t *value) { *value = epoch_value; return epoch_available; }
void rcutils_set_error_state(const char *message, const char *file, size_t line) { (void)message; (void)file; (void)line; ++errors; }
#define REQUIRE(x) do { if (!(x)) { fprintf(stderr, "failed line %d: %s\n", __LINE__, #x); return 1; } } while (0)
int main(void)
{
    int64_t now = 42;
    REQUIRE(rcutils_steady_time_now(NULL) == RCUTILS_RET_INVALID_ARGUMENT);
    REQUIRE(rcutils_steady_time_now(&now) == RCUTILS_RET_OK && now == steady_value);
    REQUIRE(rcutils_raw_steady_time_now(&now) == RCUTILS_RET_OK && now == steady_value);
    now = 42; REQUIRE(rcutils_system_time_now(&now) == RCUTILS_RET_ERROR && now == 42);
    epoch_available = true;
    REQUIRE(rcutils_system_time_now(&now) == RCUTILS_RET_OK && now == epoch_value);
    steady_value = -1; now = 42;
    REQUIRE(rcutils_steady_time_now(&now) == RCUTILS_RET_ERROR && now == 42);
    steady_value = 99; monotonic_available = false;
    REQUIRE(rcutils_raw_steady_time_now(&now) == RCUTILS_RET_ERROR && now == 42);
#ifdef RCUTILS_AVOID_DYNAMIC_ALLOCATION
    REQUIRE(errors == 0);  /* This rcutils profile deliberately suppresses messages. */
#else
    REQUIRE(errors >= 4);
#endif
    return 0;
}
