// Which legacy console lines may run while a ROS client holds the lease.
#include "LegacyAdmission.h"

#include <cstdio>

int main()
{
    struct Case { const char *line; bool allowed; };
    const Case cases[] = {
        {"M105", true}, {"M114.1", true}, {"N12 M105*34", true}, {"M112", true}, {"M999", true},
        {"ls /sd", true}, {"version", true}, {"ros takeover", true}, {"$I", true}, {"", true},
        {"; comment", true}, {"  M119", true},
        {"G1 X10", false}, {"X10", false}, {"T1", false}, {"M104 S200", false}, {"M105 M104 S200", false},
        {"M28 file.g", false}, {"m32 job.g", false}, {"play job.g", false}, {"rm job.g", false},
        {"switch fan on", false}, {"gpio PA1 1", false}, {"$H", false}, {"$J X1", false}, {"o100 call", false},
        {"config-set sd a b", false}, {"G28", false}, {"help2", false},
        // Unspaced codes and codes after a closed comment must still be seen.
        {"M105G1 X10", false}, {"M105M104 S200", false}, {"M105 (c) G1 X10", false}, {"M105 (unclosed", true},
        {"M29", false}, {"m105", false},
    };
    int failures = 0;
    for (const Case &c : cases) {
        if (LegacyAdmission::allowed_under_ros(c.line) != c.allowed) {
            std::fprintf(stderr, "'%s' expected %s\n", c.line, c.allowed ? "allowed" : "refused");
            ++failures;
        }
    }
    // Routes (T05 carried, T16): which callers skip the lease check.
    using LegacyAdmission::Route;
    struct RouteCase { const char *what; Route route; const char *line; bool admitted; };
    const RouteCase routes[] = {
        // Startup and configuration: no command core yet, every line runs.
        {"startup without owner", {false, false, false, false}, "G28", true},
        {"startup switch command", {false, false, false, false}, "M106 S255", true},
        // Nested dispatch from a ROS adapter (laser, tools, probe strategies).
        {"nested from ROS", {true, true, false, false}, "G1 X10", true},
        {"nested M28 from ROS", {true, true, false, false}, "M28 /sd/a.g", true},
        // Upload opened before the lease: its lines go to the file, M29 closes it.
        {"upload body", {true, false, true, false}, "G1 X10", true},
        {"upload close", {true, false, true, false}, "M29", true},
        // Lines of a ROS job streamed by Player.
        {"ROS job line", {true, false, false, true}, "G1 X10", true},
        // Everything else needs the lease check: Switch input commands,
        // shell switch/gpio, subroutines, a new upload, CartGrid before/after.
        {"switch input command", {true, false, false, false}, "M106 S255", false},
        {"shell switch", {true, false, false, false}, "switch fan on", false},
        {"shell gpio", {true, false, false, false}, "gpio PA1 1", false},
        {"subroutine", {true, false, false, false}, "o100 call", false},
        {"M28 regression", {true, false, false, false}, "M28 /sd/a.g", false},
        {"M28 lowercase path", {true, false, false, false}, "M28 a.g", false},
        {"probe before line", {true, false, false, false}, "G0 Z5", false},
        {"report", {true, false, false, false}, "M105", true},
    };
    for (const RouteCase &c : routes) {
        if (LegacyAdmission::admitted_without_lease(c.route, c.line) != c.admitted) {
            std::fprintf(stderr, "route %s: '%s' expected %s\n", c.what, c.line, c.admitted ? "admitted" : "lease check");
            ++failures;
        }
    }
    return failures;
}
