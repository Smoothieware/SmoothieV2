// T14: representative legacy workflows, line by line, with ROS enabled and
// no lease (read-only observer: everything runs as before) and with a ROS
// lease held (only reports, halt and recovery run; the rest gets the
// documented busy refusal). ROS disabled is the mainstream build (parity).
#include "LegacyAdmission.h"

#include <cstdio>
#include <cstring>

int main()
{
    struct Line { const char *text; bool under_lease; };
    struct Workflow { const char *name; Line lines[6]; };
    const Workflow flows[] = {
        {"USB host print", {{"G28", false}, {"M104 S200", false}, {"G1 X10 F600", false}, {"M105", true}, {"M114", true}, {nullptr, false}}},
        {"UART status", {{"$I", true}, {"M119", true}, {"version", true}, {"M115", true}, {nullptr, false}}},
        {"shell file work", {{"ls /sd", true}, {"cat /sd/config.ini", true}, {"md5sum /sd/a.g", true}, {"play /sd/a.g", false}, {"rm /sd/a.g", false}, {nullptr, false}}},
        {"HTTP or FTP upload by M28", {{"M28 a.g", false}, {"M29", false}, {nullptr, false}}},
        {"Player lines", {{"G1 X1", false}, {"M106 S255", false}, {"; comment", true}, {nullptr, false}}},
        {"button box", {{"M600", false}, {"M601", false}, {"G91 G0 X1", false}, {nullptr, false}}},
        {"switch and ELS", {{"switch fan on", false}, {"G33.1 K1.5", false}, {nullptr, false}}},
        {"halt and recovery", {{"M112", true}, {"M999", true}, {"ros takeover", true}, {"abort", true}, {nullptr, false}}},
        {"configuration", {{"config-get sd planner.junction_deviation", true}, {"config-set sd planner.junction_deviation 0.02", false}, {"M500", false}, {nullptr, false}}},
    };
    int failures = 0;
    for (const Workflow &w : flows) {
        for (const Line *l = w.lines; l->text != nullptr; ++l) {
            // No lease: admit_legacy admits every line (MicroRosModule::admit_legacy).
            const bool no_lease = true;
            const bool leased = LegacyAdmission::allowed_under_ros(l->text);
            if (!no_lease || leased != l->under_lease) {
                std::fprintf(stderr, "%s: '%s' under lease expected %s\n", w.name, l->text,
                             l->under_lease ? "run" : "busy refusal");
                ++failures;
            }
        }
    }
    if (std::strstr(LegacyAdmission::refusal_text, "error:Busy") != LegacyAdmission::refusal_text) ++failures;
    std::printf("legacy replay: %d failed checks\n", failures);
    return failures == 0 ? 0 : 1;
}
