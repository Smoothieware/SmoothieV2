#pragma once

#include <functional>
#include <cstdint>

class OutputStream;

using StartupFunc_t = std::function<void()>;
void register_startup(StartupFunc_t sf);
const char *get_config_error_msg();

// sleep for given ms, but don't block things like ?
void safe_sleep(uint32_t ms);

// get the vmotor and vfet voltages
float get_voltage_monitor(const char* name);
int get_voltage_monitor_names(const char *names[]);
extern uint8_t board_id;

#define TICKS2MS( xTicks ) ( ((xTicks) * 1000.0F) / configTICK_RATE_HZ )

// micro-ROS startup hooks. main.cpp calls them on existing lines, guarded by
// microros_hooks::enabled, so that the feature-disabled build keeps every line
// number. No macros here: -g3 records header macros in per-object debug
// sections, and extra sections reorder the linker's ITCM veneers.
#ifdef SMOOTHIE_MICROROS
#include "MicroRosModule.h"
extern bool config_error_detected;
namespace microros_hooks {
enum Feature : bool { enabled = true };  // named enumerator: no storage, no section, no anonymous-type renumbering
template <typename Stream> inline void read_configuration(Stream &config) { MicroRosModule::instance().read_configuration(config); } inline void recover_configuration() { MicroRosModule::recover_configuration(); }
inline void firmware_update_failed() { MicroRosModule::instance().note_firmware_update_failed(); } inline bool legacy_admit(OutputStream &os, const char *line) { return MicroRosModule::instance().admit_legacy(os, line); } inline const char *upload_name(const char *line) { return MicroRosModule::instance().upload_name(line); } inline void pump_renewals() { MicroRosModule::instance().pump_commands(true); } inline bool in_safety_task() { return MicroRosModule::in_safety_task(); } inline bool tune_cancelled() { return MicroRosModule::tune_cancelled(); }
inline void configuration_complete(bool ok)
{
    MicroRosModule::instance().on_configuration_complete({ok, config_error_detected, false, get_voltage_monitor_names});
}
}
#else
// Declarations only: the constant-false branches in main.cpp emit no code.
class OutputStream; namespace microros_hooks {
enum Feature : bool { enabled = false };  // named enumerator: no storage, no section, no anonymous-type renumbering
template <typename Stream> void read_configuration(Stream &config); void recover_configuration();
void firmware_update_failed(); bool legacy_admit(OutputStream &os, const char *line); const char *upload_name(const char *line); void pump_renewals(); bool in_safety_task(); bool tune_cancelled();
void configuration_complete(bool ok);
}
#endif
