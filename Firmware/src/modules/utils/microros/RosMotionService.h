#pragma once

#ifdef SMOOTHIE_MICROROS
#include <cstdint>

#include "CommandInbox.h"
#include "GcodeCore.h"
#include "JobCore.h"
#include "MotionCore.h"
#include "RosBoardStack.h"
#include "ResourceRegistry.h"
#include "SettingsRepository.h"

struct smoothie_interfaces__msg__OperationStatus;  // generated (RosServiceReplies.inc)

// ROS-task side of the motion, operation and fault services (T07):
// motion/move, motion/home, motion/control, operations/get,
// operations/cancel and faults/control; motors/control (T08) and
// heaters/control (T09); probe/run and bed_level/run (T10);
// outputs/control and gpio (T11). Requests are validated for shape and
// resource identity here, queued through the inbox with a typed payload, and
// applied by the command-side adapter (MicroRosModule::apply). Receipts
// confirm ingress only.
class RosMotionService {
public:
    struct Hooks {
        // Copies a live or retained operation; false if unknown.
        bool (*find_operation)(uint64_t op_id, MotionCore::Op &out);
        // FAULT_HALT: requested at once from the ROS task (priority path).
        void (*fault_halt)();
        uint64_t (*now_ms)();
        // Heater index of a configured temperature id; -1 if none. Reads
        // data fixed before the ROS task starts.
        int (*heater_index)(const char *id);
        // Output index of a configured output switch; -1 if none (T11).
        int (*output_index)(const char *id);
        // Output index of an allowlisted gpio switch; -1 if none.
        int (*gpio_index)(const char *id);
        // Reads a gpio pin register (safe from the ROS task).
        bool (*gpio_read)(int index);
        // Extruder index of a configured extruder id; -1 if none (T12).
        int (*extruder_index)(const char *id);
        // jobs/list page from the command thread's last SD scan (T13): copies
        // up to 8 paths from `cursor`; false before the first scan.
        bool (*job_page)(uint16_t cursor, char (*paths)[JobCore::max_path + 1], uint16_t &count, uint16_t &total,
                         uint32_t &generation);
        // config/get from the command thread's last settings capture (T13).
        SettingsRepo::Status (*setting_get)(const char *name, uint8_t view, uint32_t expected,
                                            SettingsRepo::GetResult &out);
        // Output tail of a gcode/send operation (T14); false if not kept.
        bool (*gcode_output)(uint64_t op_id, GcodeCore::Output &out);
    };

    RosMotionService(CommandInbox &inbox, const uint8_t *boot_id, const ResourceRegistry &registry,
                     uint32_t registry_generation, const Hooks &hooks);
    void install(RosBoardStack &stack);

    // MotionControl.operation values (MotionControl.srv).
    static constexpr uint8_t hold = 1, resume = 2, stop = 3, fault_halt = 4, set_feed_override = 5, set_position = 6;
    static constexpr uint8_t fault_clear = 1;  // FaultControl.CLEAR
    static constexpr uint8_t activate = 1, deactivate = 2;  // SetLifecycle
    // OperationStatus of one record (operations/get and operations/events).
    void fill_status(const MotionCore::Op &op, smoothie_interfaces__msg__OperationStatus &s) const;

    // Which of these services an inbox opcode belongs to (command side).
    enum class Kind : uint8_t { Other, Move, Home, MotionControl, Cancel, Fault, Motor, Heater, Probe, Level, Output, Gpio, Extruder, Tool, Cycle, Job, Setting, Save, Gcode, Lifecycle };
    static Kind kind(uint16_t opcode);

private:
    static bool move(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool home(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool lifecycle(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool capabilities(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool motion_control(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool cancel(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool fault_control(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool get_operation(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool motor_control(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool heater_control(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool probe(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool level(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool output_control(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool gpio(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool extruder_control(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool tool_control(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool run_cycle(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool job_control(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool list_jobs(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool get_setting(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool set_setting(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool save_settings(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool send_gcode(void *self, rcl_service_t *service, unsigned char *buffer);

    int axis_index(const char *id, size_t size) const;
    int motor_index(const char *id, size_t size) const;

    CommandInbox &inbox_;
    const uint8_t *boot_id_;
    const ResourceRegistry &registry_;
    uint32_t generation_;
    Hooks hooks_;
};
#endif
