#include "MicroRosModule.h"

#include "CommandInbox.h"
#include "LegacyAdmission.h"
#include "MotionBinding.h"
#include "MotionPayload.h"
#include "MotorBinding.h"
#include "RosBoardStack.h"
#include "RosCommandService.h"
#include "RosFreeRtosClock.h"
#include "RosTrace.h"
#include "RosWatchdog.h"
#include "RosMemory.h"
#include "RosMotionService.h"
#include "RosTopicPublisher.h"
#include "HeaterBinding.h"
#include "OutputBinding.h"
#include "InputBinding.h"
#include "HeaterCore.h"
#include "ProbeBinding.h"
#include "ToolBinding.h"
#include "GcodeBinding.h"
#include "JobBinding.h"
#include "SettingsBinding.h"
#include "ProbeCore.h"
#include "TopicCore.h"
#include "RosScratch.h"
#include "RosSession.h"
#include "SafetySupervisor.h"
#include "StateCore.h"

#include "CommandShell.h"
#include "Consoles.h"
#include "Conveyor.h"
#include "Dispatcher.h"
#include "Extruder.h"
#include "Module.h"
#include "OutputStream.h"
#include "version.h"
#include "Robot.h"
#include "StepperMotor.h"
#include "Switch.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include "stm32h7xx_hal.h"
#include <FreeRTOS_Sockets.h>

#include <cstdio>
#include <functional>
#include <new>
#include <tuple>
#include <cstring>

RosCriticalSection::RosCriticalSection() { taskENTER_CRITICAL(); }
RosCriticalSection::~RosCriticalSection() { taskEXIT_CRITICAL(); }

float get_voltage_monitor(const char *name);  // main.cpp

namespace {
constexpr size_t max_instances = 96;
// Provisional sizes from the T04 link spike; T17 sets them from measured
// high-water marks on the board.
constexpr size_t arena_bytes = 18 * 1024;  // measured peak 11,688 B; the guard needs 1.5x (test_memory_placement.py)
// 6 KB: measured peak about 2.7 KB on the Prime board (2026-11-26, stress run).
constexpr configSTACK_DEPTH_TYPE task_stack_words = 6144 / sizeof(StackType_t);
// Below the command thread (idle + 2) and the consoles (idle + 3), level with
// the player and network servers (idle + 1): ROS never delays motion commands.
constexpr UBaseType_t task_priority = tskIDLE_PRIORITY + 1;
constexpr uint32_t idle_period_ms = 10;
// Large zero-image buffers live outside AXI SRAM, whose remainder is the heap
// (SystemInit zeroes .sram_1_bss and .dtcm_bss before constructors run).
alignas(RosMemory::alignment) unsigned char arena[arena_bytes] __attribute__((section(".sram_1_bss")));

// Copies robot positions in the command thread (in_command_ctx runs about
// every 200 ms and after each G-code). Created after the one discovery pass,
// so it is deliberately absent from MachineDiscovery's group table (whose
// source scan skips the micro-ROS folder); a later rediscovery must skip it.
class SnapshotModule : public Module {
public:
    SnapshotModule() : Module("microros") { want_command_ctx = true; }
    void in_command_ctx(bool) override
    {
        MicroRosModule::instance().capture_snapshot();
        MicroRosModule::instance().pump_commands(false);
    }
};

// Command core storage (T05). The tracker lives in SRAM_1. The
// authority and inbox need the boot id, so they are built in place once.
OperationTracker tracker __attribute__((section(".sram_1_bss")));
alignas(ControlAuthority) unsigned char authority_storage[sizeof(ControlAuthority)];
alignas(CommandInbox) unsigned char inbox_storage[sizeof(CommandInbox)];
SemaphoreHandle_t inbox_mutex;

// Local safety (T06). The sink runs the existing halt broadcast from the
// supervisor task; Robot, Player and the position resync skip their unbounded
// parts there (in_safety_task) and the command thread completes them.
void immediate_sink(void *, SafetySupervisor::Reason) { Module::broadcast_halt(true); }
SafetySupervisor supervisor(immediate_sink, nullptr);
TaskHandle_t safety_task;
constexpr UBaseType_t safety_priority = tskIDLE_PRIORITY + 3;  // COMMS_PRI: above the command thread
constexpr uint32_t safety_stack_words = 1500 / 4;

void safety_entry(void *)
{
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(SafetySupervisor::tick_ms));
        uint64_t now = 0;
        if (RosFreeRtosClock::monotonic_ms(&now)) (void)supervisor.tick(now);
    }
}

const char *loss_text(SafetySupervisor::Reason reason)
{
    switch (reason) {
    case SafetySupervisor::Reason::LeaseExpired: return "ALARM: ROS client lost control (lease expired) - machine halted, use M999 to clear\n";
    case SafetySupervisor::Reason::Takeover: return "ALARM: ROS control taken over locally - machine halted, use M999 to clear\n";
    case SafetySupervisor::Reason::Released: return "ALARM: ROS client control ended while its work was running - machine halted, use M999 to clear\n";
    case SafetySupervisor::Reason::FaultHalt: return "ALARM: ROS fault halt requested - machine halted, use M999 to clear\n";
    default: return "ALARM: ROS safety halt\n";
    }
}

// ROS motion (T07): the adapter core over the firmware binding. Armed while
// a ROS motion operation is live, or ROS heater work is on (T09), so losing
// the lease halts the machine.
bool motion_armed = false, heat_armed = false;  // heat_armed: heater, probe or tool work
void update_arm()
{
    if (motion_armed || heat_armed) supervisor.arm();
    else supervisor.disarm();
}
void arm_motion(bool on)
{
    motion_armed = on;
    update_arm();
}
MotionBinding motion_machine(arm_motion);
MotionCore::Core motion(motion_machine);
// ROS motor control (T08): typed driver writes, checked before any write.
MotorBinding motor_hw;
MotorCore::Core motors(motor_hw);
// ROS heaters (T09): literal targets, tracked waits and autotune.
HeaterBinding heater_hw;
HeaterCore::Core heaters(heater_hw);
// ROS probing and strategy runs (T10).
ProbeBinding probe_hw;
ProbeCore::Core probes(probe_hw);
int heater_index(const char *id) { return heater_hw.index(id); }
// ROS outputs and assigned GPIO (T11): configured output switches only.
OutputBinding output_hw;
OutputCore::Core outputs(output_hw);
int output_index(const char *id) { return output_hw.index(id); }
// [micro-ros] gpio names resolved to output indexes; fixed before the ROS task starts.
int gpio_outputs[RosSettings::max_gpio];
const RosSettings *gpio_settings = nullptr;
// ROS extruders, laser power and drilling cycles (T12), after the other
// ROS operations: one of them running makes the tool work wait.
bool jobs_active();
bool other_ros_busy() { return motion.busy() || heaters.active() || probes.active() || jobs_active(); }
ToolBinding tool_hw(motion_machine, other_ros_busy);
ToolCore::Core tools(tool_hw);
int extruder_index(const char *id) { return tool_hw.extruder_index(id); }
// tools/state slot of a registry extruder or tool; -1 if none.
int tool_index(const char *family, const char *id)
{
    if (std::strcmp(family, "extruder") == 0) return tool_hw.extruder_index(id);
    if (std::strcmp(family, "tool") != 0) return -1;
    return std::strcmp(id, "laser") == 0   ? static_cast<int>(TopicCore::tool_laser_slot)
           : std::strcmp(id, "lathe") == 0 ? static_cast<int>(TopicCore::tool_lathe_slot)
           : std::strcmp(id, "els") == 0   ? static_cast<int>(TopicCore::tool_els_slot)
                                           : -1;
}
// ROS local jobs and configuration (T13). Player runs the file; the command
// thread scans the SD root and captures the settings for the ROS task
// (FatFS is not reentrant), every 2 s and after each change, never while a
// file plays.
bool job_other_busy() { return motion.busy() || heaters.active() || probes.active() || tools.active(); }
JobCore::Inventory job_inventory;
JobBinding job_hw(motion_machine, job_other_busy);
JobCore::Core jobs(job_hw, job_inventory);
bool jobs_active() { return jobs.active(); }
bool gcode_busy() { return other_ros_busy() || tools.active() || job_hw.playing(); }
GcodeBinding gcode_hw(gcode_busy);
GcodeCore::Core gcode(gcode_hw);
GcodeCore::Output gcode_outputs[GcodeCore::op_capacity];  // mirror, under mirror_mutex
SettingsBinding settings_hw;
SettingsRepo::Repository settings_repo(settings_hw, settings_hw);
uint64_t storage_refreshed_ms = 0;
bool storage_dirty = true;
struct JobList {
    bool ready;
    uint32_t generation;
    uint16_t total;
    char paths[JobCore::max_inventory][JobCore::max_path + 1];
};
JobList job_list{};                          // under mirror_mutex
SettingsRepo::Snapshot settings_snapshot{};  // under mirror_mutex
JobCore::Snapshot job_snapshot{};            // under mirror_mutex
uint32_t job_snapshot_sequence = 0;

int gpio_index(const char *id)
{
    if (gpio_settings == nullptr) return -1;
    for (unsigned i = 0; i < gpio_settings->gpio_count; ++i)
        if (gpio_settings->gpio[i] == id) return gpio_outputs[i];
    return -1;
}
bool gpio_read(int index)
{
    float power = 0.0F;
    output_hw.commanded(static_cast<unsigned>(index), power);
    return power > 0.0F;
}
// inputs/state sources (T10): endstops, then the probe.
InputBinding input_hw;
int input_index(const ResourceRegistry::Entry &entry)
{
    if (MachineDiscovery::source_of(entry.adapter_index) == MachineDiscovery::Source::Endstop)
        return MachineDiscovery::index_of(entry.adapter_index);
    if (std::strcmp(entry.family, "probe") == 0) return InputBinding::probe_slot;
    return std::strcmp(entry.family, "input") == 0 ? input_hw.extra_slot(entry.id) : -1;
}
uint64_t next_operation = 1;
bool motion_stepping = false;  // step() can wait cooperatively; never nested
OperationMirror mirror;        // GetOperation copy, under mirror_mutex
SemaphoreHandle_t mirror_mutex;

void refresh_mirror()
{
    if (mirror_mutex == nullptr) return;
    xSemaphoreTake(mirror_mutex, portMAX_DELAY);
    std::memcpy(mirror.ops, motion.history(), MotionCore::op_capacity * sizeof(MotionCore::Op));
    std::memcpy(mirror.ops + MotionCore::op_capacity, heaters.history(), HeaterCore::op_capacity * sizeof(MotionCore::Op));
    std::memcpy(mirror.ops + MotionCore::op_capacity + HeaterCore::op_capacity, probes.history(),
                ProbeCore::op_capacity * sizeof(MotionCore::Op));
    std::memcpy(mirror.ops + MotionCore::op_capacity + HeaterCore::op_capacity + ProbeCore::op_capacity,
                tools.history(), ToolCore::op_capacity * sizeof(MotionCore::Op));
    std::memcpy(mirror.ops + MotionCore::op_capacity + HeaterCore::op_capacity + ProbeCore::op_capacity +
                    ToolCore::op_capacity,
                jobs.history(), JobCore::op_capacity * sizeof(MotionCore::Op));
    std::memcpy(mirror.ops + MotionCore::op_capacity + HeaterCore::op_capacity + ProbeCore::op_capacity +
                    ToolCore::op_capacity + JobCore::op_capacity,
                gcode.history(), GcodeCore::op_capacity * sizeof(MotionCore::Op));
    std::memcpy(gcode_outputs, gcode.outputs(), sizeof gcode_outputs);
    JobCore::Snapshot js;
    jobs.snapshot(js);
    if (std::memcmp(&js, &job_snapshot, sizeof js) != 0) {
        job_snapshot = js;
        ++job_snapshot_sequence;
    }
    xSemaphoreGive(mirror_mutex);
}

// Lifecycle (T16): DEACTIVATE applies to the lease it was sent under; a new
// lease starts active.
uint64_t deactivated_lease = 0;
ControlAuthority &authority() { return *reinterpret_cast<ControlAuthority *>(authority_storage); }
// Lease ids only increase, so a later lease never matches.
bool ros_deactivated() { return deactivated_lease != 0 && authority().lease().id == deactivated_lease; }

// Routes a cancel to the core owning the id (one id sequence).
SmoothieCommand::Status cancel_operation(uint64_t op_id, uint64_t now)
{
    return motion.find(op_id) != nullptr    ? motion.stop(op_id)
           : heaters.find(op_id) != nullptr ? heaters.cancel(op_id, now)
           : tools.find(op_id) != nullptr   ? tools.cancel(op_id, now)
           : jobs.find(op_id) != nullptr    ? jobs.cancel(op_id, now)
                                            : probes.cancel(op_id, now);
}

// state, motion/state, joint_states (T16), under mirror_mutex.
StateCore::Snapshot state_snapshot{};

// Latest motor sample for motors/state, under mirror_mutex (T09 topics).
TopicCore::MotorSnapshot motor_snapshot{};
TopicCore::TemperatureSnapshot temperature_snapshot{};
TopicCore::InputSnapshot input_snapshot{};
TopicCore::OutputSnapshot output_snapshot{};
TopicCore::VoltageSnapshot voltage_snapshot{};
TopicCore::ToolSnapshot tool_snapshot{};
// Voltage monitor names (main.cpp map keys, stable), fixed at discovery.
const char *voltage_ids[TopicCore::max_voltages] = {};
unsigned voltage_id_count = 0;
int voltage_index(const char *id)
{
    for (unsigned i = 0; i < voltage_id_count; ++i)
        if (std::strcmp(id, voltage_ids[i]) == 0) return static_cast<int>(i);
    return -1;
}

// Command thread: one work buffer for the samples, which are built and
// published one after the other.
// A static inside command_sample<T> would allocate one array per type.
alignas(std::max_align_t) static unsigned char sample_storage[sizeof(TopicCore::InputSnapshot)];

template <typename T> T &command_sample()
{
    static_assert(sizeof(T) <= sizeof sample_storage, "sample buffer too small");
    static_assert(alignof(T) <= alignof(std::max_align_t), "sample alignment");
    return *new (sample_storage) T();
}

template <typename T> void publish_sample(T &mirrored, const T &sample)
{
    xSemaphoreTake(mirror_mutex, portMAX_DELAY);
    mirrored = sample;
    xSemaphoreGive(mirror_mutex);
}

// Samples the state topics' sources on the command thread, at most every
// topic_sample_ms (the fastest state topic runs at 20 Hz).
void refresh_topics(uint64_t now)
{
    constexpr uint64_t topic_sample_ms = 50;
    static uint64_t sampled_at = 0;
    if (mirror_mutex == nullptr || (sampled_at != 0 && now - sampled_at < topic_sample_ms)) return;
    sampled_at = now;
    {
        TopicCore::MotorSnapshot &sample = command_sample<TopicCore::MotorSnapshot>();
        sample.sequence = motor_snapshot.sequence + 1;
        sample.monotonic_ms = now;
        const bool moving = motor_hw.moving();
        for (unsigned i = 0; i < MotorCore::max_motors; ++i) {
            const MotorCore::MotorInfo &info = motor_hw.info(i);
            TopicCore::MotorSample &m = sample.motors[i];
            m.present = info.present;
            m.is_slave = info.is_slave;
            m.driver = info.driver;
            m.state = motors.state(i);
            m.moving = info.present && moving;
            m.step_position = motor_hw.step_position(i);
            m.faults = info.present ? motor_hw.driver_faults(i) : 0;
        }
        publish_sample(motor_snapshot, sample);
    }
    {
        TopicCore::TemperatureSnapshot &temps = command_sample<TopicCore::TemperatureSnapshot>();
        temps.sequence = temperature_snapshot.sequence + 1;
        temps.monotonic_ms = now;
        for (unsigned i = 0; i < heater_hw.count() && i < TopicCore::max_temperatures; ++i) {
            TopicCore::TemperatureSample &t = temps.channels[i];
            const HeaterCore::Info &info = heater_hw.info(i);
            t.present = info.present;
            t.readonly = info.readonly;
            t.tuning = heaters.tuning(i);
            t.temperature = heater_hw.temperature(i);
            t.target = heater_hw.target(i);
            t.output = heater_hw.output_fraction(i);
            t.min_c = info.min_c;
            t.max_c = info.max_c;
            t.runaway = heater_hw.runaway_state(i);
            if (!info.readonly) {
                const HeaterCore::Gains g = heater_hw.pid(i);
                t.kp = g.p;
                t.ki = g.i;
                t.kd = g.d;
            }
        }
        publish_sample(temperature_snapshot, temps);
    }
    {
        TopicCore::InputSnapshot &ins = command_sample<TopicCore::InputSnapshot>();
        ins.sequence = input_snapshot.sequence + 1;
        ins.monotonic_ms = now;
        input_hw.sample(ins);
        probe_hw.sample(ins.inputs[InputBinding::probe_slot]);
        publish_sample(input_snapshot, ins);
    }
    {
        TopicCore::OutputSnapshot &outs = command_sample<TopicCore::OutputSnapshot>();
        outs.sequence = output_snapshot.sequence + 1;
        outs.monotonic_ms = now;
        for (unsigned i = 0; i < TopicCore::max_outputs; ++i) {
            TopicCore::OutputSample &o = outs.outputs[i];
            const OutputCore::Info &info = output_hw.info(i);
            if (!info.present) continue;
            o.present = true;
            o.kind = static_cast<uint8_t>(info.kind);
            o.rule_owned = info.rule_owned;
            o.on = output_hw.commanded(i, o.power);
            o.owner = outputs.owner(i);
            o.safe_digital = info.safe_digital;
            o.safe_power = info.keeps_on_halt ? -1.0F : info.safe_power;  // -1: kept on halt
        }
        publish_sample(output_snapshot, outs);
    }
    {
        TopicCore::ToolSnapshot &tls = command_sample<TopicCore::ToolSnapshot>();
        tls.sequence = tool_snapshot.sequence + 1;
        tls.monotonic_ms = now;
        for (unsigned i = 0; i < tool_hw.extruder_count(); ++i) {
            TopicCore::ToolSample &t = tls.tools[i];
            t.present = true;
            t.kind = static_cast<uint8_t>(ToolCore::Target::Extruder);
            t.selected = tool_hw.extruder(i).selected;
            t.retracted = tools.retracted(i);
            t.factor = tool_hw.extrusion_factor(i);
        }
        if (tool_hw.laser_present()) {
            TopicCore::ToolSample &t = tls.tools[TopicCore::tool_laser_slot];
            t.present = true;
            t.kind = static_cast<uint8_t>(ToolCore::Target::Laser);
            t.power = tool_hw.laser_power();
        }
        if (tool_hw.lathe_present()) {
            TopicCore::ToolSample &t = tls.tools[TopicCore::tool_lathe_slot];
            t.present = true;
            t.kind = static_cast<uint8_t>(ToolCore::Target::Lathe);
            t.feedback = tool_hw.lathe_rpm();
            t.feedback_valid = true;
        }
        if (tool_hw.els_present()) {
            tls.tools[TopicCore::tool_els_slot].present = true;
            tls.tools[TopicCore::tool_els_slot].kind = static_cast<uint8_t>(ToolCore::Target::Els);
        }
        publish_sample(tool_snapshot, tls);
    }
    // The ADC is read at 5 Hz (voltage/state rate), not every pass.
    if (voltage_snapshot.sequence == 0 || now - voltage_snapshot.monotonic_ms >= 200) {
        auto &volts = command_sample<TopicCore::VoltageSnapshot>();
        volts.sequence = voltage_snapshot.sequence + 1;
        volts.monotonic_ms = now;
        for (unsigned i = 0; i < TopicCore::max_voltages; ++i) {
            TopicCore::VoltageSample &v = volts.channels[i];
            if (i >= voltage_id_count) continue;
            v.present = true;
            v.motor_supply = std::strcmp(voltage_ids[i], "vmotor") == 0;
            v.volts = get_voltage_monitor(voltage_ids[i]);
        }
        publish_sample(voltage_snapshot, volts);
    }
}

// Command thread: SD scan and settings capture (FatFS), then copied for the ROS task.
void refresh_storage(uint64_t now)
{
    if (!storage_dirty && now - storage_refreshed_ms < 2000) return;
    if (job_hw.playing() || mirror_mutex == nullptr) return;  // no card traffic beside Player's reader
    storage_refreshed_ms = now;
    storage_dirty = false;
    const bool scanned = job_hw.scan(job_inventory);
    static SettingsRepo::Snapshot captured;
    settings_repo.capture(captured);
    xSemaphoreTake(mirror_mutex, portMAX_DELAY);
    job_list.ready = true;
    job_list.generation = job_inventory.generation();
    job_list.total = scanned ? static_cast<uint16_t>(job_inventory.count()) : 0;
    for (unsigned i = 0; i < job_list.total; ++i) std::memcpy(job_list.paths[i], job_inventory.at(i), JobCore::max_path + 1);
    settings_snapshot = captured;
    xSemaphoreGive(mirror_mutex);
}

bool job_page(uint16_t cursor, char (*paths)[JobCore::max_path + 1], uint16_t &count, uint16_t &total,
              uint32_t &generation)
{
    if (mirror_mutex == nullptr) return false;
    xSemaphoreTake(mirror_mutex, portMAX_DELAY);
    const bool ready = job_list.ready;
    total = job_list.total;
    generation = job_list.generation;
    count = 0;
    for (unsigned i = cursor; ready && i < total && count < 8; ++i, ++count)
        std::memcpy(paths[count], job_list.paths[i], JobCore::max_path + 1);
    xSemaphoreGive(mirror_mutex);
    return ready;
}

SettingsRepo::Status setting_get(const char *name, uint8_t view, uint32_t expected, SettingsRepo::GetResult &out)
{
    if (mirror_mutex == nullptr) return SettingsRepo::Status::NotReady;
    xSemaphoreTake(mirror_mutex, portMAX_DELAY);
    const SettingsRepo::Status s = SettingsRepo::from_snapshot(settings_snapshot, name, view, expected, out);
    xSemaphoreGive(mirror_mutex);
    return s;
}

const uint8_t *job_boot_id = nullptr;  // set before the ROS task publishes
bool copy_job(JobCore::Snapshot &out, uint32_t &sequence, const uint8_t *&boot_id)
{
    boot_id = job_boot_id;
    if (mirror_mutex == nullptr) return false;
    xSemaphoreTake(mirror_mutex, portMAX_DELAY);
    out = job_snapshot;
    sequence = job_snapshot_sequence;
    xSemaphoreGive(mirror_mutex);
    return out.op_id != 0;
}

bool copy_tools(TopicCore::ToolSnapshot &out)
{
    if (mirror_mutex == nullptr) return false;
    xSemaphoreTake(mirror_mutex, portMAX_DELAY);
    out = tool_snapshot;
    xSemaphoreGive(mirror_mutex);
    return out.sequence != 0;
}

bool copy_outputs(TopicCore::OutputSnapshot &out)
{
    if (mirror_mutex == nullptr) return false;
    xSemaphoreTake(mirror_mutex, portMAX_DELAY);
    out = output_snapshot;
    xSemaphoreGive(mirror_mutex);
    return out.sequence != 0;
}

bool copy_voltages(TopicCore::VoltageSnapshot &out)
{
    if (mirror_mutex == nullptr) return false;
    xSemaphoreTake(mirror_mutex, portMAX_DELAY);
    out = voltage_snapshot;
    xSemaphoreGive(mirror_mutex);
    return out.sequence != 0;
}

bool copy_inputs(TopicCore::InputSnapshot &out)
{
    if (mirror_mutex == nullptr) return false;
    xSemaphoreTake(mirror_mutex, portMAX_DELAY);
    out = input_snapshot;
    xSemaphoreGive(mirror_mutex);
    return out.sequence != 0;
}

bool copy_temperatures(TopicCore::TemperatureSnapshot &out)
{
    if (mirror_mutex == nullptr) return false;
    xSemaphoreTake(mirror_mutex, portMAX_DELAY);
    out = temperature_snapshot;
    xSemaphoreGive(mirror_mutex);
    return out.sequence != 0;
}

bool copy_motors(TopicCore::MotorSnapshot &out)
{
    if (mirror_mutex == nullptr) return false;
    xSemaphoreTake(mirror_mutex, portMAX_DELAY);
    out = motor_snapshot;
    xSemaphoreGive(mirror_mutex);
    return out.sequence != 0;
}

bool gcode_output(uint64_t op_id, GcodeCore::Output &out)
{
    if (mirror_mutex == nullptr || op_id == 0) return false;
    bool found = false;
    xSemaphoreTake(mirror_mutex, portMAX_DELAY);
    for (const GcodeCore::Output &o : gcode_outputs)
        if (o.op_id == op_id) {
            out = o;
            found = true;
        }
    xSemaphoreGive(mirror_mutex);
    return found;
}

bool find_operation(uint64_t op_id, MotionCore::Op &out)
{
    if (mirror_mutex == nullptr) return false;
    bool found = false;
    xSemaphoreTake(mirror_mutex, portMAX_DELAY);
    for (const MotionCore::Op &op : mirror.ops)
        if (op.id == op_id) {
            out = op;
            found = true;
        }
    xSemaphoreGive(mirror_mutex);
    return found;
}

void request_fault_halt() { supervisor.request(SafetySupervisor::Reason::FaultHalt); }

// Applies one queued motion, operation or fault request (command context).
// [micro-ros] allow_* flags, fixed before the ROS task starts.
const RosSettings *area_settings = nullptr;

// The area a request acts on, and whether it only removes energy.
RosArea request_area(RosMotionService::Kind kind, uint8_t operation, const MotionPayload &p, bool &reduces)
{
    using Kind = RosMotionService::Kind;
    reduces = false;
    switch (kind) {
    case Kind::Move:
    case Kind::Home:
    case Kind::Probe:
    case Kind::Level: return RosArea::Motion;
    case Kind::MotionControl:
        reduces = operation == RosMotionService::hold || operation == RosMotionService::stop ||
                  operation == RosMotionService::fault_halt;
        return RosArea::Motion;
    case Kind::Motor: reduces = p.motor.operation == MotorCore::enable && !p.motor.enabled; return RosArea::Motion;
    case Kind::Heater: reduces = p.heater.operation == HeaterCore::off; return RosArea::Heaters;
    // No output write counts as energy-removing: a fan may be required ON.
    case Kind::Output:
    case Kind::Gpio: return RosArea::Outputs;
    // Retract, unretract and drilling move axes: motion. Factors, selection and laser power: tools.
    case Kind::Extruder: return p.tool.operation == ToolCore::set_factor ? RosArea::Tools : RosArea::Motion;
    case Kind::Tool: return RosArea::Tools;
    case Kind::Cycle: return RosArea::Motion;
    // A hold or cancel only stops the file.
    case Kind::Job: reduces = p.job.operation == JobCore::hold || p.job.operation == JobCore::cancel; return RosArea::Jobs;
    case Kind::Setting:
    case Kind::Save: return RosArea::Config;
    case Kind::Gcode: return RosArea::Gcode;
    default: return RosArea::None;  // cancel, fault clear
    }
}

CommandInbox::Applied apply(void *context, uint16_t opcode, uint8_t slot, uint64_t now)
{
    using Status = SmoothieCommand::Status;
    using Kind = RosMotionService::Kind;
    MotionPayload p;
    std::memcpy(&p, static_cast<CommandInbox *>(context)->payload(slot), sizeof p);
    const uint8_t operation = static_cast<uint8_t>(opcode & 0xff);
    Status status = Status::NotImplemented;
    uint64_t started = 0;
    bool reduces = false;
    const RosArea area = request_area(RosMotionService::kind(opcode), operation, p, reduces);
    if (area_settings == nullptr || !ros_area_allowed(*area_settings, area, reduces)) return {Status::Disabled, 0};
    if (ros_deactivated() && area != RosArea::None && !reduces) return {Status::Disabled, 0};  // lifecycle
    // A running retract or drilling cycle owns the planner until it ends.
    const Kind k = RosMotionService::kind(opcode);
    if (tools.active() && (k == Kind::Move || k == Kind::Home || k == Kind::Probe || k == Kind::Level))
        return {Status::Busy, 0};
    // A running job owns the planner and the file system (Player's reader).
    if (jobs.active() && (k == Kind::Move || k == Kind::Home || k == Kind::Probe || k == Kind::Level ||
                          k == Kind::Motor || k == Kind::Extruder || k == Kind::Tool || k == Kind::Cycle ||
                          k == Kind::Save))
        return {Status::Busy, 0};
    switch (k) {
    case Kind::Move:
    case Kind::Home:
        status = RosMotionService::kind(opcode) == Kind::Move ? motion.submit_move(p.move, next_operation, now)
                                                             : motion.submit_home(p.home_mask, next_operation, now);
        if (status == Status::Ok) started = next_operation++;
        break;
    case Kind::MotionControl:
        switch (operation) {
        case RosMotionService::hold: status = motion.hold(p.control.op_id); break;
        case RosMotionService::resume: status = motion.resume(p.control.op_id); break;
        case RosMotionService::stop: status = motion.stop(p.control.op_id); break;
        case RosMotionService::fault_halt: status = Status::Ok; break;  // requested at ingress
        case RosMotionService::set_feed_override: status = motion.set_feed_override(p.control.value); break;
        case RosMotionService::set_position: status = motion.set_position(p.position); break;
        default: status = Status::Invalid; break;
        }
        break;
    case Kind::Cancel: status = cancel_operation(p.control.op_id, now); break;
    case Kind::Lifecycle:
        if (operation == RosMotionService::deactivate) {
            MotionCore::Op live[OperationMirror::capacity];
            std::memcpy(live, mirror.ops, sizeof live);  // command thread: the only writer
            for (const MotionCore::Op &o : live)
                if (o.id != 0 && !OperationState::terminal(o.state)) (void)cancel_operation(o.id, now);
            if (tool_hw.laser_present()) {
                ToolCore::Request off{};
                off.service = ToolCore::Service::Tool;
                off.target = ToolCore::Target::Laser;
                off.operation = ToolCore::disarm;
                uint64_t ignored = 0;
                (void)tools.apply(off, next_operation, now, ignored);
            }
            deactivated_lease = authority().lease().id;
            status = Status::Ok;
        } else {
            status = Module::is_halted() || supervisor.fault().latched              ? Status::Faulted
                     : area_settings == nullptr || !area_settings->allow_control ? Status::Disabled
                                                                                 : Status::Ok;
            if (status == Status::Ok) deactivated_lease = 0;
        }
        break;
    case Kind::Fault: status = supervisor.clear(p.control.fault_id, Module::is_halted()); break;
    case Kind::Motor: status = motors.apply(p.motor); break;
    case Kind::Heater: status = heaters.apply(p.heater, next_operation, now, started); break;
    case Kind::Probe:
    case Kind::Level: status = probes.apply(p.probe, next_operation, now, started); break;
    case Kind::Output:
    case Kind::Gpio: status = outputs.apply(p.output); break;
    case Kind::Extruder:
    case Kind::Tool:
    case Kind::Cycle: status = tools.apply(p.tool, next_operation, now, started); break;
    case Kind::Job:
        if (p.job.operation == JobCore::run && !job_hw.playing()) (void)job_hw.scan(job_inventory);  // fresh approval
        status = jobs.apply(p.job, next_operation, now, started);
        storage_dirty = true;
        break;
    case Kind::Setting:
        status = settings_repo
                     .set(SettingsRepo::meta(p.setting.index).name, p.setting.value, p.setting.expected, p.setting.mode)
                     .status;
        storage_dirty = true;
        break;
    case Kind::Save: {
        if (job_hw.playing()) {
            status = Status::Busy;
            break;
        }
        const char *names[SettingsRepo::max_save];
        for (unsigned i = 0; i < p.setting.count; ++i) names[i] = SettingsRepo::meta(p.setting.ids[i]).name;
        status = settings_repo.save(p.setting.mode, names, p.setting.count, p.setting.expected).status;
        storage_dirty = true;
        break;
    }
    case Kind::Gcode: status = gcode.apply(p.gcode, next_operation, now, started); break;
    case Kind::Other: break;
    }
    return {status, started};
}

void inbox_take(void *) { xSemaphoreTake(inbox_mutex, portMAX_DELAY); }
void inbox_give(void *) { xSemaphoreGive(inbox_mutex); }

uint64_t now_ms();
}  // namespace

bool MicroRosModule::tune_cancelled() { return HeaterBinding::cancel_requested(); }

bool MicroRosModule::in_safety_task()
{
    return safety_task != nullptr && xTaskGetCurrentTaskHandle() == safety_task;
}

namespace {
uint64_t now_ms()
{
    uint64_t now = 0;
    (void)RosFreeRtosClock::monotonic_ms(&now);
    return now;
}

ControlAuthority::Local local_state(void *module)
{
    auto *self = static_cast<MicroRosModule *>(module);
    ControlAuthority::Local local{};
    local.allow_control = self->mode() == RosMode::Control;
    // Player answers "is_playing" with (playing, elapsed seconds, percent).
    std::tuple<bool, unsigned long, unsigned char> playing{false, 0, 0};
    Module *player = Module::lookup("player");
    bool suspended = false;  // a suspended job keeps local ownership of its saved state
    if (player != nullptr) {
        (void)player->request("is_playing", &playing);
        (void)player->request("is_suspended", &suspended);
    }
    local.local_job = std::get<0>(playing) || suspended;
    local.fault = Module::is_halted();
    local.registry_ok = true;  // the core only starts after discovery succeeded
    // Motion queued or a heater target set (CommandShell::is_busy). Pumps run
    // between console lines, so no local command is mid-execution here.
    local.machine_active = CommandShell::is_busy();
    return local;
}

// Samples state, motion/state and joint_states (T16) on the command thread.
void refresh_state(uint64_t now, void *module)
{
    static uint64_t sampled_at = 0;
    if (mirror_mutex == nullptr || (sampled_at != 0 && now - sampled_at < 50)) return;
    sampled_at = now;
    const ControlAuthority::Local local = local_state(module);  // asks Player: only when due
    const SafetySupervisor::Fault fault = supervisor.fault();
    const MotionCore::Snapshot ms = motion.snapshot();
    StateCore::Inputs in{};
    in.config_ok = local.registry_ok;
    in.halted = Module::is_halted();
    in.fault_latched = fault.latched;
    in.lease_live = authority().held(now);
    in.deactivated = in.lease_live && ros_deactivated();
    in.local_job = local.local_job;
    in.machine_active = local.machine_active;
    in.ros_busy = motion.busy() || heaters.active() || probes.active() || tools.active() || jobs.active();
    in.held = ms.held;
    in.stopping = ms.stopping;
    static StateCore::Snapshot s;
    s = StateCore::Snapshot{};
    s.sequence = state_snapshot.sequence + 1;
    s.monotonic_ms = now;
    s.session = StateCore::session_state(in);
    s.owner = StateCore::owner_class(in);
    s.lease_expiry_ms = in.lease_live ? authority().lease().expiry_ms : 0;
    s.fault_id = fault.latched ? fault.id : 0;
    s.control_permitted = local.allow_control && !in.deactivated;
    for (const MotionCore::Op &o : mirror.ops) {  // command thread: the only writer
        if (o.id > s.active_op && !OperationState::terminal(o.state)) s.active_op = o.id;
        if (o.id != 0 && o.state == OperationState::State::Holding) in.holding = true;
    }
    s.machine = StateCore::machine_state(in);  // after the holding scan
    for (unsigned i = 0; i < StateCore::max_axes; ++i) {
        const MotionCore::AxisInfo &axis = motion_machine.axis(i);
        if (!axis.present) continue;
        s.axes |= static_cast<uint8_t>(1u << i);
        if (axis.rotary) s.rotary |= static_cast<uint8_t>(1u << i);
        s.requested[i] = ms.requested[i];
    }
    s.homed = motion_machine.homed_mask() & s.axes;
    s.known = motion_machine.must_home() ? s.homed : s.axes;
    Robot *robot = Robot::getInstance();
    if (robot != nullptr) {
        for (size_t i = 0; i < robot->actuators.size() && s.actuators < StateCore::max_axes; ++i)
            if (!robot->actuators[i]->is_extruder()) s.steps[s.actuators++] = robot->actuators[i]->get_current_position();
        s.feedrate = robot->get_feed_rate() / 60.0F;  // mm/min -> mm/s
        s.feed_override = 6000.0F / robot->get_seconds_per_minute();
        s.relative = !robot->absolute_mode;
        s.inches = robot->inch_mode;
    }
    s.active = motion_machine.idle() ? 0 : 1;
    s.accepted_fence = ms.accepted_fence;
    s.completed_fence = ms.completed_fence;
    s.held = ms.held;
    s.stopping = ms.stopping;
    xSemaphoreTake(mirror_mutex, portMAX_DELAY);
    state_snapshot = s;
    xSemaphoreGive(mirror_mutex);
}

bool copy_state(StateCore::Snapshot &out)
{
    if (mirror_mutex == nullptr) return false;
    xSemaphoreTake(mirror_mutex, portMAX_DELAY);
    out = state_snapshot;
    out.config_generation = settings_snapshot.generation;
    xSemaphoreGive(mirror_mutex);
    return out.sequence != 0;
}

static_assert(OperationMirror::capacity <= StateCore::EventLog::capacity, "event log tracks every mirror slot");

RosMotionService *status_source = nullptr;  // set once on the ROS task before topics run
void operation_status(const MotionCore::Op &op, smoothie_interfaces__msg__OperationStatus &out)
{
    status_source->fill_status(op, out);
}

RosMemory *traced_memory = nullptr;
volatile uint32_t ros_stack_free_bytes = 0;  // last ROS task stack high-water mark (bytes free)  // the ROS arena, for the `ros` console statistics

void ros_health(StateCore::Health &out)  // ROS task
{
    out.heap_free = static_cast<uint32_t>(xPortGetFreeHeapSize());
    // xPortGetMinimumEverFreeHeapSize() reads 0 on this build (newlib heap), which
    // raised a permanent "memory low" warning on the first board run; track the
    // lowest sample of the free heap instead.
    static uint32_t lowest = UINT32_MAX;
    if (out.heap_free < lowest) lowest = out.heap_free;
    out.heap_min = lowest;
    out.ros_stack_free = static_cast<uint32_t>(uxTaskGetStackHighWaterMark(nullptr) * sizeof(StackType_t));
    ros_stack_free_bytes = out.ros_stack_free;
}

unsigned copy_operations(MotionCore::Op *out, unsigned capacity)
{
    if (mirror_mutex == nullptr || capacity < OperationMirror::capacity) return 0;
    xSemaphoreTake(mirror_mutex, portMAX_DELAY);
    std::memcpy(out, mirror.ops, sizeof mirror.ops);
    xSemaphoreGive(mirror_mutex);
    return OperationMirror::capacity;
}
constexpr size_t max_voltages = 16;

struct InstanceCollector {
    MachineDiscovery::Instance items[max_instances];
    size_t count;
    bool overflow;
};

void collect(void *context, const char *group, const char *instance, Module *module)
{
    auto *c = static_cast<InstanceCollector *>(context);
    if (c->count == max_instances) { c->overflow = true; return; }
    MachineDiscovery::Instance item{group, instance, false, 0};
    // Group names identify the class: only Switch registers "switch" and only
    // Extruder registers "extruder" (no RTTI in this firmware).
    if (std::strcmp(group, "switch") == 0) item.output = static_cast<Switch *>(module)->is_output();
    if (std::strcmp(group, "extruder") == 0) item.tool_id = static_cast<Extruder *>(module)->get_tool_id();
    c->items[c->count++] = item;
}

// Hardware RNG on the STM32H745. HSI48 is not enabled by this firmware's clock
// setup (Hal/src/system_stm32h7xx.c enables HSE and PLL1 only), and
// HAL_RCC_OscConfig enables the PLL1 Q output (stm32h7xx_hal_rcc.c), so the
// RNG kernel clock is selected from pll1_q_ck. Clock error detection stays on
// (CR.CED = 0). The network stack does not use this peripheral (it uses rand()).
// Frequency suitability and behavior are unverified until a board run (T17).
bool rng_read(void *, uint32_t *word)
{
    for (uint32_t spin = 0; spin < 100000; ++spin) {
        const uint32_t status = RNG->SR;
        if (status & (RNG_SR_SECS | RNG_SR_CECS | RNG_SR_SEIS | RNG_SR_CEIS)) return false;
        if (status & RNG_SR_DRDY) {
            *word = RNG->DR;
            return true;
        }
    }
    return false;
}
}

MicroRosModule &MicroRosModule::instance()
{
    static MicroRosModule module __attribute__((section(".dtcm_bss")));
    return module;
}

void MicroRosModule::read_configuration(std::istream &config)
{
    if (configuration_read_) return;
    configuration_read_ = true;
    config.clear();
    config.seekg(0);
    // The network predicate is applied at admission, when the Network module's
    // configuration result is known.
    configuration_ = RosConfiguration::parse(config, true);
    config.clear();
    config.seekg(0);
    input_hw.read_names(config);  // endstop names, which Endstops does not keep
    config.clear();
    config.seekg(0);
    if (!configuration_.valid) {
        printf("WARNING: micro-ROS configuration rejected: %s\n", configuration_.diagnostic.c_str());
    }
}

bool MicroRosModule::discover()
{
    Robot *robot = Robot::getInstance();
    if (robot == nullptr) {
        printf("WARNING: micro-ROS discovery: no robot\n");
        registry_.build({nullptr, 1});
        return false;
    }
    MachineDiscovery::Motor motors[MachineDiscovery::motor_keys];
    size_t motor_count = 0;
    bool motors_ok = robot->actuators.size() <= MachineDiscovery::motor_keys;
    for (size_t i = 0; motors_ok && i < robot->actuators.size(); ++i) {
        // Robot registers actuators contiguously: index i is actuator key i.
        StepperMotor *motor = robot->actuators[i];
        motors[motor_count++] = {static_cast<uint8_t>(i), static_cast<uint8_t>(i), motor->is_extruder()};
        if (motor->has_slave()) {
            // A slave is not in actuators; its motor id is its own actuator key.
            if (motor_count == MachineDiscovery::motor_keys) { motors_ok = false; break; }
            motors[motor_count++] = {motor->get_slave()->get_motor_id(), static_cast<uint8_t>(i), false};
        }
    }
    // Startup only, before the ROS task exists; nothing below here uses the scratch.
    InstanceCollector &instances = RosScratch::take<InstanceCollector>();
    ModuleInventory::for_each(collect, &instances);
    const char *voltages[max_voltages] = {};
    int voltage_count = voltage_names_ ? voltage_names_(nullptr) : 0;
    if (voltage_count < 0 || voltage_count > static_cast<int>(max_voltages)) voltage_count = -1;
    else if (voltage_count) voltage_names_(voltages);
    voltage_id_count = 0;  // the first max_voltages monitors are published
    for (int i = 0; i < voltage_count && voltage_id_count < TopicCore::max_voltages; ++i)
        voltage_ids[voltage_id_count++] = voltages[i];
    if (!motors_ok || instances.overflow || voltage_count < 0) {
        printf("WARNING: micro-ROS discovery: machine inventory exceeds the fixed limits\n");
        registry_.build({nullptr, 1});
        return false;
    }
    (void)input_hw.configure();  // a mismatch leaves the endstop inputs out
    MachineDiscovery::Inventory inventory{motors, motor_count, instances.items, instances.count,
                                          voltages, static_cast<size_t>(voltage_count)};
    inventory.endstops = input_hw.endstops();
    inventory.endstop_count = input_hw.endstop_count();
    auto result = discovery_.discover(inventory, registry_);
    if (result.status != MachineDiscovery::Status::Ok) {
        printf("WARNING: micro-ROS discovery: %s\n", result.diagnostic);
        return false;
    }
    printf("INFO: micro-ROS discovered %u resources\n", static_cast<unsigned>(result.count));
    return true;
}

void MicroRosModule::on_configuration_complete(const RosStartupOutcome &outcome)
{
    if (completed_) return;
    completed_ = true;
    voltage_names_ = outcome.voltage_names;
    RosAdmissionInput input = RosAdmissionInput::from_configuration(configuration_);
    if (!configuration_read_) input.config_valid = false;  // config.ini was never opened
    input.machine_configured = outcome.machine_configured;
    input.config_errors_reported = outcome.config_errors_reported;
    input.firmware_update_failed = outcome.firmware_update_failed || firmware_update_failed_;
    if (input.enabled) {
        // Network::create deletes the module unless [network] is enabled and
        // configures, so its presence means "configured", not a working link;
        // link and Agent state belong to the ROS session (T04).
        input.network_configured = Module::lookup("network") != nullptr;
        // Never touch Robot or module state after a failed configuration.
        input.discovery_ok = outcome.machine_configured && discover();
        __HAL_RCC_RNG_CONFIG(RCC_RNGCLKSOURCE_PLL);
        __HAL_RCC_RNG_CLK_ENABLE();
        RNG->CR = RNG_CR_RNGEN;
        const auto status = identity_.initialize(rng_read, nullptr);
        RNG->CR = 0;
        __HAL_RCC_RNG_CLK_DISABLE();
        input.identity_ok = status == RosIdentity::Status::Ok;
        if (!input.identity_ok) printf("WARNING: micro-ROS boot id unavailable (RNG status %u)\n", static_cast<unsigned>(status));
    }
    admission_ = RosAdmission::decide(input);
    printf("INFO: micro-ROS %s: %s\n", ros_mode_name(admission_.mode), admission_.reason);
    if ((admission_.mode == RosMode::ReadOnly || admission_.mode == RosMode::Control) && identity_.valid())
        start_commands();
    switch (task_start_.start(admission_.mode, create_task, this)) {
    case RosTaskStart::Result::Started:
        new SnapshotModule();
        break;
    case RosTaskStart::Result::CreateFailed:
        admission_ = {RosMode::Unavailable, "ROS task could not be created"};
        printf("ERROR: micro-ROS task could not be created\n");
        break;
    default:
        break;
    }
}

bool MicroRosModule::create_task(void *module)
{
    return xTaskCreate(task_entry, "ROSThread", task_stack_words, module, task_priority, nullptr) == pdPASS;
}

void MicroRosModule::task_entry(void *module)
{
    static_cast<MicroRosModule *>(module)->run();
    vTaskDelete(nullptr);
}

// The ROS task: owns the arena, transport, context, entities and wait set.
void MicroRosModule::run()
{
    const RosSettings &settings = configuration_.configuration;
    area_settings = &settings;
    uint32_t key = settings.client_key;
    if (key == 0 && identity_.valid()) {
        const uint8_t *id = identity_.boot_id();
        key = (uint32_t(id[0]) << 24) | (uint32_t(id[1]) << 16) | (uint32_t(id[2]) << 8) | id[3];
    }
    if (key == 0) key = 1;  // XRCE reserves no key, but 0 reads as "unset" in diagnostics
    static RosMemory memory __attribute__((section(".dtcm_bss")))(arena, sizeof arena);
    traced_memory = &memory;
    static RosBoardStack stack(memory, {FreeRTOS_inet_addr(settings.agent_address.c_str()), settings.agent_port,
                                        settings.domain_id, key,
                                        settings.device_name.empty() ? "smoothie" : settings.device_name.c_str()});
    stack.bind_owner();
    if (inbox_ != nullptr) {
        Version version;  // get_build() returns a string literal (version.cpp)
        const uint32_t lease_max = configuration_.configuration.lease_max_ms;
        static RosCommandService commands(*inbox_, identity_.boot_id(),
                                          {version.get_build(), BUILD_TARGET, registry_generation_, resource_count_, 0,
                                           lease_max < 1000 ? lease_max : 1000},
                                          now_ms);
        commands.install(stack);
        static RosMotionService motion_services(*inbox_, identity_.boot_id(), registry_, registry_generation_,
                                                {find_operation, request_fault_halt, now_ms, heater_index, output_index, gpio_index, gpio_read, extruder_index, job_page, setting_get, gcode_output});
        motion_services.install(stack);
        status_source = &motion_services;
        job_boot_id = identity_.boot_id();
        static RosTopicPublisher topics(registry_, registry_generation_, {copy_motors, copy_temperatures, heater_index, copy_inputs, input_index,
                                         copy_outputs, output_index, copy_voltages, voltage_index, copy_tools, tool_index, copy_job,
                                         copy_state, copy_operations, operation_status, ros_health, identity_.boot_id()});
        topics.install(stack);
    }
    static RosSession<RosBoardStack> session(stack, key);
    RosWatchdog::start();
    for (;;) {
        RosWatchdog::feed();
        uint64_t now = 0;
        if (RosFreeRtosClock::monotonic_ms(&now)) session.step(now);
        if (session.state() == RosSession<RosBoardStack>::State::Active) {
            (void)stack.serve(idle_period_ms);
            if (RosFreeRtosClock::monotonic_ms(&now)) stack.publish_topics(now);
        } else {
            vTaskDelay(pdMS_TO_TICKS(idle_period_ms));
        }
    }
}

void MicroRosModule::capture_snapshot()
{
    Robot *robot = Robot::getInstance();
    if (robot == nullptr || !completed_ || mode() == RosMode::Off || mode() == RosMode::Unavailable) return;
    MachineState state;
    state.stamp_ms = now_ms();
    for (size_t i = 0; i < robot->actuators.size() && state.axis_count < MachineState::max_axes; ++i) {
        StepperMotor *motor = robot->actuators[i];
        if (motor->is_extruder()) continue;
        const uint8_t axis = state.axis_count++;
        state.requested[axis] = robot->get_axis_position(static_cast<int>(i));
        state.current[axis] = motor->get_current_position();
        state.current_provenance[axis] = FeedbackProvenance::StepEstimate;
    }
    state.requested_valid = state.current_valid = state.axis_count > 0;
    snapshot_.publish(state);
}

void MicroRosModule::start_commands()
{
    // configSUPPORT_STATIC_ALLOCATION is off; created once at startup.
    inbox_mutex = xSemaphoreCreateMutex();
    if (inbox_mutex == nullptr) {
        printf("ERROR: micro-ROS command lock could not be created\n");
        return;
    }
    if (xTaskCreate(safety_entry, "SafetyThread", safety_stack_words, nullptr, safety_priority, &safety_task) != pdPASS) {
        printf("ERROR: micro-ROS safety supervisor could not start; ROS control disabled\n");
        return;
    }
    auto *authority = new (authority_storage) ControlAuthority(identity_.boot_id(), configuration_.configuration.lease_max_ms);
    authority->set_supervisor(&supervisor);
    mirror_mutex = xSemaphoreCreateMutex();
    inbox_ = new (inbox_storage) CommandInbox(tracker, *authority, {inbox_take, inbox_give, nullptr});
    const ResourceRegistry::Page first = registry_.page(0, 0, nullptr);
    registry_generation_ = first.generation;
    resource_count_ = first.total;
    static const char *const axis_ids[MotionCore::max_axes] = {"x", "y", "z", "a", "b", "c"};
    uint8_t axes = 0;
    for (unsigned i = 0; i < MotionCore::max_axes; ++i)
        if (registry_.find("axis", axis_ids[i], registry_generation_).status == ResourceRegistry::Status::Ok)
            axes |= static_cast<uint8_t>(1u << i);
    motion_machine.configure(axes);
    motor_hw.configure();
    heater_hw.configure(registry_, registry_generation_);
    output_hw.configure(registry_, registry_generation_);
    // Fail closed: a gpio name that is not a loaded digital output switch
    // (missing section, pin already owned, PWM kind) is not served.
    const RosSettings &ros_settings = configuration_.configuration;
    for (unsigned i = 0; i < ros_settings.gpio_count; ++i) {
        const int o = output_hw.index(ros_settings.gpio[i].c_str());
        char port = 0;
        uint8_t pin = 0;
        gpio_outputs[i] = o >= 0 && output_hw.digital_pin(static_cast<unsigned>(o), port, pin) ? o : -1;
        if (gpio_outputs[i] < 0)
            printf("WARNING: micro-ros: gpio '%s' is not a configured digital output switch\n", ros_settings.gpio[i].c_str());
        else if (OutputCore::hal_shared_pin(port, pin)) {
            // ADC3/SPI/UART drivers may own this pin without the allocation check.
            printf("WARNING: micro-ros: gpio '%s' uses P%c%u, shared with an ADC/SPI/UART driver; not served\n",
                   ros_settings.gpio[i].c_str(), port, static_cast<unsigned>(pin));
            gpio_outputs[i] = -1;
        }
    }
    gpio_settings = &ros_settings;
    probe_hw.configure();
    tool_hw.configure();
    job_hw.configure();
    gcode_hw.attach(gcode);
    using std::placeholders::_1;
    using std::placeholders::_2;
    THEDISPATCHER->add_handler("ros", std::bind(&MicroRosModule::ros_command, this, _1, _2));
}

void MicroRosModule::pump_commands(bool renewals_only)
{
    if (inbox_ == nullptr) return;
    if (supervisor.take_reconcile()) {
        // Deferred half of a supervisor halt, in command context.
        if (Module::is_halted()) Module::broadcast_halt(true);
        else if (Robot::getInstance() != nullptr) Robot::getInstance()->reset_position_from_current_actuator_position();
        print_to_all_consoles(loss_text(supervisor.fault().reason));
    }
    // Any halt (supervisor, ^X, kill button, driver alarm) aborts ROS motion;
    // nothing of it is appended again after M999.
    if (Module::is_halted()) motion.on_halt(now_ms());
    // A local reset (M999, $X, kill button release) ends the supervisor fault;
    // it never restores a lease: the client must ACQUIRE again.
    const SafetySupervisor::Fault fault = supervisor.fault();
    if (fault.latched && !Module::is_halted()) (void)supervisor.clear(fault.id, false);
    const bool outer = ros_executing_;  // safe_sleep inside a running ROS request
    ros_executing_ = true;
    (void)inbox_->pump_pass(apply, inbox_, local_state, this, now_ms(), renewals_only);
    // Armed before an accepted probe, strategy or tune starts blocking.
    if ((heaters.active() || probes.active() || tools.active() || jobs.active()) != heat_armed) {
        heat_armed = !heat_armed;
        update_arm();
    }
    if (!renewals_only && !motion_stepping) {
        motion_stepping = true;
        motion.step(now_ms());
        heaters.step(now_ms());  // may run an accepted autotune (blocking, cancellable)
        probes.step(now_ms());   // may run an accepted probe or strategy (blocking, cancellable)
        tools.step(now_ms());    // ends a retract or cycle when the planner is idle
        jobs.step(now_ms());     // a job ends once its file closed and every line executed
        motion_stepping = false;
    }
    ros_executing_ = outer;
    probe_hw.poll();  // a cancel or deadline stops a running probe move
    refresh_mirror();
    refresh_topics(now_ms());
    refresh_state(now_ms(), this);
    if (!renewals_only) refresh_storage(now_ms());
}

bool MicroRosModule::admit_legacy(OutputStream &os, const char *line)
{
    // An upload open before the lease keeps writing its file and can close
    // (M29); a new M28 is refused below like any other mutation.
    const LegacyAdmission::Route route{inbox_ != nullptr, ros_executing_, os.is_uploading(),
                                       jobs.owns_lines() && JobBinding::player_line(os)};
    if (LegacyAdmission::admitted_without_lease(route, line)) return true;
    if (inbox_->admit_legacy(now_ms()) != SmoothieCommand::Status::Ok) {
        os.puts(LegacyAdmission::refusal_text);
        return false;
    }
    return true;
}

const char *MicroRosModule::upload_name(const char *line)
{
    upload_name_ = std::strlen(line) > 4 ? line + 4 : "";
    return upload_name_.c_str();
}

bool MicroRosModule::ros_command(std::string &params, OutputStream &os)
{
    if (params == "-h") {
        os.printf("ros [status|takeover] - micro-ROS control state; takeover ends a ROS client's control\n");
        return true;
    }
    if (params.find("takeover") == 0) {
        const bool held = inbox_->lease_held(now_ms());
        inbox_->takeover();
        supervisor.request(SafetySupervisor::Reason::Takeover);  // halts if ROS-owned work was armed
        os.printf(held ? "ROS control ended; local commands allowed\n" : "no ROS client held control\n");
        return true;
    }
    os.printf("micro-ROS %s: %s; ROS control %s\n", ros_mode_name(admission_.mode), admission_.reason,
              inbox_->lease_held(now_ms()) ? "held by a client" : "free");
    if (traced_memory != nullptr) {
        const RosMemory::Stats m = traced_memory->stats();
        os.printf("ros arena: capacity %u B, used %u B, high water %u B, live allocations %u, peak segments %u of %u, failures %u, invalid frees %u\n",
                  static_cast<unsigned>(m.capacity), static_cast<unsigned>(m.used_bytes), static_cast<unsigned>(m.high_water_bytes),
                  static_cast<unsigned>(m.active_allocations), static_cast<unsigned>(m.peak_segments),
                  static_cast<unsigned>(RosMemory::max_segments), static_cast<unsigned>(m.allocation_failures),
                  static_cast<unsigned>(m.invalid_pointers));
    }
    os.printf("ros stack: %u B free at worst\n", static_cast<unsigned>(ros_stack_free_bytes));
    const RosTraceData &t = ros_trace();
    os.printf("ros task: step %u, agent pings %u ok %u failed, sent %u (%u B), received %u (%u B), receive misses %u, last status %d, last transport error %u, last destination %08x port %04x, sockets %u, closes %u\n",
              static_cast<unsigned>(t.step), static_cast<unsigned>(t.pings_ok), static_cast<unsigned>(t.pings_failed),
              static_cast<unsigned>(t.writes), static_cast<unsigned>(t.write_bytes), static_cast<unsigned>(t.reads),
              static_cast<unsigned>(t.read_bytes), static_cast<unsigned>(t.read_errors), static_cast<int>(t.last_status),
              static_cast<unsigned>(t.last_error), static_cast<unsigned>(t.dst_addr), static_cast<unsigned>(t.dst_port),
              static_cast<unsigned>(t.sockets), static_cast<unsigned>(t.closes));
    return true;
}

void MicroRosModule::recover_configuration() { SettingsBinding::recover_at_boot(); }
