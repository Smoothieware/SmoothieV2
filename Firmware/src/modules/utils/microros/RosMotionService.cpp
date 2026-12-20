#include "RosMotionService.h"
#include "RosScratch.h"

#ifdef SMOOTHIE_MICROROS
#include <cstring>
#include <new>

#include <rcl/service.h>

#include "MotionPayload.h"
#include "RosServiceReplies.inc"

using SmoothieCommand::Status;
using OperationState::State;

static_assert(RosMotionService::hold == smoothie_interfaces__srv__MotionControl_Request__HOLD, "MotionControl mirror");
static_assert(RosMotionService::activate == smoothie_interfaces__srv__SetLifecycle_Request__ACTIVATE &&
                  RosMotionService::deactivate == smoothie_interfaces__srv__SetLifecycle_Request__DEACTIVATE,
              "SetLifecycle mirror");
static_assert(RosMotionService::fault_halt == smoothie_interfaces__srv__MotionControl_Request__FAULT_HALT,
              "MotionControl mirror");
static_assert(RosMotionService::set_feed_override == smoothie_interfaces__srv__MotionControl_Request__SET_FEED_OVERRIDE,
              "MotionControl mirror");
static_assert(RosMotionService::set_position == smoothie_interfaces__srv__MotionControl_Request__SET_POSITION,
              "MotionControl mirror");
static_assert(MotorCore::enable == smoothie_interfaces__srv__MotorControl_Request__ENABLE &&
                  MotorCore::set_current == smoothie_interfaces__srv__MotorControl_Request__SET_CURRENT &&
                  MotorCore::set_microsteps == smoothie_interfaces__srv__MotorControl_Request__SET_MICROSTEPS &&
                  MotorCore::set_options == smoothie_interfaces__srv__MotorControl_Request__SET_OPTIONS,
              "MotorControl mirror");
static_assert(OutputCore::set_digital == smoothie_interfaces__srv__OutputControl_Request__SET_DIGITAL &&
                  OutputCore::set_power == smoothie_interfaces__srv__OutputControl_Request__SET_POWER,
              "OutputControl mirror");
static_assert(smoothie_interfaces__srv__Gpio_Request__READ == 1 && smoothie_interfaces__srv__Gpio_Request__WRITE == 2,
              "Gpio mirror");
static_assert(ToolCore::set_factor == smoothie_interfaces__srv__ExtruderControl_Request__SET_FACTOR &&
                  ToolCore::retract == smoothie_interfaces__srv__ExtruderControl_Request__RETRACT &&
                  ToolCore::unretract == smoothie_interfaces__srv__ExtruderControl_Request__UNRETRACT,
              "ExtruderControl mirror");
static_assert(ToolCore::select == smoothie_interfaces__srv__ToolControl_Request__SELECT &&
                  ToolCore::arm == smoothie_interfaces__srv__ToolControl_Request__ARM &&
                  ToolCore::set_power == smoothie_interfaces__srv__ToolControl_Request__SET_POWER &&
                  ToolCore::set_options == smoothie_interfaces__srv__ToolControl_Request__SET_OPTIONS,
              "ToolControl mirror");
static_assert(JobCore::run == smoothie_interfaces__srv__JobControl_Request__RUN &&
                  JobCore::hold == smoothie_interfaces__srv__JobControl_Request__HOLD &&
                  JobCore::resume == smoothie_interfaces__srv__JobControl_Request__RESUME &&
                  JobCore::cancel == smoothie_interfaces__srv__JobControl_Request__CANCEL,
              "JobControl mirror");
static_assert(JobCore::state_running == smoothie_interfaces__msg__JobState__RUNNING &&
                  JobCore::state_cancelled == smoothie_interfaces__msg__JobState__CANCELLED,
              "JobState mirror");
static_assert(SettingsRepo::kind_bool == smoothie_interfaces__msg__SettingValue__BOOL &&
                  SettingsRepo::kind_integer == smoothie_interfaces__msg__SettingValue__INTEGER &&
                  SettingsRepo::kind_real == smoothie_interfaces__msg__SettingValue__REAL &&
                  SettingsRepo::kind_text == smoothie_interfaces__msg__SettingValue__TEXT,
              "SettingValue mirror");
static_assert(SettingsRepo::view_effective == smoothie_interfaces__srv__GetSetting_Request__EFFECTIVE &&
                  SettingsRepo::view_persisted == smoothie_interfaces__srv__GetSetting_Request__PERSISTED &&
                  SettingsRepo::mode_transient == smoothie_interfaces__srv__SetSetting_Request__TRANSIENT &&
                  SettingsRepo::mode_stage == smoothie_interfaces__srv__SetSetting_Request__STAGE_FOR_SAVE &&
                  SettingsRepo::save_effective == smoothie_interfaces__srv__SaveSettings_Request__EFFECTIVE &&
                  SettingsRepo::save_staged == smoothie_interfaces__srv__SaveSettings_Request__STAGED,
              "Settings mirror");
static_assert(RosMotionService::fault_clear == smoothie_interfaces__srv__FaultControl_Request__CLEAR, "Fault mirror");

namespace {
const char *const axis_names[MotionCore::max_axes] = {"x", "y", "z", "a", "b", "c"};
const char *const motor_names[MotorCore::max_motors] = {"alpha", "beta", "gamma", "delta", "epsilon", "zeta"};

// A request on its way to the inbox: envelope, canonical hash and payload.
struct Pending {
    CommandInbox::Envelope e{};
    SmoothieCommand::PayloadHash hash;
    MotionPayload payload{};
    bool ok{true};
    bool stale{false};
};

void begin(Pending &p, const smoothie_interfaces__msg__CommandHeader &h, uint32_t generation, uint16_t opcode)
{
    std::memcpy(p.e.key.session, h.request.client_session, sizeof p.e.key.session);
    p.e.key.sequence = h.request.sequence;
    std::memcpy(p.e.expected_boot_id, h.expected_boot_id, sizeof p.e.expected_boot_id);
    std::memcpy(p.e.lease.boot_id, h.lease.boot_id, sizeof p.e.lease.boot_id);
    p.e.lease.lease_id = h.lease.lease_id;
    p.e.lease.epoch = h.lease.epoch;
    p.e.valid_for_ms = h.valid_for_ms;
    p.e.opcode = opcode;
    p.ok = h.interface_major == 1;
    p.stale = h.registry_generation != generation;
    p.hash.scalar(h.interface_major);
    p.hash.bytes(h.expected_boot_id, sizeof h.expected_boot_id);
    p.hash.scalar(h.registry_generation);
    p.hash.bytes(h.lease.boot_id, sizeof h.lease.boot_id);
    p.hash.scalar(h.lease.lease_id);
    p.hash.scalar(h.lease.epoch);
    p.hash.scalar(h.valid_for_ms);
}

CommandInbox::Receipt submit(CommandInbox &inbox, Pending &p, uint64_t now)
{
    CommandInbox::Receipt r{SmoothieCommand::Ingress::Rejected, Status::Invalid, CommandInbox::no_slot};
    if (!p.ok) return r;
    if (p.stale) {
        r.status = Status::StaleGeneration;
        return r;
    }
    p.e.hash = p.hash.value;
    r = inbox.try_submit(p.e, now);
    if (r.ingress == SmoothieCommand::Ingress::Queued) {
        std::memcpy(inbox.payload(r.slot), &p.payload, sizeof p.payload);
        inbox.commit(r.slot);
    }
    return r;
}

void answer(smoothie_interfaces__msg__Receipt &out, const CommandInbox::Receipt &r, const Pending &p)
{
    out.ingress = static_cast<uint8_t>(r.ingress);
    out.status = static_cast<uint16_t>(r.status);
    std::memcpy(out.request.client_session, p.e.key.session, sizeof out.request.client_session);
    out.request.sequence = p.e.key.sequence;
}

bool same_boot(const smoothie_interfaces__msg__OperationId &id, const uint8_t *boot)
{
    return id.sequence != 0 && SmoothieCommand::same_id(id.boot_id, boot);
}

uint8_t wire_state(State s)
{
    switch (s) {
    case State::Accepted: return smoothie_interfaces__msg__OperationStatus__PENDING;
    case State::Running: case State::Holding: case State::Held: return smoothie_interfaces__msg__OperationStatus__RUNNING;
    case State::Cancelling: return smoothie_interfaces__msg__OperationStatus__CANCEL_REQUESTED;
    case State::Succeeded: return smoothie_interfaces__msg__OperationStatus__SUCCEEDED;
    case State::Cancelled: return smoothie_interfaces__msg__OperationStatus__CANCELLED;
    case State::Aborted: return smoothie_interfaces__msg__OperationStatus__ABORTED;
    default: return smoothie_interfaces__msg__OperationStatus__FAILED;
    }
}

void set_text(rosidl_runtime_c__String &s, const char *text)
{
    if (s.data == nullptr || s.capacity == 0) return;
    size_t n = std::strlen(text);
    if (n > s.capacity - 1) n = s.capacity - 1;
    std::memcpy(s.data, text, n);
    s.data[n] = '\0';
    s.size = n;
}
}  // namespace

RosMotionService::RosMotionService(CommandInbox &inbox, const uint8_t *boot_id, const ResourceRegistry &registry,
                                   uint32_t registry_generation, const Hooks &hooks)
    : inbox_(inbox), boot_id_(boot_id), registry_(registry), generation_(registry_generation), hooks_(hooks)
{
}

void RosMotionService::install(RosBoardStack &stack)
{
    stack.set_service_handler(ros_service_Move, move, this);
    stack.set_service_handler(ros_service_Home, home, this);
    stack.set_service_handler(ros_service_MotionControl, motion_control, this);
    stack.set_service_handler(ros_service_CancelOperation, cancel, this);
    stack.set_service_handler(ros_service_FaultControl, fault_control, this);
    stack.set_service_handler(ros_service_GetOperation, get_operation, this);
    stack.set_service_handler(ros_service_MotorControl, motor_control, this);
    stack.set_service_handler(ros_service_HeaterControl, heater_control, this);
    stack.set_service_handler(ros_service_Probe, probe, this);
    stack.set_service_handler(ros_service_Level, level, this);
    stack.set_service_handler(ros_service_OutputControl, output_control, this);
    stack.set_service_handler(ros_service_Gpio, gpio, this);
    stack.set_service_handler(ros_service_ExtruderControl, extruder_control, this);
    stack.set_service_handler(ros_service_ToolControl, tool_control, this);
    stack.set_service_handler(ros_service_RunCycle, run_cycle, this);
    stack.set_service_handler(ros_service_JobControl, job_control, this);
    stack.set_service_handler(ros_service_ListJobs, list_jobs, this);
    stack.set_service_handler(ros_service_GetSetting, get_setting, this);
    stack.set_service_handler(ros_service_SetSetting, set_setting, this);
    stack.set_service_handler(ros_service_SaveSettings, save_settings, this);
    stack.set_service_handler(ros_service_SendGcode, send_gcode, this);
    stack.set_service_handler(ros_service_SetLifecycle, lifecycle, this);
    stack.set_service_handler(ros_service_ListResources, capabilities, this);
}

RosMotionService::Kind RosMotionService::kind(uint16_t opcode)
{
    const unsigned service = (opcode >> 8) - 1u;
    if (service == ros_service_Move) return Kind::Move;
    if (service == ros_service_Home) return Kind::Home;
    if (service == ros_service_MotionControl) return Kind::MotionControl;
    if (service == ros_service_CancelOperation) return Kind::Cancel;
    if (service == ros_service_FaultControl) return Kind::Fault;
    if (service == ros_service_MotorControl) return Kind::Motor;
    if (service == ros_service_HeaterControl) return Kind::Heater;
    if (service == ros_service_Probe) return Kind::Probe;
    if (service == ros_service_Level) return Kind::Level;
    if (service == ros_service_OutputControl) return Kind::Output;
    if (service == ros_service_Gpio) return Kind::Gpio;
    if (service == ros_service_ExtruderControl) return Kind::Extruder;
    if (service == ros_service_ToolControl) return Kind::Tool;
    if (service == ros_service_RunCycle) return Kind::Cycle;
    if (service == ros_service_JobControl) return Kind::Job;
    if (service == ros_service_SetSetting) return Kind::Setting;
    if (service == ros_service_SaveSettings) return Kind::Save;
    if (service == ros_service_SendGcode) return Kind::Gcode;
    if (service == ros_service_SetLifecycle) return Kind::Lifecycle;
    return Kind::Other;
}

int RosMotionService::axis_index(const char *id, size_t size) const
{
    if (id == nullptr || size == 0) return -1;
    if (registry_.find("axis", id, generation_).status != ResourceRegistry::Status::Ok) return -1;
    for (unsigned i = 0; i < MotionCore::max_axes; ++i)
        if (std::strcmp(id, axis_names[i]) == 0) return static_cast<int>(i);
    return -1;
}

int RosMotionService::motor_index(const char *id, size_t size) const
{
    if (id == nullptr || size == 0) return -1;
    if (registry_.find("motor", id, generation_).status != ResourceRegistry::Status::Ok) return -1;
    for (unsigned i = 0; i < MotorCore::max_motors; ++i)
        if (std::strcmp(id, motor_names[i]) == 0) return static_cast<int>(i);
    return -1;
}

bool RosMotionService::motor_control(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__MotorControl_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const auto &q = request->value;
    Pending p;
    begin(p, q.header, self->generation_, SmoothieCommand::opcode(ros_service_MotorControl, q.operation));
    const int motor = p.ok && request->valid() ? self->motor_index(q.resource_id.data, q.resource_id.size) : -1;
    p.ok = p.ok && motor >= 0;
    if (p.ok) p.hash.bytes(q.resource_id.data, q.resource_id.size);
    p.hash.scalar(q.operation);
    p.hash.scalar(q.enabled);
    p.hash.scalar(q.current_amperes);
    p.hash.scalar(q.microsteps);
    p.hash.scalar(static_cast<uint32_t>(q.options.size));
    int8_t option = -1;
    uint8_t option_value = 0;
    if (q.options.size == 1) {  // SET_OPTIONS: one boolean option; anything else leaves option at -1
        const auto &o = q.options.data[0];
        const int slot = o.name.size > 0 ? MotorCore::option_slot(o.name.data) : -1;
        const bool boolean = o.value.kind == 1, integer = o.value.kind == 2;  // SettingValue.BOOL, INTEGER
        const int64_t v = boolean ? (o.value.bool_value ? 1 : 0) : o.value.integer_value;
        if (slot >= 0 && (boolean || integer) && (v == 0 || v == 1)) {
            option = static_cast<int8_t>(slot);
            option_value = static_cast<uint8_t>(v);
        }
        p.hash.bytes(o.name.data, o.name.size);
        p.hash.scalar(v);
    }
    p.payload.motor = {static_cast<uint8_t>(motor < 0 ? 0 : motor), q.operation, q.enabled, q.current_amperes,
                       q.microsteps, static_cast<uint8_t>(q.options.size), option, option_value};
    const CommandInbox::Receipt r = submit(self->inbox_, p, self->hooks_.now_ms());
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__MotorControl_Response();
    response->bind();
    answer(response->value.receipt, r, p);
    return rcl_send_response(service, &id, &response->value) == RCL_RET_OK;
}

bool RosMotionService::heater_control(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__HeaterControl_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const auto &q = request->value;
    Pending p;
    begin(p, q.header, self->generation_, SmoothieCommand::opcode(ros_service_HeaterControl, q.operation));
    int heater = -1;
    if (p.ok && request->valid() && q.resource_id.size > 0 &&
        self->registry_.find("temperature", q.resource_id.data, self->generation_).status ==
            ResourceRegistry::Status::Ok && self->hooks_.heater_index != nullptr)
        heater = self->hooks_.heater_index(q.resource_id.data);
    p.ok = p.ok && heater >= 0;
    if (p.ok) p.hash.bytes(q.resource_id.data, q.resource_id.size);
    p.hash.scalar(q.operation);
    p.hash.scalar(q.target_celsius);
    p.hash.scalar(q.tolerance_celsius);
    p.hash.scalar(q.dwell_ms);
    p.hash.scalar(q.timeout_ms);
    p.hash.scalar(q.tune_cycles);
    p.hash.scalar(q.kp);
    p.hash.scalar(q.ki);
    p.hash.scalar(q.kd);
    p.payload.heater = {static_cast<uint8_t>(heater < 0 ? 0 : heater), q.operation, q.target_celsius,
                        q.tolerance_celsius, q.dwell_ms, q.timeout_ms, q.tune_cycles, q.kp, q.ki, q.kd};
    const CommandInbox::Receipt r = submit(self->inbox_, p, self->hooks_.now_ms());
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__HeaterControl_Response();
    response->bind();
    answer(response->value.receipt, r, p);
    return rcl_send_response(service, &id, &response->value) == RCL_RET_OK;
}

bool RosMotionService::probe(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__Probe_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const auto &q = request->value;
    Pending p;
    begin(p, q.header, self->generation_, SmoothieCommand::opcode(ros_service_Probe, ProbeCore::probe));
    p.ok = p.ok && request->valid() && q.resource_id.size > 0 &&
           self->registry_.find("probe", q.resource_id.data, self->generation_).status == ResourceRegistry::Status::Ok;
    const int axis = p.ok ? self->axis_index(q.axis_id.data, q.axis_id.size) : -1;
    p.ok = p.ok && axis >= 0 && axis <= 2;  // a probe moves X, Y or Z
    if (p.ok) {
        p.hash.bytes(q.resource_id.data, q.resource_id.size);
        p.hash.bytes(q.axis_id.data, q.axis_id.size);
    }
    p.hash.scalar(q.reverse);
    p.hash.scalar(q.speed);
    p.hash.scalar(q.max_travel);
    p.hash.scalar(q.timeout_ms);
    p.payload.probe = {ProbeCore::probe, static_cast<uint8_t>(axis < 0 ? 0 : axis), q.reverse, q.speed, q.max_travel,
                       q.timeout_ms};
    const CommandInbox::Receipt r = submit(self->inbox_, p, self->hooks_.now_ms());
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__Probe_Response();
    response->bind();
    answer(response->value.receipt, r, p);
    return rcl_send_response(service, &id, &response->value) == RCL_RET_OK;
}

bool RosMotionService::level(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__Level_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const auto &q = request->value;
    Pending p;
    // MEASURE=1, APPLY=2, CALIBRATE=3 map to ProbeCore's level operations.
    const uint8_t operation = q.operation >= 1 && q.operation <= 3 ? static_cast<uint8_t>(q.operation + 1) : 0;
    begin(p, q.header, self->generation_, SmoothieCommand::opcode(ros_service_Level, operation));
    p.ok = p.ok && request->valid() && q.resource_id.size > 0 && operation != 0 &&
           self->registry_.find("probe", q.resource_id.data, self->generation_).status == ResourceRegistry::Status::Ok;
    p.ok = p.ok && q.options.size == 0;  // no strategy parameter is on the allowlist yet
    if (p.ok) p.hash.bytes(q.resource_id.data, q.resource_id.size);
    p.hash.scalar(q.operation);
    p.hash.scalar(q.timeout_ms);
    p.hash.scalar(static_cast<uint32_t>(q.options.size));
    p.payload.probe = {operation, 0, false, 0.0, 0.0, q.timeout_ms};
    const CommandInbox::Receipt r = submit(self->inbox_, p, self->hooks_.now_ms());
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__Level_Response();
    response->bind();
    answer(response->value.receipt, r, p);
    return rcl_send_response(service, &id, &response->value) == RCL_RET_OK;
}

bool RosMotionService::move(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__Move_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const auto &q = request->value;
    Pending p;
    begin(p, q.header, self->generation_, SmoothieCommand::opcode(ros_service_Move, 0));
    p.ok = p.ok && request->valid() && q.coordinate_frame.data != nullptr &&
           std::strcmp(q.coordinate_frame.data, "machine") == 0 && q.targets.size >= 1 &&
           q.targets.size <= MotionCore::max_axes;
    MotionCore::MoveRequest &m = p.payload.move;
    if (p.ok) {
        p.hash.bytes(q.coordinate_frame.data, q.coordinate_frame.size);
        m.count = static_cast<uint8_t>(q.targets.size);
        for (size_t i = 0; i < q.targets.size; ++i) {
            const auto &t = q.targets.data[i];
            const int axis = self->axis_index(t.resource_id.data, t.resource_id.size);
            if (axis < 0) p.ok = false;
            m.targets[i] = {static_cast<uint8_t>(axis < 0 ? 0 : axis), t.position};
            p.hash.bytes(t.resource_id.data, t.resource_id.size);
            p.hash.scalar(t.position);
        }
        m.linear_speed = q.linear_speed;
        m.angular_speed = q.angular_speed;
        m.max_duration_ms = q.max_duration_ms;
        m.arc_direction = q.arc_direction;
        m.center_x = q.arc_center_x;
        m.center_y = q.arc_center_y;
    }
    p.hash.scalar(q.linear_speed);
    p.hash.scalar(q.angular_speed);
    p.hash.scalar(q.max_duration_ms);
    p.hash.scalar(q.arc_direction);
    p.hash.scalar(q.arc_center_x);
    p.hash.scalar(q.arc_center_y);
    const CommandInbox::Receipt r = submit(self->inbox_, p, self->hooks_.now_ms());
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__Move_Response();
    response->bind();
    answer(response->value.receipt, r, p);
    return rcl_send_response(service, &id, &response->value) == RCL_RET_OK;
}

bool RosMotionService::home(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__Home_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const auto &q = request->value;
    Pending p;
    begin(p, q.header, self->generation_, SmoothieCommand::opcode(ros_service_Home, 0));
    p.ok = p.ok && request->valid() && q.axis_ids.size <= MotionCore::max_axes;
    uint8_t mask = 0;
    if (p.ok) {
        for (size_t i = 0; i < q.axis_ids.size; ++i) {
            const int axis = self->axis_index(q.axis_ids.data[i].data, q.axis_ids.data[i].size);
            if (axis < 0 || (mask & (1u << axis))) p.ok = false;
            else mask |= static_cast<uint8_t>(1u << axis);
            p.hash.bytes(q.axis_ids.data[i].data, q.axis_ids.data[i].size);
        }
        // No axis listed: every configured axis, as G28 does.
        if (q.axis_ids.size == 0)
            for (unsigned i = 0; i < MotionCore::max_axes; ++i)
                if (self->axis_index(axis_names[i], 1) >= 0) mask |= static_cast<uint8_t>(1u << i);
    }
    p.hash.scalar(q.max_duration_ms);
    p.payload.home_mask = mask;
    const CommandInbox::Receipt r = submit(self->inbox_, p, self->hooks_.now_ms());
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__Home_Response();
    response->bind();
    answer(response->value.receipt, r, p);
    return rcl_send_response(service, &id, &response->value) == RCL_RET_OK;
}

bool RosMotionService::motion_control(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__MotionControl_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const auto &q = request->value;
    Pending p;
    begin(p, q.header, self->generation_, SmoothieCommand::opcode(ros_service_MotionControl, q.operation));
    const bool halt = q.operation == fault_halt;
    const bool settings = q.operation == set_feed_override || q.operation == set_position;
    p.ok = p.ok && request->valid() && q.operation >= hold && q.operation <= set_position &&
           (halt || settings || same_boot(q.operation_id, self->boot_id_));
    p.e.priority = !settings;
    p.hash.scalar(q.operation);
    p.hash.bytes(q.operation_id.boot_id, sizeof q.operation_id.boot_id);
    p.hash.scalar(q.operation_id.sequence);
    p.payload.control.operation = q.operation;
    p.payload.control.op_id = q.operation_id.sequence;
    if (q.operation == set_feed_override) {
        p.payload.control.value = q.feed_override_percent;
        p.hash.scalar(q.feed_override_percent);
    } else if (q.operation == set_position) {
        MotionCore::PositionRequest &m = p.payload.position;
        m.count = static_cast<uint8_t>(q.targets.size);
        p.ok = p.ok && q.targets.size >= 1 && q.targets.size <= MotionCore::max_axes;
        for (size_t i = 0; p.ok && i < q.targets.size; ++i) {
            const auto &t = q.targets.data[i];
            const int axis = self->axis_index(t.resource_id.data, t.resource_id.size);
            if (axis < 0) p.ok = false;
            m.targets[i] = {static_cast<uint8_t>(axis < 0 ? 0 : axis), t.position};
            p.hash.bytes(t.resource_id.data, t.resource_id.size);
            p.hash.scalar(t.position);
        }
    }
    // A software fault halt never waits for the queue or for ownership; it is
    // still recorded through the inbox when the caller owns the machine.
    if (halt && p.ok) self->hooks_.fault_halt();
    const CommandInbox::Receipt r = submit(self->inbox_, p, self->hooks_.now_ms());
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__MotionControl_Response();
    response->bind();
    answer(response->value.receipt, r, p);
    return rcl_send_response(service, &id, &response->value) == RCL_RET_OK;
}

bool RosMotionService::cancel(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__CancelOperation_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const auto &q = request->value;
    Pending p;
    begin(p, q.header, self->generation_, SmoothieCommand::opcode(ros_service_CancelOperation, 0));
    p.ok = p.ok && request->valid() && same_boot(q.operation, self->boot_id_);
    p.e.priority = true;
    p.hash.bytes(q.operation.boot_id, sizeof q.operation.boot_id);
    p.hash.scalar(q.operation.sequence);
    p.payload.control.op_id = q.operation.sequence;
    const CommandInbox::Receipt r = submit(self->inbox_, p, self->hooks_.now_ms());
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__CancelOperation_Response();
    response->bind();
    answer(response->value.receipt, r, p);
    return rcl_send_response(service, &id, &response->value) == RCL_RET_OK;
}

bool RosMotionService::fault_control(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__FaultControl_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const auto &q = request->value;
    Pending p;
    begin(p, q.header, self->generation_, SmoothieCommand::opcode(ros_service_FaultControl, q.operation));
    p.ok = p.ok && request->valid() && q.operation == fault_clear;
    p.e.priority = true;
    p.hash.scalar(q.operation);
    p.hash.scalar(q.fault_id);
    p.payload.control.operation = q.operation;
    p.payload.control.fault_id = q.fault_id;
    const CommandInbox::Receipt r = submit(self->inbox_, p, self->hooks_.now_ms());
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__FaultControl_Response();
    response->bind();
    answer(response->value.receipt, r, p);
    return rcl_send_response(service, &id, &response->value) == RCL_RET_OK;
}

bool RosMotionService::get_operation(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__GetOperation_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const smoothie_interfaces__msg__OperationId op_id = request->value.operation;
    MotionCore::Op op{};
    Status status = Status::Invalid;
    if (op_id.sequence != 0 && !SmoothieCommand::same_id(op_id.boot_id, self->boot_id_)) status = Status::BootChanged;
    else if (same_boot(op_id, self->boot_id_))
        status = self->hooks_.find_operation(op_id.sequence, op) ? Status::Ok : Status::HistoryExpired;
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__GetOperation_Response();
    response->bind();
    auto &r = response->value;
    r.result.status = static_cast<uint16_t>(status);
    if (status == Status::Ok) self->fill_status(op, r.status);
    return rcl_send_response(service, &id, &r) == RCL_RET_OK;
}
bool RosMotionService::output_control(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__OutputControl_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const auto &q = request->value;
    Pending p;
    begin(p, q.header, self->generation_, SmoothieCommand::opcode(ros_service_OutputControl, q.operation));
    int output = -1;
    if (p.ok && request->valid() && q.resource_id.size > 0 &&
        self->registry_.find("output", q.resource_id.data, self->generation_).status == ResourceRegistry::Status::Ok &&
        self->hooks_.output_index != nullptr)
        output = self->hooks_.output_index(q.resource_id.data);
    p.ok = p.ok && output >= 0;
    if (p.ok) p.hash.bytes(q.resource_id.data, q.resource_id.size);
    p.hash.scalar(q.operation);
    p.hash.scalar(q.digital_value);
    p.hash.scalar(q.power);
    p.payload.output = {q.operation, static_cast<uint8_t>(output < 0 ? 0 : output), q.digital_value, q.power};
    const CommandInbox::Receipt r = submit(self->inbox_, p, self->hooks_.now_ms());
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__OutputControl_Response();
    response->bind();
    answer(response->value.receipt, r, p);
    return rcl_send_response(service, &id, &response->value) == RCL_RET_OK;
}

// gpio: an allowlisted digital output switch ([micro-ros] gpio). WRITE is
// queued like SET_DIGITAL; READ answers at once from the pin register, with
// the value in receipt.detail ("value=0" or "value=1"), and takes no lease.
bool RosMotionService::gpio(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__Gpio_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const auto &q = request->value;
    const uint8_t operation = q.operation == smoothie_interfaces__srv__Gpio_Request__WRITE ? OutputCore::set_digital : 0;
    Pending p;
    begin(p, q.header, self->generation_, SmoothieCommand::opcode(ros_service_Gpio, operation));
    int pin = -1;
    if (p.ok && request->valid() && q.resource_id.size > 0 && self->hooks_.gpio_index != nullptr)
        pin = self->hooks_.gpio_index(q.resource_id.data);
    CommandInbox::Receipt r{SmoothieCommand::Ingress::Rejected, Status::NotConfigured, CommandInbox::no_slot};
    bool value = false;
    const bool read = q.operation == smoothie_interfaces__srv__Gpio_Request__READ;
    if (!p.ok || !request->valid()) r.status = Status::Invalid;
    else if (p.stale) r.status = Status::StaleGeneration;
    else if (pin < 0) r.status = Status::NotConfigured;
    else if (read) {
        value = self->hooks_.gpio_read(pin);
        r = {SmoothieCommand::Ingress::Queued, Status::Ok, CommandInbox::no_slot};
    } else if (operation == 0) r.status = Status::Invalid;
    else {
        p.hash.bytes(q.resource_id.data, q.resource_id.size);
        p.hash.scalar(q.operation);
        p.hash.scalar(q.value);
        p.payload.output = {OutputCore::set_digital, static_cast<uint8_t>(pin), q.value, 0.0};
        r = submit(self->inbox_, p, self->hooks_.now_ms());
    }
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__Gpio_Response();
    response->bind();
    answer(response->value.receipt, r, p);
    if (read && r.status == Status::Ok) set_text(response->value.receipt.detail, value ? "value=1" : "value=0");
    return rcl_send_response(service, &id, &response->value) == RCL_RET_OK;
}

namespace {
// Copies allowlisted NamedValue options (REAL or INTEGER) into a ToolCore
// request; an unknown, repeated or non-numeric option rejects the request.
template <typename Seq>
bool tool_options(const Seq &options, ToolCore::Service service, ToolCore::Request &r, SmoothieCommand::PayloadHash &hash)
{
    for (size_t i = 0; i < options.size; ++i) {
        const auto &o = options.data[i];
        const int slot = o.name.size > 0 ? ToolCore::option_slot(service, o.name.data) : -1;
        if (slot < 0 || (r.have & (1u << slot)) != 0) return false;
        double v = 0.0;
        if (o.value.kind == 3) v = o.value.real_value;       // SettingValue.REAL
        else if (o.value.kind == 2) v = static_cast<double>(o.value.integer_value);  // INTEGER
        else return false;
        r.values[slot] = static_cast<float>(v);
        r.have = static_cast<uint8_t>(r.have | (1u << slot));
        hash.bytes(o.name.data, o.name.size);
        hash.scalar(v);
    }
    return true;
}
}  // namespace

// extruders/control: SET_FACTOR (flow_percent, filament_diameter_mm),
// RETRACT and UNRETRACT (tracked operations, firmware retract G10/G11).
bool RosMotionService::extruder_control(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__ExtruderControl_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const auto &q = request->value;
    Pending p;
    begin(p, q.header, self->generation_, SmoothieCommand::opcode(ros_service_ExtruderControl, q.operation));
    int index = -1;
    if (p.ok && request->valid() && q.resource_id.size > 0 &&
        self->registry_.find("extruder", q.resource_id.data, self->generation_).status == ResourceRegistry::Status::Ok &&
        self->hooks_.extruder_index != nullptr)
        index = self->hooks_.extruder_index(q.resource_id.data);
    p.ok = p.ok && index >= 0;
    if (p.ok) p.hash.bytes(q.resource_id.data, q.resource_id.size);
    p.hash.scalar(q.operation);
    ToolCore::Request &t = p.payload.tool;
    t = {ToolCore::Service::Extruder, ToolCore::Target::Extruder, static_cast<uint8_t>(index < 0 ? 0 : index), q.operation,
         0.0F, 0, {}, 0};
    p.ok = p.ok && tool_options(q.options, ToolCore::Service::Extruder, t, p.hash);
    const CommandInbox::Receipt r = submit(self->inbox_, p, self->hooks_.now_ms());
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__ExtruderControl_Response();
    response->bind();
    answer(response->value.receipt, r, p);
    return rcl_send_response(service, &id, &response->value) == RCL_RET_OK;
}

// tools/control: SELECT an extruder (logical T<n>), SET_POWER on the laser
// (the M221 scale of the synchronised power). Lathe and ELS are reported but
// not controlled; laser ARM/DISARM and manual fire are not offered.
bool RosMotionService::tool_control(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__ToolControl_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const auto &q = request->value;
    Pending p;
    begin(p, q.header, self->generation_, SmoothieCommand::opcode(ros_service_ToolControl, q.operation));
    ToolCore::Target target = ToolCore::Target::Extruder;
    int index = -1;
    if (p.ok && request->valid() && q.resource_id.size > 0) {
        const char *rid = q.resource_id.data;
        if (self->registry_.find("extruder", rid, self->generation_).status == ResourceRegistry::Status::Ok &&
            self->hooks_.extruder_index != nullptr) {
            index = self->hooks_.extruder_index(rid);
        } else if (self->registry_.find("tool", rid, self->generation_).status == ResourceRegistry::Status::Ok) {
            index = 0;
            target = std::strcmp(rid, "laser") == 0   ? ToolCore::Target::Laser
                     : std::strcmp(rid, "lathe") == 0 ? ToolCore::Target::Lathe
                                                      : ToolCore::Target::Els;
        }
    }
    p.ok = p.ok && index >= 0 && q.options.size == 0;  // no tool option is on the allowlist
    if (p.ok) p.hash.bytes(q.resource_id.data, q.resource_id.size);
    p.hash.scalar(q.operation);
    p.hash.scalar(q.power);
    p.hash.scalar(q.speed);
    p.hash.scalar(static_cast<uint32_t>(q.options.size));
    p.payload.tool = {ToolCore::Service::Tool, target, static_cast<uint8_t>(index < 0 ? 0 : index), q.operation,
                      static_cast<float>(q.power), 0, {}, 0};
    const CommandInbox::Receipt r = submit(self->inbox_, p, self->hooks_.now_ms());
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__ToolControl_Response();
    response->bind();
    answer(response->value.receipt, r, p);
    return rcl_send_response(service, &id, &response->value) == RCL_RET_OK;
}

// cycles/run: one drilling cycle (G81/G82/G83 then G80) as a tracked
// operation; options x, y, z, r, f (mm/s), q (peck), p (dwell, s).
bool RosMotionService::run_cycle(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__RunCycle_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const auto &q = request->value;
    Pending p;
    begin(p, q.header, self->generation_, SmoothieCommand::opcode(ros_service_RunCycle, 1));
    p.ok = p.ok && request->valid() && q.resource_id.size > 0 &&
           self->registry_.find("cycle", q.resource_id.data, self->generation_).status == ResourceRegistry::Status::Ok &&
           std::strcmp(q.resource_id.data, "drilling") == 0;
    if (p.ok) p.hash.bytes(q.resource_id.data, q.resource_id.size);
    p.hash.scalar(q.timeout_ms);
    ToolCore::Request &t = p.payload.tool;
    t = {ToolCore::Service::Cycle, ToolCore::Target::Drilling, 0, 1, 0.0F, 0, {}, q.timeout_ms};
    p.ok = p.ok && tool_options(q.options, ToolCore::Service::Cycle, t, p.hash);
    const CommandInbox::Receipt r = submit(self->inbox_, p, self->hooks_.now_ms());
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__RunCycle_Response();
    response->bind();
    answer(response->value.receipt, r, p);
    return rcl_send_response(service, &id, &response->value) == RCL_RET_OK;
}
// jobs/control: RUN an approved SD-root file through Player; HOLD, RESUME and
// CANCEL name the job's operation. Path rules are checked again on the
// command thread against the fresh inventory.
bool RosMotionService::job_control(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__JobControl_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const auto &q = request->value;
    Pending p;
    begin(p, q.header, self->generation_, SmoothieCommand::opcode(ros_service_JobControl, q.operation));
    JobCore::Request &j = p.payload.job;
    j = JobCore::Request{};
    j.operation = q.operation;
    j.timeout_ms = q.timeout_ms;
    p.ok = p.ok && request->valid() && q.operation >= JobCore::run && q.operation <= JobCore::cancel;
    if (q.operation == JobCore::run) {
        p.ok = p.ok && q.path.size <= JobCore::max_path && JobCore::path_valid(q.path.data);
        if (p.ok) std::memcpy(j.path, q.path.data, q.path.size);
        p.hash.bytes(q.path.data, q.path.size);
    } else {
        p.ok = p.ok && same_boot(q.operation_id, self->boot_id_);
        j.op_id = q.operation_id.sequence;
        p.hash.scalar(q.operation_id.sequence);
    }
    p.hash.scalar(q.operation);
    p.hash.scalar(q.timeout_ms);
    const CommandInbox::Receipt r = submit(self->inbox_, p, self->hooks_.now_ms());
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__JobControl_Response();
    response->bind();
    answer(response->value.receipt, r, p);
    return rcl_send_response(service, &id, &response->value) == RCL_RET_OK;
}

// jobs/list: 8 paths per page; a request generation other than 0 must match.
bool RosMotionService::list_jobs(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__ListJobs_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const uint32_t expected = request->value.generation;
    const uint16_t cursor = request->value.cursor;
    using Paths = char[8][JobCore::max_path + 1];
    struct Work {
        Paths paths;
    };
    Paths &paths = RosScratch::take<Work>().paths;  // ROS task only
    uint16_t count = 0, total = 0;
    uint32_t generation = 0;
    Status status = Status::NotReady;
    if (self->hooks_.job_page != nullptr && self->hooks_.job_page(cursor, paths, count, total, generation)) {
        status = expected != 0 && expected != generation ? Status::StaleGeneration
                 : cursor > total                         ? Status::Invalid
                                                          : Status::Ok;
    }
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__ListJobs_Response();
    response->bind();
    auto &r = response->value;
    r.result.status = static_cast<uint16_t>(status);
    r.generation = generation;
    r.total = total;
    if (status == Status::Ok) {
        for (uint16_t k = 0; k < count && k < r.paths.capacity; ++k) set_text(r.paths.data[k], paths[k]);
        r.paths.size = count < r.paths.capacity ? count : r.paths.capacity;
        r.next_cursor = static_cast<uint16_t>(cursor + r.paths.size);
        r.more = r.next_cursor < total;
    }
    return rcl_send_response(service, &id, &r) == RCL_RET_OK;
}

namespace {
template <typename Value>
void put_value(Value &out, const SettingsRepo::Value &v)
{
    out.kind = v.kind;
    if (v.kind == SettingsRepo::kind_integer) out.integer_value = static_cast<int64_t>(v.number);
    else out.real_value = v.number;
}

template <typename Value>
bool take_value(const Value &in, SettingsRepo::Value &v)
{
    v.kind = in.kind;
    if (in.kind == SettingsRepo::kind_integer) v.number = static_cast<double>(in.integer_value);
    else if (in.kind == SettingsRepo::kind_real) v.number = in.real_value;
    else return false;  // no BOOL or TEXT setting is on the allowlist
    return true;
}
}  // namespace

// config/get: effective (runtime) or persisted (config.ini) value of an
// allowlisted setting, with its limits.
bool RosMotionService::get_setting(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__GetSetting_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    char name[33] = {};
    const auto &q = request->value;
    if (q.name.size < sizeof name) std::memcpy(name, q.name.data, q.name.size);
    const uint8_t view = q.view;
    const uint32_t expected = q.expected_generation;
    SettingsRepo::GetResult g{};
    const Status status = self->hooks_.setting_get != nullptr ? self->hooks_.setting_get(name, view, expected, g)
                                                              : Status::NotReady;
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__GetSetting_Response();
    response->bind();
    auto &r = response->value;
    r.result.status = static_cast<uint16_t>(status);
    r.generation = g.generation;
    const int index = SettingsRepo::find(name);
    if (index >= 0) {
        const SettingsRepo::Meta &m = SettingsRepo::meta(static_cast<unsigned>(index));
        r.writable = true;
        r.restart_required = !m.live;
        r.persistence_supported = g.persistence_supported;
        static const char *const limit_names[] = {"min", "max", "default"};
        const double limit_values[] = {m.min, m.max, m.def};
        for (unsigned k = 0; k < 3 && k < r.limits.capacity; ++k) {
            set_text(r.limits.data[k].name, limit_names[k]);
            put_value(r.limits.data[k].value, SettingsRepo::Value{m.kind, limit_values[k]});
            r.limits.size = k + 1;
        }
    }
    if (status == Status::Ok) {
        put_value(r.value, g.value);
        set_text(r.source, g.source);
    }
    return rcl_send_response(service, &id, &r) == RCL_RET_OK;
}

// config/set: TRANSIENT applies a live setting through its legacy G-code;
// STAGE_FOR_SAVE keeps the value for config/save.
bool RosMotionService::set_setting(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__SetSetting_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const auto &q = request->value;
    Pending p;
    begin(p, q.header, self->generation_, SmoothieCommand::opcode(ros_service_SetSetting, q.mode));
    const int index = request->valid() ? SettingsRepo::find(q.name.data) : -1;
    auto &s = p.payload.setting;
    s = {};
    s.mode = q.mode;
    s.index = static_cast<uint8_t>(index < 0 ? 0 : index);
    s.expected = q.expected_generation;
    p.ok = p.ok && index >= 0 && take_value(q.value, s.value);
    p.hash.bytes(q.name.data, q.name.size);
    p.hash.scalar(q.value.kind);
    p.hash.scalar(q.value.integer_value);
    p.hash.scalar(q.value.real_value);
    p.hash.scalar(q.expected_generation);
    p.hash.scalar(q.mode);
    const CommandInbox::Receipt r = submit(self->inbox_, p, self->hooks_.now_ms());
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__SetSetting_Response();
    response->bind();
    answer(response->value.receipt, r, p);
    return rcl_send_response(service, &id, &response->value) == RCL_RET_OK;
}

// config/save: writes the named (or all staged) settings to config.ini.
bool RosMotionService::save_settings(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__SaveSettings_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const auto &q = request->value;
    Pending p;
    begin(p, q.header, self->generation_, SmoothieCommand::opcode(ros_service_SaveSettings, q.mode));
    auto &s = p.payload.setting;
    s = {};
    s.mode = q.mode;
    s.expected = q.expected_generation;
    p.ok = p.ok && request->valid() && q.setting_ids.size <= SettingsRepo::max_save;
    for (size_t k = 0; p.ok && k < q.setting_ids.size; ++k) {
        const int index = SettingsRepo::find(q.setting_ids.data[k].data);
        p.ok = index >= 0;
        s.ids[k] = static_cast<uint8_t>(index < 0 ? 0 : index);
        p.hash.bytes(q.setting_ids.data[k].data, q.setting_ids.data[k].size);
    }
    if (p.ok) s.count = static_cast<uint8_t>(q.setting_ids.size);
    p.hash.scalar(q.expected_generation);
    p.hash.scalar(q.mode);
    p.hash.scalar(static_cast<uint32_t>(q.setting_ids.size));
    const CommandInbox::Receipt r = submit(self->inbox_, p, self->hooks_.now_ms());
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__SaveSettings_Response();
    response->bind();
    answer(response->value.receipt, r, p);
    return rcl_send_response(service, &id, &response->value) == RCL_RET_OK;
}
// gcode/send (T14, opt-in): one printable line of at most 120 bytes; the
// allowlist is applied on the command thread.
bool RosMotionService::send_gcode(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__SendGcode_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const auto &q = request->value;
    Pending p;
    begin(p, q.header, self->generation_, SmoothieCommand::opcode(ros_service_SendGcode, 0));
    auto &g = p.payload.gcode;
    g = {};
    p.ok = p.ok && request->valid() && q.line.data != nullptr && GcodeCore::well_formed(q.line.data, q.line.size);
    if (p.ok) {
        std::memcpy(g.line, q.line.data, q.line.size);
        g.size = static_cast<uint8_t>(q.line.size);
        p.hash.bytes(q.line.data, q.line.size);
    }
    p.hash.scalar(static_cast<uint32_t>(q.line.size));
    const CommandInbox::Receipt r = submit(self->inbox_, p, self->hooks_.now_ms());
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__SendGcode_Response();
    response->bind();
    answer(response->value.receipt, r, p);
    return rcl_send_response(service, &id, &response->value) == RCL_RET_OK;
}
void RosMotionService::fill_status(const MotionCore::Op &op, smoothie_interfaces__msg__OperationStatus &s) const
{
    std::memcpy(s.operation.boot_id, boot_id_, sizeof s.operation.boot_id);
    s.operation.sequence = op.id;
    set_text(s.family, op.family == MotionCore::Family::Home             ? "motion/home"
                       : op.family == MotionCore::Family::HeaterWait     ? "heaters/wait"
                       : op.family == MotionCore::Family::HeaterAutotune ? "heaters/autotune"
                       : op.family == MotionCore::Family::Probe          ? "probe/run"
                       : op.family == MotionCore::Family::Level          ? "bed_level/run"
                       : op.family == MotionCore::Family::Extruder       ? "extruders/control"
                       : op.family == MotionCore::Family::Cycle          ? "cycles/run"
                       : op.family == MotionCore::Family::Job            ? "jobs/control"
                       : op.family == MotionCore::Family::Gcode          ? "gcode/send"
                                                                         : "motion/move");
    s.state = wire_state(op.state);
    s.progress_known = false;
    s.result.status = static_cast<uint16_t>(op.result);
    s.started_monotonic_ms = op.started_ms;
    s.ended_monotonic_ms = op.ended_ms;
    // gcode/send: handled, never a claim that its motion has executed.
    s.completed_fence = op.state == State::Succeeded && op.family != MotionCore::Family::Gcode ? op.id : 0;
    GcodeCore::Output out;
    if (op.family == MotionCore::Family::Gcode && hooks_.gcode_output != nullptr &&
        hooks_.gcode_output(op.id, out)) {
        set_text(s.output_tail, out.tail);
        s.output_truncated = out.truncated;
        s.details.size = 1;
        set_text(s.details.data[0].name, "output_bytes");
        s.details.data[0].value.kind = 2;  // SettingValue.INTEGER
        s.details.data[0].value.integer_value = out.bytes;
    }
    s.position_known = op.position_known;
    if (op.family == MotionCore::Family::Probe || op.family == MotionCore::Family::Level) {
        static const char *const details[] = {"", "contact", "no contact", "halted (limit or fault)", "cancelled",
                                              "timeout", "probe already triggered", "retract failed",
                                              "strategy failed"};
        if (op.detail < sizeof details / sizeof details[0]) set_text(s.result.detail, details[op.detail]);
        if (op.family == MotionCore::Family::Probe && op.detail != ProbeCore::detail_none &&
            op.detail != ProbeCore::detail_triggered) {
            // Distance moved before contact (or travel used), recorded before any retract.
            s.details.size = 1;
            auto &v = s.details.data[0];
            set_text(v.name, "travel_mm");
            v.value.kind = 3;  // SettingValue.REAL
            v.value.real_value = op.value;
        }
    }
}

// SetLifecycle (T16): DEACTIVATE cancels every live ROS operation, disarms
// the laser and refuses actuator requests until ACTIVATE or a new lease.
bool RosMotionService::lifecycle(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__SetLifecycle_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const auto &q = request->value;
    Pending p;
    begin(p, q.header, self->generation_, SmoothieCommand::opcode(ros_service_SetLifecycle, q.operation));
    p.ok = p.ok && request->valid() && (q.operation == activate || q.operation == deactivate);
    p.e.priority = q.operation == deactivate;  // reduces hazard like a cancel
    p.hash.scalar(q.operation);
    p.payload.control.operation = q.operation;
    const CommandInbox::Receipt r = submit(self->inbox_, p, self->hooks_.now_ms());
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__SetLifecycle_Response();
    response->bind();
    answer(response->value.receipt, r, p);
    return rcl_send_response(service, &id, &response->value) == RCL_RET_OK;
}

// capabilities (T16): read-only registry pages, four descriptors each.
bool RosMotionService::capabilities(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosMotionService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__ListResources_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const uint32_t generation = request->value.generation;
    const uint16_t cursor = request->value.cursor;
    char family[33] = {};
    const bool valid = request->valid() && request->value.family.size < sizeof family;
    if (valid) std::memcpy(family, request->value.family.data, request->value.family.size);
    ResourceRegistry::Page &page = RosScratch::take<ResourceRegistry::Page>();  // ROS task only; too large for its stack
    page = self->registry_.page(generation, cursor, family[0] != '\0' ? family : nullptr);
    Status status = !valid                                                      ? Status::Invalid
                    : page.status == ResourceRegistry::Status::Ok              ? Status::Ok
                    : page.status == ResourceRegistry::Status::StaleGeneration ? Status::StaleGeneration
                    : page.status == ResourceRegistry::Status::NotReady        ? Status::NotReady
                                                                               : Status::Invalid;
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__ListResources_Response();
    response->bind();
    auto &r = response->value;
    r.result.status = static_cast<uint16_t>(status);
    if (status == Status::Ok) {
        r.generation = page.generation;
        r.total = page.total;
        r.next_cursor = page.next_cursor;
        r.more = page.more;
        r.resources.size = page.count;
        for (uint16_t i = 0; i < page.count; ++i) {
            const ResourceRegistry::Record &rec = page.records[i];
            auto &d = r.resources.data[i];
            set_text(d.id, rec.id);
            set_text(d.family, rec.family);
            set_text(d.parent, rec.parent);
            d.availability = smoothie_interfaces__msg__ResourceDescriptor__READY;
            set_text(d.config_provenance, "config.ini");
            d.handle_generation = page.generation;
        }
    }
    return rcl_send_response(service, &id, &r) == RCL_RET_OK;
}

#endif
