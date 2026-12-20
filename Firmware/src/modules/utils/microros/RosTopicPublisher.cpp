#include "RosTopicPublisher.h"
#include "RosScratch.h"

#ifdef SMOOTHIE_MICROROS
#include <cstring>
#include <new>

// Generated in the build folder (Rakefile): typed storage, publisher indexes,
// rates and page sizes.
#include "RosServiceReplies.inc"

namespace {
const char *const motor_names[MotorCore::max_motors] = {"alpha", "beta", "gamma", "delta", "epsilon", "zeta"};

int motor_key(const char *id)
{
    for (unsigned i = 0; i < MotorCore::max_motors; ++i)
        if (std::strcmp(id, motor_names[i]) == 0) return static_cast<int>(i);
    return -1;
}

void set_text(rosidl_runtime_c__String &field, const char *text)
{
    if (field.capacity == 0) return;  // unbound field: nothing to write
    size_t n = text != nullptr ? std::strlen(text) : 0;
    if (n + 1 > field.capacity) n = field.capacity - 1;
    if (n > 0) std::memcpy(field.data, text, n);
    field.data[n] = '\0';
    field.size = n;
}

const char *const axis_names[StateCore::max_axes] = {"x", "y", "z", "a", "b", "c"};

// Decimal text of v into out (at least 21 bytes); no printf on the ROS task.
const char *decimal(uint64_t v, char *out)
{
    char digits[21];
    unsigned n = 0;
    do {
        digits[n++] = static_cast<char>('0' + v % 10);
        v /= 10;
    } while (v != 0);
    for (unsigned i = 0; i < n; ++i) out[i] = digits[n - 1 - i];
    out[n] = '\0';
    return out;
}

void stamp(smoothie_interfaces__msg__SampleStamp &s, uint64_t sequence, uint64_t sample_ms)
{
    s.monotonic_ms = sample_ms;
    s.snapshot_sequence = sequence;
    // The locked middleware profile has no epoch sync (rmw_uros_epoch_* are
    // not built): ROS time stays zero and unsynchronized; order by monotonic_ms.
    s.time_synchronized = false;
}
}  // namespace

RosTopicPublisher::RosTopicPublisher(const ResourceRegistry &registry, uint32_t registry_generation,
                                     const Hooks &hooks)
    : registry_(registry), generation_(registry_generation), hooks_(hooks) {}

void RosTopicPublisher::install(RosBoardStack &stack) { stack.set_topic_handler(run, this); }

void RosTopicPublisher::run(void *self, RosBoardStack &stack, unsigned char *buffer, uint64_t now_ms)
{
    auto *p = static_cast<RosTopicPublisher *>(self);
    size_t topic = ros_publisher_motors_state;
    if (p->hooks_.motors != nullptr && p->schedule_.due(topic, ros_publisher_rate_hz[topic], now_ms))
        p->motors(stack, buffer, now_ms);
    topic = ros_publisher_temperatures_state;
    if (p->hooks_.temperatures != nullptr && p->hooks_.temperature_index != nullptr &&
        p->schedule_.due(topic, ros_publisher_rate_hz[topic], now_ms))
        p->temperatures(stack, buffer, now_ms);
    topic = ros_publisher_inputs_state;
    if (p->hooks_.inputs != nullptr && p->hooks_.input_index != nullptr &&
        p->schedule_.due(topic, ros_publisher_rate_hz[topic], now_ms))
        p->inputs(stack, buffer, now_ms);
    topic = ros_publisher_outputs_state;
    if (p->hooks_.outputs != nullptr && p->hooks_.output_index != nullptr &&
        p->schedule_.due(topic, ros_publisher_rate_hz[topic], now_ms))
        p->outputs(stack, buffer, now_ms);
    topic = ros_publisher_voltage_state;
    if (p->hooks_.voltages != nullptr && p->hooks_.voltage_index != nullptr &&
        p->schedule_.due(topic, ros_publisher_rate_hz[topic], now_ms))
        p->voltages(stack, buffer, now_ms);
    topic = ros_publisher_tools_state;
    if (p->hooks_.tools != nullptr && p->hooks_.tool_index != nullptr &&
        p->schedule_.due(topic, ros_publisher_rate_hz[topic], now_ms))
        p->tools(stack, buffer, now_ms);
    topic = ros_publisher_jobs_state;
    if (p->hooks_.job != nullptr && p->schedule_.due(topic, ros_publisher_rate_hz[topic], now_ms))
        p->job(stack, buffer, now_ms);
    if (p->hooks_.state == nullptr) return;
    p->state_sampled_ = p->hooks_.state(p->state_);
    topic = ros_publisher_state;
    const StateCore::Snapshot &s = p->state_;
    const bool changed = s.machine != p->published_machine_ || s.session != p->published_session_ ||
                         s.owner != p->published_owner_ || s.active_op != p->published_op_;
    if (p->state_sampled_ && (p->schedule_.due(topic, ros_publisher_rate_hz[topic], now_ms) || changed))
        p->state(stack, buffer, now_ms);  // 1 Hz and on change
    topic = ros_publisher_motion_state;
    if (p->state_sampled_ && p->schedule_.due(topic, ros_publisher_rate_hz[topic], now_ms))
        p->motion(stack, buffer, now_ms);
    topic = ros_publisher_joint_states;
    if (p->state_sampled_ && p->schedule_.due(topic, ros_publisher_rate_hz[topic], now_ms))
        p->joints(stack, buffer, now_ms);
    topic = ros_publisher_joint_quality;
    if (p->state_sampled_ && p->schedule_.due(topic, ros_publisher_rate_hz[topic], now_ms))
        p->quality(stack, buffer, now_ms);
    if (p->hooks_.operations != nullptr && p->hooks_.operation_status != nullptr) p->events(stack, buffer);
    topic = ros_publisher_diagnostics;
    if (p->hooks_.health != nullptr && p->schedule_.due(topic, ros_publisher_rate_hz[topic], now_ms))
        p->diagnostics(stack, buffer);
}

void RosTopicPublisher::motors(RosBoardStack &stack, unsigned char *buffer, uint64_t now_ms)
{
    const size_t topic = ros_publisher_motors_state;
    struct Row {
        const char *id;
        const char *parent;
        TopicCore::MotorRow row;
    };
    struct Work {
        TopicCore::MotorSnapshot sample;
        Row rows[MotorCore::max_motors];
    };
    Work &work = RosScratch::take<Work>();  // ROS task only; too large for its stack
    auto &rows = work.rows;
    auto &sample = work.sample;
    const bool sampled = hooks_.motors(sample);
    uint16_t total = 0;
    const auto entries = registry_.family(generation_, "motor");
    if (!entries.first) return;
    for (const auto &record : entries) {
        if (total == MotorCore::max_motors) break;
        const int key = motor_key(record.id);
        if (key < 0 || static_cast<unsigned>(key) >= MotorCore::max_motors) continue;
        const auto *parent = registry_.resolve({record.parent_index, generation_});
        rows[total].parent = parent ? parent->id : "";
        if (!TopicCore::motor_row(sample.motors[key], parent ? parent->family : "", rows[total].parent,
                                  rows[total].row)) continue;
        rows[total++].id = record.id;
    }

    const uint8_t per_page = ros_publisher_page_entries[topic];
    const uint16_t pages = TopicCore::page_count(total, per_page);
    for (uint16_t index = 0; index < pages; ++index) {
        uint16_t first = 0, count = 0;
        if (!TopicCore::page_range(index, per_page, total, first, count)) break;
        auto *storage = new (buffer) Storage_smoothie_interfaces__msg__MotorStateArray();
        storage->bind();
        auto &m = storage->value;
        stamp(m.stamp, sample.sequence, sample.monotonic_ms);
        m.registry_generation = generation_;
        m.page_index = index;
        m.page_count = pages;
        m.total = total;
        m.stale = !sampled || TopicCore::stale(sample.monotonic_ms, now_ms, ros_publisher_rate_hz[topic]);
        m.entries.size = count;
        for (uint16_t i = 0; i < count; ++i) {
            const Row &src = rows[first + i];
            const TopicCore::MotorRow &r = src.row;
            auto &e = m.entries.data[i];
            set_text(e.id, src.id);
            e.enabled_command = r.enabled_command;
            e.readback_valid = r.readback_valid;
            e.enabled_readback = r.enabled_readback;
            e.current_command_amperes = r.current_command_amperes;
            e.current_readback_amperes = r.current_readback_amperes;
            e.current_readback_valid = r.current_readback_valid;
            e.microsteps_command = r.microsteps_command;
            e.microsteps_readback = r.microsteps_readback;
            e.microsteps_readback_valid = r.microsteps_readback_valid;
            e.moving = r.moving;
            e.step_position = r.step_position;
            set_text(e.position_unit, r.position_unit);
            e.axis_kind = r.axis_kind;
            set_text(e.driver_type, r.driver_type);
            e.fault_flags = r.fault_flags;
            set_text(e.parent_id, src.parent);
            e.slave = r.slave;
        }
        (void)stack.publish(topic, &m);
    }
}

void RosTopicPublisher::temperatures(RosBoardStack &stack, unsigned char *buffer, uint64_t now_ms)
{
    const size_t topic = ros_publisher_temperatures_state;
    struct Row {
        const char *id;
        TopicCore::TemperatureRow row;
    };
    struct Work {
        TopicCore::TemperatureSnapshot sample;
        Row rows[TopicCore::max_temperatures];
    };
    Work &work = RosScratch::take<Work>();  // ROS task only; too large for its stack
    auto &rows = work.rows;
    auto &sample = work.sample;
    const bool sampled = hooks_.temperatures(sample);
    uint16_t total = 0;
    const auto entries = registry_.family(generation_, "temperature");
    if (!entries.first) return;
    for (const auto &record : entries) {
        if (total == TopicCore::max_temperatures) break;
        const int key = hooks_.temperature_index(record.id);
        if (key < 0 || static_cast<unsigned>(key) >= TopicCore::max_temperatures) continue;
        if (!TopicCore::temperature_row(sample.channels[key], rows[total].row)) continue;
        rows[total++].id = record.id;
    }

    const uint8_t per_page = ros_publisher_page_entries[topic];
    const uint16_t pages = TopicCore::page_count(total, per_page);
    const uint64_t age = now_ms >= sample.monotonic_ms ? now_ms - sample.monotonic_ms : 0;
    for (uint16_t index = 0; index < pages; ++index) {
        uint16_t first = 0, count = 0;
        if (!TopicCore::page_range(index, per_page, total, first, count)) break;
        auto *storage = new (buffer) Storage_smoothie_interfaces__msg__TemperatureStateArray();
        storage->bind();
        auto &m = storage->value;
        stamp(m.stamp, sample.sequence, sample.monotonic_ms);
        m.registry_generation = generation_;
        m.page_index = index;
        m.page_count = pages;
        m.total = total;
        m.stale = !sampled || TopicCore::stale(sample.monotonic_ms, now_ms, ros_publisher_rate_hz[topic]);
        m.entries.size = count;
        for (uint16_t i = 0; i < count; ++i) {
            const Row &src = rows[first + i];
            const TopicCore::TemperatureRow &r = src.row;
            auto &e = m.entries.data[i];
            set_text(e.id, src.id);
            // Monotonic board time (not synchronized): sec/nanosec since boot.
            e.sample.header.stamp.sec = static_cast<int32_t>(sample.monotonic_ms / 1000);
            e.sample.header.stamp.nanosec = static_cast<uint32_t>(sample.monotonic_ms % 1000) * 1000000u;
            set_text(e.sample.header.frame_id, src.id);
            e.sample.temperature = r.temperature;
            e.sample.variance = 0.0;  // unknown
            e.sample_valid = r.sample_valid;
            e.sensor_fault = r.sensor_fault;
            e.age_ms = age > 0xffffffffu ? 0xffffffffu : static_cast<uint32_t>(age);
            e.target_celsius = r.target_celsius;
            e.output_fraction = r.output_fraction;
            e.heater_present = r.heater_present;
            e.read_only = r.read_only;
            e.min_celsius = r.min_celsius;
            e.max_celsius = r.max_celsius;
            e.controller_state = r.controller_state;
            e.runaway_state = r.runaway_state;
            e.tune_state = r.tune_state;
            e.kp = r.kp;
            e.ki = r.ki;
            e.kd = r.kd;
        }
        (void)stack.publish(topic, &m);
    }
}

void RosTopicPublisher::inputs(RosBoardStack &stack, unsigned char *buffer, uint64_t now_ms)
{
    const size_t topic = ros_publisher_inputs_state;
    struct Row {
        const char *id;
        const char *parent;
        TopicCore::InputRow row;
    };
    struct Work {
        TopicCore::InputSnapshot sample;
        Row rows[TopicCore::max_inputs];
    };
    Work &work = RosScratch::take<Work>();  // ROS task only; too large for its stack
    auto &rows = work.rows;
    auto &sample = work.sample;
    const bool sampled = hooks_.inputs(sample);
    uint16_t total = 0;
    static const char *const families[] = {"input", "probe"};
    for (const char *family : families) {
        const auto entries = registry_.family(generation_, family);
        if (!entries.first) return;
        for (const auto &record : entries) {
            if (total == TopicCore::max_inputs) break;
            const int key = hooks_.input_index(record);
            if (key < 0 || static_cast<unsigned>(key) >= TopicCore::max_inputs) continue;
            const auto *parent = registry_.resolve({record.parent_index, generation_});
            rows[total].parent = parent ? parent->id : "";
            if (!TopicCore::input_row(sample.inputs[key], rows[total].row)) continue;
            rows[total++].id = record.id;
        }
    }

    const uint8_t per_page = ros_publisher_page_entries[topic];
    const uint16_t pages = TopicCore::page_count(total, per_page);
    const uint64_t age = now_ms >= sample.monotonic_ms ? now_ms - sample.monotonic_ms : 0;
    for (uint16_t index = 0; index < pages; ++index) {
        uint16_t first = 0, count = 0;
        if (!TopicCore::page_range(index, per_page, total, first, count)) break;
        auto *storage = new (buffer) Storage_smoothie_interfaces__msg__InputStateArray();
        storage->bind();
        auto &m = storage->value;
        stamp(m.stamp, sample.sequence, sample.monotonic_ms);
        m.registry_generation = generation_;
        m.page_index = index;
        m.page_count = pages;
        m.total = total;
        m.stale = !sampled || TopicCore::stale(sample.monotonic_ms, now_ms, ros_publisher_rate_hz[topic]);
        m.entries.size = count;
        for (uint16_t i = 0; i < count; ++i) {
            const Row &src = rows[first + i];
            const TopicCore::InputRow &r = src.row;
            auto &e = m.entries.data[i];
            set_text(e.id, src.id);
            e.raw = r.raw;
            e.active = r.active;
            e.active_high = r.active_high;
            e.debounce_ms = r.debounce_ms;
            e.valid = r.valid && sampled;
            e.age_ms = age > 0xffffffffu ? 0xffffffffu : static_cast<uint32_t>(age);
            e.role = r.role;
            set_text(e.associated_resource, src.parent);  // endstop: its axis
            e.event_count = r.event_count;
            e.event_count_valid = r.event_count_valid && sampled;
            e.encoder_count = r.encoder_count;
            e.encoder_count_valid = r.encoder_count_valid && sampled;
        }
        (void)stack.publish(topic, &m);
    }
}

// outputs/state: configured output switches in registry order (T11).
void RosTopicPublisher::outputs(RosBoardStack &stack, unsigned char *buffer, uint64_t now_ms)
{
    const size_t topic = ros_publisher_outputs_state;
    struct Row {
        const char *id;
        uint8_t slot;
    };
    struct Work {
        TopicCore::OutputSnapshot sample;
        Row rows[TopicCore::max_outputs];
    };
    Work &work = RosScratch::take<Work>();  // ROS task only; too large for its stack
    auto &rows = work.rows;
    auto &sample = work.sample;
    const bool sampled = hooks_.outputs(sample);
    uint16_t total = 0;
    const auto entries = registry_.family(generation_, "output");
    if (!entries.first) return;
    for (const auto &record : entries) {
        if (total == TopicCore::max_outputs) break;
        const int key = hooks_.output_index(record.id);
        if (key < 0 || static_cast<unsigned>(key) >= TopicCore::max_outputs) continue;
        if (!sample.outputs[key].present) continue;
        rows[total].slot = static_cast<uint8_t>(key);
        rows[total++].id = record.id;
    }

    const uint8_t per_page = ros_publisher_page_entries[topic];
    const uint16_t pages = TopicCore::page_count(total, per_page);
    for (uint16_t index = 0; index < pages; ++index) {
        uint16_t first = 0, count = 0;
        if (!TopicCore::page_range(index, per_page, total, first, count)) break;
        auto *storage = new (buffer) Storage_smoothie_interfaces__msg__OutputStateArray();
        storage->bind();
        auto &m = storage->value;
        stamp(m.stamp, sample.sequence, sample.monotonic_ms);
        m.registry_generation = generation_;
        m.page_index = index;
        m.page_count = pages;
        m.total = total;
        m.stale = !sampled || TopicCore::stale(sample.monotonic_ms, now_ms, ros_publisher_rate_hz[topic]);
        m.entries.size = count;
        for (uint16_t i = 0; i < count; ++i) {
            const TopicCore::OutputSample &o = sample.outputs[rows[first + i].slot];
            auto &e = m.entries.data[i];
            set_text(e.id, rows[first + i].id);
            e.kind = o.kind;
            e.commanded_digital = o.on;
            e.commanded_power = o.power;
            e.feedback_value = 0;
            e.feedback_valid = false;  // no loopback input is configured
            e.owner_class = o.owner;
            e.local_rule_owned = o.rule_owned;
            e.safe_digital = o.safe_digital;
            e.safe_power = o.safe_power;
            e.fault = 0;
        }
        (void)stack.publish(topic, &m);
    }
}

// voltage/state: the configured voltage monitors (T11).
void RosTopicPublisher::voltages(RosBoardStack &stack, unsigned char *buffer, uint64_t now_ms)
{
    const size_t topic = ros_publisher_voltage_state;
    struct Row {
        const char *id;
        TopicCore::VoltageRow row;
    };
    struct Work {
        TopicCore::VoltageSnapshot sample;
        Row rows[TopicCore::max_voltages];
    };
    Work &work = RosScratch::take<Work>();  // ROS task only; too large for its stack
    auto &rows = work.rows;
    auto &sample = work.sample;
    const bool sampled = hooks_.voltages(sample);
    uint16_t total = 0;
    const auto entries = registry_.family(generation_, "voltage");
    if (!entries.first) return;
    for (const auto &record : entries) {
        if (total == TopicCore::max_voltages) break;
        const int key = hooks_.voltage_index(record.id);
        if (key < 0 || static_cast<unsigned>(key) >= TopicCore::max_voltages) continue;
        if (!TopicCore::voltage_row(sample.channels[key], rows[total].row)) continue;
        rows[total++].id = record.id;
    }

    const uint8_t per_page = ros_publisher_page_entries[topic];
    const uint16_t pages = TopicCore::page_count(total, per_page);
    const uint64_t age = now_ms >= sample.monotonic_ms ? now_ms - sample.monotonic_ms : 0;
    for (uint16_t index = 0; index < pages; ++index) {
        uint16_t first = 0, count = 0;
        if (!TopicCore::page_range(index, per_page, total, first, count)) break;
        auto *storage = new (buffer) Storage_smoothie_interfaces__msg__VoltageStateArray();
        storage->bind();
        auto &m = storage->value;
        stamp(m.stamp, sample.sequence, sample.monotonic_ms);
        m.registry_generation = generation_;
        m.page_index = index;
        m.page_count = pages;
        m.total = total;
        m.stale = !sampled || TopicCore::stale(sample.monotonic_ms, now_ms, ros_publisher_rate_hz[topic]);
        m.entries.size = count;
        for (uint16_t i = 0; i < count; ++i) {
            const TopicCore::VoltageRow &r = rows[first + i].row;
            auto &e = m.entries.data[i];
            set_text(e.id, rows[first + i].id);
            e.volts = r.valid ? r.volts : 0.0;
            e.valid = r.valid && sampled;
            e.age_ms = age > 0xffffffffu ? 0xffffffffu : static_cast<uint32_t>(age);
            set_text(e.scaling_provenance, "config voltage_monitor scale");
            e.undervoltage = r.undervoltage;
            e.overvoltage = false;  // no upper limit is configured
            e.power_state = r.power_state;
            e.reference_kind = 0;  // ADC3 against VREF+, external divider
        }
        (void)stack.publish(topic, &m);
    }
}

// tools/state: extruders, then the laser, lathe and ELS, in registry order.
void RosTopicPublisher::tools(RosBoardStack &stack, unsigned char *buffer, uint64_t now_ms)
{
    const size_t topic = ros_publisher_tools_state;
    struct Row {
        const char *id;
        uint8_t slot;
    };
    struct Work {
        TopicCore::ToolSnapshot sample;
        Row rows[TopicCore::max_tools];
    };
    Work &work = RosScratch::take<Work>();  // ROS task only; too large for its stack
    auto &rows = work.rows;
    auto &sample = work.sample;
    const bool sampled = hooks_.tools(sample);
    uint16_t total = 0;
    static const char *const families[] = {"extruder", "tool"};
    for (const char *family : families) {
        const auto entries = registry_.family(generation_, family);
        if (!entries.first) return;
        for (const auto &record : entries) {
            if (total == TopicCore::max_tools) break;
            const int key = hooks_.tool_index(family, record.id);
            if (key < 0 || static_cast<unsigned>(key) >= TopicCore::max_tools) continue;
            if (!sample.tools[key].present) continue;
            rows[total].slot = static_cast<uint8_t>(key);
            rows[total++].id = record.id;
        }
    }

    const uint8_t per_page = ros_publisher_page_entries[topic];
    const uint16_t pages = TopicCore::page_count(total, per_page);
    for (uint16_t index = 0; index < pages; ++index) {
        uint16_t first = 0, count = 0;
        if (!TopicCore::page_range(index, per_page, total, first, count)) break;
        auto *storage = new (buffer) Storage_smoothie_interfaces__msg__ToolStateArray();
        storage->bind();
        auto &m = storage->value;
        stamp(m.stamp, sample.sequence, sample.monotonic_ms);
        m.registry_generation = generation_;
        m.page_index = index;
        m.page_count = pages;
        m.total = total;
        m.stale = !sampled || TopicCore::stale(sample.monotonic_ms, now_ms, ros_publisher_rate_hz[topic]);
        m.entries.size = count;
        for (uint16_t i = 0; i < count; ++i) {
            const TopicCore::ToolSample &t = sample.tools[rows[first + i].slot];
            auto &e = m.entries.data[i];
            set_text(e.id, rows[first + i].id);
            e.kind = t.kind;
            e.selected = t.selected;
            e.armed = false;  // no arm state: the laser fires only with synchronised motion
            e.commanded_power = t.power;
            e.commanded_speed = 0;
            set_text(e.speed_unit, t.feedback_valid ? "rpm" : "");
            e.feedback = t.feedback;
            e.feedback_valid = t.feedback_valid;
            e.extrusion_factor = t.factor;
            e.retracted = t.retracted;
            e.interlocks.size = 0;
            e.active_fault_ids.size = 0;
        }
        (void)stack.publish(topic, &m);
    }
}
// jobs/state: the last ROS job (Player file) and whether every line it
// sent has executed.
void RosTopicPublisher::job(RosBoardStack &stack, unsigned char *buffer, uint64_t)
{
    JobCore::Snapshot &j = RosScratch::take<JobCore::Snapshot>();  // ROS task only
    uint32_t sequence = 0;
    const uint8_t *boot_id = nullptr;
    if (!hooks_.job(j, sequence, boot_id) || boot_id == nullptr) return;
    auto *storage = new (buffer) Storage_smoothie_interfaces__msg__JobState();
    storage->bind();
    auto &m = storage->value;
    std::memcpy(m.operation.boot_id, boot_id, sizeof m.operation.boot_id);
    m.operation.sequence = j.op_id;
    set_text(m.path, j.path);
    m.bytes_processed = j.bytes;
    m.bytes_total = j.total;
    m.progress_known = j.progress_known;
    m.state = j.state;
    m.executed_fence_complete = j.fence_complete;
    (void)stack.publish(ros_publisher_jobs_state, &m);
}
// state (T16): machine, session and owner codes (documentation/micro-ros/topics.md).
void RosTopicPublisher::state(RosBoardStack &stack, unsigned char *buffer, uint64_t now_ms)
{
    const size_t topic = ros_publisher_state;
    const StateCore::Snapshot &s = state_;
    auto *storage = new (buffer) Storage_smoothie_interfaces__msg__MachineState();
    storage->bind();
    auto &m = storage->value;
    stamp(m.stamp, s.sequence, s.monotonic_ms);
    if (hooks_.boot_id != nullptr) std::memcpy(m.boot_id, hooks_.boot_id, sizeof m.boot_id);
    m.config_generation = s.config_generation;
    m.registry_generation = generation_;
    m.machine_state = s.machine;
    m.session_state = s.session;
    m.owner_class = s.owner;
    set_text(m.owner_label, s.owner == StateCore::owner_ros ? "ros" : s.owner == StateCore::owner_local ? "local" : "");
    m.lease_expiry_ms = s.lease_expiry_ms;
    if (s.active_op != 0 && hooks_.boot_id != nullptr)
        std::memcpy(m.active_operation.boot_id, hooks_.boot_id, sizeof m.active_operation.boot_id);
    m.active_operation.sequence = s.active_op;
    m.homed_mask = s.homed;
    m.position_known_mask = s.known;
    m.active_fault_ids.size = 0;
    if (s.fault_id != 0) m.active_fault_ids.data[m.active_fault_ids.size++] = s.fault_id;
    m.control_permitted = s.control_permitted;
    m.stale = TopicCore::stale(s.monotonic_ms, now_ms, ros_publisher_rate_hz[topic]);
    m.event_gap_count = events_.overflow();
    if (stack.publish(topic, &m)) {
        published_machine_ = s.machine;
        published_session_ = s.session;
        published_owner_ = s.owner;
        published_op_ = s.active_op;
    }
}

// motion/state (T16): SI units; step positions are the non-extruder
// actuators in order (equal to the axes on a Cartesian machine).
void RosTopicPublisher::motion(RosBoardStack &stack, unsigned char *buffer, uint64_t)
{
    const StateCore::Snapshot &s = state_;
    auto *storage = new (buffer) Storage_smoothie_interfaces__msg__MotionState();
    storage->bind();
    auto &m = storage->value;
    stamp(m.stamp, s.sequence, s.monotonic_ms);
    m.axis_names.size = m.requested_positions.size = 0;
    for (unsigned i = 0; i < StateCore::max_axes; ++i) {
        if ((s.axes & (1u << i)) == 0) continue;
        set_text(m.axis_names.data[m.axis_names.size++], axis_names[i]);
        m.requested_positions.data[m.requested_positions.size++] = StateCore::to_si(s.requested[i], (s.rotary & (1u << i)) != 0);
    }
    m.step_positions.size = 0;
    for (unsigned i = 0; i < s.actuators; ++i)
        m.step_positions.data[m.step_positions.size++] = StateCore::to_si(s.steps[i], (s.rotary & (1u << i)) != 0);
    const uint64_t queued = s.accepted_fence - s.completed_fence;
    m.queued_blocks = static_cast<uint16_t>(queued < 0xffff ? queued : 0xffff);
    m.queued_capacity = MotionCore::queue_capacity;
    m.active_blocks = s.active;
    m.accepted_fence = s.accepted_fence;
    m.completed_fence = s.completed_fence;
    m.linear_feedrate = StateCore::to_si(s.feedrate, false);
    m.angular_feedrate = 0.0;  // Smoothieware has one modal feed rate (linear)
    m.feed_override_percent = s.feed_override;
    m.held = s.held;
    m.stopping = s.stopping;
    m.position_known_mask = s.known;
    set_text(m.motion_mode, s.relative ? (s.inches ? "relative_inch" : "relative_mm")
                                       : (s.inches ? "absolute_inch" : "absolute_mm"));
    set_text(m.compensation_frame, "machine");
    (void)stack.publish(ros_publisher_motion_state, &m);
}

// joint_states (T16): logical axes, last requested position (SI); velocity
// and effort stay empty.
void RosTopicPublisher::joints(RosBoardStack &stack, unsigned char *buffer, uint64_t)
{
    const StateCore::Snapshot &s = state_;
    auto *storage = new (buffer) Storage_sensor_msgs__msg__JointState();
    storage->bind();
    auto &m = storage->value;
    set_text(m.header.frame_id, "");
    m.name.size = m.position.size = m.velocity.size = m.effort.size = 0;
    for (unsigned i = 0; i < StateCore::max_axes; ++i) {
        if ((s.axes & (1u << i)) == 0) continue;
        set_text(m.name.data[m.name.size++], axis_names[i]);
        m.position.data[m.position.size++] = StateCore::to_si(s.requested[i], (s.rotary & (1u << i)) != 0);
    }
    (void)stack.publish(ros_publisher_joint_states, &m);
}

// joint_quality (T16): joint_states provenance (commanded positions).
// joint_kind: 0 linear, 1 rotary.
void RosTopicPublisher::quality(RosBoardStack &stack, unsigned char *buffer, uint64_t now_ms)
{
    const StateCore::Snapshot &s = state_;
    auto *storage = new (buffer) Storage_smoothie_interfaces__msg__JointQuality();
    storage->bind();
    auto &m = storage->value;
    stamp(m.stamp, s.sequence, s.monotonic_ms);
    m.names.size = m.provenance.size = m.valid.size = m.homed.size = 0;
    m.age_ms.size = m.joint_kind.size = m.units.size = 0;
    const uint64_t age = now_ms > s.monotonic_ms ? now_ms - s.monotonic_ms : 0;
    for (unsigned i = 0; i < StateCore::max_axes; ++i) {
        if ((s.axes & (1u << i)) == 0) continue;
        const bool rotary = (s.rotary & (1u << i)) != 0;
        set_text(m.names.data[m.names.size++], axis_names[i]);
        m.provenance.data[m.provenance.size++] = smoothie_interfaces__msg__JointQuality__COMMAND;
        m.valid.data[m.valid.size++] = (s.known & (1u << i)) != 0;
        m.homed.data[m.homed.size++] = (s.homed & (1u << i)) != 0;
        m.age_ms.data[m.age_ms.size++] = static_cast<uint32_t>(age < 0xffffffffULL ? age : 0xffffffffULL);
        m.joint_kind.data[m.joint_kind.size++] = rotary ? 1 : 0;
        set_text(m.units.data[m.units.size++], rotary ? "rad" : "m");
    }
    m.source_snapshot_sequence = s.sequence;
    (void)stack.publish(ros_publisher_joint_quality, &m);
}

// operations/events (T16): one event per record transition, at most eight
// per pass (the reliable history depth); the rest wait for the next pass.
void RosTopicPublisher::events(RosBoardStack &stack, unsigned char *buffer)
{
    using Ops = MotionCore::Op[StateCore::EventLog::capacity];
    struct Work {
        Ops ops;
    };
    Ops &ops = RosScratch::take<Work>().ops;  // ROS task only
    unsigned changed[8];
    const unsigned count = hooks_.operations(ops, StateCore::EventLog::capacity);
    const unsigned n = events_.scan(ops, count, changed, 8);
    for (unsigned i = 0; i < n; ++i) {
        auto *storage = new (buffer) Storage_smoothie_interfaces__msg__OperationEvent();
        storage->bind();
        auto &m = storage->value;
        hooks_.operation_status(ops[changed[i]], m.status);
        m.overflow_count = events_.overflow();
        m.event_sequence = events_.emitted(ops, changed[i]);
        // A failed publish leaves a gap in event_sequence, which the host detects.
        (void)stack.publish(ros_publisher_operations_events, &m);
    }
}

// diagnostics (T16): configuration, safety, memory and event-loss status.
void RosTopicPublisher::diagnostics(RosBoardStack &stack, unsigned char *buffer)
{
    StateCore::Health h{};
    hooks_.health(h);
    const StateCore::Snapshot &s = state_;
    auto *storage = new (buffer) Storage_diagnostic_msgs__msg__DiagnosticArray();
    storage->bind();
    auto &m = storage->value;
    set_text(m.header.frame_id, "");
    m.status.size = 0;
    char text[21];
    auto entry = [&](uint8_t level, const char *name, const char *message) -> diagnostic_msgs__msg__DiagnosticStatus & {
        auto &e = m.status.data[m.status.size++];
        e.level = level;
        set_text(e.name, name);
        set_text(e.message, message);
        set_text(e.hardware_id, "smoothieboard");
        e.values.size = 0;
        return e;
    };
    auto value = [&](diagnostic_msgs__msg__DiagnosticStatus &e, const char *key, uint64_t v) {
        auto &kv = e.values.data[e.values.size++];
        set_text(kv.key, key);
        set_text(kv.value, decimal(v, text));
    };
    constexpr uint8_t ok = 0, warn = 1, error = 2;  // DiagnosticStatus levels
    const bool config_ok = state_sampled_ && s.machine != StateCore::config_error;
    auto &config = entry(config_ok ? ok : error, "configuration", config_ok ? "loaded" : "not loaded");
    value(config, "registry_generation", generation_);
    value(config, "config_generation", s.config_generation);
    const bool faulted = state_sampled_ && s.machine == StateCore::fault;
    auto &safety = entry(faulted ? error : ok, "safety", faulted ? "halted" : "ok");
    value(safety, "fault_id", s.fault_id);
    const bool low = h.heap_min < 4096 || h.ros_stack_free < 512;
    auto &memory = entry(low ? warn : ok, "memory", low ? "low" : "ok");
    value(memory, "heap_free", h.heap_free);
    value(memory, "heap_min", h.heap_min);
    value(memory, "ros_stack_free", h.ros_stack_free);
    auto &lost = entry(events_.overflow() != 0 ? warn : ok, "operation_events",
                       events_.overflow() != 0 ? "events lost" : "ok");
    value(lost, "overflow_count", events_.overflow());
    (void)stack.publish(ros_publisher_diagnostics, &m);
}
#endif
