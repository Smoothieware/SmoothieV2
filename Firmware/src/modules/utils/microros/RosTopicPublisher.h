#pragma once

#ifdef SMOOTHIE_MICROROS
#include "JobCore.h"
#include <cstdint>

#include "ResourceRegistry.h"
#include "StateCore.h"
#include "RosBoardStack.h"
#include "TopicCore.h"

// ROS-task side of the periodic state topics. Each due topic copies the
// latest command-side snapshot (through a hook, under the snapshot lock),
// fills the generated message storage page by page and publishes it.
// operations/events is published on each record transition.
struct smoothie_interfaces__msg__OperationStatus;  // generated (RosServiceReplies.inc)

class RosTopicPublisher {
public:
    struct Hooks {
        bool (*motors)(TopicCore::MotorSnapshot &out);  // false: never sampled
        bool (*temperatures)(TopicCore::TemperatureSnapshot &out);
        int (*temperature_index)(const char *id);  // snapshot channel; -1 if none
        bool (*inputs)(TopicCore::InputSnapshot &out);
        int (*input_index)(const ResourceRegistry::Entry &entry);  // snapshot slot; -1 if none
        bool (*outputs)(TopicCore::OutputSnapshot &out);
        int (*output_index)(const char *id);  // snapshot slot; -1 if none
        bool (*voltages)(TopicCore::VoltageSnapshot &out);
        int (*voltage_index)(const char *id);  // snapshot slot; -1 if none
        bool (*tools)(TopicCore::ToolSnapshot &out);
        int (*tool_index)(const char *family, const char *id);  // snapshot slot; -1 if none
        // Last ROS job (T13); false before the first one. boot_id: 16 bytes.
        bool (*job)(JobCore::Snapshot &out, uint32_t &sequence, const uint8_t *&boot_id);
        // T16: machine and motion sample (false before the first), operation
        // mirror copy (record count), one record's status, ROS task health.
        bool (*state)(StateCore::Snapshot &out);
        unsigned (*operations)(MotionCore::Op *out, unsigned capacity);
        void (*operation_status)(const MotionCore::Op &op, smoothie_interfaces__msg__OperationStatus &out);
        void (*health)(StateCore::Health &out);
        const uint8_t *boot_id;  // 16 bytes
    };
    RosTopicPublisher(const ResourceRegistry &registry, uint32_t registry_generation, const Hooks &hooks);
    void install(RosBoardStack &stack);

private:
    static void run(void *self, RosBoardStack &stack, unsigned char *buffer, uint64_t now_ms);
    void motors(RosBoardStack &stack, unsigned char *buffer, uint64_t now_ms);
    void temperatures(RosBoardStack &stack, unsigned char *buffer, uint64_t now_ms);
    void inputs(RosBoardStack &stack, unsigned char *buffer, uint64_t now_ms);
    void outputs(RosBoardStack &stack, unsigned char *buffer, uint64_t now_ms);
    void voltages(RosBoardStack &stack, unsigned char *buffer, uint64_t now_ms);
    void tools(RosBoardStack &stack, unsigned char *buffer, uint64_t now_ms);
    void job(RosBoardStack &stack, unsigned char *buffer, uint64_t now_ms);
    void state(RosBoardStack &stack, unsigned char *buffer, uint64_t now_ms);
    void motion(RosBoardStack &stack, unsigned char *buffer, uint64_t now_ms);
    void joints(RosBoardStack &stack, unsigned char *buffer, uint64_t now_ms);
    void quality(RosBoardStack &stack, unsigned char *buffer, uint64_t now_ms);
    void events(RosBoardStack &stack, unsigned char *buffer);
    void diagnostics(RosBoardStack &stack, unsigned char *buffer);

    const ResourceRegistry &registry_;
    uint32_t generation_;
    Hooks hooks_;
    TopicCore::Schedule schedule_;
    StateCore::Snapshot state_{};  // latest copy (ROS task)
    bool state_sampled_{false};
    uint8_t published_machine_{0xff}, published_session_{0xff}, published_owner_{0xff};
    uint64_t published_op_{~0ULL};
    StateCore::EventLog events_;
};
#endif
