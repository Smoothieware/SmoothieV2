#pragma once

#include <cstdint>

#include "CommandInbox.h"
#include "MotionCore.h"
#include "MotorCore.h"
#include "HeaterCore.h"
#include "ProbeCore.h"
#include "OutputCore.h"
#include "ToolCore.h"
#include "JobCore.h"
#include "GcodeCore.h"
#include "SettingsRepository.h"

// Typed inbox payloads of the motion, operation and fault services (T07):
// copied by the ROS task into the slot, read by the command-side adapter.
struct MotionPayload {
    union {
        MotionCore::MoveRequest move;
        uint8_t home_mask;
        MotionCore::PositionRequest position;
        MotorCore::Request motor;
        HeaterCore::Request heater;
        ProbeCore::Request probe;
        OutputCore::Request output;
        ToolCore::Request tool;
        JobCore::Request job;
        GcodeCore::Request gcode;
        struct {
            uint8_t mode;       // SetSetting.mode or SaveSettings.mode
            uint8_t index;      // SetSetting: allowlist index
            uint8_t count;      // SaveSettings: entries of ids (0: all staged)
            uint8_t ids[SettingsRepo::max_save];
            uint32_t expected;  // generation
            SettingsRepo::Value value;
        } setting;
        struct {
            uint8_t operation;      // MotionControl HOLD..FAULT_HALT, FaultControl CLEAR
            uint64_t op_id;
            uint32_t fault_id;
            double value;           // MotionControl SET_FEED_OVERRIDE percent
        } control;
    };
};
static_assert(sizeof(MotionPayload) <= CommandInbox::payload_bytes, "motion payload fits an inbox slot");

// Live mirror of an operation for GetOperation (ROS task reads it under a
// lock; the command context refreshes it after every adapter step).
struct OperationMirror {
    // Motion operations, heater waits and tunes, then probes and strategy
    // runs (one id sequence).
    static constexpr unsigned capacity = MotionCore::op_capacity + HeaterCore::op_capacity + ProbeCore::op_capacity +
                                       ToolCore::op_capacity + JobCore::op_capacity +
                                       GcodeCore::op_capacity;
    MotionCore::Op ops[capacity];
};
