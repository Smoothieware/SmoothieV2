#pragma once

#include "MachineDiscovery.h"
#include "MachineSnapshot.h"
#include "ResourceRegistry.h"
#include "RosAdmission.h"
#include "RosConfiguration.h"
#include "RosIdentity.h"
#include "RosTaskStart.h"

#include <istream>
#include <string>

class CommandInbox;
class OutputStream;

// What main.cpp knows once startup has finished, before command_handler().
struct RosStartupOutcome {
    bool machine_configured;      // main.cpp configuration result (ok)
    bool config_errors_reported;  // config_error_detected
    bool firmware_update_failed;  // flash-on-boot found an invalid image
    int (*voltage_names)(const char *names[]);  // get_voltage_monitor_names
};

struct RosCriticalSection {
    RosCriticalSection();
    ~RosCriticalSection();
};

// Startup owner of the micro-ROS configuration, discovery, boot identity and
// admission. In read-only or control mode it starts the ROS task once, which
// owns every ROS object (RosBoardStack). It never dereferences Robot or module
// state when machine configuration failed.
class MicroRosModule {
public:
    static MicroRosModule &instance();
    // True in the safety supervisor task: halt handlers defer heap, console
    // output, driver SPI and position resync to the command thread.
    static bool in_safety_task();
    static void recover_configuration();  // boot, before config.ini is read (T13)
    static bool tune_cancelled();  // a ROS cancel reached the running autotune (T09)

    // Called while config.ini is open, before any machine module is configured,
    // so that diagnostics are possible even if machine configuration fails.
    // Rewinds the stream before and after reading.
    void read_configuration(std::istream &config);
    // Called once, after overrides and the boot-time firmware update check.
    void on_configuration_complete(const RosStartupOutcome &outcome);
    // Command context: copies robot positions into the fixed snapshot.
    void capture_snapshot();
    void note_firmware_update_failed() { firmware_update_failed_ = true; }
    bool task_started() const { return task_start_.started(); }

    RosMode mode() const { return admission_.mode; }
    const char *reason() const { return admission_.reason; }
    const RosConfigurationResult &configuration() const { return configuration_; }
    const ResourceRegistry &registry() const { return registry_; }
    const RosIdentity &identity() const { return identity_; }
    SnapshotResult copy_latest(MachineState &out) const { return snapshot_.copy_latest(out); }

    // Command thread. Runs one queued ROS request (renewals only inside a
    // running command, from safe_sleep).
    void pump_commands(bool renewals_only);
    // Command thread, at dispatch_line entry: false (after printing the
    // refusal) if a ROS client holds the lease and the line may mutate.
    bool admit_legacy(OutputStream &os, const char *line);
    // M28: keeps the upload file name alive (the console copy was a
    // pointer into a destroyed temporary).
    const char *upload_name(const char *line);

private:
    MicroRosModule() = default;
    bool discover();
    void start_commands();
    bool ros_command(std::string &params, OutputStream &os);
    static bool create_task(void *module);
    static void task_entry(void *module);
    void run();

    RosConfigurationResult configuration_{};
    RosAdmission admission_{RosMode::Off, "startup not complete"};
    ResourceRegistry registry_;
    MachineDiscovery discovery_;
    RosIdentity identity_;
    MachineSnapshot<RosCriticalSection> snapshot_;
    RosTaskStart task_start_;
    bool configuration_read_{false}, completed_{false}, firmware_update_failed_{false};
    int (*voltage_names_)(const char *names[]){nullptr};
    CommandInbox *inbox_{nullptr};   // set once in the command thread, before the ROS task starts
    bool ros_executing_{false};      // an adapter is applying a ROS request (nested dispatch)
    uint32_t registry_generation_{0};
    uint16_t resource_count_{0};
    std::string upload_name_;
};
