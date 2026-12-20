#pragma once

#include "JobCore.h"

class MotionBinding;
class OutputStream;

// JobCore::Hardware over the legacy Player: Player opens, reads, suspends,
// resumes and aborts the file exactly as for the console `play`, `suspend`,
// `resume` and `abort` commands. All calls run on the command thread (FatFS
// is not reentrant: FF_FS_REENTRANT 0).
class JobBinding final : public JobCore::Hardware {
public:
    using Busy = bool (*)();  // another ROS operation runs
    JobBinding(MotionBinding &motion, Busy busy) : motion_(motion), busy_(busy) {}
    void configure();
    // Lists the approved files of the SD root into `inventory`; false (and
    // the list left as it was) without a card. Never while a file plays.
    bool scan(JobCore::Inventory &inventory);
    // The line comes from Player's file stream (its lines belong to a ROS job).
    static bool player_line(const OutputStream &os);

    bool sd_present() const override { return sd_; }
    bool start(const char *path, uint64_t &size) override;
    bool playing() const override;
    bool suspended() const override;
    bool suspend() override;
    bool resume() override;
    void abort() override;
    bool aborting() const override;
    bool fence() const override;
    uint64_t bytes_played() const override;
    bool halted() const override;
    bool other_busy() const override { return busy_ != nullptr && busy_(); }

private:
    MotionBinding &motion_;
    Busy busy_;
    bool sd_{false};
};
