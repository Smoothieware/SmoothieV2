#pragma once

#include "SettingsRepository.h"
#include "ff.h"

// SettingsRepo::Runtime over Robot/Planner (applied with the legacy M204 and
// M205 lines) and SettingsRepo::Storage over FatFS with f_sync. Command
// thread only (FatFS is not reentrant).
class SettingsBinding final : public SettingsRepo::Runtime, public SettingsRepo::Storage {
public:
    bool effective(unsigned i, double &v) const override;
    bool apply(unsigned i, double v) override;

    bool present() const override;
    Read read(const char *path, std::string &out) override;
    bool exists(const char *path) override;
    bool open_write(const char *path) override;
    bool write(const char *data, size_t n) override;
    bool sync() override;
    bool close() override;
    bool remove(const char *path) override;
    bool rename(const char *from, const char *to) override;

    // Boot (main.cpp, before config.ini is read): finish an interrupted save.
    static void recover_at_boot();

private:
    FIL file_{};
    bool open_{false};
};
