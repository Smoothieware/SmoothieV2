#include "SettingsBinding.h"

#include <cstdio>

#include "Dispatcher.h"
#include "OutputStream.h"
#include "Planner.h"
#include "Robot.h"

// Order of SettingsRepository.cpp's table.
bool SettingsBinding::effective(unsigned i, double &v) const
{
    Robot *robot = Robot::getInstance();
    Planner *planner = Planner::getInstance();
    if (robot == nullptr || planner == nullptr) return false;
    switch (i) {
    case 0: v = robot->get_default_acceleration(); return true;
    case 1: v = planner->xy_junction_deviation; return true;
    case 2: v = planner->z_junction_deviation; return true;
    case 3: v = planner->minimum_planner_speed; return true;
    case 4: v = planner->planner_queue_size; return true;  // as allocated at boot
    case 5: v = robot->get_z_maxfeedrate() * 60.0;  return true;  // stored in mm/s, configured in mm/min
    default: return false;
    }
}

// The same lines as from a console, so the owners' clamps apply.
bool SettingsBinding::apply(unsigned i, double v)
{
    static const char *const lines[] = {"M204 S%.6g", "M205 X%.6g", "M205 Z%.6g", "M205 S%.6g", nullptr, "M203 Z%.6g"};
    if (i >= sizeof lines / sizeof lines[0] || lines[i] == nullptr) return false;
    char line[32];
    std::snprintf(line, sizeof line, lines[i], i == 5 ? v / 60.0 : v);  // M203 takes mm/s
    static OutputStream quiet;
    return THEDISPATCHER->dispatch(line, quiet);
}

bool SettingsBinding::present() const
{
    DIR dir;
    if (f_opendir(&dir, "/sd") != FR_OK) return false;  // f_stat() rejects a volume root
    f_closedir(&dir);
    return true;
}

SettingsRepo::Storage::Read SettingsBinding::read(const char *path, std::string &out)
{
    FIL f;
    const FRESULT r = f_open(&f, path, FA_READ);
    if (r == FR_NO_FILE || r == FR_NO_PATH) return read_missing;
    if (r != FR_OK) return read_error;
    out.clear();
    char buf[256];
    UINT got = 0;
    bool ok = true;
    do {
        ok = f_read(&f, buf, sizeof buf, &got) == FR_OK;
        if (ok) out.append(buf, got);
    } while (ok && got == sizeof buf);
    ok = f_close(&f) == FR_OK && ok;
    return ok ? read_ok : read_error;
}

bool SettingsBinding::exists(const char *path)
{
    FILINFO info;
    return f_stat(path, &info) == FR_OK;
}

bool SettingsBinding::open_write(const char *path)
{
    if (open_) return false;
    open_ = f_open(&file_, path, FA_WRITE | FA_CREATE_ALWAYS) == FR_OK;  // FR_WRITE_PROTECTED, FR_DENIED: fail
    return open_;
}

bool SettingsBinding::write(const char *data, size_t n)
{
    UINT done = 0;
    return open_ && f_write(&file_, data, static_cast<UINT>(n), &done) == FR_OK && done == n;  // short: card full
}

bool SettingsBinding::sync() { return open_ && f_sync(&file_) == FR_OK; }

bool SettingsBinding::close()
{
    if (!open_) return false;
    open_ = false;
    return f_close(&file_) == FR_OK;
}

bool SettingsBinding::remove(const char *path)
{
    const FRESULT r = f_unlink(path);
    return r == FR_OK || r == FR_NO_FILE;
}

bool SettingsBinding::rename(const char *from, const char *to) { return f_rename(from, to) == FR_OK; }

void SettingsBinding::recover_at_boot()
{
    static SettingsBinding binding;  // effective() is not called by recover()
    SettingsRepo::Repository repo(binding, binding);
    if (repo.recover()) printf("micro-ros: restored /sd/config.ini from config.bak after an interrupted save\n");
}
