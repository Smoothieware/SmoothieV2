#include "SettingsRepository.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <sstream>

#include "ConfigReader.h"
#include "ConfigWriter.h"

namespace SettingsRepo {
namespace {
// Defaults and clamps as in Robot.cpp / Planner.cpp configure() and M204/M205.
const Meta table[] = {
    {"motion.default_acceleration", "motion control", "default_acceleration", kind_real, 1.0, 100000.0, 100.0, true},
    {"planner.junction_deviation", "planner", "junction_deviation", kind_real, 0.0, 10.0, 0.05, true},
    {"planner.z_junction_deviation", "planner", "z_junction_deviation", kind_real, -1.0, 10.0, -1.0, true},
    {"planner.minimum_planner_speed", "planner", "minimum_planner_speed", kind_real, 0.0, 1000.0, 0.0, true},
    {"planner.planner_queue_size", "planner", "planner_queue_size", kind_integer, 8.0, 128.0, 32.0, false},
    {"motion.z_axis_max_speed", "motion control", "z_axis_max_speed", kind_real, 1.0, 60000.0, 300.0, true},  // mm/min
    // Restart-only (read once by Robot::configure): staged and saved, not applied live.
    {"motion.x_axis_max_speed", "motion control", "x_axis_max_speed", kind_real, 1.0, 600000.0, 60000.0, false},  // mm/min
    {"motion.y_axis_max_speed", "motion control", "y_axis_max_speed", kind_real, 1.0, 600000.0, 60000.0, false},  // mm/min
    {"motion.max_speed", "motion control", "max_speed", kind_real, 0.0, 600000.0, 0.0, false},  // mm/min, 0 disables
    {"motion.default_feed_rate", "motion control", "default_feed_rate", kind_real, 1.0, 600000.0, 4000.0, false},  // mm/min
    {"motion.default_seek_rate", "motion control", "default_seek_rate", kind_real, 1.0, 600000.0, 4000.0, false},  // mm/min
    {"motion.mm_per_arc_segment", "motion control", "mm_per_arc_segment", kind_real, 0.0, 100.0, 0.0, false},
    {"motion.mm_max_arc_error", "motion control", "mm_max_arc_error", kind_real, 0.0001, 10.0, 0.01, false},
};
constexpr unsigned table_size = sizeof table / sizeof table[0];
static_assert(table_size <= max_settings, "snapshot arrays");

uint32_t fnv(uint32_t h, const void *data, size_t n)
{
    const auto *p = static_cast<const unsigned char *>(data);
    for (size_t i = 0; i < n; ++i) h = (h ^ p[i]) * 16777619u;
    return h;
}

std::string format(const Meta &m, double v)
{
    char buf[32];
    if (m.kind == kind_integer) std::snprintf(buf, sizeof buf, "%ld", static_cast<long>(v));
    else std::snprintf(buf, sizeof buf, "%.6g", v);
    return buf;
}
}  // namespace

unsigned count() { return table_size; }
const Meta &meta(unsigned i) { return table[i < table_size ? i : 0]; }
int find(const char *name)
{
    if (name == nullptr) return -1;
    for (unsigned i = 0; i < table_size; ++i)
        if (std::strcmp(table[i].name, name) == 0) return static_cast<int>(i);
    return -1;
}

bool Repository::parse(const std::string &text, const Meta &m, double &v)
{
    std::istringstream is(text);
    ConfigReader cr(is);
    ConfigReader::section_map_t section;
    if (!cr.get_section(m.section, section)) return false;
    const char *s = cr.get_string(section, m.key, nullptr);
    if (s == nullptr) return false;
    char *end = nullptr;
    v = std::strtod(s, &end);
    return end != s;
}

// The generation changes whenever config.ini (also through the legacy
// config-set command or a file upload) or an effective value changes.
bool Repository::refresh(std::string *file)
{
    std::string text;
    uint32_t h = 2166136261u;
    bool ok = false;
    if (st_.present()) {
        const Storage::Read r = st_.read(config_path, text);
        ok = r == Storage::read_ok;
        h = fnv(h, &r, sizeof r);
        if (ok) h = fnv(h, text.data(), text.size());
    }
    for (unsigned i = 0; i < table_size; ++i) {
        double v = 0;
        const bool known = rt_.effective(i, v);
        h = fnv(h, &known, sizeof known);
        h = fnv(h, &v, sizeof v);
    }
    if (h != fingerprint_) {
        if (fingerprint_ != 0) ++generation_;
        fingerprint_ = h;
    }
    if (file != nullptr) file->swap(text);
    return ok;
}

uint32_t Repository::generation()
{
    (void)refresh(nullptr);
    return generation_;
}

Status Repository::valid(const Meta &m, const Value &v) const
{
    if (v.kind != m.kind) return Status::Invalid;
    if (!std::isfinite(v.number) || v.number < m.min || v.number > m.max) return Status::Invalid;
    if (m.kind == kind_integer && v.number != std::floor(v.number)) return Status::Invalid;
    return Status::Ok;
}

void Repository::capture(Snapshot &out)
{
    std::string text;
    out = Snapshot{};
    out.file_ok = refresh(&text);
    out.valid = true;
    out.generation = generation_;
    out.present = st_.present();
    for (unsigned i = 0; i < table_size; ++i) {
        out.effective_ok[i] = rt_.effective(i, out.effective[i]);
        out.in_file[i] = out.file_ok && parse(text, table[i], out.persisted[i]);
        if (!out.in_file[i]) out.persisted[i] = table[i].def;
    }
}

Status from_snapshot(const Snapshot &s, const char *name, uint8_t view, uint32_t expected, GetResult &out)
{
    out = GetResult{};
    const int i = find(name);
    if (i < 0) return Status::NotConfigured;
    if (view != view_effective && view != view_persisted) return Status::Invalid;
    if (!s.valid) return Status::NotReady;
    out.generation = s.generation;
    if (expected != 0 && expected != s.generation) return Status::StaleGeneration;
    const Meta &m = table[i];
    out.value.kind = m.kind;
    out.writable = true;
    out.restart_required = !m.live;
    out.persistence_supported = s.present;
    if (view == view_effective) {
        if (!s.effective_ok[i]) return Status::NotReady;
        out.value.number = s.effective[i];
        out.source = "runtime";
        return Status::Ok;
    }
    if (!s.file_ok) return Status::IoError;
    out.value.number = s.persisted[i];
    out.source = s.in_file[i] ? "config.ini" : "default";
    return Status::Ok;
}

Status Repository::get(const char *name, uint8_t view, uint32_t expected, GetResult &out)
{
    Snapshot s;
    capture(s);
    return from_snapshot(s, name, view, expected, out);
}

Outcome Repository::set(const char *name, const Value &v, uint32_t expected, uint8_t mode)
{
    const int i = find(name);
    if (i < 0) return {Status::NotConfigured, "not an allowlisted setting"};
    const Meta &m = table[i];
    if (mode != mode_transient && mode != mode_stage) return {Status::Invalid, "mode"};
    if (valid(m, v) != Status::Ok) return {Status::Invalid, "kind or range"};
    (void)refresh(nullptr);
    if (expected != generation_) return {Status::StaleGeneration, "generation changed"};
    if (mode == mode_stage) {
        staged_[i] = true;
        staged_value_[i] = v.number;
        ++generation_;
        return {Status::Ok, m.live ? "staged" : "staged; restart required"};
    }
    if (!m.live) return {Status::Unsupported, "restart required: stage and save it"};
    if (!rt_.apply(static_cast<unsigned>(i), v.number)) return {Status::Busy, "not applied"};
    (void)refresh(nullptr);  // the effective value changed
    return {Status::Ok, "applied"};
}

Outcome Repository::save(uint8_t mode, const char *const *names, unsigned n, uint32_t expected)
{
    if (mode != save_effective && mode != save_staged) return {Status::Invalid, "mode"};
    if (n > max_save) return {Status::Invalid, "too many settings"};
    if (mode == save_effective && n == 0) return {Status::Invalid, "name the settings to save"};
    bool chosen[table_size]{};
    for (unsigned k = 0; k < n; ++k) {
        const int i = find(names[k]);
        if (i < 0) return {Status::NotConfigured, "not an allowlisted setting"};
        if (mode == save_staged && !staged_[i]) return {Status::Conflict, "setting not staged"};
        chosen[i] = true;
    }
    if (mode == save_staged && n == 0)
        for (unsigned i = 0; i < table_size; ++i) chosen[i] = staged_[i];
    bool any = false, restart = false;
    for (unsigned i = 0; i < table_size; ++i) any = any || chosen[i];
    if (!any) return {Status::Conflict, "nothing staged"};
    if (!st_.present()) return {Status::IoError, "no SD card"};

    std::string text;
    const bool file = refresh(&text);
    if (expected != generation_) return {Status::StaleGeneration, "generation changed"};
    if (!file) return {Status::IoError, "config.ini unreadable"};

    for (unsigned i = 0; i < table_size; ++i) {
        if (!chosen[i]) continue;
        double v = staged_value_[i];
        if (mode == save_effective && !rt_.effective(i, v)) return {Status::NotReady, "no effective value"};
        std::istringstream in(text);
        std::ostringstream out;
        ConfigWriter cw(in, out);
        if (!cw.write(table[i].section, table[i].key, format(table[i], v).c_str())) return {Status::IoError, "edit"};
        text = out.str();
        restart = restart || !table[i].live;
    }

    const Outcome written = write_file(text);
    if (written.status != Status::Ok) {
        (void)refresh(nullptr);
        return written;
    }
    // Readback: the file now holds exactly the edited text.
    std::string back;
    if (st_.read(config_path, back) != Storage::read_ok || back != text) {
        (void)refresh(nullptr);
        return {Status::IoError, "readback mismatch"};
    }
    for (unsigned i = 0; i < table_size; ++i)
        if (chosen[i]) staged_[i] = false;
    (void)refresh(nullptr);
    return {Status::Ok, restart ? "saved; restart required" : "saved"};
}

// write config.tmp, sync, close, verify; then config.ini -> config.bak and
// config.tmp -> config.ini. A failure before the first rename leaves
// config.ini untouched; after it, config.bak is restored here or by recover().
Outcome Repository::write_file(const std::string &text)
{
    if (!st_.remove(temp_path)) return {Status::IoError, "stale config.tmp"};
    if (!st_.open_write(temp_path)) return {Status::IoError, "SD read-only or full"};
    const bool written = st_.write(text.data(), text.size()) && st_.sync();
    const bool closed = st_.close();
    std::string check;
    if (!written || !closed || st_.read(temp_path, check) != Storage::read_ok || check != text) {
        (void)st_.remove(temp_path);
        return {Status::IoError, "write failed (SD full?)"};
    }
    if (!st_.remove(backup_path) || !st_.rename(config_path, backup_path)) {
        (void)st_.remove(temp_path);
        return {Status::IoError, "backup failed"};
    }
    if (!st_.rename(temp_path, config_path)) {
        (void)st_.rename(backup_path, config_path);  // roll back; recover() at boot otherwise
        return {Status::IoError, "rename failed"};
    }
    return {Status::Ok, ""};
}

bool Repository::recover()
{
    if (!st_.present()) return false;
    if (st_.exists(config_path)) {
        if (st_.exists(temp_path)) (void)st_.remove(temp_path);  // unfinished save: never applied
        return false;
    }
    // config.ini missing: a save stopped between the two renames. config.bak
    // is the last valid user configuration (the new text never got success).
    if (!st_.exists(backup_path)) return false;
    const bool restored = st_.rename(backup_path, config_path);
    if (restored && st_.exists(temp_path)) (void)st_.remove(temp_path);
    return restored;
}
}  // namespace SettingsRepo
