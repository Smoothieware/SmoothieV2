#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include "CommandContracts.h"

// ROS configuration repository (T13). Free of firmware types: the runtime
// values and the SD card are reached through the two interfaces below, so
// every storage phase can be failed in native tests.
//
// Only allowlisted settings exist. Live ones are applied with the legacy
// G-code that owns them; restart-required ones only change the file. Pins,
// clocks and the Ethernet PHY are never settable.
namespace SettingsRepo {
using SmoothieCommand::Status;

constexpr uint8_t kind_bool = 1, kind_integer = 2, kind_real = 3, kind_text = 4;
constexpr uint8_t view_effective = 1, view_persisted = 2;  // GetSetting.view
constexpr uint8_t mode_transient = 1, mode_stage = 2;      // SetSetting.mode
constexpr uint8_t save_effective = 1, save_staged = 2;     // SaveSettings.mode
constexpr unsigned max_save = 8;

constexpr const char *config_path = "/sd/config.ini";
constexpr const char *temp_path = "/sd/config.tmp";
constexpr const char *backup_path = "/sd/config.bak";

struct Meta {
    const char *name;      // ROS id
    const char *section;   // config.ini section
    const char *key;
    uint8_t kind;          // kind_integer or kind_real
    double min, max, def;  // def: the firmware default when the key is absent
    bool live;             // false: restart required
};
unsigned count();
const Meta &meta(unsigned i);
int find(const char *name);  // -1: not on the allowlist

struct Value {
    uint8_t kind;
    double number;  // integer settings hold whole numbers
};

class Runtime {
public:
    virtual bool effective(unsigned i, double &v) const = 0;  // current firmware value
    virtual bool apply(unsigned i, double v) = 0;             // live settings only
protected:
    ~Runtime() = default;
};

class Storage {
public:
    enum Read : uint8_t { read_ok, read_missing, read_error };
    virtual bool present() const = 0;
    virtual Read read(const char *path, std::string &out) = 0;
    virtual bool exists(const char *path) = 0;
    virtual bool open_write(const char *path) = 0;  // create or truncate
    virtual bool write(const char *data, size_t n) = 0;  // false on a short write
    virtual bool sync() = 0;
    virtual bool close() = 0;
    virtual bool remove(const char *path) = 0;   // false if it exists and stays
    virtual bool rename(const char *from, const char *to) = 0;  // fails if `to` exists (FatFS)
protected:
    ~Storage() = default;
};

struct GetResult {
    uint32_t generation;
    Value value;
    const char *source;  // "runtime", "config.ini", "default", "staged"
    bool writable, restart_required, persistence_supported;
};

// What config/get needs, captured on the command thread (FatFS) and read by
// the ROS task.
constexpr unsigned max_settings = 16;
struct Snapshot {
    bool valid;                  // captured at least once
    uint32_t generation;
    bool present, file_ok;
    bool effective_ok[max_settings], in_file[max_settings];
    double effective[max_settings], persisted[max_settings];
};
Status from_snapshot(const Snapshot &s, const char *name, uint8_t view, uint32_t expected, GetResult &out);

struct Outcome {
    Status status;
    const char *detail;  // static text
};

class Repository {
public:
    Repository(Runtime &rt, Storage &st) : rt_(rt), st_(st) {}
    // Boot: finish or roll back a save interrupted by a reset. Before the
    // firmware reads config.ini. Returns true if a file was restored.
    bool recover();
    uint32_t generation();  // refreshes from the file and the runtime first
    Status get(const char *name, uint8_t view, uint32_t expected, GetResult &out);
    Outcome set(const char *name, const Value &v, uint32_t expected, uint8_t mode);
    Outcome save(uint8_t mode, const char *const *names, unsigned n, uint32_t expected);
    void reload() { (void)generation(); }
    void capture(Snapshot &out);

private:
    bool refresh(std::string *file);
    static bool parse(const std::string &text, const Meta &m, double &v);
    Status valid(const Meta &m, const Value &v) const;
    Outcome write_file(const std::string &text);
    Runtime &rt_;
    Storage &st_;
    uint32_t generation_{1};
    uint32_t fingerprint_{0};
    bool staged_[max_settings]{};
    double staged_value_[max_settings]{};
};
}  // namespace SettingsRepo
