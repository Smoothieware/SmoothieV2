// T13: configuration repository with storage fault injection (native).
#include <cstdio>
#include <cstring>
#include <map>
#include <string>

#include "SettingsRepository.h"

namespace {
int failures = 0;
#define CHECK(c)                                                         \
    do {                                                                 \
        if (!(c)) {                                                      \
            std::printf("FAIL %s:%d %s\n", __func__, __LINE__, #c);      \
            ++failures;                                                  \
        }                                                                \
    } while (0)

using SettingsRepo::Status;
namespace S = SettingsRepo;

const char *const original =
    "# user config\n"
    "[motion control]\n"
    "default_acceleration = 300   # mm/s2\n"
    "arc_segment = 0.5\n"
    "\n"
    "[planner]\n"
    "junction_deviation = 0.02\n"
    "\n"
    "[switch]\n"
    "fan.enable = true\n";

struct Runtime : S::Runtime {
    double v[16] = {500.0, 0.02, -1.0, 0.0, 32.0, 300.0, 60000.0, 60000.0, 0.0, 4000.0, 4000.0, 0.0, 0.01};
    bool refuse = false;
    int applies = 0;
    bool effective(unsigned i, double &out) const override { out = v[i]; return true; }
    bool apply(unsigned i, double x) override
    {
        if (refuse) return false;
        ++applies;
        v[i] = x;
        return true;
    }
};

// FatFS-like card. Every mutating call is one phase. fail_at: that phase
// fails once. crash_at: power lost at that phase (it and all later ones
// fail, as after a reset nothing more is written).
struct Card : S::Storage {
    std::map<std::string, std::string> files;
    bool inserted = true, read_only = false, full = false;
    int phase = 0, fail_at = -1, crash_at = -1;
    std::string open_path, buffer;
    bool pending = false;  // written but not synced/closed

    bool step()
    {
        ++phase;
        if (crash_at >= 0 && phase >= crash_at) return false;
        return phase != fail_at;
    }
    bool present() const override { return inserted; }
    Read read(const char *path, std::string &out) override
    {
        if (!inserted) return read_error;
        auto it = files.find(path);
        if (it == files.end()) return read_missing;
        out = it->second;
        return read_ok;
    }
    bool exists(const char *path) override { return files.count(path) != 0; }
    bool open_write(const char *path) override
    {
        if (!step() || read_only) return false;
        open_path = path;
        buffer.clear();
        files[path] = "";
        pending = true;
        return true;
    }
    bool write(const char *data, size_t n) override
    {
        if (!step()) return false;
        if (full) {
            buffer.append(data, n / 2);
            return false;
        }
        buffer.append(data, n);
        return true;
    }
    bool sync() override
    {
        if (!step()) return false;
        files[open_path] = buffer;
        return true;
    }
    bool close() override
    {
        const bool ok = step();
        if (ok) files[open_path] = buffer;
        pending = false;
        return ok;
    }
    bool remove(const char *path) override
    {
        if (!files.count(path)) return true;
        if (!step()) return false;
        files.erase(path);
        return true;
    }
    bool rename(const char *from, const char *to) override
    {
        if (!files.count(from) || files.count(to)) return false;
        if (!step()) return false;
        files[to] = files[from];
        files.erase(from);
        return true;
    }
};

S::Value real(double x) { return S::Value{S::kind_real, x}; }
S::Value integer(double x) { return S::Value{S::kind_integer, x}; }

void allowlist()
{
    CHECK(S::count() == 13);
    CHECK(S::find("motion.default_acceleration") == 0);
    CHECK(S::find("planner.planner_queue_size") == 4);
    CHECK(!S::meta(4).live && S::meta(0).live);
    CHECK(S::find("network.ip_address") < 0);
    CHECK(S::find("motor.alpha.step_pin") < 0);
    CHECK(S::find(nullptr) < 0);
    for (unsigned i = 0; i < S::count(); ++i) CHECK(std::strlen(S::meta(i).name) <= 32);
}

void effective_versus_file()
{
    Runtime rt;
    Card card;
    card.files[S::config_path] = original;
    S::Repository repo(rt, card);
    S::GetResult g;
    CHECK(repo.get("motion.default_acceleration", S::view_effective, 0, g) == Status::Ok);
    CHECK(g.value.number == 500.0 && std::strcmp(g.source, "runtime") == 0 && g.writable && !g.restart_required);
    CHECK(repo.get("motion.default_acceleration", S::view_persisted, 0, g) == Status::Ok);
    CHECK(g.value.number == 300.0 && std::strcmp(g.source, "config.ini") == 0 && g.persistence_supported);
    CHECK(repo.get("planner.minimum_planner_speed", S::view_persisted, 0, g) == Status::Ok);
    CHECK(g.value.number == 0.0 && std::strcmp(g.source, "default") == 0);
    CHECK(repo.get("planner.planner_queue_size", S::view_effective, 0, g) == Status::Ok);
    CHECK(g.restart_required && g.value.kind == S::kind_integer);
    CHECK(repo.get("nope", S::view_effective, 0, g) == Status::NotConfigured);
    CHECK(repo.get("planner.junction_deviation", 7, 0, g) == Status::Invalid);
    CHECK(repo.get("planner.junction_deviation", S::view_effective, g.generation + 5, g) == Status::StaleGeneration);
    card.inserted = false;
    CHECK(repo.get("planner.junction_deviation", S::view_persisted, 0, g) == Status::IoError);
    CHECK(repo.get("planner.junction_deviation", S::view_effective, 0, g) == Status::Ok && !g.persistence_supported);
}

void set_transient_and_stage()
{
    Runtime rt;
    Card card;
    card.files[S::config_path] = original;
    S::Repository repo(rt, card);
    uint32_t gen = repo.generation();
    CHECK(repo.generation() == gen);  // nothing changed
    CHECK(repo.set("planner.junction_deviation", real(0.05), gen - 1, S::mode_transient).status == Status::StaleGeneration);
    CHECK(repo.set("planner.junction_deviation", real(11), gen, S::mode_transient).status == Status::Invalid);
    CHECK(repo.set("planner.junction_deviation", integer(1), gen, S::mode_transient).status == Status::Invalid);
    CHECK(repo.set("planner.planner_queue_size", integer(31.5), gen, S::mode_stage).status == Status::Invalid);
    CHECK(repo.set("planner.junction_deviation", real(0.05), gen, 9).status == Status::Invalid);
    CHECK(repo.set("x", real(1), gen, S::mode_transient).status == Status::NotConfigured);
    CHECK(rt.applies == 0);
    CHECK(repo.set("planner.junction_deviation", real(0.05), gen, S::mode_transient).status == Status::Ok);
    CHECK(rt.v[1] == 0.05 && rt.applies == 1);
    CHECK(card.files[S::config_path] == original);  // transient: file untouched
    const uint32_t after = repo.generation();
    CHECK(after != gen);
    // Restart-required settings never change live.
    const S::Outcome live = repo.set("planner.planner_queue_size", integer(64), after, S::mode_transient);
    CHECK(live.status == Status::Unsupported && rt.v[4] == 32.0);
    rt.refuse = true;
    CHECK(repo.set("planner.minimum_planner_speed", real(1), after, S::mode_transient).status == Status::Busy);
    rt.refuse = false;
    const S::Outcome staged = repo.set("planner.planner_queue_size", integer(64), after, S::mode_stage);
    CHECK(staged.status == Status::Ok && std::strstr(staged.detail, "restart") != nullptr);
    CHECK(repo.generation() == after + 1);
    // A legacy M204 changes the effective value: the generation moves.
    const uint32_t g2 = repo.generation();
    rt.v[0] = 1000;
    CHECK(repo.generation() == g2 + 1);
}

void save_exact_keys()
{
    Runtime rt;
    Card card;
    card.files[S::config_path] = original;
    card.files[S::backup_path] = "old backup\n";
    S::Repository repo(rt, card);
    uint32_t gen = repo.generation();
    CHECK(repo.save(S::save_staged, nullptr, 0, gen).status == Status::Conflict);  // nothing staged
    CHECK(repo.set("motion.default_acceleration", real(1200), gen, S::mode_stage).status == Status::Ok);
    gen = repo.generation();
    CHECK(repo.set("planner.planner_queue_size", integer(64), gen, S::mode_stage).status == Status::Ok);
    gen = repo.generation();
    const char *names[] = {"planner.junction_deviation"};
    CHECK(repo.save(S::save_staged, names, 1, gen).status == Status::Conflict);  // not staged
    CHECK(repo.save(S::save_staged, nullptr, 0, gen - 1).status == Status::StaleGeneration);
    const S::Outcome saved = repo.save(S::save_staged, nullptr, 0, gen);
    CHECK(saved.status == Status::Ok && std::strstr(saved.detail, "restart") != nullptr);
    const std::string expected =
        "# user config\n"
        "[motion control]\n"
        "default_acceleration = 1200  # mm/s2\n"  // ConfigWriter keeps the comment, two spaces
        "arc_segment = 0.5\n"
        "\n"
        "[planner]\n"
        "junction_deviation = 0.02\n"
        "\n"
        "planner_queue_size = 64\n"  // appended after the section's blank line (mainstream ConfigWriter)
        "\n"
        "[switch]\n"
        "fan.enable = true\n";
    CHECK(card.files[S::config_path] == expected);
    if (card.files[S::config_path] != expected) std::printf("%s", card.files[S::config_path].c_str());
    CHECK(card.files[S::backup_path] == original);
    CHECK(card.files.count(S::temp_path) == 0);
    CHECK(rt.v[0] == 500.0 && rt.v[4] == 32.0);  // saving staged values does not apply them
    // Reload readback: the file view now shows the saved values.
    S::GetResult g;
    CHECK(repo.get("motion.default_acceleration", S::view_persisted, 0, g) == Status::Ok && g.value.number == 1200.0);
    CHECK(repo.get("planner.planner_queue_size", S::view_persisted, 0, g) == Status::Ok && g.value.number == 64.0);
    CHECK(g.generation != gen);
    CHECK(repo.save(S::save_staged, nullptr, 0, g.generation).status == Status::Conflict);  // staging cleared

    // EFFECTIVE mode writes the runtime value of the named settings only.
    const char *one[] = {"planner.junction_deviation"};
    rt.v[1] = 0.07;
    gen = repo.generation();
    CHECK(repo.save(S::save_effective, nullptr, 0, gen).status == Status::Invalid);
    CHECK(repo.save(S::save_effective, one, 1, gen).status == Status::Ok);
    CHECK(card.files[S::config_path].find("junction_deviation = 0.07\n") != std::string::npos);
    CHECK(card.files[S::config_path].find("default_acceleration = 1200") != std::string::npos);
    const char *nine[9] = {};
    CHECK(repo.save(S::save_effective, nine, 9, repo.generation()).status == Status::Invalid);
}

void concurrent_legacy_save()
{
    Runtime rt;
    Card card;
    card.files[S::config_path] = original;
    S::Repository repo(rt, card);
    uint32_t gen = repo.generation();
    CHECK(repo.set("planner.minimum_planner_speed", real(2), gen, S::mode_stage).status == Status::Ok);
    gen = repo.generation();
    // Legacy config-set rewrites the file between the client's read and save.
    card.files[S::config_path] = std::string(original) + "extra = 1\n";
    const std::string legacy = card.files[S::config_path];
    CHECK(repo.save(S::save_staged, nullptr, 0, gen).status == Status::StaleGeneration);
    CHECK(card.files[S::config_path] == legacy && card.files.count(S::backup_path) == 0);
    gen = repo.generation();
    CHECK(repo.save(S::save_staged, nullptr, 0, gen).status == Status::Ok);  // staging kept; retry works
    CHECK(card.files[S::config_path].find("extra = 1\n") != std::string::npos);
    CHECK(card.files[S::config_path].find("minimum_planner_speed = 2\n") != std::string::npos);
}

void card_faults()
{
    for (int fault = 0; fault < 3; ++fault) {
        Runtime rt;
        Card card;
        card.files[S::config_path] = original;
        S::Repository repo(rt, card);
        uint32_t gen = repo.generation();
        repo.set("planner.junction_deviation", real(0.1), gen, S::mode_stage);
        gen = repo.generation();
        if (fault == 0) card.inserted = false;
        if (fault == 1) card.read_only = true;
        if (fault == 2) card.full = true;
        const S::Outcome o = repo.save(S::save_staged, nullptr, 0, gen);
        CHECK(o.status == Status::IoError || (fault == 0 && o.status == Status::IoError));
        CHECK(card.files[S::config_path] == original);
        CHECK(card.files.count(S::temp_path) == 0 || fault == 0);
    }
    // Missing config.ini.
    Runtime rt;
    Card card;
    S::Repository repo(rt, card);
    uint32_t gen = repo.generation();
    repo.set("planner.junction_deviation", real(0.1), gen, S::mode_stage);
    CHECK(repo.save(S::save_staged, nullptr, 0, repo.generation()).status == Status::IoError);
    CHECK(card.files.count(S::config_path) == 0);
}

// Saves with one failing phase, then with power lost at that phase followed
// by a reboot (recover + reload). Never success on a partial save, and
// config.ini is always the original or the complete new text.
void interrupted_saves()
{
    int phases = 0;
    {
        Runtime rt;
        Card card;
        card.files[S::config_path] = original;
        card.files[S::backup_path] = "old backup\n";
        S::Repository repo(rt, card);
        repo.set("motion.default_acceleration", real(900), repo.generation(), S::mode_stage);
        CHECK(repo.save(S::save_staged, nullptr, 0, repo.generation()).status == Status::Ok);
        phases = card.phase;
    }
    CHECK(phases >= 6);  // open, write, sync, close, remove bak, 2 renames
    const std::string saved_text = []() {
        std::string t = original;
        const std::string from = "default_acceleration = 300 ", to = "default_acceleration = 900";
        t.replace(t.find(from), from.size(), to);
        return t;
    }();
    for (int crash = 0; crash < 2; ++crash) {
        for (int at = 1; at <= phases; ++at) {
            Runtime rt;
            Card card;
            card.files[S::config_path] = original;
            card.files[S::backup_path] = "old backup\n";
            S::Repository repo(rt, card);
            repo.set("motion.default_acceleration", real(900), repo.generation(), S::mode_stage);
            card.phase = 0;
            if (crash) card.crash_at = at;
            else card.fail_at = at;
            const S::Outcome o = repo.save(S::save_staged, nullptr, 0, repo.generation());
            CHECK(o.status != Status::Ok);
            if (o.status == Status::Ok) std::printf("  phase %d crash %d reported success\n", at, crash);
            if (!crash) CHECK(card.files[S::config_path] == original);  // rolled back in place
            // Reboot: power back, recover before the firmware reads config.ini.
            card.crash_at = card.fail_at = -1;
            Runtime rt2;
            S::Repository after(rt2, card);
            (void)after.recover();
            CHECK(card.files.count(S::config_path) == 1);
            CHECK(card.files[S::config_path] == original);
            CHECK(card.files.count(S::temp_path) == 0);
            S::GetResult g;
            CHECK(after.get("motion.default_acceleration", S::view_persisted, 0, g) == Status::Ok);
            CHECK(g.value.number == 300.0);
        }
    }
    // Reset after the last rename but before the reply: the new file stands.
    Card card;
    card.files[S::config_path] = saved_text;
    card.files[S::backup_path] = original;
    Runtime rt;
    S::Repository repo(rt, card);
    CHECK(!repo.recover() && card.files[S::config_path] == saved_text);
    // Reset between the two renames: config.bak is restored.
    Card gap;
    gap.files[S::backup_path] = original;
    gap.files[S::temp_path] = saved_text;
    S::Repository repo2(rt, gap);
    CHECK(repo2.recover() && gap.files[S::config_path] == original && gap.files.count(S::temp_path) == 0);
}
}  // namespace

int main()
{
    allowlist();
    effective_versus_file();
    set_transient_and_stage();
    save_exact_keys();
    concurrent_legacy_save();
    card_faults();
    interrupted_saves();
    std::printf("settings repository: %d failed checks\n", failures);
    return failures == 0 ? 0 : 1;
}
