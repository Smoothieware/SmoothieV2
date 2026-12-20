#include "JobBinding.h"

#include <cstring>
#include <string>

#include "MessageQueue.h"
#include "Module.h"
#include "MotionBinding.h"
#include "OutputStream.h"
#include "Player.h"
#include "ff.h"

namespace {
// Command queue depth: xQueueCreate(10, ...) in libs/MessageQueue.cpp.
constexpr int message_queue_depth = 10;
OutputStream quiet;  // Player's replies are reported through the operation record
}  // namespace

void JobBinding::configure()
{
    DIR dir;
    sd_ = f_opendir(&dir, "/sd") == FR_OK;  // f_stat() rejects a volume root
    if (sd_) f_closedir(&dir);
}

bool JobBinding::scan(JobCore::Inventory &inventory)
{
    DIR dir;
    if (playing() || f_opendir(&dir, "/sd") != FR_OK) {
        sd_ = sd_ && playing();
        return false;
    }
    sd_ = true;
    inventory.begin();
    FILINFO info;
    char path[JobCore::max_path + 2];
    while (f_readdir(&dir, &info) == FR_OK && info.fname[0] != '\0') {
        if ((info.fattrib & (AM_DIR | AM_HID | AM_SYS)) != 0) continue;
        if (std::strlen(info.fname) + 4 > JobCore::max_path) continue;
        std::strcpy(path, "/sd/");
        std::strcat(path, info.fname);
        (void)inventory.add(path);  // invalid names are not approved
    }
    f_closedir(&dir);
    inventory.end();
    return true;
}

bool JobBinding::player_line(const OutputStream &os) { return &os == &Player::nullos; }

bool JobBinding::start(const char *path, uint64_t &size)
{
    Player *p = Player::instance;
    if (p == nullptr) return false;
    FILINFO info;
    if (f_stat(path, &info) != FR_OK) return false;
    std::string params(path);  // path_valid(): no spaces and no leading '-', so no Player option
    (void)p->play_command(params, quiet);
    if (p->current_file_handler == nullptr || !p->playing_file) return false;
    size = static_cast<uint64_t>(info.fsize);
    return true;
}

bool JobBinding::playing() const
{
    const Player *p = Player::instance;
    return p != nullptr && (p->playing_file || p->current_file_handler != nullptr);
}

// Player::suspend_command sets `suspended` at once and finishes in its
// command context (suspend_part2) when suspend_loops reaches 0.
bool JobBinding::suspended() const
{
    const Player *p = Player::instance;
    return p != nullptr && p->suspended && p->suspend_loops == 0;
}

bool JobBinding::suspend()
{
    Player *p = Player::instance;
    if (p == nullptr || p->suspended) return false;
    std::string params;
    (void)p->suspend_command(params, quiet);
    return p->suspended;
}

bool JobBinding::resume()
{
    Player *p = Player::instance;
    if (p == nullptr || !suspended()) return false;
    std::string params;
    (void)p->resume_command(params, quiet);
    return !p->suspended;
}

void JobBinding::abort()
{
    Player *p = Player::instance;
    if (p == nullptr) return;
    std::string params;  // empty: flush the queued lines in command context
    (void)p->abort_command(params, quiet);
}

bool JobBinding::aborting() const
{
    const Player *p = Player::instance;
    return p != nullptr && (p->abort_flg || p->abort_thread);
}

bool JobBinding::fence() const { return get_message_queue_space() == message_queue_depth && motion_.idle(); }

uint64_t JobBinding::bytes_played() const
{
    const Player *p = Player::instance;
    return p != nullptr ? p->played_cnt : 0;
}

bool JobBinding::halted() const { return Module::is_halted(); }
