#pragma once

#include <cctype>
#include <cstddef>
#include <cstring>

// Classifies one console line (USB, UART, telnet, websocket, Player, button
// box, Switch input commands; all reach dispatch_line). While a ROS client
// holds the machine lease, only lines classified here as allowed run; every
// other line is refused with refusal_text. The list is deliberately short:
// unknown means refused.
namespace LegacyAdmission {

constexpr const char *refusal_text =
    "error:Busy - a ROS client holds machine control; local command refused. Use 'ros takeover' to end ROS control\n";

namespace detail {
inline bool word_is(const char *start, size_t length, const char *word)
{
    return std::strlen(word) == length && std::strncmp(start, word, length) == 0;
}

// Shell commands that only read state, plus safety stops and the ROS
// control command itself.
inline bool allowed_command(const char *start, size_t length)
{
    static const char *const words[] = {
        "help", "ls", "cat", "version", "mem", "get", "md5sum", "modules", "thermistors", "progress",
        "config-get", "net", "echo", "cd", "ros", "abort", "$#", "$G", "$I", "$S",
    };
    for (const char *word : words)
        if (word_is(start, length, word)) return true;
    return false;
}

// G/M codes that only report, plus local halt and halt recovery.
inline bool allowed_code(char letter, unsigned code)
{
    if (letter != 'M') return false;
    switch (code) {
    case 20: case 27: case 105: case 114: case 115: case 119: case 503:  // reports
    case 112: case 999:                                                  // halt, clear halt
        return true;
    default:
        return false;
    }
}
}  // namespace detail

// True if this line may run while a ROS client holds the lease.
inline bool allowed_under_ros(const char *line)
{
    while (*line == ' ' || *line == '\t') ++line;
    if (*line == '\0' || *line == ';' || *line == '(') return true;  // nothing to run
    if (std::islower(static_cast<unsigned char>(*line)) || *line == '$') {
        size_t length = 0;
        while (line[length] && line[length] != ' ' && line[length] != '\t') ++length;
        return detail::allowed_command(line, length);
    }
    // G-code: every G/M word must be allowed (multi-code and unspaced lines
    // too; fail closed). Parenthesised comments are skipped, ';' ends the line.
    bool any = false;
    for (const char *p = line; *p; ++p) {
        if (*p == ';') break;
        if (*p == '(') {
            while (*p && *p != ')') ++p;
            if (!*p) break;
            continue;
        }
        const char letter = static_cast<char>(std::toupper(static_cast<unsigned char>(*p)));
        if ((letter != 'G' && letter != 'M') || !std::isdigit(static_cast<unsigned char>(p[1]))) continue;
        unsigned code = 0;
        const char *q = p + 1;
        while (std::isdigit(static_cast<unsigned char>(*q))) code = code * 10 + static_cast<unsigned>(*q++ - '0');
        if (!detail::allowed_code(letter, code)) return false;
        any = true;
        p = q - 1;
    }
    return any;
}

// Callers that bypass the lease check (dispatch_line hook).
struct Route {
    bool core_started;   // false during startup and configuration: no owner can exist
    bool ros_executing;  // nested dispatch from a ROS adapter
    bool uploading;      // M28 upload opened before the lease; M29 closes it
    bool ros_job_line;   // a line of a ROS job streamed by Player
};
inline bool admitted_without_lease(const Route &r, const char *line)
{
    return !r.core_started || r.ros_executing || r.uploading || r.ros_job_line || allowed_under_ros(line);
}

}  // namespace LegacyAdmission
