#include "RosConfiguration.h"
#include "RosDomain.h"
#include <cerrno>
#include <cstdlib>
#include <set>

namespace {
bool bounded_line(std::istream &input, std::string &line, bool &too_long)
{
    line.clear();
    too_long = false;
    bool received = false;
    char c;
    while (input.get(c)) {
        received = true;
        if (c == '\n') break;
        if (line.size() < 512) line.push_back(c);
        else too_long = true;
    }
    return received;
}

std::string trim(const std::string &value)
{
    const auto first = value.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return {};
    return value.substr(first, value.find_last_not_of(" \t\r\n") - first + 1);
}

bool boolean(const std::string &text, bool &value)
{
    if (text == "true") { value = true; return true; }
    if (text == "false") { value = false; return true; }
    return false;
}

bool number(const std::string &text, unsigned long max, unsigned long &value, int base = 10)
{
    // strtoul skips control whitespace and accepts signs; require a digit
    // before it can perform either normalization or unsigned negation.
    if (text.empty() || text[0] < '0' || text[0] > '9') return false;
    char *end = nullptr;
    errno = 0;
    const auto parsed = std::strtoul(text.c_str(), &end, base);
    if (errno == ERANGE || end == text.c_str() || end != text.c_str() + text.size() || parsed > max) return false;
    value = parsed;
    return true;
}

bool ipv4(const std::string &text)
{
    size_t pos = 0;
    unsigned long octet = 0;
    for (unsigned i = 0; i < 4; ++i) {
        const auto end = text.find('.', pos);
        if ((i < 3 && end == std::string::npos) || (i == 3 && end != std::string::npos)) return false;
        const auto part = text.substr(pos, end == std::string::npos ? end : end - pos);
        for (char c : part) if (c < '0' || c > '9') return false;
        if (part.size() > 3 || !number(part, 255, octet)) return false;
        if (i == 0 && (octet == 0 || octet >= 224)) return false;
        pos = end == std::string::npos ? text.size() : end + 1;
    }
    return true;
}

bool name_valid(const std::string &name)
{
    if (name.empty() || name.size() > 32 || name[0] < 'a' || name[0] > 'z') return false;
    for (char c : name) {
        if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_')) return false;
    }
    return true;
}

RosConfigurationResult invalid(const std::string &message)
{
    RosConfigurationResult result;
    result.diagnostic = message;
    return result;
}
}

RosConfigurationResult RosConfiguration::parse(std::istream &input, bool network_enabled)
{
    RosSettings settings;
    std::set<std::string> keys;
    bool section_seen = false, active = false;
    std::string line;
    line.reserve(512);
    bool too_long = false;
    while (bounded_line(input, line, too_long)) {
        if (too_long) {
            if (active || line.find("micro-ros") != std::string::npos)
                return invalid("micro-ros configuration line too long");
            continue;
        }
        const auto comment = line.find('#');
        if (comment != std::string::npos) line.erase(comment);
        line = trim(line);
        if (line.empty()) continue;
        if (line[0] == '[') {
            const auto close = line.find(']');
            if (close == std::string::npos || !trim(line.substr(close + 1)).empty()) {
                if (active || line.find("micro-ros") != std::string::npos) return invalid("invalid section header");
                active = false;
                continue;
            }
            const auto section = line.substr(1, close - 1);
            if (section.compare(0, 9, "micro-ros") == 0 && section != "micro-ros")
                return invalid("unsupported micro-ros policy section: " + section);
            active = section == "micro-ros";
            if (active && section_seen) return invalid("duplicate micro-ros section");
            section_seen |= active;
            continue;
        }
        if (!active) continue;
        const auto equal = line.find('=');
        if (equal == std::string::npos) return invalid("invalid micro-ros setting");
        const auto key = trim(line.substr(0, equal));
        const auto value = trim(line.substr(equal + 1));
        if (key.empty() || !keys.insert(key).second) return invalid("duplicate or empty micro-ros key: " + key);
        bool *flag = nullptr;
        if (key == "enable") flag = &settings.enabled;
        else if (key == "allow_control") flag = &settings.allow_control;
        else if (key == "allow_motion") flag = &settings.allow_motion;
        else if (key == "allow_heaters") flag = &settings.allow_heaters;
        else if (key == "allow_outputs") flag = &settings.allow_outputs;
        else if (key == "allow_tools") flag = &settings.allow_tools;
        else if (key == "allow_jobs") flag = &settings.allow_jobs;
        else if (key == "allow_gcode") flag = &settings.allow_gcode;
        else if (key == "allow_config") flag = &settings.allow_config;
        if (flag) {
            if (!boolean(value, *flag)) return invalid("invalid boolean: " + key);
        } else if (key == "device_name") {
            if (!name_valid(value)) return invalid("invalid device_name");
            settings.device_name = value;
        } else if (key == "agent_address") {
            if (!ipv4(value)) return invalid("invalid agent_address");
            settings.agent_address = value;
        } else if (key == "gpio") {
            // Comma-separated [switch] names; pins come from those sections only.
            std::string::size_type start = 0;
            for (;;) {
                const auto comma = value.find(',', start);
                const auto name = trim(value.substr(start, comma == std::string::npos ? std::string::npos : comma - start));
                if (!name_valid(name) || settings.gpio_count >= RosSettings::max_gpio)
                    return invalid("gpio must list at most 8 switch names");
                for (unsigned i = 0; i < settings.gpio_count; ++i)
                    if (settings.gpio[i] == name) return invalid("duplicate gpio name: " + name);
                settings.gpio[settings.gpio_count++] = name;
                if (comma == std::string::npos) break;
                start = comma + 1;
            }
        } else if (key == "loss_policy") {
            if (value != "fault_halt") return invalid("invalid loss_policy");
            settings.loss_policy = value;
        } else {
            unsigned long parsed = 0;
            if (key == "agent_port" || key == "local_port") {
                if (!number(value, 65535, parsed) || (key == "agent_port" && !parsed)) return invalid("invalid port: " + key);
                if (key == "agent_port") settings.agent_port = static_cast<uint16_t>(parsed);
                else settings.local_port = static_cast<uint16_t>(parsed);
            } else if (key == "client_key" || key == "domain_id" || key == "lease_max_ms") {
                // Match context admission and the DDS UDP domain range.
                const auto limit = key == "domain_id" ? static_cast<unsigned long>(RosDomain::maximum_id) : static_cast<unsigned long>(UINT32_MAX);
                if (!number(value, limit, parsed, key == "client_key" ? 0 : 10)) return invalid("invalid number: " + key);
                if (key == "client_key") settings.client_key = static_cast<uint32_t>(parsed);
                else if (key == "domain_id") settings.domain_id = static_cast<uint32_t>(parsed);
                else {
                    // Contract v1 permits a stricter local lease, never a longer one.
                    if (parsed == 0 || parsed > 2000) return invalid("lease_max_ms must be between 1 and 2000");
                    settings.lease_max_ms = static_cast<uint32_t>(parsed);
                }
            } else return invalid("unknown micro-ros key: " + key);
        }
    }
    if (input.bad() || (input.fail() && !input.eof())) return invalid("configuration read failed");
    if (settings.enabled && !network_enabled) return invalid("enabled micro-ros requires networking");
    if (settings.enabled && (settings.device_name.empty() || settings.agent_address.empty() || !settings.client_key || !settings.lease_max_ms))
        return invalid("enabled micro-ros requires device name, Agent address, client key and lease limit");
    if (!settings.allow_control && (settings.allow_motion || settings.allow_heaters || settings.allow_outputs ||
                                    settings.allow_tools || settings.allow_jobs || settings.allow_gcode || settings.allow_config))
        return invalid("resource control requires allow_control");
    RosConfigurationResult result;
    result.valid = true;
    result.configuration = settings;
    return result;
}

bool ros_area_allowed(const RosSettings &settings, RosArea area, bool reduces_hazard)
{
    if (reduces_hazard) return true;
    switch (area) {
    case RosArea::None: return true;
    case RosArea::Motion: return settings.allow_motion;
    case RosArea::Heaters: return settings.allow_heaters;
    case RosArea::Outputs: return settings.allow_outputs;
    case RosArea::Tools: return settings.allow_tools;
    case RosArea::Jobs: return settings.allow_jobs;
    case RosArea::Gcode: return settings.allow_gcode;
    case RosArea::Config: return settings.allow_config;
    }
    return false;
}
