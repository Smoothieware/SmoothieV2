#pragma once

#include "Module.h"
#include "Pin.h"
#include "ConfigReader.h"
#include "OutputStream.h"

#include <string>
#include <atomic>

class GCode;
class OutputStream;
class RotaryEncoder;

class MPG : public Module {
    public:
        MPG(const char *name);
        static bool create(ConfigReader& cr);
        virtual void in_command_ctx(bool idle);

    private:
        bool configure(ConfigReader& cr, ConfigReader::section_map_t& m, const std::string& name);
        bool handle_cmd(std::string& params, OutputStream& os);
        void check_encoder();
        bool set_ppmm(GCode& gcode, OutputStream& os);
        char get_target_letter() const;
        float& get_per_pulse();
        void move_axis(int32_t d);
        void change_feedrate(int32_t d);
        void change_spindle_speed(int32_t d);

        // what the wheel is currently controlling
        enum TARGET { NO_TARGET, AXIS_TARGET, FEEDRATE_TARGET, SPINDLE_TARGET };
        TARGET target{NO_TARGET};

        float mm_per_pulse{0};          // axis: distance to move per pulse
        float percent_per_pulse{1};     // feedrate: M220 percentage change per pulse
        float speed_per_pulse{1};       // spindle: M3 S value change per pulse
        float min_speed{1};             // spindle: lowest S value the wheel can set
        float max_speed{0};             // spindle: highest S value the wheel can set, 0 means no limit
        uint8_t axis{0};
        bool shared{false};
        OutputStream nullos;            // output of the M codes we issue is not wanted
        RotaryEncoder *enc;
        volatile uint32_t last_count{0};
        std::atomic_int32_t delta_change;
};
