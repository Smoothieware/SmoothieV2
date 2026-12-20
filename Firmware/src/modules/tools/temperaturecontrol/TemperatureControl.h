#pragma once

#include "Module.h"
#include "ConfigReader.h"

#include <string>

class TempSensor;
class SigmaDeltaPwm;
class GCode;
class OutputStream;
class Pin;

class TemperatureControl : public Module
{

public:
    TemperatureControl(const char *name);
    ~TemperatureControl();

    static bool load_controls(ConfigReader& cr);
    void on_halt(bool flg);
    bool request(const char *key, void *value);

    using pad_temperature_t = struct pad_temperature {
        float current_temperature;
        float target_temperature;
        int pwm;
        uint8_t tool_id;
        std::string designator;
    };

    friend class PID_Autotuner; friend class HeaterBinding; friend class ToolBinding; // micro-ROS typed heater and tool boundaries (no members added)

private:
    bool configure(ConfigReader& cr, ConfigReader::section_map_t& m, const char *name);

    void set_desired_temperature(float desired_temperature);
    float get_temperature();
    const char *get_designator() const { return designator.c_str(); }

    void thermistor_read_tick(void);
    void pid_process(float);
    void setPIDp(float p);
    void setPIDi(float i);
    void setPIDd(float d);
    void check_runaway();
    bool handle_mcode(GCode& gcode, OutputStream& os);
    bool handle_M6(GCode& gcode, OutputStream& os);
    bool handle_autopid(GCode& gcode, OutputStream& os);

    float target_temperature;
    float max_temp, min_temp;

    float preset1;
    float preset2;

    TempSensor *sensor{nullptr};
    float i_max;
    int o;
    float last_reading;
    float readings_per_second;

    SigmaDeltaPwm *heater_pin{nullptr};
    std::string designator;

    float hysteresis;
    float iTerm;
    float lastInput;
    // PID settings
    float p_factor;
    float i_factor;
    float d_factor;
    float PIDdt;


    enum RUNAWAY_TYPE {NOT_HEATING, HEATING_UP, COOLING_DOWN, TARGET_TEMPERATURE_REACHED};

    float runaway_error_range;
    uint16_t runaway_heating_timeout; // secs
    uint16_t runaway_cooling_timeout; // secs
    uint16_t runaway_timer;
    uint8_t runaway_range;

    uint8_t tool_id{0};

    uint16_t set_m_code;
    uint16_t set_and_wait_m_code;
    uint16_t get_m_code;

    // pack these to save memory
    struct {
        RUNAWAY_TYPE runaway_state: 2;
        bool use_bangbang: 1;
        bool temp_violated: 1;
        bool active: 1;
        bool readonly: 1;
        bool windup: 1;
        bool sensor_settings: 1;
        bool ponm:1;
    };
};

