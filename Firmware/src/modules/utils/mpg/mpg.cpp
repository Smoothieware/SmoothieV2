#include "mpg.h"

#include "ConfigReader.h"
#include "SlowTicker.h"
#include "Consoles.h"
#include "Dispatcher.h"
#include "GCode.h"
#include "RotaryEncoder.h"
#include "Pin.h"
#include "OutputStream.h"
#include "Robot.h"
#include "StepperMotor.h"
#include "Conveyor.h"

#include <cmath>

#define enable_key "enable"
#define enca_pin_key "enca_pin"
#define encb_pin_key "encb_pin"
#define mmpp_key "mmperpulse"
#define ppp_key "percentperpulse"
#define spp_key "speedperpulse"
#define min_speed_key "minspeed"
#define max_speed_key "maxspeed"

REGISTER_MODULE(MPG, MPG::create)

bool MPG::create(ConfigReader& cr)
{
    printf("DEBUG: configure MPG(s)\n");

    ConfigReader::sub_section_map_t ssmap;
    if(!cr.get_sub_sections("mpg", ssmap)) {
        printf("INFO: configure-mpg: no mpg section found\n");
        return false;
    }

    int cnt = 0;
    bool have_shared = false;
    bool have_axis = false;
    for(auto& i : ssmap) {
        // foreach mpg
        std::string name = i.first;
        auto& m = i.second;
        if(cr.get_bool(m, enable_key, false)) {
            // feedrate and spindle MPGs can be used with either, but shared and axis MPGs cannot be mixed
            bool is_axis = (name != "shared" && name != "feedrate" && name != "spindle");
            if((name == "shared" && have_axis) || (is_axis && have_shared)) {
                printf("ERROR: Cannot mix shared and axis MPGs\n");
                continue;
            }

            MPG *t = new MPG(name.c_str());
            if(t->configure(cr, m, name)) {
                ++cnt;
                if(name == "shared") have_shared = true;
                if(is_axis) have_axis = true;
            } else {
                printf("WARNING: failed to configure MPG %s\n", name.c_str());
                delete t;
            }
        }
    }

    printf("INFO: %d mpg(s) loaded\n", cnt);
    return cnt > 0;
}

MPG::MPG(const char *name) : Module("mpg", name)
{
}

// configure each instance of MPG, one instance per axis under control,
// unless shared in which case there can only be one,
// plus optionally one instance for the feedrate and one for the spindle speed
bool MPG::configure(ConfigReader& cr, ConfigReader::section_map_t& m, const std::string& name)
{
    // foreach axis, name needs to be x,y,z,a,b,c or shared, feedrate or spindle
    // check it is a valid axis designation
    if(name == "shared") {
        shared = true;
        target = NO_TARGET; // nothing selected
    } else if(name == "feedrate") {
        shared = false;
        target = FEEDRATE_TARGET;

        percent_per_pulse = cr.get_float(m, ppp_key, 1.0F);
        if(percent_per_pulse <= 0) {
            printf("ERROR: configure-mpg %s: percent per pulse must be > 0\n", name.c_str());
            return false;
        }
        printf("INFO: configure-mpg %s: percent per pulse is set to %1.4f\n", name.c_str(), percent_per_pulse);
    } else if(name == "spindle") {
        shared = false;
        target = SPINDLE_TARGET;

        speed_per_pulse = cr.get_float(m, spp_key, 1.0F);
        min_speed = cr.get_float(m, min_speed_key, 1.0F);
        max_speed = cr.get_float(m, max_speed_key, 0.0F);
        if(speed_per_pulse <= 0) {
            printf("ERROR: configure-mpg %s: speed per pulse must be > 0\n", name.c_str());
            return false;
        }
        printf("INFO: configure-mpg %s: speed per pulse is set to %1.4f\n", name.c_str(), speed_per_pulse);
    } else {
        shared = false;
        target = AXIS_TARGET;
        if(name.size() != 1 || name.find_first_of("xyzabc") == name.npos) {
            printf("ERROR: configure-dro: axis %s is not one of xyzabc or shared\n", name.c_str());
            return false;
        }
        // convert to axis 0-5
        char c = name[0];
        int n = c - 'x';
        if(n < 0) n = c - 'a';
        if(n >= X_AXIS && n < Robot::getInstance()->get_number_registered_motors()) {
            axis = n;
        } else {
            printf("ERROR: configure-dro: illegal axis %s, %d\n", name.c_str(), n);
            return false;
        }

        // see if a default mm per pulse is defined
        mm_per_pulse = cr.get_float(m, mmpp_key, -1);
        if(mm_per_pulse <= 0) {
            // calculate the default by using the minimum resolution of the axis to 4 dp
            float spmm = Robot::getInstance()->actuators[axis]->get_steps_per_mm();
            mm_per_pulse = 1.0F / spmm;
            // round to 4dp
            float f = mm_per_pulse + 0.000055555F; // round up 4dp
            mm_per_pulse = ((float)((int)(f * 10000.0F))) / 10000.0F; // take 4 dp and truncate
        }
        printf("INFO: configure-mpg %s: mm per pulse is set to %1.4f\n", name.c_str(), mm_per_pulse);
    }

    // pin1 and pin2 must be interrupt capable pins that have not already got interrupts assigned for that line number
    Pin *pin1, *pin2;
    pin1 = new Pin(cr.get_string(m, enca_pin_key , "nc"));
    pin2 = new Pin(cr.get_string(m, encb_pin_key , "nc"));

    enc = new RotaryEncoder(*pin1, *pin2, std::bind(&MPG::check_encoder, this));
    if(!enc->setup()) {
        printf("ERROR: configure-mpg %s: enca and/or encb pins are not valid interrupt pins\n", name.c_str());
        delete pin1;
        delete pin2;
        delete enc;
        return false;
    }


// reset encoder state for new axis
         last_count = enc->get_count();
        delta_change.store(0);

    // set this so the command ctx ll back gets called
    want_command_ctx = true;

    // register gcodes and mcodes
    using std::placeholders::_1;
    using std::placeholders::_2;
    Dispatcher::getInstance()->add_handler(Dispatcher::MCODE_HANDLER, 922, std::bind(&MPG::set_ppmm, this, _1, _2));

    return true;
}

// returns the letter M922 uses for the current target, 0 if there is none
char MPG::get_target_letter() const
{
    switch(target) {
        case AXIS_TARGET:
            if(axis >= X_AXIS && axis <= Z_AXIS) return 'X' + axis;
            if(axis >= A_AXIS && axis <= C_AXIS) return 'A' + axis - A_AXIS;
            return 0;
        case FEEDRATE_TARGET: return 'F';
        case SPINDLE_TARGET: return 'S';
        default: return 0;
    }
}

// returns the amount to change the current target by per pulse
float& MPG::get_per_pulse()
{
    switch(target) {
        case FEEDRATE_TARGET: return percent_per_pulse;
        case SPINDLE_TARGET: return speed_per_pulse;
        default: return mm_per_pulse;
    }
}

// set the amount to change per pulse via a M922 code,
// the argument is the axis (XYZABC) for a distance in mm, F for the feedrate percentage, or S for the spindle speed
// when shared, this also selects what the MPG controls
bool MPG::set_ppmm(GCode& gcode, OutputStream& os)
{
    char a;
    if(shared) {
        if(gcode.get_num_args() > 1) {
            os.printf("only one axis, F or S can be specified\n");
            return false;
        }

        if(gcode.get_num_args() == 0) {
            target = NO_TARGET; // disable all axis
            return true;
        }

        if(gcode.has_arg('X')) { a = 'X'; axis = X_AXIS; target = AXIS_TARGET; }
        else if(gcode.has_arg('Y')) { a = 'Y'; axis = Y_AXIS; target = AXIS_TARGET; }
        else if(gcode.has_arg('Z')) { a = 'Z'; axis = Z_AXIS; target = AXIS_TARGET; }
        else if(gcode.has_arg('A')) { a = 'A'; axis = A_AXIS; target = AXIS_TARGET; }
        else if(gcode.has_arg('B')) { a = 'B'; axis = B_AXIS; target = AXIS_TARGET; }
        else if(gcode.has_arg('C')) { a = 'C'; axis = C_AXIS; target = AXIS_TARGET; }
        else if(gcode.has_arg('F')) { a = 'F'; target = FEEDRATE_TARGET; }
        else if(gcode.has_arg('S')) { a = 'S'; target = SPINDLE_TARGET; }
        else {
            os.printf("Arg must be one of XYZABCFS");
            return false;
        }

        // reset encoder state for new target
        last_count = enc->get_count();
        delta_change.store(0);

    } else {
        a = get_target_letter();
        if(a == 0) return false;
    }

    if(gcode.has_arg(a)) {
        float& per_pulse = get_per_pulse();
        per_pulse = gcode.get_arg(a); // amount to change per pulse
        if(per_pulse <= 0) {
            os.printf("per pulse (%f) for %c must be > 0.0\n", per_pulse, a);
            if(shared) target = NO_TARGET; // disable as invalid per pulse
        } else {
            os.printf("per pulse for %c = %f\n", a, per_pulse);
        }
        return true;
    }

    return false;
}

// this gets called in command thread to apply the accumulated encoder movement to whatever is being controlled
void MPG::in_command_ctx(bool idle)
{
    if(target == NO_TARGET) return; // all disabled

    // get any accumulated encoder movement
    int32_t d = delta_change.exchange(0);
    if(d == 0) return;

    switch(target) {
        case AXIS_TARGET: move_axis(d); break;
        case FEEDRATE_TARGET: change_feedrate(d); break;
        case SPINDLE_TARGET: change_spindle_speed(d); break;
        default: break;
    }
}

// issue the delta_move()
void MPG::move_axis(int32_t d)
{
    int n_motors = Robot::getInstance()->get_number_registered_motors();
    if(axis >= n_motors) return;

    float delta[n_motors];
    for (int i = 0; i < n_motors; ++i) {
        delta[i] = NAN;
    }

    // amount to move
    delta[axis] = d * mm_per_pulse;
    // always move at the maximum rate for the axis
    float fr = Robot::getInstance()->actuators[axis]->get_max_rate();
    Robot::getInstance()->delta_move(delta, fr, n_motors);
}

// issue a M220 to change the feedrate override, Robot limits the result to its allowed range
void MPG::change_feedrate(int32_t d)
{
    // Robot holds the override as seconds per minute, M220 sets it as a percentage
    float percent = 6000.0F / Robot::getInstance()->get_seconds_per_minute();
    percent += d * percent_per_pulse;
    THEDISPATCHER->dispatch(nullos, 'M', 220, 'S', percent, 0);
}

// issue a M3 to change the spindle speed
void MPG::change_spindle_speed(int32_t d)
{
    // M5 sets S to 0, so the spindle is off and must not be turned on by the MPG
    float speed = Robot::getInstance()->get_s_value();
    if(speed <= 0) return;

    speed += d * speed_per_pulse;
    if(speed < min_speed) speed = min_speed;
    if(max_speed > 0 && speed > max_speed) speed = max_speed;
    THEDISPATCHER->dispatch(nullos, 'M', 3, 'S', speed, 0);
}

// interrupt handler
void MPG::check_encoder()
{
    uint32_t cnt = enc->get_count();
    // handle wrap around
    uint32_t qemax = 0XFFFFFFFF;
    uint32_t delta = 0;
    int sign = 1;

    // handle encoder wrap around and get encoder pulses since last read
    if(cnt < last_count && (last_count - cnt) > (qemax / 2)) {
        delta = (qemax - last_count) + cnt + 1;
        sign = 1;
    } else if(cnt > last_count && (cnt - last_count) > (qemax / 2)) {
        delta = (qemax - cnt) + last_count + 1;
        sign = -1;
    } else if(cnt > last_count) {
        delta = cnt - last_count;
        sign = 1;
    } else if(cnt < last_count) {
        delta = last_count - cnt;
        sign = -1;
    }
    last_count = cnt;

    int32_t d = sign * delta;

    if(d != 0) {
        delta_change.fetch_add(d);
    }
}

/*
    example config.ini entry:-

    [mpg]
    x.enable = true
    x.enca_pin = PF10^  # must be an interrupt pin that the line number (10) is unused
    x.encb_pin = PF6^   # must be an interrupt pin that the line number (6) is unused
    x.mmperpulse = 0.01 # optionally set the default mm per pulse to move defaults to resolution of axis

    y.enable = true
    y.enca_pin = PA3^
    y.encb_pin = PA4^

    OR
    shared.enable = true
    shared.enca_pin = PF10^  # must be an interrupt pin that the line number (10) is unused
    shared.encb_pin = PF6^   # must be an interrupt pin that the line number (6) is unused
    # then an axis is enabled by setting the mmperpulse with M922 X0.01
    # it can be disabled with M922 and no arguments
    # otherwise it stays enabled until a different axis is enabled
    # shared can also control the feedrate override with M922 F1 (percent per pulse, sent as M220),
    # or the spindle speed with M922 S10 (S value per pulse, sent as M3)

    OR (can be used with either of the above) dedicated wheels for the feedrate override and the spindle speed
    feedrate.enable = true
    feedrate.enca_pin = PA5^
    feedrate.encb_pin = PA6^
    feedrate.percentperpulse = 1   # optionally set the M220 percentage change per pulse, defaults to 1

    spindle.enable = true
    spindle.enca_pin = PA7^
    spindle.encb_pin = PA8^
    spindle.speedperpulse = 10     # optionally set the S value change per pulse, defaults to 1
    spindle.minspeed = 100         # optionally set the lowest S value, defaults to 1
    spindle.maxspeed = 24000       # optionally set the highest S value, defaults to no limit
    # the spindle wheel only changes the speed while the spindle is on (after M3 S...)
*/
