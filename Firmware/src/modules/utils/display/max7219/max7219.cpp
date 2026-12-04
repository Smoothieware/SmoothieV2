/**
 * code to talk to a Max7219 driving an 8 digit 7 segment display, bit banged or
 * using hardware SPI
 * Ported from the example for pico...
 */

#include "max7219.h"
#include "ConfigReader.h"
#include "Pin.h"
#include "benchmark_timer.h"
#include "DisplayBus.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include <cstring>

const uint8_t CMD_NOOP = 0;
const uint8_t CMD_DIGIT0 = 1; // Goes up to 8, for each line, 0 is on the right
const uint8_t CMD_DECODEMODE = 9;
const uint8_t CMD_BRIGHTNESS = 10;
const uint8_t CMD_SCANLIMIT = 11;
const uint8_t CMD_SHUTDOWN = 12;
const uint8_t CMD_DISPLAYTEST = 15;

const uint8_t CHAR_MINUS = 0x0A; // code B font
const uint8_t CHAR_BLANK = 0x0F;
const uint8_t DECIMAL_POINT = 0x80;

// noise on the wires can corrupt any register, so everything is rewritten this often
#define REFRESH_MS 1000


#define enable_key "enable"
#define clk_pin_key "clk"
#define mosi_pin_key "mosi"
#define cs_pin_key "cs"
#define cascaded_key "cascaded"
#define interface_key "interface"

REGISTER_MODULE(MAX7219, MAX7219::create)

bool MAX7219::create(ConfigReader& cr)
{
    printf("DEBUG: configure MAX7219 display\n");
    MAX7219 *st = new MAX7219();
    if(!st->configure(cr)) {
        printf("INFO: MAX7219 not enabled\n");
        delete st;
    }
    return true;
}

MAX7219::MAX7219() : Module("max7219")
{
    plock = (void*)xSemaphoreCreateMutex();
}

MAX7219::~MAX7219()
{
    if(clk != nullptr) {
        delete clk;
    }
    if(mosi != nullptr) {
        delete mosi;
    }

    for(auto cs : cs_list) {
        if(cs != nullptr) {
            delete cs;
        }
    }
    if(plock != nullptr) {
        vSemaphoreDelete(plock);
    }
}

bool MAX7219::configure(ConfigReader& cr)
{
    ConfigReader::section_map_t m;
    if(!cr.get_section("max7219", m)) return false;

    if(!cr.get_bool(m, enable_key, false)) {
        return false;
    }

    // if displays are cascaded or need individual cs pins
    cascaded = cr.get_int(m, cascaded_key, 0);
    if(cascaded != 0 && (cascaded < 2 || cascaded > MAX_DISPLAYS)) {
        printf("ERROR: config_max7219: cascaded must be 0 or 2 to %d\n", MAX_DISPLAYS);
        return false;
    }

    std::string interface = cr.get_string(m, interface_key, "bitbang");
    if(interface != "bitbang" && interface != "spi") {
        printf("ERROR: config_max7219: interface must be bitbang or spi, not %s\n", interface.c_str());
        return false;
    }

    if(cascaded != 0) {
        // just one cs pin for all displays
        std::string cs_pin = cr.get_string(m, cs_pin_key, "nc");
        Pin *cs = new Pin(cs_pin.c_str(), Pin::AS_OUTPUT_ON); // set high on creation
        if(!cs->connected()) {
            printf("ERROR: config_max7219: cascaded mode requires a cs pin to be defined\n");
            delete cs;
            return false;
        }
        cs_list.push_back(cs);
        printf("DEBUG: config_max7219: cascaded cs pin: %s\n", cs->to_string().c_str());
    }

    if(interface == "spi") {
        // clk and mosi must be SCK and MOSI of one SPI. The bus can be shared as the
        // MAX7219 only takes in data when CS rises
        bus = DisplayBus::attach(cr.get_string(m, clk_pin_key, "PA5"),
                                 cr.get_string(m, mosi_pin_key, "PB5"), 8, false, false);
        if(bus == nullptr) {
            printf("ERROR: config_max7219: hardware SPI is not available\n");
            return false;
        }
        return true;
    }

    std::string clk_pin = cr.get_string(m, clk_pin_key, "nc");
    clk = new Pin(clk_pin.c_str(), Pin::AS_OUTPUT_OFF); // set low on creation
    if(!clk->connected()) {
        printf("ERROR: config_max7219: spi clk pin %s is invalid\n", clk_pin.c_str());
        return false;
    }
    printf("DEBUG: config_max7219: spi clk pin: %s\n", clk->to_string().c_str());

    std::string mosi_pin = cr.get_string(m, mosi_pin_key, "nc");
    mosi = new Pin(mosi_pin.c_str(), Pin::AS_OUTPUT_OFF); // set low on creation
    if(!mosi->connected()) {
        printf("ERROR: config_max7219: spi mosi pin %s is invalid\n", mosi_pin.c_str());
        return false;
    }
    printf("DEBUG: config_max7219: spi mosi pin: %s\n", mosi->to_string().c_str());

    return true;
}

int MAX7219::add_instance(const char *cs_pin)
{
    if(cascaded > 0) {
        printf("ERROR: max7219.add_instance(): cannot add_instance for cascaded displays\n");
        return -1;
    }

    if((int)cs_list.size() >= MAX_DISPLAYS) {
        printf("ERROR: max7219.add_instance(): only %d displays are supported\n", MAX_DISPLAYS);
        return -1;
    }

    Pin *cs = new Pin(cs_pin, Pin::AS_OUTPUT_ON); // set high on creation
    if(!cs->connected()) {
        printf("ERROR: max7219.add_instance(): spi cs pin %s is invalid\n", cs_pin);
        delete cs;
        return -1;
    }
    int id = cs_list.size();
    cs_list.push_back(cs);
    printf("DEBUG: max7219.add_instance(): id %d, cs pin: %s\n", id, cs->to_string().c_str());
    return id;
}

bool MAX7219::lock()
{
    if(plock != nullptr) {
        // take lock
        uint32_t t = 0; // pdMS_TO_TICKS(10);
        if(xSemaphoreTake(plock, t) != pdTRUE) {
            return false;
        }
    }

    return true;
}

void MAX7219::unlock()
{
    if(plock != nullptr) {
        // release lock
        xSemaphoreGive(plock);
    }
}

void MAX7219::spi_write(uint16_t v)
{
    for (int b = 15; b >= 0; --b) {
        mosi->set(((v >> b) & 0x01) != 0);
        benchmark_timer_wait_ns(25);
        clk->set(true);
        benchmark_timer_wait_ns(50);
        clk->set(false);
        benchmark_timer_wait_ns(50);
    }
}

void MAX7219::cs_select(int id, bool flg)
{
    if(cascaded > 0) id = 0;
    cs_list[id]->set(!flg);
}

// write to specified display, the other displays get NOP
// All words are sent within one CS low period and are latched when it rises
void MAX7219::write_register_to(int disp, uint8_t reg, uint8_t data)
{
    // the first word sent ends up in the display furthest along the chain
    uint8_t buf[MAX_DISPLAYS * 2];
    size_t n = 0;
    int chain = cascaded > 0 ? cascaded : 1;
    for (int i = chain - 1; i >= 0; --i) {
        bool us = cascaded == 0 || disp == i;
        buf[n++] = us ? reg : CMD_NOOP;
        buf[n++] = us ? data : 0;
    }

    // SPI mode 0, MSB first. Take the bus before selecting
    if(bus != nullptr && !bus->begin(8, 0, false)) return;

    cs_select(disp, true);
    benchmark_timer_wait_ns(50);
    if(bus != nullptr) {
        bus->write(buf, n);
    } else {
        for (size_t i = 0; i < n; i += 2) {
            spi_write((buf[i] << 8) | buf[i + 1]);
        }
    }
    benchmark_timer_wait_ns(50);
    cs_select(disp, false);
    benchmark_timer_wait_ns(50); // minimum CS high time

    if(bus != nullptr) bus->end();
}

void MAX7219::write_register(int id, uint8_t reg, uint8_t data)
{
    if(id < 0 || id >= count()) return;
    write_register_to(id, reg, data);
}

// all the setup registers, safe to repeat while the display is running
void MAX7219::write_control(int id)
{
    write_register(id, CMD_DISPLAYTEST, 0);
    write_register(id, CMD_SCANLIMIT, NDIGITS - 1);
    write_register(id, CMD_DECODEMODE, 255);
    write_register(id, CMD_BRIGHTNESS, 8);
    write_register(id, CMD_SHUTDOWN, 1);
}

// update the digits that differ from what the display already shows
void MAX7219::write_digits(int id, const uint8_t *digits)
{
    if(id < 0 || id >= count()) return;
    refresh_if_due();
    for (int i = 0; i < NDIGITS; ++i) {
        if(!inited || shadow[id][i] != digits[i]) {
            shadow[id][i] = digits[i];
            write_register(id, CMD_DIGIT0 + i, digits[i]);
        }
    }
}

void MAX7219::refresh_if_due()
{
    if(!inited) return;
    uint32_t now = xTaskGetTickCount();
    if(now - last_refresh < pdMS_TO_TICKS(REFRESH_MS)) return;
    last_refresh = now;

    for (int i = 0; i < count(); ++i) {
        write_control(i);
        for (int d = 0; d < NDIGITS; ++d) {
            write_register(i, CMD_DIGIT0 + d, shadow[i][d]);
        }
    }
}

// displays integer right aligned
// if negative displays '-' in first digit
// if leading_zeroes is true then 0 is displayed in left digits
// otherwise blanks
void MAX7219::display_int(int id, int32_t num, bool leading_zeros)
{
    uint8_t digits[NDIGITS];
    int ndigits = NDIGITS;
    // unsigned so that the most negative number can be negated
    uint32_t n = num;
    if(num < 0) {
        n = -n;
        digits[7] = CHAR_MINUS;
        ndigits = 7;
    }

    for (int i = 0; i < ndigits; i++) {
        // start at right most digit and work to the left, zero still shows one 0
        if(n != 0 || i == 0 || leading_zeros) {
            digits[i] = n % 10;
            n /= 10;
        } else {
            digits[i] = CHAR_BLANK;
        }
    }
    write_digits(id, digits);
}

// display a float to 3dp
void MAX7219::display_float3(int id, float num)
{
    uint8_t digits[NDIGITS];
    int ndigits = NDIGITS;
    if(num < 0) {
        num = -num;
        digits[7] = CHAR_MINUS;
        ndigits = 7;
    }

    // 5 integer digits, or 4 with a sign. Rather than silently dropping the top
    // digits show dashes when it does not fit (also catches NaN)
    if(!(num < (ndigits == NDIGITS ? 99999.999F : 9999.999F))) {
        memset(digits, CHAR_MINUS, sizeof(digits));
        write_digits(id, digits);
        return;
    }

    float f = num + 0.00055555F; // round up 3dp
    int32_t fi = f * 1000; // take 3 dp and truncate

    // right most 3 digits are the fraction
    for (int i = 0; i < 3; ++i) {
        digits[i] = fi % 10;
        fi /= 10;
    }

    // next digit has decimal point
    digits[3] = (fi % 10) | DECIMAL_POINT;
    fi /= 10;

    for (int i = 4; i < ndigits; ++i) {
        if(fi == 0) {
            // blank rest of digits
            digits[i] = CHAR_BLANK;
        } else {
            digits[i] = fi % 10;
            fi /= 10;
        }
    }
    write_digits(id, digits);
}

// blanks display
void MAX7219::clear(int id)
{
    if(id < 0 || id >= count()) return;
    // unconditional, the display content is unknown at power up
    memset(shadow[id], CHAR_BLANK, NDIGITS);
    for (int i = 0; i < NDIGITS; i++) {
        write_register(id, CMD_DIGIT0 + i, CHAR_BLANK);
    }
}

void MAX7219::init()
{
    for (int i = 0; i < count(); ++i) {
        // Send init sequence to all devices, blank them before they light up
        write_register(i, CMD_SHUTDOWN, 0);
        clear(i);
        write_control(i);
    }
    last_refresh = xTaskGetTickCount();
    inited = true;
}

/*
    example config.ini entry:-

# for cascaded modules, bit banged (default)...
[max7219]
enable = true
clk = PJ7
mosi = PE8
cascaded = 3
cs = PE4

# for modules with a chip select each... Caller specifies cs pin
[max7219]
enable = true
clk = PJ7
mosi = PE8

# hardware SPI: clk and mosi must be SCK and MOSI of one SPI (see lathe.md),
# PA5 and PB5 if left out
# NOTE not yet tested on hardware. The MAX7219 runs from 5V and wants 3.5V logic
# highs, so buffer CLK, DIN and CS with a 74AHCT125 or similar. If the bus is
# shared with a TM1638, PB5 is open drain and keeps its pullup to 5V
[max7219]
enable = true
interface = spi
cascaded = 2
cs = PE4

*/
