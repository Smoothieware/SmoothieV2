// Model 1 type TM1638 7 segment LED display
// Ported from https://github.com/gavinlyonsrepo/TM1638plus

#include "TM1638.h"

#include "ConfigReader.h"
#include "SlowTicker.h"
#include "main.h"
#include "DisplayBus.h"
#include "benchmark_timer.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include <cstring>

#define enable_key "enable"
#define clock_pin_key "clock_pin"
#define data_pin_key "data_pin"
#define strobe_pin_key "strobe_pin"
#define interface_key "interface"

/*
    example config.ini entries:-

# bit banged (default), any three pins
[tm1638]
enable = true
clock_pin = PJ11
data_pin = PJ6         # add 'o' for open drain with an external pullup to 5V
strobe_pin = PJ9

# hardware SPI: clock_pin and data_pin must be SCK and MOSI of one SPI
# (see lathe.md), PA5 and PB5 if left out
[tm1638]
enable = true
interface = spi        # NOTE not yet tested on hardware
strobe_pin = PJ11
# PB5 (DIO) needs an external 1.5K - 2.2K pullup to 5V
# PA5 (CLK) is a 3.3V only pin: drive the module through a 74AHCT125 or similar
#           and never connect a 5V pullup to it
*/

REGISTER_MODULE(TM1638, TM1638::create)

bool TM1638::create(ConfigReader& cr)
{
    printf("DEBUG: configure TM1638 display\n");
    TM1638 *tm = new TM1638();
    if(!tm->configure(cr)) {
        printf("INFO: TM1638 not enabled\n");
        delete tm;
    }
    return true;
}

TM1638::TM1638() : Module("tm1638")
{
    plock= (void*)xSemaphoreCreateMutex();
}

TM1638::~TM1638()
{
    if(plock != nullptr) {
        vSemaphoreDelete(plock);
    }
}

bool TM1638::lock()
{
    if(plock != nullptr) {
        // take lock
        uint32_t t= 0; // pdMS_TO_TICKS(10);
        if(xSemaphoreTake(plock, t) != pdTRUE) {
            return false;
        }
    }

    return true;
}

void TM1638::unlock()
{
    if(plock != nullptr) {
        // release lock
        xSemaphoreGive(plock);
    }
}

bool TM1638::configure(ConfigReader& cr)
{
    ConfigReader::section_map_t m;
    if(!cr.get_section("tm1638", m)) return false;

    if(!cr.get_bool(m, enable_key, false)) {
        return false;
    }

    std::string interface = cr.get_string(m, interface_key, "bitbang");
    if(interface != "bitbang" && interface != "spi") {
        printf("ERROR: TM1638-configure - interface must be bitbang or spi, not %s\n", interface.c_str());
        return false;
    }
    bool use_spi = interface == "spi";

    // all lines idle high
    if(strobe_pin.from_string(cr.get_string(m,  strobe_pin_key , "nc"))) {
        if(strobe_pin.as_output()) strobe_pin.set(true);
    }

    if(!use_spi) {
        if(clock_pin.from_string(cr.get_string(m,  clock_pin_key , "nc"))) {
            if(clock_pin.as_output()) clock_pin.set(true);
        }
        if(data_pin.from_string(cr.get_string(m,  data_pin_key , "nc"))) {
            if(data_pin.as_output()) data_pin.set(true);
        }
    }

    if(!strobe_pin.connected() || (!use_spi && (!clock_pin.connected() || !data_pin.connected()))) {
        printf("ERROR: TM1638-configure - pin assignment error\n");
        return false;
    }

    if(use_spi) {
        // STB selects the chip, so the bus can be shared. DIO is bidirectional
        // the pins must be SCK and MOSI of one SPI, which attach() checks
        bus = DisplayBus::attach(cr.get_string(m, clock_pin_key, "PA5"),
                                 cr.get_string(m, data_pin_key, "PB5"), 8, true, false);
        if(bus == nullptr) {
            printf("ERROR: TM1638-configure - hardware SPI is not available\n");
            return false;
        }
    }

    // SlowTicker::getInstance()->attach(5, std::bind(&TM1638::button_tick, this));

    return true;
}

void TM1638::button_tick()
{
    // could read buttons here
}

void TM1638::displayBegin()
{
    level = TM_DEFAULT_BRIGHTNESS;
    reset(); // clears the memory and then turns the display on
}

// take the bus (if any) and select the chip
bool TM1638::openFrame()
{
    // SPI mode 3: clock idles high and data is sampled on the rising edge, LSB first
    if(bus != nullptr && !bus->begin(8, 3, true)) return false;
    strobe_pin.set(false);
    benchmark_timer_wait_ns(TM_STROBE_DELAY * 1000);
    return true;
}

void TM1638::closeFrame()
{
    benchmark_timer_wait_ns(TM_STROBE_DELAY * 1000); // last clock to STB high
    strobe_pin.set(true);
    benchmark_timer_wait_ns(TM_STROBE_DELAY * 1000); // minimum STB high time
    if(bus != nullptr) bus->end();
}

// one command, optionally followed by data, within one strobe
void TM1638::sendFrame(const uint8_t *data, size_t n)
{
    if(!openFrame()) return;
    if(bus != nullptr) {
        bus->write(data, n);
    } else {
        for (size_t i = 0; i < n; ++i) {
            HighFreqshiftOut(data[i]);
        }
    }
    closeFrame();
}

void TM1638::sendCommand(uint8_t value)
{
    sendFrame(&value, 1);
}

// send the whole display state. The mode and brightness commands are repeated
// each time so the display recovers by itself from noise or a power glitch
void TM1638::update()
{
    uint8_t buf[TM_RAM_SIZE + 1];
    buf[0] = TM_SEG_ADR; // starting address
    memcpy(&buf[1], ram, TM_RAM_SIZE);

    sendCommand(TM_WRITE_INC); // set auto increment mode
    sendFrame(buf, sizeof(buf));
    sendCommand(TM_BRIGHT_ADR + level);
}

void TM1638::reset()
{
    memset(ram, 0, sizeof(ram));
    update();
}

void TM1638::setSegments(uint8_t position, uint8_t value)
{
    if(position < TM_DISPLAY_SIZE) ram[position * 2] = value;
}

void TM1638::setLEDByte(uint8_t position, uint8_t value)
{
    if(position < TM_DISPLAY_SIZE) ram[position * 2 + 1] = value;
}

void TM1638::setLED(uint8_t position, uint8_t value)
{
    setLEDByte(position, value);
    update();
}

void TM1638::setLEDs(uint16_t ledvalues)
{
    for (uint8_t LEDposition = 0;  LEDposition < 8; LEDposition++) {
        uint8_t colour = 0;

        if ((ledvalues & (1 << LEDposition)) != 0) {
            colour |= TM_RED_LED; //scan lower byte, set Red if one
        }

        if ((ledvalues & (1 << (LEDposition + 8))) != 0) {
            colour |= TM_GREEN_LED; //scan upper byte, set green if one
        }

        setLEDByte(LEDposition, colour);
    }
    update();
}

void TM1638::displayIntNum(unsigned long number, bool leadingZeros, AlignTextType_e TextAlignment)
{
    char values[TM_DISPLAY_SIZE + 1];
    char TextDisplay[5] = "%";
    char TextLeft[3] = "ld";
    char TextRight[4] = "8ld";

    if (TextAlignment == TMAlignTextLeft) {
        strcat(TextDisplay , TextLeft); // %ld
    } else if ( TextAlignment == TMAlignTextRight) {
        strcat(TextDisplay , TextRight); // %8ld
    }

    snprintf(values, TM_DISPLAY_SIZE + 1, leadingZeros ? "%08ld" : TextDisplay, number);
    displayText(values);
}

void TM1638::DisplayDecNumNibble(uint16_t  numberUpper, uint16_t numberLower, bool leadingZeros, AlignTextType_e TextAlignment)
{
    char valuesUpper[TM_DISPLAY_SIZE + 1];
    char valuesLower[TM_DISPLAY_SIZE / 2 + 1];
    char TextDisplay[5] = "%";
    char TextLeft[4] = "-4d";
    char TextRight[3] = "4d";

    if (TextAlignment == TMAlignTextLeft) {
        strcat(TextDisplay , TextLeft); // %-4d
    } else if ( TextAlignment == TMAlignTextRight) {
        strcat(TextDisplay , TextRight); // %4d
    }

    snprintf(valuesUpper, TM_DISPLAY_SIZE / 2 + 1, leadingZeros ? "%04d" : TextDisplay, numberUpper);
    snprintf(valuesLower, TM_DISPLAY_SIZE / 2 + 1, leadingZeros ? "%04d" : TextDisplay, numberLower);

    strcat(valuesUpper , valuesLower);
    displayText(valuesUpper);
}

// segments for an ASCII character, blank if the font does not have it
static uint8_t glyph(uint8_t ascii)
{
    if(ascii < TM_ASCII_OFFSET || ascii - TM_ASCII_OFFSET >= (int)sizeof(SevenSeg)) return 0;
    return SevenSeg[ascii - TM_ASCII_OFFSET];
}

void TM1638::displayText(const char *text)
{
    char c, pos;
    pos = 0;
    while ((c = (*text++)) && pos < TM_DISPLAY_SIZE)  {
        if (*text == '.' && c != '.') {
            setSegments(pos++, glyph(c) | TM_DOT_MASK_DEC);

            text++;
        }  else {
            setSegments(pos++, glyph(c));
        }
    }
    update();
}

void TM1638::displayASCIIwDot(uint8_t position, uint8_t ascii)
{
    // 0x80 turns on the decimal point/dot in seven seg
    display7Seg(position, glyph(ascii) | TM_DOT_MASK_DEC);
}

void TM1638::display7Seg(uint8_t position, uint8_t value)   // call 7-segment
{
    setSegments(position, value);
    update();
}

void TM1638::displayASCII(uint8_t position, uint8_t ascii)
{
    display7Seg(position, glyph(ascii));
}

void TM1638::displayHex(uint8_t position, uint8_t hex)
{
    uint8_t offset = 0;
    hex = hex % 16;
    if (hex <= 9) {
        display7Seg(position, SevenSeg[hex + TM_HEX_OFFSET]);
        // 16 is offset in reduced ASCII table for 0
    } else if ((hex >= 10) && (hex <= 15)) {
        // Calculate offset in reduced ASCII table for AbCDeF
        switch(hex) {
            case 10: offset = 'A'; break;
            case 11: offset = 'b'; break;
            case 12: offset = 'C'; break;
            case 13: offset = 'd'; break;
            case 14: offset = 'E'; break;
            case 15: offset = 'F'; break;
        }
        display7Seg(position, SevenSeg[offset - TM_ASCII_OFFSET]);
    }

}

uint8_t TM1638::readButtons()
{
    uint8_t data[4] {};
    bool ok = true;

    if(!openFrame()) return 0;

    if(bus != nullptr) {
        const uint8_t cmd = TM_BUTTONS_MODE;
        // write() ends with a delay longer than the 1uS the chip needs before a read
        ok = bus->write(&cmd, 1) && bus->read(data, sizeof(data));

    } else {
        HighFreqshiftOut(TM_BUTTONS_MODE);
        // release DIO and read it with no internal pull (as_output() cleared it):
        // modules pull DIO up to 5V, and the internal pullup must be off above 3.3V
        data_pin.set(true);
        data_pin.as_input();
        benchmark_timer_wait_ns(TM_STROBE_DELAY * 1000); // wait before reading
        for (uint8_t i = 0; i < sizeof(data); i++) {
            data[i] = HighFreqshiftin();
        }
    }

    closeFrame();

    // only drive DIO again once STB is high and the chip has let go of it
    if(bus == nullptr) data_pin.as_output();

    if(!ok) return 0;

    // all ones means nothing is pulling DIO down (module unplugged or DIO stuck,
    // which relies on a pullup on the module or an external one),
    // do not report that as every button being pressed
    if((data[0] & data[1] & data[2] & data[3]) == 0xFF) return 0;

    uint8_t buttons = 0;
    for (uint8_t i = 0; i < sizeof(data); i++) {
        buttons |= data[i] << i;
    }
    return buttons;
}

void TM1638::brightness(uint8_t brightness)
{
    level = TM_BRIGHT_MASK & brightness;
    sendCommand(TM_BRIGHT_ADR + level);
}

// Bit banging runs in the calling task with interrupts left enabled, on purpose:
// the TM1638 only has minimum timings, so being preempted just stretches a clock,
// whereas masking interrupts would delay step generation. An interrupt per clock
// edge would cost more than the busy wait it replaces. interface = spi shortens
// the busy time (the task still polls the SPI flags, it is not freed).
// The clock idles high, DIO changes on the falling edge and is sampled on the
// rising edge, least significant bit first.
uint8_t  TM1638::HighFreqshiftin()
{
    uint8_t value = 0;

    for(uint8_t i = 0; i < 8; ++i) {
        clock_pin.set(false);
        benchmark_timer_wait_ns(TM_READ_DELAY * 1000);
        // sample at the end of the low period, giving DIO the longest time to settle
        value |= ((data_pin.get() ? 1 : 0) << i);
        clock_pin.set(true);
        benchmark_timer_wait_ns(TM_READ_DELAY * 1000);
    }
    return value;
}

void TM1638::HighFreqshiftOut(uint8_t val)
{
    for (uint8_t i = 0; i < 8; i++)  {
        clock_pin.set(false);
        data_pin.set((val & (1 << i)) != 0);
        benchmark_timer_wait_ns(TM_WRITE_DELAY * 1000);
        clock_pin.set(true);
        benchmark_timer_wait_ns(TM_WRITE_DELAY * 1000);
    }
}
