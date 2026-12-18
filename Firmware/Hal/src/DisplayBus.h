#pragma once

/**
 * Hardware SPI for the lathe displays (TM1638, MAX7219, ST7920).
 *
 * Uses any SPI peripheral as a slow, transmit or half duplex master. Which one
 * follows from the configured pins (see SpiPins.h):
 *   SCK  = default PA5 (a 3.3V only pin: never pull it up to 5V)
 *   DATA = default PB5 (MOSI, also read back from the TM1638)
 * Select/strobe/load signals are ordinary GPIOs owned by each driver.
 *
 * This is separate from the SPI class because the displays need things it does
 * not do: 1 line half duplex, LSB first, a different clock mode per device, a
 * delay before disabling the peripheral, and timer paced DMA.
 *
 * NOTE written from the datasheets, the reference manual and the errata sheet
 * (ES0445), not yet tested on hardware.
 */

#include <cstdint>
#include <cstddef>
#include <string>

class Pin;

class DisplayBus
{
public:
    // Set up the bus on these pins, or join the one already on them.
    // Prints why and returns nullptr if the pins are not an SCK and MOSI pair of
    // one SPI, or the pins or the SPI are not available.
    // max_bits: largest frame the user sends, over 16 only SPI1 to 3 can do
    // open_drain: DATA is open drain with an external pullup to 5V (TM1638). Once
    //             any user asks for it the pin stays open drain for all of them.
    // exclusive:  the user has no select line, so nothing else may use the bus.
    static DisplayBus *attach(const std::string& sck, const std::string& mosi, int max_bits,
                              bool open_drain, bool exclusive);

    // Take the bus and set the frame format. Call BEFORE asserting a select line:
    // changing mode moves the idle level of SCK.
    // bits is the frame size (8 or 24), mode the usual SPI mode 0-3
    bool begin(int bits, int mode, bool lsb_first);
    void end();

    // blocking transfers of 8 bit frames, between begin() and end()
    bool write(const uint8_t *data, size_t n);
    bool read(uint8_t *data, size_t n); // half duplex, DATA is turned around

    // Send 24 bit frames, one every period_us, with DMA doing the work and the
    // calling task asleep. frames must be in DMA reachable RAM, 32 byte aligned,
    // with a size that is a multiple of 32 bytes (for the cache clean).
    bool write_paced(const uint32_t *frames, size_t n, uint32_t period_us);

    // called from the DMA interrupt
    void dma_done(bool ok);

private:
    DisplayBus(int spi) : spi_number(spi) {}
    bool setup();
    bool join(bool open_drain, bool exclusive);
    void set_data_pin();
    void start(size_t n, bool rx);
    bool wait_for(uint32_t flag);
    bool finish(bool ok);

    static DisplayBus *instances[];

    int spi_number;
    void *regs{nullptr};
    Pin *sck_pin{nullptr}, *mosi_pin{nullptr};
    uint8_t sck_af{0}, mosi_af{0};
    uint32_t prescaler{0};
    void *mutex{nullptr};
    void *done{nullptr};
    int users{0};
    bool open_drain{false};
    bool exclusive{false};
    bool dma_ready{false};
    volatile bool dma_ok{false};
};
