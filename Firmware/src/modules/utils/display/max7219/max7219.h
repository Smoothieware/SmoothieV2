#pragma once

#include "Module.h"
#include "Pin.h"

#include <vector>

class ConfigReader;
class DisplayBus;

class MAX7219 : public Module
{

public:
    // Constructor
    MAX7219();
    virtual ~MAX7219();

    static bool create(ConfigReader& cr);
    bool configure(ConfigReader& cr);
    int add_instance(const char *cs_pin);

    void display_int(int id, int32_t num, bool leading_zeros=false);
    void display_float3(int id, float num);

    void clear(int id);
    void init();
    bool is_cascaded() const { return cascaded != 0; }

    // Mutex to stop concurrent access, the caller is responsible for locking and unlocking access
    bool lock();
    void unlock();

private:
    static const int MAX_DISPLAYS = 8;
    static const int NDIGITS = 8;

    void spi_write(uint16_t b);
    void write_register_to(int disp, uint8_t reg, uint8_t data);
    void write_register(int id, uint8_t reg, uint8_t data);
    void write_control(int id);
    void write_digits(int id, const uint8_t *digits);
    void refresh_if_due();
    int count() const { return cascaded > 0 ? cascaded : (int)cs_list.size(); }

    void cs_select(int id, bool flg);
    int cascaded{0};
    Pin *clk{nullptr};
    Pin *mosi{nullptr};
    std::vector<Pin *> cs_list;
    void *plock{nullptr};
    DisplayBus *bus{nullptr}; // set when using hardware SPI, otherwise bit banged

    // what each display should be showing, used to send only what changes and to
    // restore a display that has lost its registers
    uint8_t shadow[MAX_DISPLAYS][NDIGITS] {};
    uint32_t last_refresh{0};
    bool inited{false};
};
