#include "SpiPins.h"

namespace SpiPins {

struct Entry {
    Role role;
    char port;
    uint8_t pin;
    uint8_t spi;
    uint8_t af;
};

// sorted by role, port, pin and SPI
static const Entry table[] = {
    {SCK , 'A',  5, 1, 5},
    {SCK , 'A',  5, 6, 8},
    {SCK , 'A',  9, 2, 5},
    {SCK , 'A', 12, 2, 5},
    {SCK , 'B',  3, 1, 5},
    {SCK , 'B',  3, 3, 6},
    {SCK , 'B',  3, 6, 8},
    {SCK , 'B', 10, 2, 5},
    {SCK , 'B', 13, 2, 5},
    {SCK , 'C', 10, 3, 6},
    {SCK , 'D',  3, 2, 5},
    {SCK , 'E',  2, 4, 5},
    {SCK , 'E', 12, 4, 5},
    {SCK , 'F',  7, 5, 5},
    {SCK , 'G', 11, 1, 5},
    {SCK , 'G', 13, 6, 5},
    {SCK , 'H',  6, 5, 5},
    {SCK , 'I',  1, 2, 5},
    {SCK , 'K',  0, 5, 5},
    {MOSI, 'A',  7, 1, 5},
    {MOSI, 'A',  7, 6, 8},
    {MOSI, 'B',  2, 3, 7},
    {MOSI, 'B',  5, 1, 5},
    {MOSI, 'B',  5, 3, 7},
    {MOSI, 'B',  5, 6, 8},
    {MOSI, 'B', 15, 2, 5},
    {MOSI, 'C',  1, 2, 5},
    {MOSI, 'C',  3, 2, 5},
    {MOSI, 'C', 12, 3, 6},
    {MOSI, 'D',  6, 3, 5},
    {MOSI, 'D',  7, 1, 5},
    {MOSI, 'E',  6, 4, 5},
    {MOSI, 'E', 14, 4, 5},
    {MOSI, 'F',  9, 5, 5},
    {MOSI, 'F', 11, 5, 5},
    {MOSI, 'G', 14, 6, 5},
    {MOSI, 'I',  3, 2, 5},
    {MOSI, 'J', 10, 5, 5},
};

int alternate_function(int spi, Role role, char port, int pin)
{
    for(const Entry& e : table) {
        if(e.spi == spi && e.role == role && e.port == port && e.pin == pin) return e.af;
    }
    return -1;
}

bool is_valid(Role role, char port, int pin)
{
    for(int spi = 1; spi <= N_SPI; ++spi) {
        if(alternate_function(spi, role, port, pin) >= 0) return true;
    }
    return false;
}

std::string list(Role role)
{
    std::string s;
    const Entry *last = nullptr;
    for(const Entry& e : table) {
        if(e.role != role) continue;
        if(last != nullptr && last->port == e.port && last->pin == e.pin) {
            s.back() = ',';
        } else {
            if(!s.empty()) s.append(" ");
            s.append("P").append(1, e.port).append(std::to_string(e.pin)).append("(SPI");
        }
        s.append(std::to_string(e.spi)).append(")");
        last = &e;
    }
    return s;
}

}
