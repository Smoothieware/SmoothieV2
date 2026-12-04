#pragma once

/**
 * Which pins of the STM32H745 can be the clock (SCK) or data out (MOSI) of which
 * SPI peripheral, and with which alternate function. Taken from ST's pin data
 * (STM32_open_pin_data, GPIO-STM32H747_gpio_v1_0). No hardware access here.
 *
 * NOTE that the board does not bring out all of these pins, and some are black
 * listed or used by something else, which Pin::from_string() reports.
 */

#include <cstdint>
#include <string>

namespace SpiPins {

enum Role { SCK, MOSI };

// number of SPI peripherals, they are numbered from 1
static const int N_SPI = 6;

// alternate function that connects the pin to SPIn in this role, -1 if it can't
int alternate_function(int spi, Role role, char port, int pin);

// true if the pin can be this signal of any SPI
bool is_valid(Role role, char port, int pin);

// the valid pins for a role, for error messages, eg "PA5(SPI1,6) PB3(SPI1,3,6)"
std::string list(Role role);

}
