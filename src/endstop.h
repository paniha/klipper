#ifndef __ENDSTOP_H
#define __ENDSTOP_H

#include <stdint.h> // uint8_t
#include "board/gpio.h" // struct gpio_in

struct gpio_in endstop_oid_pin(uint8_t oid);

#endif // endstop.h
