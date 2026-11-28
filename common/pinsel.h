#ifndef PINSEL_H
#define PINSEL_H

#include <stdint.h>
#ifndef PART_TM4C1290NCPDT
#define PART_TM4C1290NCPDT
#endif // PART_TM4C1290NCPDT

// data structures to hold GPIO PIN information
struct gpio_pin_t {
  uint8_t pin_number;
  char *name;
  int priority;
};

#if defined(REV2) || defined(REV3)

#define X(name, pin, port, localpin, input) \
  name = pin,
enum pins {
#include "gpio_pins_rev2.def"
};

#define isFPGAF1_PRESENT() (read_gpio_pin(_F1_INSTALLED) == 0)
#define isFPGAF2_PRESENT() (read_gpio_pin(_F2_INSTALLED) == 0)

#else
#error "Unknown board revision"
#endif

void pinsel(int pin, uint32_t *x_gpio_port, uint8_t *x_gpio_pin);

extern const char *const pin_names[];

#endif // PINSEL_H
