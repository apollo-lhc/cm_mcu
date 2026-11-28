#include <stdint.h>
#include <stdbool.h>
#include "inc/hw_memmap.h"
#include "driverlib/gpio.h"

#include "pinsel.h"

#ifdef DEBUG
extern void __error__(char *pcFilename, uint32_t ui32Line);
#endif // DEBUG

#if defined(REV2) || defined(REV3)
void pinsel(int pin, uint32_t *x_gpio_port, uint8_t *x_gpio_pin)
{
  uint8_t gpio_pin = -1;
  uint32_t gpio_port = -1;

  switch (pin) {
#define X(NAME, PPIN, PPORT, LOCALPIN, INPUT) \
  case NAME: {                                \
    gpio_port = GPIO_PORT##PPORT##_BASE;      \
    gpio_pin = GPIO_PIN_##LOCALPIN;           \
    break;                                    \
  }
#include "gpio_pins_rev2.def"
    default: {
      gpio_port = -1;
      gpio_pin = -1;
#ifdef DEBUG
      __error__(__FILE__, __LINE__);
#endif // DEBUG
      break;
    }
  }
  *x_gpio_port = gpio_port;
  *x_gpio_pin = gpio_pin;
}

#else // no valid revision defined
#error "No board defined"
#endif
