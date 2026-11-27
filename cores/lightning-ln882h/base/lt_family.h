/* Copyright (c) Etienne Le Cousin 2024-02-10. */

#pragma once

#include <lt_pins.h>

// UART2 has no pins on the LN882H boards; it is enabled with -DHAS_SERIAL2=1 and -DPIN_SERIAL2_RX / _TX (any AFIO
// pin). Without a PINS_SERIAL2_* list validatePins() takes UART2 as a port without pins and refuses every pin
// ("Serial pin numbers RX=11,TX=25 invalid for port 2", measured on an LN-02), so Serial2 never started: make the
// pins given the valid ones. A list given as well (-DPINS_SERIAL2_TX={25u,24u}) is kept, for setPins() to others.
#if LT_HW_UART2
#if !defined(PINS_SERIAL2_RX) && PIN_SERIAL2_RX != PIN_INVALID
#define PINS_SERIAL2_RX {PIN_SERIAL2_RX}
#endif
#if !defined(PINS_SERIAL2_TX) && PIN_SERIAL2_TX != PIN_INVALID
#define PINS_SERIAL2_TX {PIN_SERIAL2_TX}
#endif
#endif

// Choose the main UART output port
// Per Tuya WL2H-U datasheet, UART1 (PB8/PB9) is the designated log port;
// UART0 (PA2/PA3) is the user UART and should remain free as GPIO.
#ifndef LT_UART_DEFAULT_PORT
#if LT_HW_UART1
#define LT_UART_DEFAULT_PORT 1
#elif LT_HW_UART0
#define LT_UART_DEFAULT_PORT 0
#elif LT_HW_UART2
#define LT_UART_DEFAULT_PORT 2
#else
#error "No serial port is available"
#endif
#endif
