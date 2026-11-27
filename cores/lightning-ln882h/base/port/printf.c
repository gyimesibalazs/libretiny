/* Copyright (c) Etienne Le Cousin 2024-02-19. */

#include <libretiny.h>
#include <sdk_private.h>

#include <printf/printf.h>

extern Serial_t *serial_handles[SER_PORT_NUM];

uint8_t uart_print_port = LT_UART_DEFAULT_LOGGER;

void putchar_(char c) {
	putchar_p(c, uart_print_port);
}

void putchar_p(char c, unsigned long port) {
	// no handle while the port is closed (e.g. during Serial.end() / begin()); skip a
	// handle that was put there without being opened (no hardware behind it yet)
	Serial_t *handle = serial_handles[port];
	if (handle && handle->is_open)
		serial_putchar(handle, c);
}

WRAP_PRINTF(ln_printf);
WRAP_VPRINTF(ln_vprintf);
