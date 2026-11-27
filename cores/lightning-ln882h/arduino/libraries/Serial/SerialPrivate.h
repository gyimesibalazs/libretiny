/* Copyright (c) Etienne Le Cousin 2024-02-10. */

#pragma once

#include <ArduinoPrivate.h>
#include <Serial.h>

struct SerialData {
	Serial_t serial; // SDK serial port opened by configure()
	bool open;		 // serial is open (the SDK never clears serial.is_open)
	uint8_t rxMask;	 // data bits of a received character (0x7F for 7-bit)
};
