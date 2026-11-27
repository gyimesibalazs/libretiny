/* Copyright (c) Etienne Le Cousin 2024-02-10. */

#if LT_ARD_HAS_SERIAL || DOXYGEN

#include "SerialPrivate.h"

#include <FreeRTOS.h>
#include <task.h>

extern "C" {
#include "serial_hw.h"

extern Serial_t m_LogSerial;
extern Serial_t *serial_handles[SER_PORT_NUM];
}

// the port each RX callback reads from (set by configure(), NULL when closed)
static SerialData *serial_data[SER_PORT_NUM];
static SerialRingBuffer *serial_buf[SER_PORT_NUM];

static void serial_rx(uint8_t port) {
	SerialData *data = serial_data[port];
	if (!data || !serial_buf[port])
		return;
	char ch;
	while (serial_read(&data->serial, &ch, 1)) {
		serial_buf[port]->store_char(ch & data->rxMask);
	}
}

#if LT_HW_UART0
static void callback_uart0(void) {
	serial_rx(0);
}
#else
#define callback_uart0 nullptr
#endif

#if LT_HW_UART1
static void callback_uart1(void) {
	serial_rx(1);
}
#else
#define callback_uart1 nullptr
#endif

#if LT_HW_UART2
static void callback_uart2(void) {
	serial_rx(2);
}
#else
#define callback_uart2 nullptr
#endif

static const serial_rx_callbcak serial_rx_callbacks[SER_PORT_NUM] = {
	callback_uart0,
	callback_uart1,
	callback_uart2,
};

static const uint32_t uart_base[SER_PORT_NUM] = {UART0_BASE, UART1_BASE, UART2_BASE};

// Closing and opening a port changes the SDK handle that the logger writes to
// (serial_handles[port], see putchar_p()): keep other tasks from logging meanwhile.
static bool portLock() {
	if (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING)
		return false;
	vTaskSuspendAll();
	return true;
}

static void portUnlock(bool locked) {
	if (locked)
		xTaskResumeAll();
}

// Close the SDK handle open on the port, whichever it is (a SerialClass's, the SDK
// logger's m_LogSerial, ...). serial_deinit() leaves is_open set, so clear it here;
// a handle that was never opened (is_open 0) is left alone.
static void portClose(uint8_t port) {
	Serial_t *fd = serial_handles[port];
	if (!fd || !fd->is_open)
		return;
	serial_deinit(fd);
	fd->is_open = LN_FALSE;
}

static uint8_t pinToGpio(pin_size_t pinNumber) {
	PinInfo *pin = pinInfo(pinNumber);
	return pin ? pin->gpio : SERIAL_HW_NO_PIN;
}

void SerialClass::beginPrivate(unsigned long baudrate, uint16_t config) {
	if (!this->data)
		return;
	serial_buf[this->port] = this->rxBuf;
}

void SerialClass::configure(unsigned long baudrate, uint16_t config) {
	if (!this->data)
		return;

	// the UART's word length includes the parity bit (8 or 9 bits)
	uint8_t dataBits = ((config & SERIAL_DATA_MASK) >> 8) + 4; // 0x100..0x400 -> 5..8
	uint16_t parity	 = config & SERIAL_PARITY_MASK;
	uint16_t stop	 = config & SERIAL_STOP_BIT_MASK;
	bool hasParity	 = parity == SERIAL_PARITY_EVEN || parity == SERIAL_PARITY_ODD;
	if (!(dataBits == 8 || (dataBits == 7 && hasParity)) || (parity != SERIAL_PARITY_NONE && !hasParity)) {
		LT_W("Serial%u: config 0x%03x not supported (8N/8E/8O/7E/7O only), using 8N", this->port, config);
		dataBits  = 8;
		parity	  = SERIAL_PARITY_NONE;
		hasParity = false;
	}

	serial_hw_config_t cfg;
	cfg.tx		 = pinToGpio(this->tx);
	cfg.rx		 = pinToGpio(this->rx);
	cfg.word_len = (dataBits == 8 && hasParity) ? UART_WORD_LEN_9 : UART_WORD_LEN_8;
	cfg.parity	 = UART_PARITY_NONE;
	if (parity == SERIAL_PARITY_EVEN)
		cfg.parity = UART_PARITY_EVEN;
	else if (parity == SERIAL_PARITY_ODD)
		cfg.parity = UART_PARITY_ODD;
	cfg.stop_bits = UART_STOP_BITS_1;
	if (stop == SERIAL_STOP_BIT_2)
		cfg.stop_bits = UART_STOP_BITS_2;
	else if (stop == SERIAL_STOP_BIT_1_5)
		cfg.stop_bits = UART_STOP_BITS_1_5;

	// reopen the port with the new settings, on this port's own handle
	bool locked				= portLock();
	serial_data[this->port] = NULL;
	portClose(this->port);
	data->open	 = false;
	data->rxMask = dataBits == 7 ? 0x7F : 0xFF;
	serial_hw_set_config((serial_port_id_t)this->port, &cfg);
	// serial_init() also points serial_handles[port] (the logger's output) at the handle
	serial_init(&data->serial, (serial_port_id_t)this->port, baudrate, serial_rx_callbacks[this->port]);
	data->open				= true;
	serial_data[this->port] = data;
	portUnlock(locked);

	this->baudrate = baudrate;
	this->config   = config;
}

void SerialClass::endPrivate() {
	if (!this->data)
		return;

	bool locked				= portLock();
	serial_data[this->port] = NULL;
	serial_buf[this->port]	= NULL;
	if (data->open && serial_handles[this->port] == &data->serial)
		portClose(this->port);
	data->open = false;

	if (this->port == LT_UART_DEFAULT_PORT) {
		// give the SDK log port back its own handle (8N1, default pins)
		serial_hw_reset_config((serial_port_id_t)this->port);
		serial_init(&m_LogSerial, (serial_port_id_t)this->port, CFG_UART_BAUDRATE_LOG, NULL);
	}
	portUnlock(locked);
}

void SerialClass::flush() {
	if (!this->data || !data->open)
		return;
	serial_flush(&data->serial);
	// wait for the last character to leave the shift register (e.g. before switching an RS-485 driver)
	unsigned long start = millis();
	while (hal_uart_flag_get(uart_base[this->port], USART_FLAG_TC) != HAL_SET && millis() - start < 100) {}
}

size_t SerialClass::write(uint8_t c) {
	if (!this->data || !data->open)
		return 0;
	serial_putchar(&data->serial, c);
	return 1;
}

#endif
