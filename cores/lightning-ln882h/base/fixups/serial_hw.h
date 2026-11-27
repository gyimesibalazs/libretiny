#ifndef __SERIAL_HW_H__
#define __SERIAL_HW_H__

#include "hal/hal_uart.h"
#include "ln_types.h"

struct SerialHardware;
struct Serial;

typedef enum {
    SER_PORT_UART0 = 0,
    SER_PORT_UART1 = 1,
    SER_PORT_UART2 = 2,
    SER_PORT_NUM   = 3,  /**< Number of serial ports */
    SER_PORT_ID_INVALID = SER_PORT_NUM
}serial_port_id_t;

struct SerialHardwareVT
{
    void   (*init       )(struct SerialHardware *ctx, struct Serial *ser, uint32_t baudrate);
    void   (*cleanup    )(struct SerialHardware *ctx);
    void   (*txStart    )(struct SerialHardware *ctx);
    int8_t (*txSending  )(struct SerialHardware *ctx);
    int8_t (*setBaudrate)(struct SerialHardware *ctx, uint32_t baudrate);
};

struct SerialHardware
{
    const struct SerialHardwareVT *table;
    unsigned char                 *txbuffer;
    unsigned char                 *rxbuffer;
    size_t                         txbuffer_size;
    size_t                         rxbuffer_size;
    void                          *hw_device;
    volatile int8_t                isSending;
};

struct SerialHardware *serial_hw_getdesc(serial_port_id_t port_id);

#define SERIAL_HW_NO_PIN 0xFF

typedef struct
{
    uint8_t             tx;        /**< TX GPIO number (PA00 = 0, PB00 = 16), SERIAL_HW_NO_PIN: none */
    uint8_t             rx;        /**< RX GPIO number, SERIAL_HW_NO_PIN: none */
    uart_word_len_enum  word_len;  /**< data bits including the parity bit */
    uart_parity_enum    parity;
    uart_stop_bits_enum stop_bits;
} serial_hw_config_t;

/**
 * Set the pins and line settings used by the next serial_init() of the port
 * (default: 8N1; UART0 PA02/PA03, UART1 PB09/PB08, UART2 no pins).
 */
void serial_hw_set_config(serial_port_id_t port_id, const serial_hw_config_t *config);

/**
 * Restore the default pins and line settings of the port (8N1; see serial_hw_set_config()).
 */
void serial_hw_reset_config(serial_port_id_t port_id);



#endif /* __SERIAL_HW_H__ */
