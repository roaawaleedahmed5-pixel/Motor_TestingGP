#ifndef TIVA_PLATFORM_H
#define TIVA_PLATFORM_H

#include <stdbool.h>
#include "motor_service.h"

typedef void (*TivaUartPollFn)(void);

void tiva_set_uart_poll(TivaUartPollFn fn);
void tiva_set_uart_ingress(TivaUartPollFn fn);
bool tiva_uart_getc(int *ch);
unsigned tiva_uart_rx_errors(void);
void tiva_uart_putc(char c);
/* Cooperative UART TX: enqueue a whole CRLF-terminated line or reject it. */
bool tiva_uart_tx_enqueue_line(const char *line);
bool tiva_uart_tx_enqueue_optional(const char *line);
bool tiva_uart_tx_stream_ready(void);
void tiva_uart_tx_poll(void);
void tiva_can_bit_counts(uint32_t *tx, uint32_t *rx);
MotorServicePlatform tiva_platform_init(void);

typedef struct {
    const char *reason;
    unsigned sts, err, peak_tec, peak_rec, tx_ok, tx_att, rx_hw;
    unsigned ack, bit1, bit0, stuff, form, crc;
    bool ready, fault, rx_overrun;
} TivaCanSnapshot;

/* Copy the controller's last observations without polling or CAN I/O. */
TivaCanSnapshot tiva_can_snapshot(void);
void tiva_print_can_fields(const TivaCanSnapshot *snapshot);

/* Correlated snapshots for AQ discovery outside live motion. */
void tiva_report_aq_sdo_can(uint32_t request_id, const char *phase);

#endif
