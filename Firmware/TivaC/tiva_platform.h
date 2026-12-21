#ifndef TIVA_PLATFORM_H
#define TIVA_PLATFORM_H

#include <stdbool.h>
#include "motor_service.h"

typedef void (*TivaUartPollFn)(void);

void tiva_set_uart_poll(TivaUartPollFn fn);
void tiva_set_uart_ingress(TivaUartPollFn fn);
bool tiva_uart_getc(int *ch);
void tiva_uart_putc(char c);
/* Cooperative UART TX: enqueue a whole CRLF-terminated line or reject it. */
bool tiva_uart_tx_enqueue_line(const char *line);
bool tiva_uart_tx_enqueue_optional(const char *line);
void tiva_uart_tx_poll(void);
MotorServicePlatform tiva_platform_init(void);

/* Correlated snapshots for AQ discovery outside live motion. */
void tiva_report_aq_sdo_can(uint32_t request_id, const char *phase);

#endif
