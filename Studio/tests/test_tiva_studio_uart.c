#include "tiva_platform.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>
#include <stdlib.h>
#include "driverlib/gpio.h"
#include "driverlib/sysctl.h"
#include "driverlib/timer.h"
#include "driverlib/uart.h"

/* Explicitly fail if this host test ever crosses into hardware setup. */
bool SysCtlPeripheralReady(uint32_t p) { (void)p; abort(); }
uint32_t SysCtlClockGet(void) { abort(); }
void SysCtlPeripheralReset(uint32_t p) { (void)p; abort(); }
void SysCtlPeripheralEnable(uint32_t p) { (void)p; abort(); }
void SysCtlClockSet(uint32_t c) { (void)c; abort(); }
void GPIOPinConfigure(uint32_t p) { (void)p; abort(); }
void GPIOPinTypeCAN(uint32_t port, uint8_t p) { (void)port; (void)p; abort(); }
void GPIOPinTypeUART(uint32_t port, uint8_t p) { (void)port; (void)p; abort(); }
void UARTConfigSetExpClk(uint32_t base, uint32_t clk, uint32_t baud, uint32_t config)
{ (void)base; (void)clk; (void)baud; (void)config; abort(); }
void TimerConfigure(uint32_t base, uint32_t cfg) { (void)base; (void)cfg; abort(); }
void TimerLoadSet(uint32_t base, uint32_t timer, uint32_t load)
{ (void)base; (void)timer; (void)load; abort(); }
void TimerEnable(uint32_t base, uint32_t timer) { (void)base; (void)timer; abort(); }

int _write(int fd, const char *ptr, int len);

static char tx[400], rx[65];
static const char command[]="MODE_STATUS,1087663311,3764233190\n";
static unsigned tx_count, rx_count, available, cpu_calls, ingress_calls;

bool UARTCharPutNonBlocking(uint32_t uart, unsigned char byte)
{
    (void)uart;
    /* Model a busy TX FIFO with an RX byte arriving before each TX retry. */
    if ((cpu_calls++ & 1U)==0U) {
        if (available<sizeof(command)-1U) ++available;
        return false;
    }
    tx[tx_count++]=(char)byte;
    return true;
}

bool UARTCharsAvail(uint32_t uart)
{
    (void)uart;
    return rx_count<available;
}

int32_t UARTCharGetNonBlocking(uint32_t uart)
{
    (void)uart;
    return command[rx_count];
}

static void ingress(void)
{
    ++ingress_calls;
    int ch;
    while (tiva_uart_getc(&ch)) rx[rx_count++]=(char)ch;
}

int main(void)
{
    const char *burst="MODE7_STREAM,COMPLETE,cycles=4800,rpdo=4800,sync=4800,pending=0\n";
    tiva_set_uart_ingress(ingress);
    assert(tiva_uart_tx_enqueue_line("STUDIO,3,1,MODE_STATE"));
    assert(_write(1,burst,(int)strlen(burst))==(int)strlen(burst));
    assert(ingress_calls && !strcmp(rx,command));
    assert(!strcmp(tx,"STUDIO,3,1,MODE_STATE\r\nMODE7_STREAM,COMPLETE,cycles=4800,rpdo=4800,sync=4800,pending=0\r\n"));
    puts("Tiva UART terminal burst drains RX without interleaving TX");
    return 0;
}
