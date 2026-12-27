/* TM4C123GH6PM CAN0 Studio platform implementation (SPMS376E ch.17).
 * Preserves proven V5 80 MHz / 20 tq / 80% SP / SJW=4 / DAR=0 configuration. */
#include "tiva_platform.h"
#include "can_flight_recorder.h"
#include <stdio.h>
#include <inttypes.h>
#include <string.h>
#include "inc/hw_memmap.h"
#include "inc/hw_types.h"
#include "inc/hw_can.h"
#include "inc/hw_gpio.h"
#include "inc/hw_sysctl.h"
#include "inc/hw_timer.h"
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/pin_map.h"
#include "driverlib/uart.h"
#include "driverlib/interrupt.h"
#include "inc/hw_ints.h"
#include "inc/hw_uart.h"
#include <stdatomic.h>
#include "driverlib/timer.h"

#define C(reg) HWREG(CAN0_BASE + CAN_O_##reg)
#define G(reg) HWREG(GPIO_PORTB_BASE + GPIO_O_##reg)
#define S(reg) HWREG(SYSCTL_##reg)

#define CAN_RX_PIN GPIO_PIN_4
#define CAN_TX_PIN GPIO_PIN_5
#define CAN_PINS (CAN_RX_PIN | CAN_TX_PIN)
#define TX_LATCH HWREG(GPIO_PORTB_BASE + (CAN_TX_PIN << 2))

#define CLOCK_MHZ 80U
#define RX_FIFO_COUNT 16U
#define RX_FIFO_MASK ((1U << RX_FIFO_COUNT) - 1U)
#define TX_OBJ 32U
#define TX_OBJ_MASK (1U << (TX_OBJ - 17U))
#define RX_RING_CAP 64U
#define TX_DEFAULT_TIMEOUT_US 50000LL
#define TX_TIMED_WINDOW_US 2000LL

_Static_assert(TX_OBJ >= 17U && TX_OBJ <= 32U, "TX object must map to TXRQ2");

typedef struct {
    CanFrame frame;
    int64_t rx_us;
} RxSlot;

static TivaUartPollFn uart_poll_fn, uart_ingress_fn;
static uint32_t last_timer_tick;
static uint64_t accum_ticks;

static RxSlot rx_ring[RX_RING_CAP];
static unsigned rx_head, rx_tail, rx_count, rx_high_water;

static bool can_ready, transport_fault, rx_overrun;
static const char *fault_reason = "NONE";
static unsigned tx_attempts, tx_successes, peak_tec, peak_rec;
static uint32_t rx_frames,last_rx_id;
static uint32_t can_tx_bits, can_rx_bits;

void tiva_can_bit_counts(uint32_t *tx, uint32_t *rx)
{
    *tx = can_tx_bits;
    *rx = can_rx_bits;
}

/* Nominal standard CAN frame length, including intermission.
 * Excludes bit stuffing, error frames and retransmissions.
 * Unsigned counters support wrap-safe interval calculations. */
static inline uint32_t can_nominal_bits(unsigned dlc)
{
    return 47U + 8U * dlc;
}
static int64_t last_rx_us;
static unsigned lec_cnt[8];
static unsigned prev_lec = 7U, prev_err = 0U;
static unsigned last_sts, last_err;
static CanFlightRecorder can_trace;

static struct {
    uint16_t nwda1, nwda2;
    uint16_t txrq1, txrq2;
    uint16_t msg1val, msg2val;
    uint16_t if1crq, if2crq;
    uint16_t if2mctl, if2arb2;
} trace_hw;

static void tiva_trace_reset(void)
{
    memset(&trace_hw, 0, sizeof trace_hw);
    can_trace_reset(&can_trace);
}

static void tiva_trace_freeze(void)
{
    if (!can_trace.active) return;
    can_trace_freeze(&can_trace);

    if (!can_ready) return;

    trace_hw.nwda1 = C(NWDA1);
    trace_hw.nwda2 = C(NWDA2);
    trace_hw.txrq1 = C(TXRQ1);
    trace_hw.txrq2 = C(TXRQ2);
    trace_hw.msg1val = C(MSG1VAL);
    trace_hw.msg2val = C(MSG2VAL);
    trace_hw.if1crq = C(IF1CRQ);
    trace_hw.if2crq = C(IF2CRQ);
    trace_hw.if2mctl = C(IF2MCTL);
    trace_hw.if2arb2 = C(IF2ARB2);
}

static void tiva_trace_report(void)
{
    if (!can_trace.frozen) return;

    printf("CAN_TRACE_HW,nwda1=%04X,nwda2=%04X,"
           "txrq1=%04X,txrq2=%04X,"
           "msg1val=%04X,msg2val=%04X,"
           "if1crq=%04X,if2crq=%04X,"
           "if2mctl=%04X,if2arb2=%04X\n",
           (unsigned)trace_hw.nwda1,
           (unsigned)trace_hw.nwda2,
           (unsigned)trace_hw.txrq1,
           (unsigned)trace_hw.txrq2,
           (unsigned)trace_hw.msg1val,
           (unsigned)trace_hw.msg2val,
           (unsigned)trace_hw.if1crq,
           (unsigned)trace_hw.if2crq,
           (unsigned)trace_hw.if2mctl,
           (unsigned)trace_hw.if2arb2);

    can_trace_report(&can_trace);
    can_trace.frozen = false;
}

static void trace_event(CanTraceKind kind, unsigned mailbox,
                        unsigned pending, unsigned control,
                        const CanFrame *frame, int64_t stamp)
{
    if (!can_trace.active || can_trace.frozen) return;

    CanTraceEntry e = {
        .timestamp_us = (uint32_t)stamp,
        .kind = (uint8_t)kind,
        .mailbox = (uint8_t)mailbox,
        .pending = (uint16_t)pending,
        .control = (uint16_t)control,
        .error = (uint16_t)last_err,
        .status = (uint16_t)last_sts,
        .queued = (uint8_t)rx_count
    };

    if (frame) {
        e.id = frame->id;
        e.dlc = frame->dlc;
        memcpy(e.data, frame->data,
               frame->dlc <= 8U ? frame->dlc : 8U);
    }

    can_trace_record(&can_trace, &e);
}

void tiva_set_uart_poll(TivaUartPollFn fn) { uart_poll_fn = fn; }
void tiva_set_uart_ingress(TivaUartPollFn fn) { uart_ingress_fn = fn; }

/* Single producer (ISR), single consumer (Studio scheduler). */
#define UART_RX_CAPACITY 1024U
#define UART_RX_MASK (UART_RX_CAPACITY - 1U)
#define UART_RX_SOFTWARE_OVERFLOW 0x100U

static unsigned char uart_rx_ring[UART_RX_CAPACITY];
static atomic_uint uart_rx_head;
static atomic_uint uart_rx_tail;
static atomic_uint uart_rx_errors;

void StudioUART0Handler(void)
{
    uint32_t flags = UARTIntStatus(UART0_BASE, true);
    UARTIntClear(UART0_BASE, flags);

    unsigned errors = UARTRxErrorGet(UART0_BASE);
    if (errors) {
        atomic_fetch_or(&uart_rx_errors, errors);
        UARTRxErrorClear(UART0_BASE);
    }

    /* Bound interrupt work to the hardware FIFO capacity. */
    for (unsigned i = 0; i < 16U; ++i) {
        if (!UARTCharsAvail(UART0_BASE)) break;

        uint32_t raw = HWREG(UART0_BASE + UART_O_DR);

        if (raw & 0xF00U) {
            atomic_fetch_or(&uart_rx_errors,
                            (raw >> 8) & 0xFU);
            continue;
        }

        unsigned head = atomic_load_explicit(
            &uart_rx_head, memory_order_relaxed);

        unsigned next = (head + 1U) & UART_RX_MASK;

        if (next == atomic_load_explicit(
                &uart_rx_tail, memory_order_acquire)) {
            atomic_fetch_or(&uart_rx_errors,
                            UART_RX_SOFTWARE_OVERFLOW);
            continue;
        }

        uart_rx_ring[head] = (unsigned char)raw;

        atomic_store_explicit(
            &uart_rx_head, next, memory_order_release);
    }
}

unsigned tiva_uart_rx_errors(void)
{
    return atomic_exchange(&uart_rx_errors, 0U);
}

bool tiva_uart_getc(int *ch)
{
    unsigned tail = atomic_load_explicit(
        &uart_rx_tail, memory_order_relaxed);

    if (tail == atomic_load_explicit(
            &uart_rx_head, memory_order_acquire))
        return false;

    *ch = uart_rx_ring[tail];

    atomic_store_explicit(
        &uart_rx_tail,
        (tail + 1U) & UART_RX_MASK,
        memory_order_release);

    return true;
}

static void uart_rx_interrupt_init(void)
{
    UARTIntDisable(UART0_BASE, 0xFFFFFFFFU);
    UARTFIFOEnable(UART0_BASE);

    UARTFIFOLevelSet(
        UART0_BASE, UART_FIFO_TX1_8, UART_FIFO_RX1_8);

    UARTRxErrorClear(UART0_BASE);
    UARTIntClear(UART0_BASE, 0xFFFFFFFFU);

    IntPrioritySet(INT_UART0, 0x80U);

    UARTIntEnable(UART0_BASE,
        UART_INT_RX | UART_INT_RT |
        UART_INT_OE | UART_INT_BE |
        UART_INT_PE | UART_INT_FE);

    IntEnable(INT_UART0);
    IntMasterEnable();
}

/* Only the cooperative Studio owner accesses this ring (no ISR or other task).
 * The real-time protocol formats at most 159 characters plus CRLF per reply.
 * Reserve four whole replies; enqueue is atomic with respect to capacity. */
#define UART_TX_LINE_MAX 159U
#define UART_TX_QUEUE_CAP (4U * (UART_TX_LINE_MAX + 2U))
#define UART_TX_POLL_BUDGET 4U
static unsigned char uart_tx_ring[UART_TX_QUEUE_CAP];
static unsigned uart_tx_head, uart_tx_tail, uart_tx_count;

static void uart_tx_push(unsigned char c)
{
    uart_tx_ring[uart_tx_head] = c;
    if (++uart_tx_head == UART_TX_QUEUE_CAP) uart_tx_head = 0U;
    ++uart_tx_count;
}

static void uart_tx_pop(void)
{
    if (++uart_tx_tail == UART_TX_QUEUE_CAP) uart_tx_tail = 0U;
    --uart_tx_count;
}

bool tiva_uart_tx_enqueue_line(const char *line)
{
    if (!line) return false;
    unsigned n = 0U;
    while (n <= UART_TX_LINE_MAX && line[n]) {
        if (line[n] == '\r' || line[n] == '\n') return false;
        ++n;
    }
    if (n > UART_TX_LINE_MAX || n + 2U > UART_TX_QUEUE_CAP - uart_tx_count)
        return false;
    for (unsigned i = 0U; i < n; ++i) uart_tx_push((unsigned char)line[i]);
    uart_tx_push('\r');
    uart_tx_push('\n');
    return true;
}

bool tiva_uart_tx_enqueue_optional(const char *line)
{
    /* At most one optional frame behind the existing reply. Leave room
     * for at least two full ordinary replies even before the UART drains. */
    unsigned length=0;
    while (length<135U && line[length]) ++length;
    if (length>=135U || uart_tx_count>UART_TX_LINE_MAX+2U ||
        length+2U+2U*(UART_TX_LINE_MAX+2U)>UART_TX_QUEUE_CAP-uart_tx_count)
        return false;
    return tiva_uart_tx_enqueue_line(line);
}

/* Two complete command replies remain reserved. Check before encoding. */
bool tiva_uart_tx_stream_ready(void)
{
    return uart_tx_count <= UART_TX_LINE_MAX+2U &&
        3U*(UART_TX_LINE_MAX+2U) <= UART_TX_QUEUE_CAP-uart_tx_count;
}

void tiva_uart_tx_poll(void)
{
    for (unsigned i = 0U; i < UART_TX_POLL_BUDGET && uart_tx_count; ++i) {
        if (!UARTCharPutNonBlocking(UART0_BASE, uart_tx_ring[uart_tx_tail]))
            break; /* FIFO full: leave byte queued, do not spin. */
        uart_tx_pop();
    }
}

/* Ordinary synchronous output (including terminal diagnostics) must follow,
 * not overtake, queued real-time replies. The live MODE_STATE path uses only
 * enqueue/poll, never this blocking path. */
static void uart_tx_sync_byte(unsigned char byte)
{
    /* Stdout is line-preserving and used outside the timed stream. Drain RX
     * while the FIFO shifts out bytes. This callback never dispatches or
     * writes UART, so it cannot recurse or overtake the current output. */
    while (!UARTCharPutNonBlocking(UART0_BASE, byte)) {
        if (uart_ingress_fn) uart_ingress_fn();
    }
}

static void uart_tx_flush_queued(void)
{
    while (uart_tx_count) {
        uart_tx_sync_byte(uart_tx_ring[uart_tx_tail]);
        uart_tx_pop();
    }
}

void tiva_uart_putc(char c)
{
    uart_tx_flush_queued();
    uart_tx_sync_byte((unsigned char)c);
}

int _write(int fd, const char *ptr, int len)
{
    (void)fd;
    uart_tx_flush_queued();
    for (int i = 0; i < len; ++i) {
        if (ptr[i] == '\n') uart_tx_sync_byte('\r');
        uart_tx_sync_byte((unsigned char)ptr[i]);
    }
    return len;
}

static int64_t tiva_now_us(void)
{
    uint32_t cur = HWREG(TIMER0_BASE + TIMER_O_TAV);
    accum_ticks += (uint32_t)(cur - last_timer_tick);
    last_timer_tick = cur;
    return (int64_t)(accum_ticks / CLOCK_MHZ);
}

static void park_tx_recessive(void)
{
    TX_LATCH = CAN_TX_PIN;
    G(DIR) |= CAN_TX_PIN;
    G(AFSEL) &= ~CAN_TX_PIN;
    G(DEN) |= CAN_TX_PIN;
    TX_LATCH = CAN_TX_PIN;
}

static bool wait_peripheral(uint32_t periph)
{
    for (unsigned i = 0; i < 200000U; ++i)
        if (SysCtlPeripheralReady(periph)) return true;
    return false;
}

static bool idle_if(uint32_t offset)
{
    int64_t deadline = tiva_now_us() + 1000LL;
    while (HWREG(CAN0_BASE + offset) & CAN_IF1CRQ_BUSY) {
        if (tiva_now_us() >= deadline) return false;
    }
    return true;
}

static void latch_fault(const char *why)
{
    if (!transport_fault) fault_reason = why;
    transport_fault = true;
}

static bool poll_status(bool *tx_seen)
{
    uint32_t s = C(STS), e = C(ERR);
    uint32_t lec = s & CAN_STS_LEC_M;
    unsigned tec = e & 0xFFU, rec = (e >> 8) & 0x7FU;
    last_sts = s; last_err = e;
    if (tx_seen && (s & CAN_STS_TXOK)) *tx_seen = true;
    if (tec > peak_tec) peak_tec = tec;
    if (rec > peak_rec) peak_rec = rec;
    /* Count observed error transitions or increasing hardware counters.
     * Counter recovery with a persistent LEC is not a new error.
     * Preserve sticky TXOK and the existing transmission protocol.
     */
    unsigned previous_tec = prev_err & 0xFFU;
    unsigned previous_rec = (prev_err >> 8) & 0x7FU;
    bool new_error = lec != prev_lec ||
                     tec > previous_tec ||
                     rec > previous_rec;

    if (lec >= 1U && lec <= 6U && new_error) {
        lec_cnt[lec]++;
        trace_event(CAN_TRACE_ERROR, 0, 0, 0, NULL, tiva_now_us());
    }
    prev_lec = lec; prev_err = e;
    if ((s & (CAN_STS_BOFF | CAN_STS_EPASS | CAN_STS_EWARN)) ||
        (e & CAN_ERR_RP) || tec >= 96U || rec >= 96U) {
        latch_fault((s & CAN_STS_BOFF) ? "BUS_OFF" : "ERROR_PASSIVE_OR_WARN");
        return false;
    }
    return !transport_fault;
}

static int64_t rx_poll_previous_us;
static int64_t rx_poll_max_gap_us;

static void drain_hw_rx(void)
{
    if (!can_ready) {
        rx_poll_previous_us = 0;
        return;
    }
    int64_t poll_us = tiva_now_us();
    if (rx_poll_previous_us && poll_us >= rx_poll_previous_us) {
        int64_t gap = poll_us - rx_poll_previous_us;
        if (gap > rx_poll_max_gap_us)
            rx_poll_max_gap_us = gap;
    }
    rx_poll_previous_us = poll_us;
    for (unsigned pass = 0; pass < RX_FIFO_COUNT * 2U; ++pass) {
        uint32_t pending = C(NWDA1) & RX_FIFO_MASK;
        if (!pending) break;
        for (unsigned obj = 1U; obj <= RX_FIFO_COUNT; ++obj) {
            if (!(pending & (1U << (obj - 1U)))) continue;
            if (!idle_if(CAN_O_IF2CRQ)) { latch_fault("IF2_BUSY"); return; }
            /* Read and acknowledge the same message object transaction. */
            C(IF2CMSK) = CAN_IF1CMSK_MASK | CAN_IF1CMSK_ARB | CAN_IF1CMSK_CONTROL |
                         CAN_IF1CMSK_DATAA | CAN_IF1CMSK_DATAB |
                         CAN_IF1CMSK_CLRINTPND | CAN_IF1CMSK_NEWDAT;
            C(IF2CRQ) = obj;
            if (!idle_if(CAN_O_IF2CRQ)) { latch_fault("IF2_BUSY"); return; }
            uint32_t mc = C(IF2MCTL);
            if (mc & CAN_IF1MCTL_MSGLST) {
                trace_event(CAN_TRACE_RX_OVERRUN, obj, pending,
                            mc, NULL, tiva_now_us());
                rx_overrun = true;
                latch_fault("RX_HW_OVERRUN");
                return;
            }
            if (!(mc & CAN_IF1MCTL_NEWDAT)) {
                trace_event(CAN_TRACE_RX_EMPTY, obj, pending,
                            mc, NULL, tiva_now_us());
                continue;
            }
            uint32_t arb = C(IF2ARB2);
            unsigned dlc = mc & 0xFU;
            if ((arb & CAN_IF1ARB2_XTD) || (arb & CAN_IF1ARB2_DIR) || dlc > 8U) {
                CanFrame rejected = {0};
                rejected.id = (uint16_t)((arb >> 2) & 0x7FFU);
                rejected.dlc = (uint8_t)dlc;
                trace_event(CAN_TRACE_RX_REJECTED, obj, pending,
                            mc, &rejected, tiva_now_us());
                continue;
            }
            CanFrame frame = {0};
            frame.id = (uint16_t)((arb >> 2) & 0x7FFU);
            frame.dlc = (uint8_t)dlc;
            for (unsigned i = 0; i < 4U; ++i) {
                uint32_t w = HWREG(CAN0_BASE + CAN_O_IF2DA1 + 4U * i);
                if (2U * i < dlc) frame.data[2U * i] = (uint8_t)(w & 0xFFU);
                if (2U * i + 1U < dlc) frame.data[2U * i + 1U] = (uint8_t)((w >> 8) & 0xFFU);
            }
            if (rx_count >= RX_RING_CAP) {
                trace_event(CAN_TRACE_RX_OVERRUN, obj, pending,
                            mc, &frame, tiva_now_us());
                rx_overrun = true;
                latch_fault("RX_SW_OVERRUN");
                return;
            }
            RxSlot *slot = &rx_ring[rx_head];
            slot->frame = frame;
            slot->rx_us = tiva_now_us();
            trace_event(CAN_TRACE_RX, obj, pending,
                        mc, &frame, slot->rx_us);
            can_rx_bits += can_nominal_bits(frame.dlc);
            ++rx_frames; last_rx_id=frame.id; last_rx_us=slot->rx_us;
            rx_head = (rx_head + 1U) % RX_RING_CAP;
            rx_count++;
            if (rx_count > rx_high_water) rx_high_water = rx_count;
        }
    }
}

static bool clock_ok(void)
{
    uint32_t a = S(RCC), b = S(RCC2);
    if (SysCtlClockGet() != CLOCK_MHZ * 1000000U ||
        (a & (SYSCTL_RCC_XTAL_M | SYSCTL_RCC_MOSCDIS)) != SYSCTL_RCC_XTAL_16MHZ)
        return false;
    return (S(PLLSTAT) & SYSCTL_PLLSTAT_LOCK) && (a & SYSCTL_RCC_USESYSDIV) &&
        (b & (SYSCTL_RCC2_USERCC2 | SYSCTL_RCC2_DIV400 | SYSCTL_RCC2_SYSDIV2_M |
              SYSCTL_RCC2_SYSDIV2LSB | SYSCTL_RCC2_PWRDN2 | SYSCTL_RCC2_BYPASS2 |
              SYSCTL_RCC2_OSCSRC2_M)) ==
        (SYSCTL_RCC2_USERCC2 | SYSCTL_RCC2_DIV400 | (4U << 22));
}

static bool configure_can0(void)
{
    can_ready = false;
    park_tx_recessive();
    SysCtlPeripheralReset(SYSCTL_PERIPH_CAN0);
    if (!wait_peripheral(SYSCTL_PERIPH_CAN0)) return false;
    if (!(C(CTL) & CAN_CTL_INIT)) return false;

    /* Verified V5 timing: 80 MHz, BRP=4 (50 ns/tq), 20 tq/bit, TSEG1=15, TSEG2=4 (80% SP), SJW=4, DAR=0. */
    const uint32_t bit = ((15U - 1U) << 8) | ((4U - 1U) << 12) | ((4U - 1U) << 6) | (4U - 1U);
    C(CTL) = CAN_CTL_INIT | CAN_CTL_CCE;
    C(BIT) = bit;
    C(BRPE) = 0U;
    C(CTL) = CAN_CTL_INIT;

    if (!idle_if(CAN_O_IF1CRQ)) return false;
    C(IF1CMSK) = CAN_IF1CMSK_WRNRD | CAN_IF1CMSK_MASK | CAN_IF1CMSK_ARB |
                 CAN_IF1CMSK_CONTROL | CAN_IF1CMSK_DATAA | CAN_IF1CMSK_DATAB |
                 CAN_IF1CMSK_CLRINTPND;
    C(IF1MSK1) = 0U; C(IF1MSK2) = 0U;
    C(IF1ARB1) = 0U; C(IF1ARB2) = 0U;
    C(IF1MCTL) = 0U;
    C(IF1DA1) = 0U; C(IF1DA2) = 0U; C(IF1DB1) = 0U; C(IF1DB2) = 0U;
    for (unsigned i = 1U; i <= 32U; ++i) {
        C(IF1CRQ) = i;
        if (!idle_if(CAN_O_IF1CRQ)) return false;
    }
    if (C(MSG1VAL) | C(MSG2VAL) | C(TXRQ1) | C(TXRQ2) | C(NWDA1) | C(NWDA2) |
        C(MSG1INT) | C(MSG2INT))
        return false;

    /* 16-object standard data-frame FIFO (objects 1..16); TX uses object 32. */
    for (unsigned i = 1U; i <= RX_FIFO_COUNT; ++i) {
        if (!idle_if(CAN_O_IF1CRQ)) return false;
        uint32_t mctl = CAN_IF1MCTL_UMASK | 8U |
            (i == RX_FIFO_COUNT ? CAN_IF1MCTL_EOB : 0U);
        C(IF1MSK1) = 0U;
        C(IF1MSK2) = CAN_IF1MSK2_MXTD | CAN_IF1MSK2_MDIR;
        C(IF1ARB1) = 0U;
        C(IF1ARB2) = CAN_IF1ARB2_MSGVAL;
        C(IF1MCTL) = mctl;
        C(IF1CMSK) = CAN_IF1CMSK_WRNRD | CAN_IF1CMSK_MASK | CAN_IF1CMSK_ARB | CAN_IF1CMSK_CONTROL;
        C(IF1CRQ) = i;
        if (!idle_if(CAN_O_IF1CRQ) || !idle_if(CAN_O_IF2CRQ)) return false;
        C(IF2CMSK) = CAN_IF1CMSK_MASK | CAN_IF1CMSK_ARB | CAN_IF1CMSK_CONTROL;
        C(IF2CRQ) = i;
        if (!idle_if(CAN_O_IF2CRQ)) return false;
        if ((C(IF2MSK2) & (CAN_IF1MSK2_MXTD | CAN_IF1MSK2_MDIR | CAN_IF1MSK2_IDMSK_M)) !=
                (CAN_IF1MSK2_MXTD | CAN_IF1MSK2_MDIR) ||
            C(IF2MSK1) != 0U || C(IF2ARB1) != 0U ||
            (C(IF2ARB2) & 0xFFFCU) != CAN_IF1ARB2_MSGVAL ||
            (C(IF2MCTL) & 0xFF8FU) != mctl)
            return false;
    }
    if (C(MSG1VAL) != RX_FIFO_MASK || C(MSG2VAL) != 0U) return false;

    GPIOPinConfigure(GPIO_PB4_CAN0RX);
    GPIOPinConfigure(GPIO_PB5_CAN0TX);
    G(AMSEL) &= ~CAN_PINS;
    GPIOPinTypeCAN(GPIO_PORTB_BASE, CAN_PINS);

    if (!clock_ok() || C(BIT) != bit || C(BRPE) != 0U ||
        (C(CTL) & 0xFFU) != CAN_CTL_INIT ||
        (G(AFSEL) & CAN_PINS) != CAN_PINS ||
        (G(PCTL) & 0x00FF0000U) != 0x00880000U ||
        (G(DEN) & CAN_PINS) != CAN_PINS ||
        ((G(AMSEL) | G(ODR) | G(PUR) | G(PDR)) & CAN_PINS) != 0U ||
        (G(DR8R) & CAN_PINS) != CAN_PINS || (G(SLR) & CAN_PINS) != 0U) {
        C(CTL) = CAN_CTL_INIT;
        park_tx_recessive();
        return false;
    }
    C(STS) = CAN_STS_LEC_NOEVENT;
    prev_lec = 7U; prev_err = 0U;
    C(CTL) = 0U;
    if ((C(CTL) & 0xFFU) != 0U) {
        C(CTL) = CAN_CTL_INIT;
        park_tx_recessive();
        return false;
    }
    rx_head = rx_tail = rx_count = 0U;
    transport_fault = false;
    rx_overrun = false;
    fault_reason = "NONE";
    can_ready = true;
    return true;
}

static void cancel_tx_obj(void)
{
    if (!idle_if(CAN_O_IF1CRQ)) return;
    C(IF1ARB1) = 0U;
    C(IF1ARB2) = 0U;
    C(IF1MCTL) = 0U;
    C(IF1CMSK) = CAN_IF1CMSK_WRNRD | CAN_IF1CMSK_ARB |
                 CAN_IF1CMSK_CONTROL | CAN_IF1CMSK_CLRINTPND;
    C(IF1CRQ) = TX_OBJ;
    (void)idle_if(CAN_O_IF1CRQ);
}

static bool tx_pending(void) { return (C(TXRQ2) & TX_OBJ_MASK) != 0U; }

static CanBackendResult transmit(const CanFrame *frame, int64_t deadline_us,
                                 int64_t *done_us, bool timed)
{
    if (!can_ready || transport_fault || !frame || !done_us ||
        frame->id > 0x7FFU || frame->dlc > 8U)
        return CAN_BACKEND_ERROR;
    int64_t start = tiva_now_us();
    if (deadline_us <= start || (timed && deadline_us - start > TX_TIMED_WINDOW_US))
        return CAN_BACKEND_ERROR;
    drain_hw_rx();
    if (!poll_status(NULL)) return CAN_BACKEND_ERROR;
    if (C(TXRQ1) || C(TXRQ2)) { latch_fault("TX_PENDING"); return CAN_BACKEND_ERROR; }
    if (!idle_if(CAN_O_IF1CRQ)) { latch_fault("IF1_BUSY"); return CAN_BACKEND_ERROR; }

    uint8_t buf[8] = {0};
    if (frame->dlc) memcpy(buf, frame->data, frame->dlc);
    uint32_t arb = ((uint32_t)frame->id << 2) | CAN_IF1ARB2_DIR | CAN_IF1ARB2_MSGVAL;
    C(IF1ARB1) = 0U;
    C(IF1ARB2) = arb;
    C(IF1MCTL) = (uint32_t)frame->dlc | CAN_IF1MCTL_EOB;
    for (unsigned i = 0; i < 4U; ++i)
        HWREG(CAN0_BASE + CAN_O_IF1DA1 + 4U * i) = buf[2U * i] | ((uint32_t)buf[2U * i + 1U] << 8);
    if (C(IF1ARB2) != arb || (C(IF1MCTL) & 0xFU) != frame->dlc ||
        C(IF1DA1) != (buf[0] | ((uint32_t)buf[1] << 8)) ||
        C(IF1DA2) != (buf[2] | ((uint32_t)buf[3] << 8)) ||
        C(IF1DB1) != (buf[4] | ((uint32_t)buf[5] << 8)) ||
        C(IF1DB2) != (buf[6] | ((uint32_t)buf[7] << 8))) {
        latch_fault("TX_STAGING");
        return CAN_BACKEND_ERROR;
    }
    if (!poll_status(NULL)) return CAN_BACKEND_ERROR;
    if (tiva_now_us() >= deadline_us) return CAN_BACKEND_ERROR;

    /* Proven V5 order: clear sticky state only immediately before submission. */
    C(STS) = CAN_STS_LEC_NOEVENT;
    prev_lec = 7U; prev_err = C(ERR);
    tx_attempts++;
    C(IF1CMSK) = CAN_IF1CMSK_WRNRD | CAN_IF1CMSK_ARB | CAN_IF1CMSK_CONTROL |
                 CAN_IF1CMSK_TXRQST | CAN_IF1CMSK_DATAA | CAN_IF1CMSK_DATAB;
    C(IF1CRQ) = TX_OBJ;
    trace_event(CAN_TRACE_TX_REQUEST, TX_OBJ, 0,
                frame->dlc, frame, tiva_now_us());
    if (!idle_if(CAN_O_IF1CRQ)) { latch_fault("IF1_BUSY"); return CAN_BACKEND_ERROR; }

    bool tx_seen = false;
    for (;;) {
        drain_hw_rx();
        if (!poll_status(&tx_seen)) {
            cancel_tx_obj();
            return CAN_BACKEND_ERROR;
        }
        if (tx_seen && !tx_pending()) {
            int64_t done = tiva_now_us();
            if (done >= deadline_us) {
                latch_fault("TX_DEADLINE");
                return CAN_BACKEND_ERROR;
            }
            trace_event(CAN_TRACE_TX_COMPLETE, TX_OBJ, 0,
                        frame->dlc, frame, done);
            tx_successes++;
            can_tx_bits += can_nominal_bits(frame->dlc);
            *done_us = done;
            return CAN_BACKEND_OK;
        }
        if (tiva_now_us() >= deadline_us) {
            cancel_tx_obj();
            latch_fault("TX_DEADLINE");
            return CAN_BACKEND_ERROR;
        }
        if (uart_poll_fn) uart_poll_fn();
    }
}

static CanBackendResult tiva_send_deadline(const CanFrame *frame, int64_t deadline_us, int64_t *done_us)
{
    int64_t bound=tiva_now_us()+TX_TIMED_WINDOW_US;
    return transmit(frame, deadline_us<bound?deadline_us:bound, done_us, true);
}

static CanBackendResult tiva_backend_send(void *ctx, const CanFrame *frame)
{
    (void)ctx;
    int64_t done = 0;
    return transmit(frame, tiva_now_us() + TX_DEFAULT_TIMEOUT_US, &done, false);
}

/* Called by the cooperative CAN owner after transport_clean().
 * No hardware access, frame removal, allocation or queue mutation. */
static bool tiva_queued_heartbeat(uint8_t node, uint8_t nmt,
                                  int64_t *timestamp_us)
{
    if (!timestamp_us || !can_ready || transport_fault ||
        rx_overrun || node < 1U || node > 126U)
        return false;

    int64_t latest = 0;
    unsigned pos = rx_tail;

    for (unsigned i = 0; i < rx_count; ++i) {
        const RxSlot *slot = &rx_ring[pos];

        if (slot->frame.id == 0x700U + node) {
            /* Never conceal malformed or changed heartbeat states. */
            if (slot->frame.dlc != 1U ||
                slot->frame.data[0] != nmt)
                return false;

            if (slot->rx_us > latest)
                latest = slot->rx_us;
        }

        pos = (pos + 1U) % RX_RING_CAP;
    }

    if (!latest) return false;
    *timestamp_us = latest;
    return true;
}

static CanBackendResult tiva_receive_timed(CanFrame *frame, int64_t *rx_us)
{
    if (!can_ready || !frame || !rx_us) return CAN_BACKEND_ERROR;
    drain_hw_rx();
    (void)poll_status(NULL);
    if (transport_fault) return CAN_BACKEND_ERROR;
    if (!rx_count) return CAN_BACKEND_WOULD_BLOCK;
    RxSlot slot = rx_ring[rx_tail];
    rx_tail = (rx_tail + 1U) % RX_RING_CAP;
    rx_count--;
    *frame = slot.frame;
    *rx_us = slot.rx_us;
    return CAN_BACKEND_OK;
}

static CanBackendResult tiva_backend_receive(void *ctx, CanFrame *frame)
{
    (void)ctx;
    int64_t us = 0;
    return tiva_receive_timed(frame, &us);
}

static const char *tiva_prepare_detection(void)
{
    if (!can_ready || transport_fault) {
        if (!configure_can0()) return "CAN_INIT";
    } else {
        drain_hw_rx();
        rx_head = rx_tail = rx_count = 0U;
        if (!poll_status(NULL)) return "CAN_STATE";
    }
    return NULL;
}

static bool tiva_transport_clean(void)
{
    if (!can_ready) return false;
    drain_hw_rx();
    return poll_status(NULL) && !rx_overrun;
}

TivaCanSnapshot tiva_can_snapshot(void)
{
    return (TivaCanSnapshot){
        .reason=fault_reason,.sts=last_sts,.err=last_err,.peak_tec=peak_tec,.peak_rec=peak_rec,
        .tx_ok=tx_successes,.tx_att=tx_attempts,.rx_hw=rx_high_water,.ack=lec_cnt[3],
        .bit1=lec_cnt[4],.bit0=lec_cnt[5],.stuff=lec_cnt[1],.form=lec_cnt[2],.crc=lec_cnt[6],
        .ready=can_ready,.fault=transport_fault,.rx_overrun=rx_overrun,
    };
}

void tiva_print_can_fields(const TivaCanSnapshot *s)
{
    printf("ready=%u,fault=%u,reason=%s,sts=%02X,err=%04X,tec=%u,rec=%u,"
           "peak_tec=%u,peak_rec=%u,tx_ok=%u,tx_att=%u,rx_hw=%u,ack=%u,bit1=%u,bit0=%u,stuff=%u,form=%u,crc=%u,rx_overrun=%u\n",
        (unsigned)s->ready, (unsigned)s->fault, s->reason,
        s->sts, s->err, s->err & 0xFFU, (s->err >> 8) & 0x7FU,
        s->peak_tec,s->peak_rec,s->tx_ok,s->tx_att,s->rx_hw,
        s->ack,s->bit1,s->bit0,s->stuff,s->form,s->crc,(unsigned)s->rx_overrun);
    fflush(stdout);
}

static void tiva_capture_can_evidence(MotorCanEvidence *e)
{
    *e=(MotorCanEvidence){.tx_attempts=tx_attempts,.tx_ok=tx_successes,.rx_frames=rx_frames,
        .ack=lec_cnt[3],.bit1=lec_cnt[4],.bit0=lec_cnt[5],.stuff=lec_cnt[1],.form=lec_cnt[2],.crc=lec_cnt[6],
        .sts=last_sts,.err=last_err,.rx_queued=rx_count,.rx_high_water=rx_high_water,
        .last_rx_id=last_rx_id,.last_rx_us=last_rx_us,
        .rx_poll_max_gap_us=rx_poll_max_gap_us,
        .fault=transport_fault,.rx_overrun=rx_overrun};
    rx_poll_max_gap_us = 0;
    rx_poll_previous_us = 0;
}

static void tiva_report_transport(void)
{
    TivaCanSnapshot snapshot = tiva_can_snapshot();
    fputs("TIVA_CAN_STATUS,",stdout);
    tiva_print_can_fields(&snapshot);
}

void tiva_report_aq_sdo_can(uint32_t request_id, const char *phase)
{
    if (can_ready) (void)poll_status(NULL);
    TivaCanSnapshot snapshot = tiva_can_snapshot();
    printf("AQ_SDO_CAN,3,%" PRIu32 ",%s,",request_id,phase);
    tiva_print_can_fields(&snapshot);
}

static const char *tiva_recover_transport(void)
{
    if (!configure_can0()) return "CAN_RECOVER_FAILED";
    return NULL;
}

static void tiva_wait(void)
{
    int64_t end = tiva_now_us() + 1000LL;
    do {
        if (uart_poll_fn) uart_poll_fn();
        drain_hw_rx();
        if (can_ready) (void)poll_status(NULL);
    } while (tiva_now_us() < end);
}

static bool tiva_wait_until(int64_t target_us)
{
    while (tiva_now_us() < target_us) {
        if (uart_poll_fn) uart_poll_fn();
        drain_hw_rx();
        if (can_ready) (void)poll_status(NULL);
    }
    return true;
}

static bool tiva_motion_transport_qualified(void)
{
    return can_ready && !transport_fault && !rx_overrun;
}

MotorServicePlatform tiva_platform_init(void)
{
    SysCtlClockSet(SYSCTL_OSC_MAIN | SYSCTL_XTAL_16MHZ | SYSCTL_SYSDIV_2_5 | SYSCTL_USE_PLL);
    (void)SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOB);
    (void)wait_peripheral(SYSCTL_PERIPH_GPIOB);
    park_tx_recessive();

    (void)SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOA);
    (void)SysCtlPeripheralEnable(SYSCTL_PERIPH_UART0);
    (void)wait_peripheral(SYSCTL_PERIPH_GPIOA);
    (void)wait_peripheral(SYSCTL_PERIPH_UART0);
    GPIOPinConfigure(GPIO_PA0_U0RX);
    GPIOPinConfigure(GPIO_PA1_U0TX);
    GPIOPinTypeUART(GPIO_PORTA_BASE, GPIO_PIN_0 | GPIO_PIN_1);
    UARTConfigSetExpClk(UART0_BASE, CLOCK_MHZ * 1000000U, 115200U,
        UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE | UART_CONFIG_PAR_NONE);
    UARTFIFOEnable(UART0_BASE);
    UARTRxErrorClear(UART0_BASE);
    setvbuf(stdout, NULL, _IONBF, 0);

    (void)SysCtlPeripheralEnable(SYSCTL_PERIPH_TIMER0);
    (void)wait_peripheral(SYSCTL_PERIPH_TIMER0);
    TimerConfigure(TIMER0_BASE, TIMER_CFG_PERIODIC_UP);
    TimerLoadSet(TIMER0_BASE, TIMER_A, UINT32_MAX);
    TimerEnable(TIMER0_BASE, TIMER_A);
    last_timer_tick = HWREG(TIMER0_BASE + TIMER_O_TAV);
    accum_ticks = 0U;

    (void)SysCtlPeripheralEnable(SYSCTL_PERIPH_CAN0);
    (void)wait_peripheral(SYSCTL_PERIPH_CAN0);
    (void)configure_can0();
    uart_rx_interrupt_init();

    return (MotorServicePlatform){
        .can = {
            .context = NULL,
            .send = tiva_backend_send,
            .receive = tiva_backend_receive,
            .close = NULL,
            .confirmed_cycle_required = true,
            .confirmed_cycle = NULL,
        },
        .prepare_detection = tiva_prepare_detection,
        .transport_clean = tiva_transport_clean,
        .report_transport = tiva_report_transport,
        .capture_can_evidence = tiva_capture_can_evidence,
        .trace_reset=tiva_trace_reset,
        .trace_freeze=tiva_trace_freeze,
        .trace_report=tiva_trace_report,
        .recover_transport = tiva_recover_transport,
        .now_us = tiva_now_us,
        .wait = tiva_wait,
        .wait_until = tiva_wait_until,
        .send_deadline = tiva_send_deadline,
        .receive_timed = tiva_receive_timed,
        .queued_heartbeat = tiva_queued_heartbeat,
        .recover_isolated_sdo = NULL,
        .motion_transport_qualified = tiva_motion_transport_qualified,
        .recover_idle_heartbeat = NULL,
    };
}
