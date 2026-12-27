#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#define CAN_TRACE_CAPACITY 16U

typedef enum {
    CAN_TRACE_TX_REQUEST = 1,
    CAN_TRACE_TX_COMPLETE,
    CAN_TRACE_RX,
    CAN_TRACE_RX_REJECTED,
    CAN_TRACE_RX_EMPTY,
    CAN_TRACE_RX_OVERRUN,
    CAN_TRACE_ERROR
} CanTraceKind;

typedef struct {
    uint32_t timestamp_us;
    uint16_t id;
    uint16_t pending;
    uint16_t control;
    uint16_t error;
    uint16_t status;
    uint8_t kind;
    uint8_t mailbox;
    uint8_t dlc;
    uint8_t queued;
    uint8_t data[8];
} CanTraceEntry;

typedef struct {
    CanTraceEntry entries[CAN_TRACE_CAPACITY];
    unsigned head;
    unsigned count;
    bool active;
    bool frozen;
} CanFlightRecorder;

_Static_assert(sizeof(CanFlightRecorder) <= 512U,
               "CAN recorder exceeds RAM budget");

static inline void can_trace_reset(CanFlightRecorder *r)
{
    r->head = 0;
    r->count = 0;
    r->frozen = false;
    r->active = true;
}

static inline void can_trace_freeze(CanFlightRecorder *r)
{
    r->frozen = true;
    r->active = false;
}

static inline void can_trace_record(
    CanFlightRecorder *r, const CanTraceEntry *entry)
{
    if (!r->active || r->frozen) return;

    r->entries[r->head] = *entry;
    r->head = (r->head + 1U) % CAN_TRACE_CAPACITY;

    if (r->count < CAN_TRACE_CAPACITY)
        ++r->count;
}

static inline void can_trace_report(
    const CanFlightRecorder *r)
{
    if (!r->frozen) return;

    printf("CAN_TRACE_BEGIN,count=%u\n", r->count);

    unsigned first =
        (r->head + CAN_TRACE_CAPACITY - r->count)
        % CAN_TRACE_CAPACITY;

    for (unsigned i = 0; i < r->count; ++i) {
        const CanTraceEntry *e =
            &r->entries[(first + i) % CAN_TRACE_CAPACITY];

        printf("CAN_TRACE,index=%u,t_us=%lu,event=%u,"
               "id=%03X,mailbox=%u,dlc=%u,"
               "pending=%04X,control=%04X,"
               "err=%04X,sts=%04X,queued=%u,data=",
               i, (unsigned long)e->timestamp_us,
               (unsigned)e->kind, (unsigned)e->id,
               (unsigned)e->mailbox, (unsigned)e->dlc,
               (unsigned)e->pending,
               (unsigned)e->control,
               (unsigned)e->error,
               (unsigned)e->status,
               (unsigned)e->queued);

        for (unsigned j = 0; j < 8U; ++j)
            printf("%02X", (unsigned)e->data[j]);

        putchar('\n');
    }

    printf("CAN_TRACE_END\n");
    fflush(stdout);
}
