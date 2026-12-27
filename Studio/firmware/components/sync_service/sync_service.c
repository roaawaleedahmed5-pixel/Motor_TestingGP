#include "sync_service.h"
#include "avatar_m_pdo.h"
#include "canopen_ids.h"
#include <stddef.h>

#define RX_LIMIT 64U

bool studio_sync_group_init(StudioSyncGroup *g, const uint8_t *nodes,
                            const int32_t *refs, unsigned count)
{
    if (!g || !nodes || !refs || count < 2U || count > STUDIO_SYNC_MAX_AXES)
        return false;
    StudioSyncGroup next = {0};
    for (unsigned i = 0; i < count; ++i) {
        if (!canopen_node_id_valid(nodes[i]) || nodes[i] == 127U) return false;
        for (unsigned j = 0; j < i; ++j)
            if (nodes[i] == nodes[j]) return false;
        next.axes[i] = (StudioSyncAxis){.node=nodes[i], .applied_target=refs[i]};
    }
    next.count = count;
    *g = next;
    return true;
}

/* Centralized transaction stage and transmission evidence. */
static void begin_tx(StudioSyncGroup *g, const char *stage,
                     uint8_t node)
{
    g->stage = stage;
    g->exchange_node = node;
    g->tx_confirmed = false;
    g->last_tx_done_us = 0;
}

static void confirm_tx(StudioSyncGroup *g, uint64_t done)
{
    g->tx_confirmed = true;
    g->last_tx_done_us = done;
}

static const char *fail(StudioSyncGroup *g, const char *reason)
{
    g->faulted = true;
    return reason;
}

/* Preserve the original terminal reason while exposing exactly where
 * correlation stopped. The owner reports the record after group disable. */
static const char *tpdo_failure(StudioSyncGroup *g,const StudioSyncIo *io,
    unsigned axis,const char *reason,const char *detail,uint64_t done,uint64_t deadline,
    unsigned remaining,int rc,uint64_t rx,uint16_t id)
{
    g->fault_node=g->axes[axis].node;
    g->fault_detail=detail;
    g->fault_tx_done_us=done;
    g->fault_time_us=io->transport->now_us(io->context);
    g->fault_deadline_us=deadline;
    g->fault_rx_us=rx;
    g->fault_rx_id=id;
    g->fault_rx_result=rc;
    g->fault_rx_remaining=remaining;
    return fail(g,reason);
}

static bool tpdo4(uint16_t id) { return id > 0x480U && id <= 0x4ffU; }
static bool foreign_command(uint16_t id)
{
    return id == 0x080U || (id > 0x500U && id <= 0x57fU);
}

/* Drain unexpected traffic before staging and before SYNC. The observer
 * remains responsible for all peer and heartbeat policy. */
static bool drain(const StudioSyncIo *io, unsigned *remaining, uint64_t deadline)
{
    const CanBackendConfirmedCycle *t = io->transport;
    while (*remaining) {
        uint64_t now = t->now_us(io->context), rx = 0;
        CanFrame f = {0};
        if (now >= deadline || !io->guard(io->context)) return false;
        --*remaining;
        CanBackendResult rc = t->receive_until(io->context, &f, now, &rx);
        if (rc == CAN_BACKEND_WOULD_BLOCK) return true;
        if (rc != CAN_BACKEND_OK || rx > t->now_us(io->context) ||
            tpdo4(f.id) || foreign_command(f.id) || !io->observe(io->context, &f, rx))
            return false;
    }
    return false;
}

/* Receive and correlate one staged axis response.
 * Shares the cycle deadline and receive budget. */
static const char *receive_axis_feedback(
    StudioSyncGroup *g, const StudioSyncIo *io,
    unsigned i, uint64_t done, uint64_t staging,
    unsigned *remaining, AvatarMFeedback *feedback,
    uint64_t *stamp)
{
    const CanBackendConfirmedCycle *t = io->transport;
    CanFrame f = {0};
    for (;;) {
        uint64_t rx = 0;
        const char *detail = !*remaining ? "RX_BUDGET" :
            t->now_us(io->context)>=staging ? "DEADLINE" :
            !io->guard(io->context) ? "GUARD" : NULL;
        if(detail)
            return tpdo_failure(g,io,i,"SYNC_TPDO_TIMEOUT",detail,done,staging,*remaining,-1,0,0);
        --*remaining;
        CanBackendResult rc=t->receive_until(io->context,&f,staging,&rx);
        if(rc!=CAN_BACKEND_OK) {
            detail=rc==CAN_BACKEND_ERROR ? "RX_BACKEND" :
                !io->guard(io->context) ? "GUARD" : "NO_REPLY";
            return tpdo_failure(g,io,i,"SYNC_TPDO_TIMEOUT",detail,done,staging,*remaining,(int)rc,rx,0);
        }
        g->last_rx_id=f.id; g->last_rx_us=rx;
        if(rx>=staging || rx>t->now_us(io->context))
            return tpdo_failure(g,io,i,"SYNC_TPDO_TIMEOUT",rx>=staging?"LATE_REPLY":"TIMESTAMP",
                done,staging,*remaining,(int)rc,rx,f.id);
        if (tpdo4(f.id)) {
            const char *bad=rx<=done ? "STALE_TIMESTAMP" :
                f.id!=0x480U+g->axes[i].node ? "WRONG_NODE" :
                !avatar_m_parse_tpdo4(g->axes[i].node,&f,&(*feedback)) ? "INVALID_FRAME" :
                ((*feedback).statusword!=0x0037U && (*feedback).statusword!=0x0437U) ? "DRIVE_STATUS" : NULL;
            g->fault_rx_dlc=f.dlc;
            g->fault_statusword=(*feedback).statusword;
            g->fault_actual=(*feedback).actual_position;
            if(bad) return tpdo_failure(g,io,i,"SYNC_TPDO_CORRELATION",bad,
                done,staging,*remaining,(int)rc,rx,f.id);
            if (io->feedback && !io->feedback(io->context,i,(*feedback).actual_position,
                                              (*feedback).statusword,rx))
                return tpdo_failure(g,io,i,"SYNC_FEEDBACK_GUARD","FEEDBACK_GUARD",
                    done,staging,*remaining,(int)rc,rx,f.id);
            g->fault_rx_dlc=0; g->fault_statusword=0; g->fault_actual=0;
            StudioSyncAxis *a=&g->axes[i];
            a->last_reply_us=(uint32_t)(rx-done);
            if(a->last_reply_us>a->max_reply_us) a->max_reply_us=a->last_reply_us;
            ++a->replies;
            *stamp = rx;
            return NULL;
        }
        if (foreign_command(f.id) || !io->observe(io->context, &f, rx))
            return fail(g, "SYNC_PEER_FAULT");
    }
}

const char *studio_sync_group_cycle(StudioSyncGroup *g, const StudioSyncIo *io,
                                   const int32_t *targets, unsigned count,
                                   uint64_t deadline)
{
    if (!g || !io || !io->transport || !io->transport->now_us ||
        !io->transport->send_confirmed || !io->transport->receive_until ||
        !io->guard || !io->observe || !targets || count != g->count ||
        count < 2U || count > STUDIO_SYNC_MAX_AXES) return "SYNC_ARGUMENT";
    if (g->faulted || g->pending) return "SYNC_GROUP_LATCHED";
    const CanBackendConfirmedCycle *t = io->transport;
    unsigned remaining = RX_LIMIT;
    uint64_t staging=io->staging_deadline_us ? io->staging_deadline_us : deadline;
    if(staging>deadline) return fail(g,"SYNC_ARGUMENT");
    begin_tx(g, "PREFLIGHT", 0);
    if (!drain(io, &remaining, staging)) return fail(g, "SYNC_PREFLIGHT");

    AvatarMFeedback feedback[STUDIO_SYNC_MAX_AXES] = {0};
    uint64_t stamps[STUDIO_SYNC_MAX_AXES] = {0};
    for (unsigned i = 0; i < count; ++i) {
        CanFrame f = {0};
        uint64_t before = t->now_us(io->context), done = 0;
        begin_tx(g, "RPDO", g->axes[i].node);
        if (before >= staging || !io->guard(io->context) ||
            !avatar_m_build_rpdo4(g->axes[i].node, targets[i], &f))
            return fail(g, "SYNC_RPDO_GUARD");
        g->pending = true;
        if (t->send_confirmed(io->context, &f, staging, &done) != CAN_BACKEND_OK ||
            done < before || done >= staging || t->now_us(io->context) < done)
            return fail(g, "SYNC_RPDO_TX");
        confirm_tx(g, done);
        g->stage="TPDO";

        const char *error = receive_axis_feedback(
            g, io, i, done, staging, &remaining,
            &feedback[i], &stamps[i]);
        if (error) return error;
    }
    g->stage="PRE_RELEASE"; g->exchange_node=0;
    if (!drain(io, &remaining, staging)) return fail(g, "SYNC_PRE_RELEASE");
    begin_tx(g, "SYNC", 0);
    CanFrame sync;
    avatar_m_build_sync(&sync);
    uint64_t before = t->now_us(io->context), done = 0;
    if (before >= deadline || !io->guard(io->context))
        return fail(g, "SYNC_RELEASE_GUARD");
    if (t->send_confirmed(io->context, &sync, deadline, &done) != CAN_BACKEND_OK ||
        done < before || done >= deadline || t->now_us(io->context) < done ||
        t->now_us(io->context) >= deadline)
        return fail(g, "SYNC_RELEASE_TX");
    for (unsigned i = 0; i < count; ++i) {
        g->axes[i].feedback_target = g->axes[i].applied_target;
        g->axes[i].actual_position = feedback[i].actual_position;
        g->axes[i].statusword = feedback[i].statusword;
        g->axes[i].feedback_us = stamps[i];
        g->axes[i].applied_target = targets[i];
    }
    confirm_tx(g, done);
    g->last_sync_us = done;
    g->stage="COMPLETE";
    ++g->cycles;
    g->pending = false;
    return NULL;
}
