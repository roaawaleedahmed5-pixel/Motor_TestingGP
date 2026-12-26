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

static const char *fail(StudioSyncGroup *g, const char *reason)
{
    g->faulted = true;
    return reason;
}

/* Preserve the original terminal reason while exposing exactly where
 * correlation stopped. The owner reports the record after group disable. */
static const char *tpdo_timeout(StudioSyncGroup *g,const StudioSyncIo *io,
    unsigned axis,const char *detail,uint64_t done,uint64_t deadline,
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
    return fail(g,"SYNC_TPDO_TIMEOUT");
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
    if (!drain(io, &remaining, deadline)) return fail(g, "SYNC_PREFLIGHT");

    AvatarMFeedback feedback[STUDIO_SYNC_MAX_AXES] = {0};
    uint64_t stamps[STUDIO_SYNC_MAX_AXES] = {0};
    for (unsigned i = 0; i < count; ++i) {
        CanFrame f = {0};
        uint64_t before = t->now_us(io->context), done = 0;
        if (before >= deadline || !io->guard(io->context) ||
            !avatar_m_build_rpdo4(g->axes[i].node, targets[i], &f))
            return fail(g, "SYNC_RPDO_GUARD");
        g->pending = true;
        if (t->send_confirmed(io->context, &f, deadline, &done) != CAN_BACKEND_OK ||
            done < before || done >= deadline || t->now_us(io->context) < done)
            return fail(g, "SYNC_RPDO_TX");

        for (;;) {
            uint64_t rx = 0;
            const char *detail = !remaining ? "RX_BUDGET" :
                t->now_us(io->context)>=deadline ? "DEADLINE" :
                !io->guard(io->context) ? "GUARD" : NULL;
            if(detail)
                return tpdo_timeout(g,io,i,detail,done,deadline,remaining,-1,0,0);
            --remaining;
            CanBackendResult rc=t->receive_until(io->context,&f,deadline,&rx);
            if(rc!=CAN_BACKEND_OK) {
                detail=rc==CAN_BACKEND_ERROR ? "RX_BACKEND" :
                    !io->guard(io->context) ? "GUARD" : "NO_REPLY";
                return tpdo_timeout(g,io,i,detail,done,deadline,remaining,(int)rc,rx,0);
            }
            if(rx>=deadline || rx>t->now_us(io->context))
                return tpdo_timeout(g,io,i,rx>=deadline?"LATE_REPLY":"TIMESTAMP",
                    done,deadline,remaining,(int)rc,rx,f.id);
            if (tpdo4(f.id)) {
                if (rx <= done || !avatar_m_parse_tpdo4(g->axes[i].node, &f, &feedback[i]) ||
                    (feedback[i].statusword != 0x0037U && feedback[i].statusword != 0x0437U))
                    return fail(g, "SYNC_TPDO_CORRELATION");
                if (io->feedback && !io->feedback(io->context,i,feedback[i].actual_position,
                                                  feedback[i].statusword,rx))
                    return fail(g,"SYNC_TRACKING");
                stamps[i] = rx;
                break;
            }
            if (foreign_command(f.id) || !io->observe(io->context, &f, rx))
                return fail(g, "SYNC_PEER_FAULT");
        }
    }
    if (!drain(io, &remaining, deadline)) return fail(g, "SYNC_PRE_RELEASE");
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
    g->last_sync_us = done;
    ++g->cycles;
    g->pending = false;
    return NULL;
}
