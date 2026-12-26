#include "sync_service.h"
#include "avatar_m_pdo.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    uint64_t now;
    CanFrame staged[8];
    unsigned count;
    CanFrame rx;
    bool ready;
    unsigned fault;
    bool allowed;
} Bus;

static uint64_t tick(void *ctx) { return ((Bus *)ctx)->now++; }
static bool guard(void *ctx) { return ((Bus *)ctx)->allowed; }
static bool observe(void *ctx, const CanFrame *f, uint64_t stamp)
{ (void)ctx; (void)stamp; return f->id != 0x083U; }

static CanBackendResult send(void *ctx, const CanFrame *f, uint64_t limit, uint64_t *done)
{
    Bus *b = ctx;
    if (b->now+10 >= limit) return CAN_BACKEND_ERROR;
    b->staged[b->count++] = *f;
    *done = b->now += 10;
    if (f->id != 0x080U) {
        uint8_t node = (uint8_t)(f->id - 0x500U);
        if (b->fault == 1 && b->count == 2) return CAN_BACKEND_OK;
        if (b->fault == 2 && b->count == 2) node = 1;
        avatar_m_build_tpdo4(node, (int32_t)node * 100, b->fault == 3 ? 0x0040 : 0x0437, &b->rx);
        b->ready = true;
    }
    return CAN_BACKEND_OK;
}
static CanBackendResult receive(void *ctx, CanFrame *f, uint64_t limit, uint64_t *stamp)
{
    Bus *b = ctx;
    if (!b->ready) {
        if (b->now < limit) b->now = limit;
        return CAN_BACKEND_WOULD_BLOCK;
    }
    *f = b->rx;
    *stamp = b->fault == 4 ? b->now-4 : b->now+1;
    b->now += 2;
    b->ready = false;
    return CAN_BACKEND_OK;
}

int main(void)
{
    const CanBackendConfirmedCycle ops = {tick, send, receive};
    uint8_t nodes[] = {3, 4, 5, 6, 1, 2};
    int32_t target[] = {100, -50, 23, 12, 0, 0};
    int32_t refs[6] = {0};
    for (unsigned count=2; count<=6; count+=4) {
        StudioSyncGroup g;
        Bus b = {.now=100,.allowed=true};
        StudioSyncIo io = {.context=&b,.transport=&ops,.guard=guard,.observe=observe};
        assert(studio_sync_group_init(&g,nodes,refs,count));
        assert(!studio_sync_group_cycle(&g,&io,target,count,10000));
        assert(g.cycles==1 && b.count==count+1 && b.staged[count].id==0x080);
        for (unsigned i=0;i<count;++i) {
            assert(b.staged[i].id==0x500U+nodes[i]);
            assert(g.axes[i].applied_target==target[i] && g.axes[i].actual_position==nodes[i]*100);
        }
        assert(!g.pending && !g.faulted);
    }
    for (unsigned fault=1;fault<=4;++fault) {
        StudioSyncGroup g;
        Bus b = {.now=100,.allowed=true,.fault=fault};
        StudioSyncIo io = {.context=&b,.transport=&ops,.guard=guard,.observe=observe};
        assert(studio_sync_group_init(&g,nodes,refs,2));
        assert(studio_sync_group_cycle(&g,&io,target,2,10000));
        assert(g.faulted && g.pending && !g.cycles);
        if(fault==1) {
            assert(g.fault_node==nodes[1] && !strcmp(g.fault_detail,"NO_REPLY"));
            assert(g.fault_time_us>=g.fault_deadline_us && g.fault_tx_done_us<g.fault_deadline_us);
            assert(g.fault_rx_result==CAN_BACKEND_WOULD_BLOCK);
        }
        for (unsigned i=0;i<b.count;++i) assert(b.staged[i].id!=0x080U);
        unsigned before=b.count;
        assert(studio_sync_group_cycle(&g,&io,target,2,20000));
        assert(b.count==before);
    }
    StudioSyncGroup g;
    {
        Bus b = {.now=100,.allowed=false};
        StudioSyncIo io = {.context=&b,.transport=&ops,.guard=guard,.observe=observe};
        assert(studio_sync_group_init(&g,nodes,refs,2));
        assert(studio_sync_group_cycle(&g,&io,target,2,10000));
        assert(g.faulted && !g.pending && b.count==0);
    }
    {
        Bus b = {.now=100,.allowed=true};
        StudioSyncIo io = {.context=&b,.transport=&ops,.guard=guard,.observe=observe};
        assert(studio_sync_group_init(&g,nodes,refs,2));
        assert(studio_sync_group_cycle(&g,&io,target,2,105));
        assert(g.faulted && !g.cycles);
        for (unsigned i=0;i<b.count;++i) assert(b.staged[i].id!=0x080U);
    }
    uint8_t duplicate[]={3,3};
    assert(!studio_sync_group_init(&g,duplicate,refs,2));
    puts("SYNC GROUP PASS");
}
