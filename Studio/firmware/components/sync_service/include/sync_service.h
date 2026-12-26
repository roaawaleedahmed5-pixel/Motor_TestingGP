#ifndef STUDIO_SYNC_SERVICE_H
#define STUDIO_SYNC_SERVICE_H

#include "can_backend.h"
#include <stdbool.h>
#include <stdint.h>

#define STUDIO_SYNC_MAX_AXES 6U

/* Portable group transaction. Not a drive lifecycle or motion authorization.
 * Its owner must supply a qualified group, deadline, and guard. */
typedef struct {
    void *context;
    const CanBackendConfirmedCycle *transport;
    bool (*guard)(void *context);
    bool (*observe)(void *context, const CanFrame *frame, uint64_t rx_us);
    /* Optional existing-executor checks on correlated feedback before SYNC. */
    uint64_t staging_deadline_us; /* All feedback must precede the common SYNC slot; 0 uses cycle deadline. */
    bool (*feedback)(void *context, unsigned axis, int32_t actual,
                     uint16_t statusword, uint64_t rx_us);
} StudioSyncIo;

typedef struct {
    uint8_t node;
    int32_t applied_target;
    int32_t feedback_target; /* Target in effect when feedback was acquired. */
    int32_t actual_position;
    uint16_t statusword;
    uint64_t feedback_us;
    uint32_t replies, last_reply_us, max_reply_us;
} StudioSyncAxis;

typedef struct {
    StudioSyncAxis axes[STUDIO_SYNC_MAX_AXES];
    unsigned count;
    uint32_t cycles;
    uint64_t last_sync_us;
    bool faulted;
    bool pending; /* May be retained by drives after an uncertain transaction. */
    /* Failure-only correlation diagnostics. No extra traffic or UART work
     * in successful real-time cycles. */
    uint8_t fault_node;
    const char *fault_detail;
    uint64_t fault_tx_done_us, fault_time_us, fault_deadline_us, fault_rx_us;
    uint16_t fault_rx_id, fault_statusword;
    uint8_t fault_rx_dlc;
    int32_t fault_actual;
    int fault_rx_result;
    unsigned fault_rx_remaining;
    uint8_t exchange_node;
    uint16_t last_rx_id;
    uint64_t last_rx_us;
    const char *stage;
    uint64_t last_tx_done_us;
    bool tx_confirmed;
} StudioSyncGroup;

/* Prepare a fresh software group only, using previously qualified references.
 * Does not clear drive-side caches, recover a fault or touch the CAN bus. */
bool studio_sync_group_init(StudioSyncGroup *group, const uint8_t *nodes,
                            const int32_t *references, unsigned count);
/* Following CANComm's confirmed transaction: one RPDO/TPDO pair per axis,
 * then one broadcast SYNC. Feedback belongs to the preceding applied target.
 * On any failure the owner must contain the group; no automatic retry. */
const char *studio_sync_group_cycle(StudioSyncGroup *group, const StudioSyncIo *io,
                                   const int32_t *targets, unsigned count,
                                   uint64_t deadline_us);
#endif
