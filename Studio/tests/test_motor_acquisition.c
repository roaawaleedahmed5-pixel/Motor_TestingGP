#include "motor_service.h"
#include <assert.h>
#include <string.h>

static int64_t clock_us = 0xffffffffLL - 3600000LL;
static int64_t next_heartbeat;
static unsigned frames_pending, guarded_seconds;
static unsigned timer_value = 100, writes, cancel_requests;
static unsigned velocity_width = 3, velocity_bits = 0xf0ffee;
static bool inhibit = true, fail_restore, drop_transport, refuse_timer, emcy;
static CanFrame reply;
static MotorAqFrame capture_storage[MOTOR_AQ_CAPACITY];
static bool reply_pending;
static bool suppress_heartbeat, fail_cancel, inject_next;
static uint16_t missing_index;
static uint8_t missing_sub;
static int64_t late_at_us, transport_loss_at_us;
static unsigned upload_requests;

static int64_t now_us(void) { return clock_us; }
static bool clean(void) { return !drop_transport; }
static void report(void) {}
static const char *prepare(void) { next_heartbeat = clock_us; return NULL; }
static const char *recover(void) { return NULL; }
static void wait_step(void) { clock_us += 1000; }

static CanBackendResult receive_timed(CanFrame *frame, int64_t *time)
{
    if (drop_transport || (transport_loss_at_us && clock_us >= transport_loss_at_us))
        return CAN_BACKEND_ERROR;
    *time = clock_us;
    if (late_at_us && clock_us >= late_at_us) {
        *frame = (CanFrame){.id=0x585,.dlc=8,.data={0x41,0x08,0x10,0,12}};
        late_at_us = 0;
    } else if (reply_pending) {
        *frame = reply;
        reply_pending = false;
    } else if (emcy) {
        *frame = (CanFrame){.id=0x85,.dlc=8};
        emcy = false;
    } else if (!suppress_heartbeat && clock_us >= next_heartbeat) {
        *frame = (CanFrame){.id=0x705,.dlc=1,.data={5}};
        next_heartbeat += 100000;
    } else if (frames_pending) {
        *frame = (CanFrame){.id=0x385,.dlc=8};
        --frames_pending;
    } else return CAN_BACKEND_WOULD_BLOCK;
    return CAN_BACKEND_OK;
}

static CanBackendResult receive(void *context, CanFrame *frame)
{
    int64_t timestamp;
    (void)context;
    return receive_timed(frame,&timestamp);
}

static CanBackendResult send(void *context, const CanFrame *frame)
{
    (void)context;
    assert(frame->id == 0x605 && frame->dlc == 8);
    uint16_t index = frame->data[1] | ((uint16_t)frame->data[2] << 8);
    unsigned value = 0;
    reply = (CanFrame){.id=0x585,.dlc=8};
    memcpy(&reply.data[1],&frame->data[1],3);
    reply_pending = true;
    if (frame->data[0] == 0x80U) {
        assert((index == 0x100a || index == 0x1008 || index == 0x1800) && frame->data[6] == 4);
        assert(frame->data[4] == (index == 0x100a ? 1 : 0) && frame->data[7] == 5);
        reply_pending = false;
        ++cancel_requests;
        return fail_cancel ? CAN_BACKEND_ERROR : CAN_BACKEND_OK;
    }
    if (frame->data[0] == 0x2BU) {
        assert((index == 0x1800U || index == 0x1802U) && frame->data[3] == 5U);
        value = frame->data[4] | ((unsigned)frame->data[5] << 8);
        ++writes;
        if ((fail_restore && value == 100) || refuse_timer) {
            reply.data[0] = 0x80U;
            reply.data[7] = 6U;
        } else {
            timer_value = value;
            reply.data[0] = 0x60U;
        }
        return CAN_BACKEND_OK;
    }
    assert(frame->data[0] == 0x40U);
    ++upload_requests;
    if (index == missing_index && frame->data[3] == missing_sub) {
        reply_pending = false;
        return CAN_BACKEND_OK;
    }
    if (inject_next) {
        late_at_us = clock_us;
        inject_next = false;
    }
    reply.data[0] = 0x4bU;
    switch (index) {
    case 0x100a: reply.data[0] = 0x41U; value = 9; break;
    case 0x6064: reply.data[0] = 0x43U; value = 12345; break;
    case 0x606c: reply.data[0] = (uint8_t)(0x43U | (4U-velocity_width)*4U);
                 value = velocity_bits; break;
    case 0x2612: reply.data[0] = 0x80U; value = 0x06020000; break;
    case 0x6040: ++guarded_seconds; value = inhibit ? 0 : 15; break;
    case 0x6041: value = 0x0414; break;
    case 0x1800: case 0x1802:
        if (frame->data[3] == 1) {
            reply.data[0] = 0x43;
            value = index == 0x1800 ? 0x185 : 0x385;
        } else if (frame->data[3] == 2) {
            reply.data[0] = 0x4f;
            value = 255;
        } else value = timer_value;
        break;
    }
    for (unsigned i=0; i < 4U; ++i) reply.data[4U+i]=(uint8_t)(value>>(8U*i));
    return CAN_BACKEND_OK;
}

static void test_optional_configuration(bool strict)
{
    MotorAqRead record;
    assert(!strcmp(motor_service_aq_read(0x1800,4,&record),"AQ_OBJECT"));
    assert(!strcmp(motor_service_aq_read(0x1800,6,&record),"AQ_OBJECT"));
    assert(upload_requests == 0);
    missing_index = 0x1800;
    missing_sub = 5;
    velocity_width = 2;
    velocity_bits = 0;
    if (strict) {
        assert(!strcmp(motor_service_aq_start(10,200,50,1,50),"SDO_TIMEOUT"));
        assert(!strncmp(motor_service_aq_read(0x6064,0,&record),"LOCKED_",7));
        assert(cancel_requests == 0);
    } else {
        assert(!motor_service_aq_read(0x1800,5,&record) && record.timed_out);
        assert(record.client_abort_code == 0x05040000U);
        assert(!motor_service_aq_read(0x6064,0,&record) && record.size == 4);
        assert(!strcmp(motor_service_aq_start(10,200,50,1,50),"AQ_SDO_RETIRED"));
        assert(cancel_requests == 1);
    }
    assert(writes == 0 && !motor_service_aq_active());
}

static void test_discovery(const char *scenario)
{
    MotorAqRead record;
    missing_index = 0x1008;
    if (!strcmp(scenario,"late")) {
        late_at_us = clock_us + 260000;
        assert(!motor_service_aq_read(0x1008,0,&record));
        assert(record.timed_out && !record.timestamp_us && record.request_us > 0);
        assert(record.late_response_us == record.request_us + 260000);
        assert(record.client_abort_code == 0x05040000U && cancel_requests == 1);
        unsigned submitted = upload_requests;
        assert(!motor_service_aq_read(0x1008,0,&record) && record.retired);
        assert(upload_requests == submitted && !record.request_us);
        inject_next = true;
        assert(!motor_service_aq_read(0x6064,0,&record));
        assert(record.size == 4U && record.frame.data[1] == 0x64 &&
            record.frame.data[4] == 0x39 && !record.timed_out);
        assert(cancel_requests == 1 && writes == 0 && upload_requests == submitted + 1U);
        /* The same tuple is never retried, including after closing/reopening AQ. */
        motor_service_aq_close();
        assert(!motor_service_aq_open(5));
        assert(!motor_service_aq_read(0x1008,0,&record) && record.retired);
        return;
    }

    const char *reason = "SDO_TIMEOUT";
    if (!strcmp(scenario,"mandatory")) missing_index = 0x6064;
    else if (!strcmp(scenario,"heartbeat")) {
        suppress_heartbeat = true;
        clock_us += 1300000;
        reason = "HEARTBEAT_STALE";
    } else if (!strcmp(scenario,"cancel")) {
        fail_cancel = true;
        reason = "AQ_SDO_CANCEL_TX";
    } else {
        assert(!strcmp(scenario,"disconnected"));
        transport_loss_at_us = clock_us + 20000;
        reason = "SDO_RX";
    }
    assert(!strcmp(motor_service_aq_read(missing_index,0,&record),reason));
    assert(record.request_us > 0 && !record.timestamp_us && !record.client_abort_code);
    assert(record.timed_out == !transport_loss_at_us);
    assert(cancel_requests == (fail_cancel ? 1U : 0U));
    assert(!strncmp(motor_service_aq_read(0x606c,0,&record),"LOCKED_",7));
    assert(!strncmp(motor_service_aq_open(5),"LOCKED_",7));
    assert(upload_requests == 1U && writes == 0);
}

int main(int argc, char **argv)
{
    CanBackend can = {.send=send,.receive=receive};
    MotorServicePlatform platform = {
        .can=can,.prepare_detection=prepare,.transport_clean=clean,.report_transport=report,
        .recover_transport=recover,.now_us=now_us,.wait=wait_step,.receive_timed=receive_timed
    };
    assert(motor_service_init(&platform));
    assert(motor_service_aq_open(5));
    assert(motor_service_aq_enable(capture_storage,MOTOR_AQ_CAPACITY));
    assert(!motor_service_aq_open(5));
    if (argc > 1 && strcmp(argv[1],"transport")) {
        if (!strcmp(argv[1],"optional_config") || !strcmp(argv[1],"strict_timer"))
            test_optional_configuration(!strcmp(argv[1],"strict_timer"));
        else test_discovery(argv[1]);
        return 0;
    }
    MotorAqRead r;
    assert(!motor_service_aq_read(0x606c,0,&r) && r.size_known && r.size == 3 &&
        r.frame.data[6] == 0xf0);
    assert(!motor_service_aq_read(0x2612,0,&r) && r.aborted && r.frame.data[7] == 6);
    assert(!motor_service_aq_read(0x100a,0,&r) && r.segmented && cancel_requests == 1);
    assert(r.client_abort_code == 0x05040001U && !r.timed_out);
    assert(motor_service_aq_read(0x6040,1,&r));
    assert(motor_service_aq_start(500,400,2000,0,0));
    inhibit = false;
    assert(motor_service_aq_start(10,200,50,1,50));
    assert(writes == 0 && guarded_seconds == 1);
    inhibit = true;
    assert(!strcmp(motor_service_aq_start(10,200,50,1,50),"AQ_VELOCITY_WIDTH"));
    velocity_width = 4;
    velocity_bits = 0x0000ffff;
    assert(!strcmp(motor_service_aq_start(10,200,50,1,50),"AQ_NOT_STATIONARY"));
    assert(writes == 0);
    velocity_bits = 0xffffffffU;
    refuse_timer = true;
    assert(motor_service_aq_start(10,200,50,1,50));
    assert(timer_value == 100 && writes == 1);
    assert(!strcmp(motor_service_aq_status().timer_restore,"VERIFIED"));
    refuse_timer = false;

    assert(!motor_service_aq_start(10,200,50,1,50));
    assert(motor_service_aq_active() && timer_value == 50 && writes == 2);
    int64_t t, start = now_us();
    CanFrame f;
    assert(!motor_service_aq_frame(0,&t,&f));
    frames_pending = 8;
    motor_service_idle();
    clock_us += 100000;
    frames_pending = 8;
    motor_service_idle();
    clock_us += 100000;
    motor_service_idle();
    MotorAqStatus status = motor_service_aq_status();
    assert(!strcmp(status.reason,"COMPLETE") && status.count >= 16 &&
        status.ended_us == start + 200000 && status.started_us == start);
    assert(motor_service_aq_frame(0,&t,&f) && t < 0xffffffffLL);
    assert(motor_service_aq_frame(status.count-1,&t,&f) && t >= 0xffffffffLL);
    assert(timer_value == 100 && writes == 3 && !strcmp(status.timer_restore,"VERIFIED"));

    assert(!motor_service_aq_start(10,200,50,3,50));
    motor_service_signal_stop();
    motor_service_idle();
    assert(!motor_service_aq_active() && timer_value == 100);
    assert(!strcmp(motor_service_aq_status().reason,"STOPPED"));
    motor_service_aq_close();
    assert(!motor_service_aq_open(5));
    assert(!motor_service_aq_start(10,200,50,0,0));
    frames_pending = MOTOR_AQ_CAPACITY + 1;
    for (unsigned i=0; i < 20; ++i) motor_service_idle();
    status = motor_service_aq_status();
    assert(status.count == MOTOR_AQ_CAPACITY && status.dropped == 1);
    assert(!strcmp(status.reason,"BUFFER_FULL"));

    assert(!motor_service_aq_start(10,200,50,1,50));
    if (argc > 1) {
        drop_transport = true;
        motor_service_idle();
        assert(!strcmp(motor_service_aq_status().reason,"AQ_RESTORE_FAILED"));
        assert(!strcmp(motor_service_aq_status().timer_restore,"AQ_RESTORE_TRANSPORT"));
    } else {
        fail_restore = true;
        motor_service_aq_close();
        assert(!strcmp(motor_service_aq_status().reason,"AQ_RESTORE_FAILED"));
        assert(!strcmp(motor_service_aq_status().timer_restore,"AQ_TIMER_ABORT"));
    }
    assert(!motor_service_aq_active() && timer_value == 50);
    assert(!strncmp(motor_service_aq_open(5),"LOCKED_",7));
    MotorInitReport result;
    MotorInitSettings settings = {0};
    assert(motor_service_initialize(5,&settings,&result));
    return 0;
}
