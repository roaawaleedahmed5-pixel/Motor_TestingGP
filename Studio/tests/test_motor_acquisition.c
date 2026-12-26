#include "motor_service.h"
#include "aq_stream_wire.h"
#include <stdio.h>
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
static unsigned upload_requests, disable_requests, position_cache;
static bool disable_abort, keep_pwm, move_after_disable, bad_align_mapping;
static uint16_t controlword, statusword = 0x0414, pwm, alarm, delayed_index, abort_index;
static int64_t reply_at_us, reply_delay_us;
static MotorAqPreparation last_step, status_step;
static unsigned before_steps, after_steps;

static void prep_observe(const MotorAqPreparation *step, bool after)
{
    if (after) {
        assert(before_steps == after_steps + 1U);
        last_step = *step;
        if (step->index == 0x6041) status_step = *step;
        ++after_steps;
    } else {
        assert(before_steps == after_steps);
        ++before_steps;
    }
}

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
    } else if (reply_pending && clock_us >= reply_at_us) {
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
    reply_at_us = clock_us;
    if (frame->data[0] == 0x80U) {
        assert((index == 0x100a || index == 0x1008 || index == 0x1800 || index == 0x2616) && frame->data[6] == 4);
        assert(frame->data[4] == (index == 0x100a ? 1 : 0) && frame->data[7] == 5);
        reply_pending = false;
        ++cancel_requests;
        return fail_cancel ? CAN_BACKEND_ERROR : CAN_BACKEND_OK;
    }
    if (frame->data[0] == 0x2BU && index == 0x6040U) {
        assert(!frame->data[3] && !frame->data[4] && !frame->data[5]);
        ++disable_requests;
        if (disable_abort) {
            reply.data[0] = 0x80U;
            reply.data[7] = 6U;
        } else {
            controlword = 0;
            statusword = 0x0434;
            if (!keep_pwm) pwm = 0;
            if (move_after_disable) velocity_bits = 20;
            reply.data[0] = 0x60U;
        }
        return CAN_BACKEND_OK;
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
    if (index == delayed_index) reply_at_us += reply_delay_us;
    if (index == abort_index) {
        reply.data[0] = 0x80;
        reply.data[6] = 2;
        reply.data[7] = 6;
        return CAN_BACKEND_OK;
    }
    if (inject_next) {
        late_at_us = clock_us;
        inject_next = false;
    }
    reply.data[0] = 0x4bU;
    switch (index) {
    case 0x100a: reply.data[0] = 0x41U; value = 9; break;
    case 0x2610: value = 321; break;
    case 0x2615: value = 5; break;
    case 0x6060: reply.data[0] = 0x4fU; value = 1; break;
    case 0x6078: value = 8; break;
    case 0x6079: value = 7986; break;
    case 0x1017: value = 1000; break;
    case 0x1016: reply.data[0] = 0x43U; value = 0x007f03e8; break;
    case 0x261d: value = 3503; break;
    case 0x607a: reply.data[0] = 0x43U; value = position_cache; break;
    case 0x60ff: reply.data[0] = 0x43U; value = 0; break;
    case 0x6081: reply.data[0] = 0x43U; value = 1500; break;
    case 0x6083: reply.data[0] = 0x43U; value = 20000; break;
    case 0x6064: reply.data[0] = 0x43U; value = 12345; break;
    case 0x606c: reply.data[0] = (uint8_t)(0x43U | (4U-velocity_width)*4U);
                 value = velocity_bits; break;
    case 0x2612: reply.data[0] = 0x80U; value = 0x06020000; break;
    case 0x6040: ++guarded_seconds; value = inhibit ? controlword : 15; break;
    case 0x6041: value = statusword; break;
    case 0x2613: value = pwm; break;
    case 0x260e: value = alarm; break;
    case 0x1a02:
        reply.data[0] = frame->data[3] == 0 ? 0x4f : 0x43;
        value = frame->data[3] == 0 ? 2 : frame->data[3] == 1 ? 0x60640020U :
            bad_align_mapping ? 0x606c0010U : 0x606c0020U;
        break;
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

/* Undocumented addresses: present, refused by the drive, or no answer at all.
 * None of the three may lock the motor service or write anything. */
static void test_hidden(void)
{
    MotorAqRead r;
    assert(!motor_service_aq_read(0x2610,0,&r) && r.size == 2U && r.frame.data[4] == 0x41);
    abort_index = 0x2611;
    assert(!motor_service_aq_read(0x2611,0,&r) && r.aborted);
    missing_index = 0x2616;
    assert(!motor_service_aq_read(0x2616,0,&r) && r.timed_out && !r.retired);
    unsigned submitted = upload_requests;
    assert(!motor_service_aq_read(0x2616,0,&r) && r.retired && upload_requests == submitted);
    assert(!strcmp(motor_service_aq_read(0x2630,0,&r),"AQ_OBJECT"));
    assert(!strcmp(motor_service_aq_read(0x2610,1,&r),"AQ_OBJECT"));
    assert(!strcmp(motor_service_aq_read(0x5fff,0,&r),"AQ_OBJECT"));
    assert(!motor_service_aq_read(0x6064,0,&r) && r.size == 4U);
    assert(writes == 0 && disable_requests == 0);
    motor_service_aq_close();
    assert(!strcmp(motor_service_aq_read(0x2610,0,&r),"AQ_READ_STATE"));
    puts("Undocumented register reads passed");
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

static const char *prepare_run(void)
{
    before_steps = after_steps = 0;
    return motor_service_aq_start(10,400,50,0,0);
}

static void verify_failure(const char *reason, const char *check)
{
    assert(!motor_service_aq_active());
    MotorAqStatus status = motor_service_aq_status();
    assert(!strcmp(status.reason,reason) && !status.started_us && !status.ended_us && !status.count);
    assert(before_steps == after_steps && after_steps > 0);
    assert(!strcmp(last_step.check,check) && !strcmp(last_step.error,reason));
    assert(!writes);
}

static void test_preparation(const char *scenario)
{
    velocity_width = 2;
    velocity_bits = 0;
    motor_service_aq_set_preparation_observer(prep_observe);
    if (!strcmp(scenario,"prep_valid")) {
        for (unsigned i=0; i < 2; ++i) {
            statusword = i ? 0x0434 : 0x0414;
            delayed_index = 0x6041;
            reply_delay_us = 120000;
            assert(!prepare_run());
            assert(motor_service_aq_active() && after_steps == 5U && before_steps == after_steps);
            assert(!strcmp(last_step.check,"STATIONARY_VELOCITY") && !last_step.error);
            assert(status_step.actual == statusword && !status_step.error && !status_step.response.timed_out);
            assert(status_step.response.timestamp_us - status_step.response.request_us == 120000);
            motor_service_aq_close();
            assert(!motor_service_aq_open(5));
        }
    } else if (!strcmp(scenario,"prep_invalid")) {
        controlword = 2;
        assert(!strcmp(prepare_run(),"AQ_DISABLE_READBACK"));
        verify_failure("AQ_DISABLE_READBACK","CONTROLWORD_ZERO");
        assert(last_step.actual_valid && last_step.actual == 2 && last_step.expected == 0 &&
               after_steps == 1U && last_step.response.timestamp_us >= last_step.response.request_us);
        controlword = 0;
        statusword = 0x0437;
        assert(!strcmp(prepare_run(),"AQ_DISABLE_READBACK"));
        verify_failure("AQ_DISABLE_READBACK","DISABLED_STATUSWORD");
        assert(last_step.actual == 0x0437 && last_step.expected == 0x0414 &&
               last_step.alternate == 0x0434);
        statusword = 0x0414;
        pwm = 60;
        assert(!strcmp(prepare_run(),"AQ_DISABLE_READBACK"));
        verify_failure("AQ_DISABLE_READBACK","PWM_ZERO");
        pwm = 0;
        alarm = 1;
        assert(!strcmp(prepare_run(),"AQ_DISABLE_READBACK"));
        verify_failure("AQ_DISABLE_READBACK","ALARM_ZERO");
    } else if (!strcmp(scenario,"prep_abort")) {
        abort_index = 0x6041;
        assert(!strcmp(prepare_run(),"SDO_ABORT"));
        verify_failure("SDO_ABORT","DISABLED_STATUSWORD");
        assert(last_step.response.aborted && !last_step.actual_valid &&
               last_step.response.frame.data[7] == 6);
    } else {
        assert(!strcmp(scenario,"prep_timeout"));
        delayed_index = 0x6041;
        reply_delay_us = 270000;
        assert(!strcmp(prepare_run(),"SDO_TIMEOUT"));
        verify_failure("SDO_TIMEOUT","DISABLED_STATUSWORD");
        assert(last_step.response.timed_out && last_step.response.request_us &&
               !last_step.response.timestamp_us && !last_step.actual_valid);
        assert(motor_service_aq_start(10,400,50,0,0));
        assert(!motor_service_aq_active() && !writes && upload_requests == 2);
    }
}

static void test_guarded_disable(const char *scenario)
{
    velocity_width = 2;
    velocity_bits = 0;
    controlword = 2;
    pwm = 60;
    motor_service_aq_set_preparation_observer(prep_observe);

    if (!strcmp(scenario,"cold_disabled")) {
        controlword = 0;
        pwm = 0;
        assert(!motor_service_aq_guarded_disable(true,true));
        assert(disable_requests == 0 && after_steps == 18);
        assert(!prepare_run() && motor_service_aq_active());
        return;
    }
    if (!strcmp(scenario,"cold_success")) {
        assert(!motor_service_aq_guarded_disable(true,true));
        assert(disable_requests == 1 && controlword == 0 && pwm == 0);
        assert(!strcmp(motor_service_aq_status().reason,"DISABLE_VERIFIED"));
        assert(after_steps == 109 && before_steps == after_steps);
        assert(!motor_service_aq_active());
        assert(!prepare_run() && motor_service_aq_active());
        return;
    }
    if (!strcmp(scenario,"cold_noauth")) {
        assert(!strcmp(motor_service_aq_guarded_disable(true,false),"AQ_DISABLE_AUTH_REQUIRED"));
        assert(!strcmp(motor_service_aq_guarded_disable(false,true),"AQ_INHIBITION_REQUIRED"));
        assert(disable_requests == 0 && upload_requests == 0);
        assert(!strcmp(prepare_run(),"AQ_DISABLE_READBACK"));
        assert(disable_requests == 0 && controlword == 2 && !motor_service_aq_active());
        return;
    }

    const char *reason;
    bool attempted = true;
    if (!strcmp(scenario,"cold_invalid")) {
        position_cache = 3000;
        reason = "INIT_UNQUALIFIED_ENTRY";
        attempted = false;
    } else if (!strcmp(scenario,"cold_heartbeat")) {
        suppress_heartbeat = true;
        clock_us = next_heartbeat + 1450000;
        reason = "HEARTBEAT_STALE";
        attempted = false;
    } else if (!strcmp(scenario,"cold_abort")) {
        disable_abort = true;
        reason = "AQ_DISABLE_ABORT";
    } else if (!strcmp(scenario,"cold_pwm")) {
        keep_pwm = true;
        reason = "AQ_POST_DISABLE_PWM";
    } else {
        assert(!strcmp(scenario,"cold_stationary"));
        move_after_disable = true;
        reason = "AQ_NOT_STATIONARY";
    }
    assert(!strcmp(motor_service_aq_guarded_disable(true,true),reason));
    assert(!strcmp(motor_service_aq_status().reason,reason));
    assert(!motor_service_aq_active() && disable_requests == (attempted ? 1U : 0U) && !writes);
    assert(before_steps == after_steps);
    if (attempted) assert(!strcmp(prepare_run(),"AQ_START_STATE"));
}

static bool fail_timed_send;
static unsigned timed_sends;
static CanBackendResult send_deadline(const CanFrame *frame, int64_t deadline, int64_t *done)
{
    assert(deadline > clock_us && deadline - clock_us <= 2000);
    ++timed_sends;
    if (fail_timed_send) return CAN_BACKEND_ERROR;
    *done = clock_us;
    return send(NULL,frame);
}

static void test_hybrid(const char *scenario)
{
    unsigned rate = !strcmp(scenario,"hybrid_10") ? 10 :
                    !strcmp(scenario,"hybrid_50") ? 50 : 100;
    unsigned duration = 200;
    velocity_width = 2;
    velocity_bits = 0;
    assert(!strcmp(motor_service_aq_start_hybrid(200,200,900,0,0),"AQ_HYBRID_RATE"));
    assert(!strcmp(motor_service_aq_start_hybrid(100,400,710,0,0),"AQ_CAPACITY"));
    assert(!strcmp(motor_service_aq_start_hybrid(rate,201,7*rate+10,0,0),"AQ_HYBRID_DURATION"));
    assert(!strcmp(motor_service_aq_start_hybrid(rate,duration,rate,0,0),"AQ_CAPACITY"));
    assert(!motor_service_aq_start_hybrid(rate,duration,7*rate+10,3,1000/rate));
    int64_t start = now_us();
    if (!strcmp(scenario,"hybrid_timeout")) missing_index=0x6078;
    if (!strcmp(scenario,"hybrid_abort")) abort_index=0x6078;
    if (!strcmp(scenario,"hybrid_tx")) fail_timed_send=true;
    if (!strcmp(scenario,"hybrid_pwm")) pwm=1;
    if (!strcmp(scenario,"hybrid_late")) { delayed_index=0x6078; reply_delay_us=4000; }
    if (!strcmp(scenario,"hybrid_release")) clock_us+=4000;
    if (!strcmp(scenario,"hybrid_stop")) {
        motor_service_signal_stop();
        motor_service_idle();
        assert(!strcmp(motor_service_aq_status().reason,"STOPPED"));
        assert(timer_value==100);
        return;
    }
    motor_service_idle();
    if (!strcmp(scenario,"hybrid_pending_stop")) motor_service_signal_stop();
    if (!strcmp(scenario,"hybrid_wrong")) reply.data[1]=0x79;
    for (;clock_us <= start+duration*1000LL && motor_service_aq_active();clock_us+=100) {
        if ((clock_us-start)%(1000000/rate)==0) ++frames_pending;
        motor_service_idle();
    }
    MotorAqStatus status=motor_service_aq_status();
    assert(!motor_service_aq_active());
    if (!strcmp(scenario,"hybrid_timeout") || !strcmp(scenario,"hybrid_late"))
        assert(!strcmp(status.reason,"AQ_HYBRID_SDO_TIMEOUT") ||
               !strcmp(status.reason,"AQ_HYBRID_CORRELATION"));
    else if (!strcmp(scenario,"hybrid_abort")) {
        assert(!strcmp(status.reason,"AQ_HYBRID_SDO_ABORT"));
        CanFrame f; int64_t t;
        assert(motor_service_aq_frame(status.count-1,&t,&f) && f.data[0]==0x80);
    } else if (!strcmp(scenario,"hybrid_tx")) assert(!strcmp(status.reason,"AQ_HYBRID_SDO_TX"));
    else if (!strcmp(scenario,"hybrid_wrong")) assert(!strcmp(status.reason,"AQ_HYBRID_CORRELATION"));
    else if (!strcmp(scenario,"hybrid_pwm")) assert(!strcmp(status.reason,"AQ_HYBRID_PWM_NONZERO"));
    else if (!strcmp(scenario,"hybrid_release")) {
        assert(!strcmp(status.reason,"AQ_HYBRID_RELEASE_MISSED"));
        assert(timer_value==100 && !timed_sends);
        return;
    } else if (!strcmp(scenario,"hybrid_pending_stop"))
        assert(!strcmp(status.reason,"AQ_HYBRID_STOP_PENDING"));
    else {
        assert(!strcmp(status.reason,"COMPLETE"));
        assert(timed_sends == 3*rate*duration/1000);
        unsigned counts[3]={0};
        int64_t previous=start;
        for (unsigned i=0;i<status.count;++i) {
            CanFrame f; int64_t t;
            assert(motor_service_aq_frame(i,&t,&f));
            assert(t>=previous && t<start+duration*1000LL);
            previous=t;
            if (f.id==0x585) {
                unsigned index=f.data[1] | ((unsigned)f.data[2]<<8);
                unsigned k=index==0x6078 ? 0 : index==0x6079 ? 1 : 2;
                assert(f.data[0]==0x4b && (k!=2 || index==0x2613));
                ++counts[k];
            }
        }
        for (unsigned i=0;i<3;++i) assert(counts[i]==rate*duration/1000);
        assert(timer_value==100 && !strcmp(status.timer_restore,"VERIFIED"));
        return;
    }
    assert(status.timer_restore && strcmp(status.timer_restore,"VERIFIED"));
    assert(motor_service_aq_open(5)); /* fail closed: no new transaction */
}

static void test_stream(const char *scenario)
{
    unsigned rate=!strcmp(scenario,"stream_10")?10:!strcmp(scenario,"stream_50")?50:100;
    velocity_width=2;
    velocity_bits=0;
    assert(!strcmp(motor_service_aq_start_stream(rate,60001,440,3,1000/rate),"AQ_HYBRID_DURATION"));
    assert(!strcmp(motor_service_aq_start_stream(rate,60000,441,3,1000/rate),"AQ_CAPACITY"));
    assert(!strcmp(motor_service_aq_start_stream(rate,60000,440,0,0),"AQ_STREAM_TIMER"));
    assert(!motor_service_aq_start_stream(rate,60000,440,3,1000/rate));
    int64_t start=now_us(), previous=start;
    unsigned received=0, sdos=0, pdos=0;
    bool overflow=!strcmp(scenario,"stream_overflow"), lease=!strcmp(scenario,"stream_lease");
    bool stop=!strcmp(scenario,"stream_stop"), pending=!strcmp(scenario,"stream_pending");
    bool transport=!strcmp(scenario,"stream_transport");
    if (pending) {
        motor_service_idle();
        motor_service_signal_stop();
    }
    for (;clock_us<=start+60000000LL && motor_service_aq_active();clock_us+=100) {
        if ((clock_us-start)%100000==0 && !lease) assert(motor_service_aq_stream_keepalive());
        if ((clock_us-start)%(1000000/rate)==0) ++frames_pending;
        if (stop && clock_us==start+200000) motor_service_signal_stop();
        if (transport && clock_us==start+200000) drop_transport=true;
        motor_service_idle();
        MotorAqFrame batch[MOTOR_AQ_STREAM_BATCH];
        unsigned n=overflow?0:motor_service_aq_stream_peek(batch,MOTOR_AQ_STREAM_BATCH);
        if (n) {
            assert(motor_service_aq_stream_cursor()==received);
            assert(n<=MOTOR_AQ_STREAM_BATCH);
            /* A rejected UART enqueue must not consume. */
            MotorAqFrame again[MOTOR_AQ_STREAM_BATCH];
            assert(motor_service_aq_stream_peek(again,MOTOR_AQ_STREAM_BATCH)==n);
            for(unsigned j=0;j<n;++j) {
                assert(again[j].timestamp_us==batch[j].timestamp_us && again[j].frame.id==batch[j].frame.id);
                assert(batch[j].timestamp_us>=previous && batch[j].timestamp_us<start+60000000LL);
                previous=batch[j].timestamp_us;
                if(batch[j].frame.id==0x585) ++sdos;
                if(batch[j].frame.id==0x385) ++pdos;
            }
            char line[AQ_STREAM_LINE_CAP];
            assert(aq_stream_wire_encode(line,42,received,start,batch,n));
            assert(strlen(line)<=152U);
            assert(motor_service_aq_stream_consume(n));
            received+=n;
        }
    }
    assert(!motor_service_aq_active());
    MotorAqStatus status=motor_service_aq_status();
    if(overflow) {
        assert(!strcmp(status.reason,"BUFFER_FULL") && status.dropped==1);
        assert(status.count==MOTOR_AQ_CAPACITY && motor_service_aq_stream_peak()==MOTOR_AQ_CAPACITY);
    } else if(lease) {
        assert(!strcmp(status.reason,"AQ_STREAM_HOST_TIMEOUT"));
        assert(status.ended_us<start+1100000);
    } else if(pending) {
        assert(!strcmp(status.reason,"AQ_HYBRID_STOP_PENDING"));
        assert(strcmp(status.timer_restore,"VERIFIED"));
    } else if(transport) {
        assert(!strcmp(status.reason,"AQ_RX_BACKEND"));
        assert(strcmp(status.timer_restore,"VERIFIED"));
    } else if(stop) {
        assert(!strcmp(status.reason,"STOPPED"));
    } else {
        assert(!strcmp(status.reason,"COMPLETE"));
        assert(status.ended_us==start+60000000LL);
        assert(sdos==180*rate && pdos==60*rate);
        assert(received==status.count && received>MOTOR_AQ_CAPACITY);
        assert(!status.dropped && timer_value==100 && !strcmp(status.timer_restore,"VERIFIED"));
    }
    assert(!motor_service_aq_stream_consume(MOTOR_AQ_STREAM_BATCH+1));
}

static void test_aligned(const char *scenario)
{
    unsigned rate=!strcmp(scenario,"align_10")?10:!strcmp(scenario,"align_50")?50:100;
    unsigned duration=10000;
    unsigned target=duration*rate/1000;
    velocity_width=2; velocity_bits=0;
    if (!strcmp(scenario,"align_mapping")) {
        bad_align_mapping=true;
        assert(!strcmp(motor_service_aq_start_aligned(rate,duration,440,3,1000/rate),"AQ_ALIGN_MAPPING"));
        assert(!writes && timer_value==100);
        return;
    }
    assert(!strcmp(motor_service_aq_start_aligned(rate,60000,440,3,1000/rate),"AQ_ALIGN_DURATION"));
    assert(!motor_service_aq_start_aligned(rate,duration,440,3,1000/rate));
    int64_t start=clock_us, next=start+8500, anchor=0;
    unsigned pdos=0, replies=0, received=0;
    unsigned injected=0;
    bool missing=!strcmp(scenario,"align_missing"), early=!strcmp(scenario,"align_early");
    bool stopped=!strcmp(scenario,"align_stop"), pending_stop=!strcmp(scenario,"align_pending");
    bool timeout=!strcmp(scenario,"align_timeout");
    if (timeout) missing_index=0x6078;
    if (pending_stop) { delayed_index=0x6078; reply_delay_us=500; }
    for (;clock_us<=start+duration*1000LL+2000000/rate && motor_service_aq_active();clock_us+=100) {
        if ((clock_us-start)%100000==0) assert(motor_service_aq_stream_keepalive());
        if (clock_us>=next && (!missing || injected<1)) {
            ++frames_pending; ++injected;
            next+=early?1000:1000000/rate-6; /* model measured drive clock drift */
        }
        if (stopped && injected==1 && clock_us>=start+14000) motor_service_signal_stop();
        if (pending_stop && timed_sends==1) motor_service_signal_stop();
        motor_service_idle();
        MotorAqFrame batch[MOTOR_AQ_STREAM_BATCH];
        unsigned n=motor_service_aq_stream_peek(batch,MOTOR_AQ_STREAM_BATCH);
        if (n) {
            for (unsigned j=0;j<n;++j) {
                if (batch[j].frame.id==0x385) { anchor=batch[j].timestamp_us; ++pdos; }
                if (batch[j].frame.id==0x585) {
                    assert(pdos && batch[j].timestamp_us>=anchor);
                    assert(batch[j].timestamp_us-anchor>=2500LL*(replies%3));
                    assert(batch[j].timestamp_us-anchor<2500LL*(replies%3+1));
                    ++replies;
                }
            }
            assert(motor_service_aq_stream_consume(n));
            received+=n;
        }
    }
    /* Drain the terminal partial batch, if needed. */
    MotorAqFrame batch[MOTOR_AQ_STREAM_BATCH];
    unsigned n;
    while ((n=motor_service_aq_stream_peek(batch,MOTOR_AQ_STREAM_BATCH))) {
        for (unsigned j=0;j<n;++j) {
            if (batch[j].frame.id==0x385) { anchor=batch[j].timestamp_us; ++pdos; }
            if (batch[j].frame.id==0x585) {
                assert(pdos && batch[j].timestamp_us-anchor>=2500LL*(replies%3));
                assert(batch[j].timestamp_us-anchor<2500LL*(replies%3+1));
                ++replies;
            }
        }
        assert(motor_service_aq_stream_consume(n)); received+=n;
    }
    MotorAqStatus status=motor_service_aq_status();
    assert(!motor_service_aq_active() && received==status.count && !status.dropped);
    if (missing) assert(!strcmp(status.reason,"AQ_ALIGN_PDO_TIMEOUT"));
    else if (early) assert(!strcmp(status.reason,"AQ_ALIGN_PDO_SEQUENCE"));
    else if (timeout) assert(!strcmp(status.reason,"AQ_HYBRID_SDO_TIMEOUT"));
    else if (pending_stop) assert(!strcmp(status.reason,"AQ_HYBRID_STOP_PENDING"));
    else if (stopped) assert(!strcmp(status.reason,"STOPPED"));
    else {
        assert(!strcmp(status.reason,"COMPLETE"));
        assert(pdos==target && replies==3*target);
    }
    if (timeout || pending_stop) assert(strcmp(status.timer_restore,"VERIFIED"));
    else assert(timer_value==100 && !strcmp(status.timer_restore,"VERIFIED"));
}

static void test_wire(void)
{
    MotorAqFrame batch[2]={
        {.timestamp_us=4294967298LL,.frame={.id=0x385,.dlc=8,.data={1,2,3,4,5,6,7,8}}},
        {.timestamp_us=4294967300LL,.frame={.id=0x705,.dlc=1,.data={5}}}
    };
    char line[AQ_STREAM_LINE_CAP];
    assert(aq_stream_wire_encode(line,42,7,4294967290LL,batch,2));
    puts(line);
}

int main(int argc, char **argv)
{
    CanBackend can = {.send=send,.receive=receive};
    MotorServicePlatform platform = {
        .can=can,.prepare_detection=prepare,.transport_clean=clean,.report_transport=report,
        .recover_transport=recover,.now_us=now_us,.wait=wait_step,.receive_timed=receive_timed,
        .send_deadline=send_deadline
    };
    assert(motor_service_init(&platform));
    assert(motor_service_aq_open(5));
    assert(motor_service_aq_enable(capture_storage,MOTOR_AQ_CAPACITY));
    assert(!motor_service_aq_open(5));
    if (argc > 1 && strcmp(argv[1],"transport")) {
        if (!strcmp(argv[1],"wire")) test_wire();
        else if (!strcmp(argv[1],"hidden")) test_hidden();
        else if (!strncmp(argv[1],"align_",6)) test_aligned(argv[1]);
        else if (!strncmp(argv[1],"stream_",7)) test_stream(argv[1]);
        else if (!strncmp(argv[1],"hybrid_",7)) test_hybrid(argv[1]);
        else if (!strncmp(argv[1],"cold_",5)) test_guarded_disable(argv[1]);
        else if (!strncmp(argv[1],"prep_",5)) test_preparation(argv[1]);
        else if (!strcmp(argv[1],"optional_config") || !strcmp(argv[1],"strict_timer"))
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
