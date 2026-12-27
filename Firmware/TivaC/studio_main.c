/* Tiva C entry point for GP Robot Studio using shared Studio protocol & motor_service. */
#include <stdbool.h>
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "tiva_platform.h"
#include "motor_service.h"
#include "aq_stream_wire.h"
#include "studio_protocol.h"

#define COMMAND_QUEUE_DEPTH 4U
#define STUDIO_COMMAND_CAPACITY 160U

typedef struct {
    char text[STUDIO_COMMAND_CAPACITY];
} StudioCommand;

static StudioCommand cmd_queue[COMMAND_QUEUE_DEPTH];
static unsigned cmd_head, cmd_tail, cmd_count;
static bool queue_fault;
_Static_assert(sizeof(MotorAqStoredFrame) == 16U,
               "Acquisition storage must remain compact");
static MotorAqStoredFrame aq_frames[MOTOR_AQ_CAPACITY];
static uint32_t aq_stream_token;

static char rx_line[STUDIO_COMMAND_CAPACITY];
static unsigned rx_len;
static bool rx_overflow;
static unsigned uart_rx_error_flags;

/* A guarded disable runs before AQ_START. Its transcript can stream without
 * allocating another preparation buffer or delaying a capture window. */
typedef struct {
    uint32_t id;
    unsigned sequence;
    TivaCanSnapshot before;
} AqDisableTrace;
static AqDisableTrace *aq_disable_trace;

static void poll_uart_ingress(void)
{
    unsigned errors = tiva_uart_rx_errors();
    if (errors) {
        uart_rx_error_flags |= errors;
        rx_overflow = true;
    }

    int c = 0;
    for (unsigned i = 0; i < 64U && tiva_uart_getc(&c); ++i) {
        if (c == '\r' || c == '\n') {
            if (rx_len && !rx_overflow && !queue_fault) {
                rx_line[rx_len] = '\0';
                if (!strncmp(rx_line, "MODE_STOP,", 10) || !strncmp(rx_line, "SYNC_STOP,", 10)) motor_service_signal_stop();
                if (cmd_count >= COMMAND_QUEUE_DEPTH) {
                    queue_fault = true;
                    if (aq_disable_trace) motor_service_signal_stop();
                } else {
                    memcpy(cmd_queue[cmd_head].text, rx_line, rx_len + 1U);
                    cmd_head = (cmd_head + 1U) % COMMAND_QUEUE_DEPTH;
                    cmd_count++;
                }
            }
            rx_len = 0U;
            rx_overflow = false;
        } else if (rx_len + 1U < sizeof(rx_line) && !rx_overflow && c >= 32 && c <= 126) {
            rx_line[rx_len++] = (char)c;
        } else {
            rx_overflow = true;
        }
    }
}

static void poll_uart(void)
{
    poll_uart_ingress();
    /* RX (including Stop) stays first; TX work is bounded and never waits. */
    tiva_uart_tx_poll();
    poll_uart_ingress();

    /* During cleanup, service only read-only group status.
     * Never dispatch a command that can acquire CAN ownership. */
    if (!queue_fault && cmd_count &&
        motor_service_sync_finalizing()) {
        if (studio_dispatch_finalization_status(
                cmd_queue[cmd_tail].text)) {
            cmd_tail = (cmd_tail + 1U) % COMMAND_QUEUE_DEPTH;
            --cmd_count;
        }
    }
}

static bool realtime_output(const char *line)
{
    if (tiva_uart_tx_enqueue_line(line)) return true;
    /* The protocol also signals Stop on a rejected reply. Reuse the existing
     * link-overflow containment path; never truncate a response or rearm. */
    queue_fault = true;
    return false;
}

static bool observation_output(const char *line)
{
    return !queue_fault && !cmd_count && tiva_uart_tx_enqueue_optional(line);
}

static bool aq_arg(const char **p, unsigned *value, unsigned max)
{
    if (**p != ',') return false;
    ++*p;
    if (**p < '0' || **p > '9') return false;
    unsigned result = 0;
    do {
        unsigned digit = (unsigned)(**p - '0');
        if (result > max / 10U || (result == max / 10U && digit > max % 10U))
            return false;
        result = result * 10U + digit;
        ++*p;
    } while (**p >= '0' && **p <= '9');
    *value = result;
    return true;
}

static void aq_reply(uint32_t id, const char *kind, const char *payload)
{
    char line[180];
    snprintf(line,sizeof line,"STUDIO,3,%" PRIu32 ",%s%s%s",
        id,kind,payload?",":"",payload?payload:"");
    if (motor_service_aq_active()) (void)realtime_output(line);
    else { puts(line); fflush(stdout); }
}

static void aq_frame_hex(const CanFrame *f, char hex[17])
{
    static const char digits[] = "0123456789abcdef";
    for (unsigned i=0; i < f->dlc; ++i) {
        hex[i*2U] = digits[f->data[i] >> 4];
        hex[i*2U+1U] = digits[f->data[i] & 15U];
    }
    hex[f->dlc*2U] = 0;
}

static int64_t aq_server_abort_code(const MotorAqRead *reply)
{
    if (!reply->aborted) return -1;
    const uint8_t *d = reply->frame.data;
    return d[4] | ((uint32_t)d[5] << 8) | ((uint32_t)d[6] << 16) | ((uint32_t)d[7] << 24);
}

static void aq_frame_reply(uint32_t id, const char *kind, unsigned seq,
                           int64_t timestamp_us, const CanFrame *f, int size,
                           const char *status)
{
    char line[120], hex[17];
    aq_frame_hex(f,hex);
    snprintf(line,sizeof line,"%u,%lld,%u,%u,%s,%d,%s",seq,(long long)timestamp_us,
        (unsigned)f->id,(unsigned)f->dlc,hex,size,status);
    aq_reply(id,kind,line);
}

static void aq_read_reply(uint32_t id, uint16_t index, uint8_t sub)
{
    MotorAqRead reply;
    tiva_report_aq_sdo_can(id,"before");
    const char *error = motor_service_aq_read(index,sub,&reply);
    tiva_report_aq_sdo_can(id,"after");
    const char *result = reply.aborted ? "ABORT" : reply.segmented ? "SEGMENTED" :
        reply.size_known ? "EXPEDITED" : "UNKNOWN_SIZE";
    printf("AQ_SDO_TRACE,3,%" PRIu32 ",%u,%u,%lld,%lld,%lld,%u,%lld,%" PRIu32 ",%s\n",
        id,(unsigned)index,(unsigned)sub,(long long)reply.request_us,(long long)reply.timestamp_us,
        (long long)reply.late_response_us,(unsigned)reply.timed_out,(long long)aq_server_abort_code(&reply),
        reply.client_abort_code,error?error:reply.retired?"RETIRED":reply.timed_out?"TIMED_OUT":result);
    if (error) aq_reply(id,"ERR",error);
    else if (reply.timed_out || reply.retired)
        aq_reply(id,"AQ_TIMEOUT",reply.retired?"RETIRED":"RECOVERED");
    else aq_frame_reply(id,"AQ_SDO",0U,reply.timestamp_us,&reply.frame,
                        reply.size_known ? (int)reply.size : -1,result);
}

/* Staged in RAM during preparation. Print only after capture stops or
 * preparation fails, so tracing cannot stretch the capture window. */
#define AQ_PREPARATION_CAPACITY 16U
static struct {
    MotorAqPreparation step;
    TivaCanSnapshot before, after;
} aq_preparation[AQ_PREPARATION_CAPACITY];
static unsigned aq_preparation_count, aq_preparation_dropped;

static void print_preparation(const char *prefix, uint32_t id, unsigned seq,
                              const MotorAqPreparation *s, const TivaCanSnapshot *before,
                              const TivaCanSnapshot *after)
{
    const MotorAqRead *r = &s->response;
    char hex[17];
    aq_frame_hex(&r->frame,hex);
    printf("AQ_PREP_CAN,3,%" PRIu32 ",before,",id);
    tiva_print_can_fields(before);
    printf("AQ_PREP_CAN,3,%" PRIu32 ",after,",id);
    tiva_print_can_fields(after);
    printf("%s,3,%" PRIu32 ",AQ_PREP,%u,%u,%u,%u,%s,%u,%" PRIu32 ",%" PRIu32 ",%" PRIu32
           ",%lld,%lld,%lld,%u,%lld,%" PRIu32 ",%d,%u,%s,%s\n",
           prefix,id,seq,(unsigned)s->index,(unsigned)s->sub,(unsigned)s->rule,s->check,
           (unsigned)s->width,s->mask,s->expected,s->alternate,
           s->actual_valid?(long long)s->actual:-1LL,(long long)r->request_us,(long long)r->timestamp_us,
           (unsigned)r->timed_out,(long long)aq_server_abort_code(r),r->client_abort_code,
           r->size_known?(int)r->size:-1,(unsigned)r->frame.id,hex,s->error?s->error:"OK");
    fflush(stdout);
}

static void note_preparation(const MotorAqPreparation *step, bool after)
{
    if (aq_disable_trace) {
        if (!after) aq_disable_trace->before = tiva_can_snapshot();
        else {
            TivaCanSnapshot snapshot = tiva_can_snapshot();
            print_preparation("AQ_DISABLE_STEP",aq_disable_trace->id,
                aq_disable_trace->sequence++,step,&aq_disable_trace->before,&snapshot);
        }
        return;
    }
    unsigned n = aq_preparation_count;
    if (n == AQ_PREPARATION_CAPACITY) {
        if (after) ++aq_preparation_dropped;
        return;
    }
    if (!after) aq_preparation[n].before = tiva_can_snapshot();
    else {
        aq_preparation[n].step = *step;
        aq_preparation[n].after = tiva_can_snapshot();
        ++aq_preparation_count;
    }
}

static const char *aq_guarded_disable(uint32_t id, bool torque_inhibited, bool authorized)
{
    AqDisableTrace trace = {.id=id};
    aq_disable_trace = &trace;
    const char *error = motor_service_aq_guarded_disable(torque_inhibited,authorized);
    aq_disable_trace = NULL;
    return error;
}

/* At most one bounded batch per main-loop iteration, after CAN servicing.
 * Cursor advances only after a complete line is accepted. */
static void aq_stream_poll(void)
{
    if (!aq_stream_token || queue_fault || cmd_count || !tiva_uart_tx_stream_ready()) return;
    MotorAqFrame batch[MOTOR_AQ_STREAM_BATCH];
    unsigned n=motor_service_aq_stream_peek(batch,MOTOR_AQ_STREAM_BATCH);
    if (!n) return;
    char line[AQ_STREAM_LINE_CAP];
    if (!aq_stream_wire_encode(line,aq_stream_token,motor_service_aq_stream_cursor(),
                               motor_service_aq_status().started_us,batch,n)) {
        queue_fault=true;
        aq_stream_token=0;
        return;
    }
    if (tiva_uart_tx_enqueue_line(line))
        (void)motor_service_aq_stream_consume(n);
}

static bool acquisition_command(const char *verb, unsigned length, uint32_t id, const char *p)
{
    if (length < 3 || memcmp(verb,"AQ_",3)) {
        /* Ordinary Studio requests retain the existing dispatch and safety
         * checks. A takeover ends qualification before they touch the bus. */
        motor_service_aq_close();
        return false;
    }
#define AQ_VERB(literal) (length == sizeof(literal)-1U && !memcmp(verb,literal,length))
    const char *error = "AQ_ARGUMENTS";
    unsigned a, b, c, d, slot = 0, timer = 0;
    if (AQ_VERB("AQ_STREAM_PING") && aq_arg(&p,&a,UINT32_MAX) && !*p) {
        if (!aq_stream_token || a!=aq_stream_token || !motor_service_aq_stream_keepalive()) {
            aq_reply(id,"ERR","AQ_STREAM_TOKEN");
        } else {
            char payload[120];
            TivaCanSnapshot snapshot=tiva_can_snapshot();
            snprintf(payload,sizeof payload,"%u,%u,%u,%u,%u,%u,%u,%u,%u,%u",
                (unsigned)motor_service_aq_active(),motor_service_aq_stream_cursor(),motor_service_aq_status().count,
                motor_service_aq_stream_peak(),snapshot.ack,snapshot.err&255U,
                (snapshot.err>>8)&127U,snapshot.tx_ok,(unsigned)snapshot.fault,(unsigned)snapshot.rx_overrun);
            aq_reply(id,"AQ_STREAM_STATE",payload);
        }
        return true;
    }
    if (AQ_VERB("AQ_STATUS") && !*p) {
        MotorAqStatus status = motor_service_aq_status();
        if (!motor_service_aq_active())
            printf("AQ_PREP_INFO,3,%" PRIu32 ",%u,%u\n",
                   id,aq_preparation_count,aq_preparation_dropped);
        char payload[145];
        snprintf(payload,sizeof payload,"%lld,%lld,%u,%u,%s,%u,%u,%u,%u,%s",
            (long long)status.started_us,(long long)status.ended_us,
            status.count,status.dropped,status.reason,(unsigned)status.timer_index,
            (unsigned)status.timer_before,(unsigned)status.timer_requested,
            (unsigned)status.timer_readback,status.timer_restore?status.timer_restore:"UNKNOWN");
        aq_reply(id,"AQ_STATUS",payload);
        return true;
    }
    if (AQ_VERB("AQ_CLOSE") && !*p) {
        motor_service_aq_close();
        aq_reply(id,"AQ_OK",NULL);
        return true;
    }
    if (motor_service_aq_active()) error = "AQ_CAPTURING";
    else if (AQ_VERB("AQ_OPEN") && aq_arg(&p,&a,126) && !*p) {
        aq_preparation_count = aq_preparation_dropped = 0;
        error = motor_service_aq_open((uint8_t)a);
        if (!error) aq_stream_token=0;
    } else if (AQ_VERB("AQ_DISABLE") && aq_arg(&p,&a,1) && aq_arg(&p,&b,1) && !*p) {
        error = aq_guarded_disable(id,a == 1U,b == 1U);
    } else if ((AQ_VERB("AQ_HYBRID_INFO") || AQ_VERB("AQ_STREAM_INFO") || AQ_VERB("AQ_ALIGN_INFO")) && !*p) {
        error = NULL;
    } else if ((AQ_VERB("AQ_STREAM") || AQ_VERB("AQ_ALIGN")) && aq_arg(&p,&a,100) && aq_arg(&p,&b,MOTOR_AQ_STREAM_MAX_MS) &&
             aq_arg(&p,&c,MOTOR_AQ_STREAM_MAX_FPS) && aq_arg(&p,&d,1) &&
             aq_arg(&p,&slot,3) && aq_arg(&p,&timer,1000) && !*p) {
        aq_preparation_count=aq_preparation_dropped=0;
        error=d!=1U ? "AQ_INHIBITION_REQUIRED" : AQ_VERB("AQ_ALIGN") ?
            motor_service_aq_start_aligned(a,b,c,slot,timer) : motor_service_aq_start_stream(a,b,c,slot,timer);
        if (!error) {
            aq_stream_token=id;
            char payload[32];
            snprintf(payload,sizeof payload,"%lld",(long long)motor_service_aq_status().started_us);
            aq_reply(id,"AQ_STREAM_READY",payload);
            return true;
        }
    } else if ((AQ_VERB("AQ_START") || AQ_VERB("AQ_HYBRID")) && aq_arg(&p,&a,500) && aq_arg(&p,&b,2000) &&
             aq_arg(&p,&c,2200) && aq_arg(&p,&d,1) &&
             (!*p || (aq_arg(&p,&slot,3) && aq_arg(&p,&timer,1000))) && !*p) {
        aq_preparation_count = aq_preparation_dropped = 0;
        error = d != 1U ? "AQ_INHIBITION_REQUIRED" :
            AQ_VERB("AQ_HYBRID") ? motor_service_aq_start_hybrid(a,b,c,slot,timer) :
            motor_service_aq_start(a,b,c,slot,timer);
    } else if (AQ_VERB("AQ_PREP") && aq_arg(&p,&a,AQ_PREPARATION_CAPACITY-1U) && !*p) {
        if (a < aq_preparation_count) {
            print_preparation("STUDIO",id,a,&aq_preparation[a].step,
                              &aq_preparation[a].before,&aq_preparation[a].after);
            return true;
        }
        error = "AQ_PREP_MISSING";
    } else if (AQ_VERB("AQ_READ") && aq_arg(&p,&a,65535) && aq_arg(&p,&b,255) && !*p) {
        aq_read_reply(id,(uint16_t)a,(uint8_t)b);
        return true;
    } else if (AQ_VERB("AQ_FRAME") && aq_arg(&p,&a,MOTOR_AQ_CAPACITY-1U) && !*p) {
        CanFrame frame;
        int64_t received_us;
        if (motor_service_aq_frame(a,&received_us,&frame)) {
            aq_frame_reply(id,"AQ_FRAME",a,received_us,&frame,-1,"RX");
            return true;
        }
        error = "AQ_FRAME_MISSING";
    } else if (AQ_VERB("AQ_DIAG") && !*p) {
        motor_service_report_transport();
        error = NULL;
    }
    aq_reply(id,error?"ERR":"AQ_OK",error);
    return true;
#undef AQ_VERB
}


/* Shared telemetry budget: 100 samples/s across selected axes.
 * Optional traffic must never block a mandatory protocol response.
 */
/* Optional CAN load telemetry, independent of motion mode. */
static void can_load_poll(int64_t timestamp_us)
{
    static int64_t next_us;

    if (timestamp_us < next_us) return;
    next_us = timestamp_us + 100000;

    if (queue_fault || cmd_count ||
        motor_service_aq_active() ||
        !tiva_uart_tx_stream_ready()) return;

    uint32_t tx, rx;
    tiva_can_bit_counts(&tx, &rx);

    char line[96];
    int n = snprintf(line, sizeof line,
        "CAN_LOAD,%llu,%lu,%lu",
        (unsigned long long)timestamp_us,
        (unsigned long)tx,
        (unsigned long)rx);

    if (n > 0 && (unsigned)n < sizeof line)
        (void)observation_output(line);
}

static void sync_trace_poll(int64_t timestamp_us)
{
    static int64_t next_us;
    static unsigned axis;
    static uint32_t sequence;

    if (!motor_service_sync_active()) {
        axis = 0;
        sequence = 0;
        next_us = 0;
        return;
    }

    if (timestamp_us < next_us)
        return;

    next_us = timestamp_us + 10000;

    MotorSyncTrace sample;

    if (!motor_service_sync_trace(axis, &sample)) {
        axis = 0;
        if (!motor_service_sync_trace(axis, &sample))
            return;
    }

    ++axis;
    ++sequence;

    if (queue_fault || cmd_count || !tiva_uart_tx_stream_ready())
        return;

    char line[112];

    int n = snprintf(line, sizeof line,
        "SYNC_TRACE,%lu,%u,%llu,%ld,%ld",
        (unsigned long)sequence,
        (unsigned)sample.node,
        (unsigned long long)sample.timestamp_us,
        (long)sample.target,
        (long)sample.actual);

    if (n > 0 && (unsigned)n < sizeof line)
        (void)observation_output(line);
}

int main(void)
{
    MotorServicePlatform platform = tiva_platform_init();
    tiva_set_uart_poll(poll_uart);
    tiva_set_uart_ingress(poll_uart_ingress);
    if (!motor_service_init(&platform)) {
        puts("STUDIO_INIT_ERROR");
        fflush(stdout);
        for (;;) {}
    }
    studio_set_realtime_output(realtime_output);
    studio_set_observation_output(observation_output);
    if (motor_service_aq_enable(aq_frames,MOTOR_AQ_CAPACITY)) {
        motor_service_aq_set_preparation_observer(note_preparation);
        studio_set_acquisition_handler(acquisition_command);
    }
    puts("STUDIO_BOOT,3");
    fflush(stdout);

    for (;;) {
        poll_uart();
        if (queue_fault) {
            motor_service_aq_close();
            if (motor_service_realtime()) motor_service_signal_stop();
            (void)motor_service_mode_end();
            motor_service_idle();
            // Never execute delayed commands. Report once per overflow and recover
            // so a fresh host handshake can reconnect without resetting the MCU.
            puts("STUDIO_LINK_FAULT,COMMAND_QUEUE_OVERFLOW");
            fflush(stdout);
            cmd_head = cmd_tail = cmd_count = 0U;
            rx_len = 0U;
            rx_overflow = false;
            queue_fault = false;
        } else if (cmd_count) {
            StudioCommand cmd = cmd_queue[cmd_tail];
            cmd_tail = (cmd_tail + 1U) % COMMAND_QUEUE_DEPTH;
            cmd_count--;
            bool realtime = motor_service_realtime();
            int64_t started = realtime ? platform.now_us() : 0;
            studio_dispatch(cmd.text);
            if (realtime) motor_service_note_dispatch(platform.now_us() - started);
        }
        if (!cmd_count && !queue_fault) studio_observation_poll();
        motor_service_idle();
        if (uart_rx_error_flags &&
            !motor_service_realtime() &&
            !motor_service_aq_active() &&
            !motor_service_sync_active()) {
            printf("STUDIO_UART_RX_ERROR,flags=%u\n",
                   uart_rx_error_flags);
            uart_rx_error_flags = 0;
        }
        aq_stream_poll();
        sync_trace_poll(platform.now_us());
        can_load_poll(platform.now_us());
        if (!motor_service_realtime() && !motor_service_aq_active()) platform.wait();
    }
}
