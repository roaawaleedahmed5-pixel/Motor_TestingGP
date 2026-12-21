#ifndef AQ_STREAM_WIRE_H
#define AQ_STREAM_WIRE_H
#include "motor_service.h"

/* Version 1: AQB,<base64(token:u32, first_seq:u32, 1..7 records, CRC32:u32)>
 * Record: offset_us:u32, ID | DLC<<11:u16, eight padded data bytes.
 * All integers little endian, CRC32/ISO-HDLC over the decoded payload.
 * Maximum 154 wire bytes including CRLF. No dynamic allocation. */
#define AQ_STREAM_LINE_CAP 153U
static inline void aq_wire_u32(uint8_t *p, uint32_t v)
{
    for (unsigned i=0; i<4; ++i) p[i]=(uint8_t)(v>>(8U*i));
}
static inline uint32_t aq_wire_crc(const uint8_t *p, unsigned n)
{
    uint32_t c=UINT32_MAX;
    while(n--) {
        c ^= *p++;
        for(unsigned j=0;j<8;++j) c=(c>>1)^((c&1U)?0xedb88320U:0U);
    }
    return ~c;
}
static inline bool aq_stream_wire_encode(char out[AQ_STREAM_LINE_CAP], uint32_t token,
    uint32_t first, int64_t start, const MotorAqFrame *frames, unsigned n)
{
    static const char alphabet[]="ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    if (!token || !n || n>MOTOR_AQ_STREAM_BATCH) return false;
    uint8_t data[12U+14U*MOTOR_AQ_STREAM_BATCH];
    aq_wire_u32(data,token); aq_wire_u32(data+4,first);
    unsigned len=8;
    for(unsigned i=0;i<n;++i) {
        const CanFrame *f=&frames[i].frame;
        int64_t offset=frames[i].timestamp_us-start;
        if(offset<0 || offset>=1000LL*MOTOR_AQ_STREAM_MAX_MS || f->dlc>8 || f->id>0x7ff)
            return false;
        aq_wire_u32(data+len,(uint32_t)offset);
        unsigned tag=f->id | ((unsigned)f->dlc<<11);
        data[len+4]=(uint8_t)tag; data[len+5]=(uint8_t)(tag>>8);
        for(unsigned j=0;j<8;++j) data[len+6+j]=j<f->dlc?f->data[j]:0U;
        len+=14;
    }
    aq_wire_u32(data+len,aq_wire_crc(data,len)); len+=4;
    out[0]='A'; out[1]='Q'; out[2]='B'; out[3]=',';
    unsigned pos=4;
    for(unsigned i=0;i<len;i+=3) {
        uint32_t v=(uint32_t)data[i]<<16;
        if(i+1<len) v|=(uint32_t)data[i+1]<<8;
        if(i+2<len) v|=data[i+2];
        out[pos++]=alphabet[v>>18]; out[pos++]=alphabet[(v>>12)&63U];
        out[pos++]=i+1<len?alphabet[(v>>6)&63U]:'=';
        out[pos++]=i+2<len?alphabet[v&63U]:'=';
    }
    out[pos]=0;
    return true;
}
#endif
