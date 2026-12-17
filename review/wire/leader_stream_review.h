/* Host-only stream framing experiment; no USB ISR or servo integration. */
#ifndef LEADER_STREAM_REVIEW_H
#define LEADER_STREAM_REVIEW_H
#include <stdint.h>
#include <stddef.h>
#include <string.h>
typedef struct { uint8_t buf[35]; size_t used; } leader_stream;
typedef void (*leader_sink)(const uint8_t *,unsigned);
static inline void leader_stream_reset(leader_stream *r) { r->used=0; }
static inline void leader_stream_drop(leader_stream *r) {
    --r->used; memmove(r->buf,r->buf+1,r->used);
}
static inline void leader_stream_feed(leader_stream *r,const uint8_t *p,size_t n,leader_sink sink) {
    for (size_t i=0;i<n;++i) {
        r->buf[r->used++]=p[i];
        while (r->used) {
            if (r->buf[0]!=255 || (r->used>=2 && r->buf[1]!=5)) {
                leader_stream_drop(r); continue;
            }
            if (r->used<3) break;
            unsigned dlen;
            switch (r->buf[2]) {
                case 0x61: dlen=29; break;
                case 0x62: case 0x63: dlen=1; break;
                case 0x64: dlen=3; break;
                default: leader_stream_drop(r); continue;
            }
            if (r->used<4) break;
            if (r->buf[3]!=dlen) { leader_stream_drop(r); continue; }
            if (r->used<dlen+6) break;
            uint8_t s=0,a=0;
            for (unsigned k=0;k<dlen+4;++k) { s=(uint8_t)(s+r->buf[k]); a=(uint8_t)(a+s); }
            if (s!=r->buf[dlen+4] || a!=r->buf[dlen+5]) {
                leader_stream_drop(r); continue;
            }
            sink(r->buf,dlen+6);
            r->used-=dlen+6;
            memmove(r->buf,r->buf+dlen+6,r->used);
        }
    }
}
#endif
