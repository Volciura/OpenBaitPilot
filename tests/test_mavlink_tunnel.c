#include "obp_mavlink.h"
#include <assert.h>
#include <stdio.h>
static ObpMavParser parser;
static ObpTunnelRx rx;
static uint32_t now=10;
static size_t feed(const uint8_t *p,size_t n) {
    size_t complete=0;
    for(size_t i=0;i<n;++i) if(obp_mav_feed(&parser,p[i],now)) {
        size_t len=obp_tunnel_accept(&rx,parser.bytes,1,1,now);
        if(len) { assert(!complete); complete=len; }
    }
    return complete;
}
int main(void) {
    uint8_t data[384],batch[OBP_TUNNEL_BATCH_MAX],seq=0;
    for(size_t i=0;i<sizeof(data);++i) data[i]=(uint8_t)(i*7);
    for(size_t n=1;n<=sizeof(data);++n) {
        size_t wire=obp_tunnel_pack(data,n,(uint32_t)n,255,190,1,1,&seq,batch);
        assert(wire<=sizeof(batch));
        assert(feed(batch,wire)==n); assert(!memcmp(data,rx.bytes,n));
    }
    size_t wire=obp_tunnel_pack(data,384,500,255,190,1,1,&seq,batch);
    assert(!feed(batch,145)); assert(!feed(batch,145)); // duplicate fragment
    assert(feed(batch+145,wire-145)==384);
    obp_tunnel_pack(data,384,501,255,190,1,1,&seq,batch);
    assert(!feed(batch,145)); assert(!feed(batch+290,wire-290)); // missing fragment
    obp_tunnel_pack(data,384,502,255,190,1,1,&seq,batch);
    assert(feed(batch,wire)==384); // full retry
    obp_tunnel_pack(data,384,503,255,190,1,1,&seq,batch);
    batch[30]^=1; assert(!feed(batch,wire)); // corrupt CRC
    now+=1100;
    obp_tunnel_pack(data,384,504,255,190,1,1,&seq,batch);
    assert(!feed(batch,145)); now+=1100; assert(!feed(batch+145,wire-145));
    obp_tunnel_pack(data,384,505,255,190,2,1,&seq,batch);
    assert(!feed(batch,wire)); // wrong target
    obp_tunnel_pack(data,384,506,255,190,1,1,&seq,batch);
    assert(feed(batch,wire)==384);
    // Standard MAVLink 2 trims trailing zeros, including a zero final fragment.
    uint8_t zero=0, trimmed[OBP_MAV_FRAME_MAX];
    obp_tunnel_pack(&zero,1,507,255,190,1,1,&seq,batch);
    size_t payloadSize=133;
    while(payloadSize>1 && batch[10+payloadSize-1]==0) --payloadSize;
    size_t trimmedSize=obp_mav_pack(385,batch+10,(uint8_t)payloadSize,255,190,&seq,trimmed);
    assert(feed(trimmed,trimmedSize)==1 && rx.bytes[0]==0);
    puts("MAVLink tunnel: sizes 1..384, duplicate, loss, CRC, expiry, addressing PASS");
}
