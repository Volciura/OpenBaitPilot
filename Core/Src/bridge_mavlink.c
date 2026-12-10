#include "bridge_mavlink.h"
#include "bridge_uart.h"
#include "navigation.h"
#include "obp_mavlink.h"
#include <math.h>
#include <string.h>

volatile uint8_t bridge_mavlink_enabled=1;
uint32_t bridge_mavlink_frames;
static uint8_t sequence;
static uint32_t last_update;
static uint8_t active;

static void put16(uint8_t *p, uint16_t value) {
    p[0] = value; p[1] = value >> 8;
}
static void put32(uint8_t *p, uint32_t value) {
    for (unsigned i = 0; i < 4; ++i) p[i] = value >> (8 * i);
}
/* Tunnel replies and navigation share one MAVLink sequence and UART queue. */
static uint32_t transfer_id;
static ObpMavParser parser;
static ObpTunnelRx tunnel;
static uint8_t reply_system=255, reply_component=190;
static void send_frame(uint32_t id, uint8_t extra, const uint8_t *payload, uint8_t size) {
    (void)extra;
    uint8_t frame[OBP_MAV_FRAME_MAX];
    size_t length=obp_mav_pack(id,payload,size,1,1,&sequence,frame);
    if(BridgeUART_Write(frame,length)) ++bridge_mavlink_frames;
}
size_t BridgeMavlink_Feed(uint8_t byte,uint32_t now,const uint8_t **message) {
    if(!obp_mav_feed(&parser,byte,now)) return 0;
    size_t n=obp_tunnel_accept(&tunnel,parser.bytes,1,1,now);
    if(n) {
        reply_system=tunnel.system;
        reply_component=tunnel.component;
        *message=tunnel.bytes;
    }
    return n;
}
int BridgeMavlink_Reply(const uint8_t *message,size_t length) {
    static uint8_t batch[OBP_TUNNEL_BATCH_MAX];
    size_t n=obp_tunnel_pack(message,length,++transfer_id,1,1,
        reply_system,reply_component,&sequence,batch);
    if(!n || !BridgeUART_Write(batch,n)) return 0;
    bridge_mavlink_frames+=(uint32_t)((length+OBP_TUNNEL_CHUNK-1)/OBP_TUNNEL_CHUNK);
    return 1;
}

void BridgeMavlink_Process(const GPS_Data *g, uint32_t now) {
    if (!bridge_mavlink_enabled) { active = 0; return; }
    if (active && (uint32_t)(now - last_update) < 1000U) return;
    active = 1;
    last_update = now;
    /* Surface boat, generic autopilot, unarmed, standby, MAVLink version 3. */
    uint8_t heartbeat[9] = {0, 0, 0, 0, 11, 0, 0, 3, 3};
    send_frame(0, 50, heartbeat, sizeof(heartbeat));

    uint8_t valid = g->valid && (uint32_t)(now - g->rmc_ms) < gps_timeout_ms &&
                    (uint32_t)(now - g->gga_ms) < gps_timeout_ms;
    uint8_t raw[30] = {0};
    uint64_t usec = (uint64_t)now * 1000U;
    put32(raw, (uint32_t)usec);
    put32(raw + 4, (uint32_t)(usec >> 32));
    put16(raw + 20, UINT16_MAX);
    put16(raw + 22, UINT16_MAX);
    put16(raw + 24, UINT16_MAX);
    put16(raw + 26, UINT16_MAX);
    raw[28] = valid ? 2 : 1; /* NMEA GGA confirms position, not 3D fix. */
    raw[29] = (uint32_t)(now - g->gga_ms) < gps_timeout_ms ? g->satellites : 0;
    if (valid) {
        put32(raw + 8, (uint32_t)g->latitude_e7);
        put32(raw + 12, (uint32_t)g->longitude_e7);
        put32(raw + 16, (uint32_t)(int32_t)(g->altitude_m * 1000.0f));
        if (g->hdop >= 0 && g->hdop < 655.35f) put16(raw + 20, (uint16_t)(g->hdop * 100));
        if (g->motion_valid && g->speed_mps >= 0 && g->speed_mps < 655.35f)
            put16(raw + 24, (uint16_t)(g->speed_mps * 100));
        if (g->course_valid && g->course_deg >= 0 && g->course_deg < 360)
            put16(raw + 26, (uint16_t)(g->course_deg * 100));
    }
    send_frame(24, 24, raw, sizeof(raw));
    uint8_t heading_valid = orientation_data.heading_valid &&
        (uint32_t)(now - orientation_data.timestamp_ms) < 500 &&
        isfinite(orientation_data.heading_deg);
    if (heading_valid) {
        uint8_t attitude[28] = {0};
        put32(attitude, now);
        float yaw = Nav_Wrap180(orientation_data.heading_deg) * 0.01745329252f;
        /* Kogger drops an attitude with all three angles zero. */
        if (fabsf(yaw) < 0.000001f) yaw = 0.000001f;
        uint32_t bits;
        memcpy(&bits, &yaw, sizeof(bits));
        put32(attitude + 12, bits);
        send_frame(30, 39, attitude, sizeof(attitude));
    }
    if (!valid) return;
    uint8_t position[28] = {0};
    put32(position, now);
    memcpy(position + 4, raw + 8, 12);
    /* Relative altitude and vertical velocity are unavailable. */
    if (g->motion_valid && g->course_valid && g->speed_mps >= 0 && g->speed_mps < 327.67f) {
        float radians = g->course_deg * 0.01745329252f;
        put16(position + 20, (uint16_t)(int16_t)(100 * g->speed_mps * cosf(radians)));
        put16(position + 22, (uint16_t)(int16_t)(100 * g->speed_mps * sinf(radians)));
    }
    put16(position + 26, heading_valid ? (uint16_t)(Nav_Wrap360(orientation_data.heading_deg) * 100) : UINT16_MAX);
    send_frame(33, 104, position, sizeof(position));
}
