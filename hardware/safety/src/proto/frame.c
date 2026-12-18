/* Copied from humanoid-ws arti-h1:firmware/safety-esp32/lib/safety_core/frame.c (do not edit here).
 * The ESP32 firmware and this controller must change together: edit the firmware copy, copy it here
 * unchanged below this comment, and bump PROTO_MAJOR on any incompatible change. */
#include "frame.h"

enum { P_SYNC0, P_SYNC1, P_TYPE, P_LEN, P_PAYLOAD, P_CRC0, P_CRC1 };

static uint16_t crc_step(uint16_t crc, uint8_t b) {
    crc ^= (uint16_t)b << 8;
    for (int i = 0; i < 8; i++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    return crc;
}

uint16_t frame_crc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) crc = crc_step(crc, data[i]);
    return crc;
}

size_t frame_encode(uint8_t type, const uint8_t *payload, uint8_t len, uint8_t *out, size_t out_size) {
    if (len > FRAME_MAX_PAYLOAD || out_size < (size_t)len + FRAME_OVERHEAD) return 0;
    out[0] = FRAME_SYNC0;
    out[1] = FRAME_SYNC1;
    out[2] = type;
    out[3] = len;
    for (uint8_t i = 0; i < len; i++) out[4 + i] = payload[i];
    uint16_t crc = frame_crc16(out + 2, (size_t)len + 2);
    out[4 + len] = (uint8_t)(crc & 0xFF);
    out[5 + len] = (uint8_t)(crc >> 8);
    return (size_t)len + FRAME_OVERHEAD;
}

void frame_parser_init(frame_parser_t *p) {
    p->st = P_SYNC0;
    p->type = p->len = p->idx = p->crc_lo = 0;
    p->crc_errors = 0;
}

bool frame_parser_feed(frame_parser_t *p, uint8_t b) {
    switch (p->st) {
    case P_SYNC0:
        if (b == FRAME_SYNC0) p->st = P_SYNC1;
        return false;
    case P_SYNC1:
        p->st = (b == FRAME_SYNC1) ? P_TYPE : (b == FRAME_SYNC0 ? P_SYNC1 : P_SYNC0);
        return false;
    case P_TYPE:
        p->type = b;
        p->st = P_LEN;
        return false;
    case P_LEN:
        if (b > FRAME_MAX_PAYLOAD) { p->st = P_SYNC0; return false; }
        p->len = b;
        p->idx = 0;
        p->st = b ? P_PAYLOAD : P_CRC0;
        return false;
    case P_PAYLOAD:
        p->payload[p->idx++] = b;
        if (p->idx >= p->len) p->st = P_CRC0;
        return false;
    case P_CRC0:
        p->crc_lo = b;
        p->st = P_CRC1;
        return false;
    case P_CRC1: {
        p->st = P_SYNC0;
        uint16_t crc = crc_step(crc_step(0xFFFF, p->type), p->len);
        for (uint8_t i = 0; i < p->len; i++) crc = crc_step(crc, p->payload[i]);
        if (crc == (uint16_t)(p->crc_lo | ((uint16_t)b << 8))) return true;
        p->crc_errors++;
        return false;
    }
    default:
        p->st = P_SYNC0;
        return false;
    }
}

static void put16(uint8_t *o, uint16_t v) { o[0] = (uint8_t)v; o[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *o, uint32_t v) { put16(o, (uint16_t)v); put16(o + 2, (uint16_t)(v >> 16)); }
static uint16_t get16(const uint8_t *i) { return (uint16_t)(i[0] | ((uint16_t)i[1] << 8)); }
static uint32_t get32(const uint8_t *i) { return (uint32_t)get16(i) | ((uint32_t)get16(i + 2) << 16); }

uint8_t host_cmd_pack(const host_cmd_t *c, uint8_t *o) {
    put32(o, c->counter);
    o[4] = c->mode;
    o[5] = c->flags;
    o[6] = c->rearm_seq;
    return HOST_CMD_LEN;
}

uint8_t host_cmd_unpack(const uint8_t *i, uint8_t len, host_cmd_t *c) {
    if (len != HOST_CMD_LEN) return 0;
    c->counter = get32(i);
    c->mode = i[4];
    c->flags = i[5];
    c->rearm_seq = i[6];
    return HOST_CMD_LEN;
}

uint8_t esp_hello_pack(const esp_hello_t *h, uint8_t *o) {
    o[0] = h->proto_major;
    o[1] = h->proto_minor;
    o[2] = h->fw_major;
    o[3] = h->fw_minor;
    o[4] = h->fw_patch;
    for (int k = 0; k < 8; k++) o[5 + k] = (uint8_t)h->git_hash[k];
    o[13] = h->reset_reason;
    return ESP_HELLO_LEN;
}

uint8_t esp_hello_unpack(const uint8_t *i, uint8_t len, esp_hello_t *h) {
    if (len != ESP_HELLO_LEN) return 0;
    h->proto_major = i[0];
    h->proto_minor = i[1];
    h->fw_major = i[2];
    h->fw_minor = i[3];
    h->fw_patch = i[4];
    for (int k = 0; k < 8; k++) h->git_hash[k] = (char)i[5 + k];
    h->reset_reason = i[13];
    return ESP_HELLO_LEN;
}

uint8_t esp_status_pack(const esp_status_t *s, uint8_t *o) {
    o[0] = s->state;
    o[1] = s->trip_reason;
    put16(o + 2, s->faults);
    o[4] = s->stop_flags;
    o[5] = s->coil;
    put16(o + 6, s->motor_mv);
    put16(o + 8, s->tof_min_mm);
    put16(o + 10, s->tof_age_ms);
    put32(o + 12, s->uptime_ms);
    return ESP_STATUS_LEN;
}

uint8_t esp_status_unpack(const uint8_t *i, uint8_t len, esp_status_t *s) {
    if (len != ESP_STATUS_LEN) return 0;
    s->state = i[0];
    s->trip_reason = i[1];
    s->faults = get16(i + 2);
    s->stop_flags = i[4];
    s->coil = i[5];
    s->motor_mv = get16(i + 6);
    s->tof_min_mm = get16(i + 8);
    s->tof_age_ms = get16(i + 10);
    s->uptime_ms = get32(i + 12);
    return ESP_STATUS_LEN;
}
