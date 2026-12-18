// Frame codec of the ESP32 safety link (humanoid-interfaces safety_frame/frame.h): CRC, encoder, streaming
// parser and payload packers. No hardware.

#include <cstdint>
#include <cstring>
#include <vector>

#include "safety_frame/frame.h"

#include "tests/check.hpp"

namespace {

std::vector<uint8_t> encode(uint8_t type, const uint8_t* payload, uint8_t len) {
    std::vector<uint8_t> out(static_cast<size_t>(len) + FRAME_OVERHEAD);
    const size_t n = frame_encode(type, payload, len, out.data(), out.size());
    out.resize(n);
    return out;
}

// feeds bytes; returns the number of complete frames, the last one stays in the parser
int feed(frame_parser_t& p, const std::vector<uint8_t>& bytes) {
    int frames = 0;
    for (const uint8_t b : bytes) {
        if (frame_parser_feed(&p, b)) ++frames;
    }
    return frames;
}

void test_crc() {
    // CRC-16/CCITT-FALSE check value
    const char* s = "123456789";
    CHECK_EQ(frame_crc16(reinterpret_cast<const uint8_t*>(s), 9), 0x29B1);
    CHECK_EQ(frame_crc16(nullptr, 0), 0xFFFF);
}

void test_host_cmd_bytes() {
    host_cmd_t c{};
    c.counter = 0x01020304u;
    c.mode = MODE_AUTONOMOUS;
    c.flags = CMD_POWER_REQ | CMD_TOF_CAL;
    c.rearm_seq = 7;
    uint8_t payload[HOST_CMD_LEN];
    CHECK_EQ(host_cmd_pack(&c, payload), HOST_CMD_LEN);
    const uint8_t expected[HOST_CMD_LEN] = {0x04, 0x03, 0x02, 0x01, 0x01, 0x09, 0x07};   // little-endian counter
    CHECK(std::memcmp(payload, expected, HOST_CMD_LEN) == 0);

    const auto frame = encode(MSG_HOST_CMD, payload, HOST_CMD_LEN);
    CHECK_EQ(frame.size(), static_cast<size_t>(HOST_CMD_LEN + FRAME_OVERHEAD));
    CHECK_EQ(frame[0], FRAME_SYNC0);
    CHECK_EQ(frame[1], FRAME_SYNC1);
    CHECK_EQ(frame[2], MSG_HOST_CMD);
    CHECK_EQ(frame[3], HOST_CMD_LEN);
    const uint16_t crc = frame_crc16(frame.data() + 2, HOST_CMD_LEN + 2);
    CHECK_EQ(frame[4 + HOST_CMD_LEN], crc & 0xFF);
    CHECK_EQ(frame[5 + HOST_CMD_LEN], crc >> 8);

    frame_parser_t p;
    frame_parser_init(&p);
    CHECK_EQ(feed(p, frame), 1);
    CHECK_EQ(p.type, MSG_HOST_CMD);
    host_cmd_t d{};
    CHECK_EQ(host_cmd_unpack(p.payload, p.len, &d), HOST_CMD_LEN);
    CHECK_EQ(d.counter, c.counter);
    CHECK_EQ(d.mode, c.mode);
    CHECK_EQ(d.flags, c.flags);
    CHECK_EQ(d.rearm_seq, c.rearm_seq);
}

void test_status_roundtrip() {
    esp_status_t s{};
    s.state = 2;
    s.trip_reason = 0;
    s.faults = 0x0102;
    s.stop_flags = 0x11;
    s.coil = 1;
    s.motor_mv = 25200;
    s.tof_min_mm = 0xFFFF;
    s.tof_age_ms = 33;
    s.uptime_ms = 0xA1B2C3D4u;
    uint8_t payload[ESP_STATUS_LEN];
    CHECK_EQ(esp_status_pack(&s, payload), ESP_STATUS_LEN);
    CHECK_EQ(payload[2], 0x02);   // faults, little-endian
    CHECK_EQ(payload[3], 0x01);
    CHECK_EQ(payload[12], 0xD4);  // uptime, little-endian
    CHECK_EQ(payload[15], 0xA1);

    frame_parser_t p;
    frame_parser_init(&p);
    CHECK_EQ(feed(p, encode(MSG_ESP_STATUS, payload, ESP_STATUS_LEN)), 1);
    esp_status_t d{};
    CHECK_EQ(esp_status_unpack(p.payload, p.len, &d), ESP_STATUS_LEN);
    CHECK_EQ(d.state, s.state);
    CHECK_EQ(d.faults, s.faults);
    CHECK_EQ(d.stop_flags, s.stop_flags);
    CHECK_EQ(d.coil, s.coil);
    CHECK_EQ(d.motor_mv, s.motor_mv);
    CHECK_EQ(d.tof_min_mm, s.tof_min_mm);
    CHECK_EQ(d.tof_age_ms, s.tof_age_ms);
    CHECK_EQ(d.uptime_ms, s.uptime_ms);

    CHECK_EQ(esp_status_unpack(p.payload, ESP_STATUS_LEN - 1, &d), 0);   // wrong length
}

void test_hello_roundtrip() {
    esp_hello_t h{};
    h.proto_major = PROTO_MAJOR;
    h.proto_minor = PROTO_MINOR;
    h.fw_major = 0;
    h.fw_minor = 1;
    h.fw_patch = 2;
    std::memcpy(h.git_hash, "abc1234 ", 8);
    h.reset_reason = 1;
    uint8_t payload[ESP_HELLO_LEN];
    CHECK_EQ(esp_hello_pack(&h, payload), ESP_HELLO_LEN);
    esp_hello_t d{};
    CHECK_EQ(esp_hello_unpack(payload, ESP_HELLO_LEN, &d), ESP_HELLO_LEN);
    CHECK_EQ(d.proto_major, PROTO_MAJOR);
    CHECK_EQ(d.fw_patch, 2);
    CHECK(std::memcmp(d.git_hash, "abc1234 ", 8) == 0);
    CHECK_EQ(d.reset_reason, 1);
    CHECK_EQ(esp_hello_unpack(payload, ESP_HELLO_LEN + 1, &d), 0);

    const uint8_t host_hello[HOST_HELLO_LEN] = {PROTO_MAJOR, PROTO_MINOR};
    frame_parser_t p;
    frame_parser_init(&p);
    CHECK_EQ(feed(p, encode(MSG_HOST_HELLO, host_hello, HOST_HELLO_LEN)), 1);
    CHECK_EQ(p.type, MSG_HOST_HELLO);
    CHECK_EQ(p.len, HOST_HELLO_LEN);
    CHECK_EQ(p.payload[0], PROTO_MAJOR);
}

void test_parser_robustness() {
    host_cmd_t c{};
    c.counter = 42;
    uint8_t payload[HOST_CMD_LEN];
    host_cmd_pack(&c, payload);
    const auto good = encode(MSG_HOST_CMD, payload, HOST_CMD_LEN);

    // garbage and a false sync before the frame, then a repeated sync byte
    frame_parser_t p;
    frame_parser_init(&p);
    std::vector<uint8_t> bytes = {0x00, 0x5A, 0xA5, 0x00, 0xFF, 0xA5};
    bytes.insert(bytes.end(), good.begin(), good.end());
    CHECK_EQ(feed(p, bytes), 1);
    CHECK_EQ(p.crc_errors, 0u);

    // a corrupted payload byte: dropped and counted, the next good frame still parses
    auto bad = good;
    bad[5] ^= 0x01;
    frame_parser_init(&p);
    std::vector<uint8_t> two = bad;
    two.insert(two.end(), good.begin(), good.end());
    CHECK_EQ(feed(p, two), 1);
    CHECK_EQ(p.crc_errors, 1u);

    // a length above FRAME_MAX_PAYLOAD is rejected without waiting for its payload
    frame_parser_init(&p);
    std::vector<uint8_t> big = {FRAME_SYNC0, FRAME_SYNC1, MSG_HOST_CMD, FRAME_MAX_PAYLOAD + 1};
    big.insert(big.end(), good.begin(), good.end());
    CHECK_EQ(feed(p, big), 1);

    // zero-length frame
    frame_parser_init(&p);
    CHECK_EQ(feed(p, encode(0x7F, nullptr, 0)), 1);
    CHECK_EQ(p.type, 0x7F);
    CHECK_EQ(p.len, 0);

    // back-to-back frames
    frame_parser_init(&p);
    std::vector<uint8_t> many;
    for (int i = 0; i < 5; ++i) many.insert(many.end(), good.begin(), good.end());
    CHECK_EQ(feed(p, many), 5);
}

void test_encode_limits() {
    uint8_t payload[FRAME_MAX_PAYLOAD + 1] = {};
    uint8_t out[FRAME_MAX_PAYLOAD + FRAME_OVERHEAD + 1];
    CHECK_EQ(frame_encode(MSG_HOST_CMD, payload, FRAME_MAX_PAYLOAD + 1, out, sizeof(out)), 0u);
    CHECK_EQ(frame_encode(MSG_HOST_CMD, payload, HOST_CMD_LEN, out, HOST_CMD_LEN + FRAME_OVERHEAD - 1), 0u);
    CHECK_EQ(frame_encode(MSG_HOST_CMD, payload, HOST_CMD_LEN, out, HOST_CMD_LEN + FRAME_OVERHEAD),
             static_cast<size_t>(HOST_CMD_LEN + FRAME_OVERHEAD));
    host_cmd_t c{};
    CHECK_EQ(host_cmd_unpack(payload, HOST_CMD_LEN - 1, &c), 0);
}

} // namespace

int main() {
    test_crc();
    test_host_cmd_bytes();
    test_status_roundtrip();
    test_hello_roundtrip();
    test_parser_robustness();
    test_encode_limits();
    return test::result("test_safety_frame");
}
