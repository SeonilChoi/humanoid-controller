/* Copied from humanoid-ws arti-h1:firmware/safety-esp32/lib/safety_core/frame.h (do not edit here).
 * The ESP32 firmware and this controller must change together: edit the firmware copy, copy it here
 * unchanged below this comment, and bump PROTO_MAJOR on any incompatible change. */
/* Serial frame format between the controller (host) and the ESP32-S3 safety board.
 * Pure C, no libc. The controller keeps a copy of this file; change both together
 * and bump PROTO_MAJOR on any incompatible change.
 *
 * Frame: 0xA5 0x5A | type u8 | len u8 | payload[len] | crc16 u16 (LE)
 * crc16 = CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over type, len, payload.
 * All multi-byte fields are little-endian.
 */
#ifndef FRAME_H
#define FRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FRAME_SYNC0 0xA5
#define FRAME_SYNC1 0x5A
#define FRAME_MAX_PAYLOAD 32
#define FRAME_OVERHEAD 6 /* sync x2, type, len, crc x2 */

#define PROTO_MAJOR 1
#define PROTO_MINOR 0

/* host -> ESP32 */
#define MSG_HOST_HELLO 0x01  /* proto_major u8, proto_minor u8 */
#define MSG_HOST_CMD 0x02    /* counter u32, mode u8, flags u8, rearm_seq u8 */
#define HOST_HELLO_LEN 2
#define HOST_CMD_LEN 7

/* ESP32 -> host */
#define MSG_ESP_HELLO 0x81   /* see esp_hello_t */
#define MSG_ESP_STATUS 0x82  /* see esp_status_t */
#define ESP_HELLO_LEN 14
#define ESP_STATUS_LEN 16

/* HOST_CMD flags */
#define CMD_POWER_REQ 0x01   /* host wants motor power on */
#define CMD_SOFT_ESTOP 0x02  /* software e-stop active: host is trying to stand */
#define CMD_STOOD 0x04       /* during software e-stop: robot reached stand */
#define CMD_TOF_CAL 0x08     /* rising edge: take the current ToF frame as the floor baseline */

/* HOST_CMD mode */
#define MODE_JOYSTICK 0
#define MODE_AUTONOMOUS 1

typedef struct {
    uint32_t counter;
    uint8_t mode;
    uint8_t flags;
    uint8_t rearm_seq;
} host_cmd_t;

typedef struct {
    uint8_t proto_major, proto_minor;
    uint8_t fw_major, fw_minor, fw_patch;
    char git_hash[8];
    uint8_t reset_reason;
} esp_hello_t;

typedef struct {
    uint8_t state;        /* safety_state_t */
    uint8_t trip_reason;  /* trip_reason_t, why the coil is off */
    uint16_t faults;      /* FAULT_* bits, latched until ESP32 reset */
    uint8_t stop_flags;   /* STOP_* bits, requests to the host */
    uint8_t coil;         /* 1 = coil output on */
    uint16_t motor_mv;    /* motor-side voltage */
    uint16_t tof_min_mm;  /* 0xFFFF = nothing valid in range */
    uint16_t tof_age_ms;  /* age of the last ToF frame, saturates */
    uint32_t uptime_ms;
} esp_status_t;

uint16_t frame_crc16(const uint8_t *data, size_t len);

/* Writes a whole frame into out (size >= len + FRAME_OVERHEAD). Returns bytes written, 0 on error. */
size_t frame_encode(uint8_t type, const uint8_t *payload, uint8_t len, uint8_t *out, size_t out_size);

/* Streaming parser. Feed one byte at a time; returns true when a valid frame is complete,
 * then type/len/payload hold it until the next byte. Bad CRC or length drops the frame. */
typedef struct {
    uint8_t st;
    uint8_t type;
    uint8_t len;
    uint8_t idx;
    uint8_t payload[FRAME_MAX_PAYLOAD];
    uint8_t crc_lo;
    uint32_t crc_errors;
} frame_parser_t;

void frame_parser_init(frame_parser_t *p);
bool frame_parser_feed(frame_parser_t *p, uint8_t byte);

/* Payload packers. Return payload length, or 0 if len is wrong (decoders). */
uint8_t host_cmd_pack(const host_cmd_t *c, uint8_t *out);
uint8_t host_cmd_unpack(const uint8_t *in, uint8_t len, host_cmd_t *c);
uint8_t esp_hello_pack(const esp_hello_t *h, uint8_t *out);
uint8_t esp_hello_unpack(const uint8_t *in, uint8_t len, esp_hello_t *h);
uint8_t esp_status_pack(const esp_status_t *s, uint8_t *out);
uint8_t esp_status_unpack(const uint8_t *in, uint8_t len, esp_status_t *s);

#ifdef __cplusplus
}
#endif

#endif
