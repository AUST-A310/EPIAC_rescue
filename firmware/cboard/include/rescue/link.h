#ifndef RESCUE_LINK_H
#define RESCUE_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** C board ↔ vision computer, protocol v1. See docs/protocol.md for wire offsets. */
enum {
    RL_VERSION = 1,
    RL_MAX_PAYLOAD = 64,
    RL_HEADER_BYTES = 13,
    RL_RAW_MAX = RL_HEADER_BYTES + RL_MAX_PAYLOAD + 2,
    RL_BLOCK_MAX = RL_RAW_MAX + 1,
    RL_WIRE_MAX = RL_BLOCK_MAX + 2
};

enum rl_message {
    RL_HELLO = 0x01,
    RL_SYNC = 0x02,
    RL_STATE_QUERY = 0x03,
    RL_DIAG_QUERY = 0x04,
    RL_AUX_QUERY = 0x05,
    RL_DEVICE_QUERY = 0x06,
    RL_PROFILE_QUERY = 0x07,
    RL_FEEDBACK_QUERY = 0x08,
    RL_STATUS_QUERY =
        0x09, /**< Strict query; RL_STATE_QUERY is the original broadcast-shaped query. */
    RL_IDENTITY_QUERY = 0x0a, RL_VISION_READY = 0x13, RL_IDENTITY = 0x8b,
    RL_WHEELS = 0x10,
    RL_PUSH = 0x11,
    RL_STOP = 0x12,
    RL_GUIDE_PWM = 0x14,
    RL_WELCOME = 0x81,
    RL_SYNC_REPLY = 0x82,
    RL_STATUS = 0x83,
    RL_ACK = 0x84,
    RL_DIAG = 0x85,
    RL_AUX = 0x86,
    RL_DEVICE = 0x87,
    RL_PROFILE = 0x88,
    RL_FEEDBACK = 0x89,
    RL_STATUS_REPLY = 0x8a
};

/** Extended queries require this WELCOME bit; their replies always echo the query sequence.
 * Lengths and offsets are identical on all hosts and do not depend on struct padding. */
enum { RL_CAP_IDENTITY = 1u << 12, RL_IDENTITY_BYTES = 54 };
enum { RL_CAP_COMPACT_TB6612 = 1u << 13, RL_CAP_GUIDE_PWM = 1u << 14 };
enum { RL_CAP_CONTROL_FEEDBACK = 1u << 11, RL_PROFILE_BYTES = 41, RL_FEEDBACK_BYTES = 60 };
enum rl_profile_flags {
    RL_P_VALID = 1u << 0,
    RL_P_SERVO = 1u << 1,
    RL_P_STROKE = 1u << 2,
    RL_P_OBSERVE_ONLY = 1u << 3
};
enum rl_feedback_flags {
    RL_F_ENCODERS = 1u << 0,
    RL_F_GYRO = 1u << 1,
    RL_F_ACCEL = 1u << 2,
    RL_F_LAST_ACTION = 1u << 3,
    RL_F_WHEEL_LEASE = 1u << 4,
    RL_F_PUSH_LEASE = 1u << 5,
    RL_F_STOWED = 1u << 6,
    RL_F_HOMED = 1u << 7,
    RL_F_TORQUE_OFF = 1u << 8,
    RL_F_AT_TARGET = 1u << 9,
    RL_F_CAN_DRIVE = 1u << 10,
    RL_F_PUSH_POSITION = 1u << 11
};

enum rl_result {
    RL_OK = 0,
    RL_SESSION = 1,
    RL_SEQUENCE = 2,
    RL_EXPIRED = 3,
    RL_STATE = 4,
    RL_RANGE = 5,
    RL_UNAVAILABLE = 6,
    RL_FAULT = 7
};

enum rl_push_action { RL_RELEASE = 0, RL_HOME = 1, RL_POSITION = 2 };
enum rl_validity {
    RL_V_ENCODERS = 1u << 0,
    RL_V_GYRO = 1u << 1,
    RL_V_ACCEL = 1u << 2,
    RL_V_BATTERY = 1u << 3,
    RL_V_LEFT_CURRENT = 1u << 4,
    RL_V_RIGHT_CURRENT = 1u << 5,
    RL_V_PUSH_POS = 1u << 6,
    RL_V_PUSH_CURRENT = 1u << 7,
    RL_V_HOME = 1u << 8,
    RL_V_PUSH_ERROR = 1u << 9
};

typedef struct {
    uint8_t type;
    uint32_t session;
    uint16_t seq;
    uint32_t deadline_ms; /**< Board monotonic millisecond counter, modulo 2^32. */
    uint8_t len;
    uint8_t payload[RL_MAX_PAYLOAD];
} rl_frame_t;

typedef struct {
    uint8_t block[RL_BLOCK_MAX];
    uint8_t used;
    bool discard;
} rl_parser_t; /**< Zero-initialize before first byte or after UART loss. */

typedef enum { RL_MORE, RL_FRAME, RL_BAD } rl_parse_result_t;

/** Consume one UART octet. Output is valid only on RL_FRAME. RL_BAD discards one block. */
rl_parse_result_t rl_feed(rl_parser_t *parser, uint8_t byte, rl_frame_t *out);
/** Encode a complete delimited record. Returns 0 on unknown type, invalid length or short buffer.
 */
size_t rl_encode(const rl_frame_t *frame, uint8_t *wire, size_t capacity);
/** Validate the v1 message type and its exact payload length. No state or authorization checks. */
bool rl_shape_valid(const rl_frame_t *frame);
/** True for distances 1..32767 modulo 65536. The first seq of a session has no predecessor. */
bool rl_seq_newer(uint16_t candidate, uint16_t last);
/** True only for deadlines strictly in the future up to max_ahead_ms (< 2^31). */
bool rl_deadline_valid(uint32_t now_ms, uint32_t deadline_ms, uint32_t max_ahead_ms);

/** Unaligned-safe little-endian field access. Caller provides 2 or 4 accessible bytes. */
uint16_t rl_get_u16(const uint8_t *p);
int16_t rl_get_i16(const uint8_t *p);
uint32_t rl_get_u32(const uint8_t *p);
int32_t rl_get_i32(const uint8_t *p);
void rl_put_u16(uint8_t *p, uint16_t value);
void rl_put_i16(uint8_t *p, int16_t value);
void rl_put_u32(uint8_t *p, uint32_t value);
void rl_put_i32(uint8_t *p, int32_t value);

/** Encoder counts are wheel-positive forward. Sensor fields require their corresponding valid bit.
 *  Velocities are mm/s, angular rate mrad/s, acceleration mg, currents mA and voltage mV.
 *  Outputs use signed per mille. Bit 0 of inputs is KEY pressed, bit 1 is home active.
 */
typedef struct {
    uint32_t now_ms, elapsed_ms, faults;
    uint16_t valid;
    uint8_t match_state, push_state;
    int32_t left_counts, right_counts;
    int16_t left_mm_s, right_mm_s, gyro_z_mrad_s, accel_x_mg, accel_y_mg, accel_z_mg;
    uint16_t battery_mv, left_ma, right_ma, push_position;
    int16_t push_ma;
    uint8_t inputs, stop_reason;
    int16_t left_permille, right_permille;
    uint8_t push_error;
} rl_status_t;

/** Serialize status fields into frame type/len/payload. Keeps session, seq and deadline_ms. */
void rl_pack_status(rl_frame_t *frame, const rl_status_t *status);

#endif
