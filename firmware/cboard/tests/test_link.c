#include "rescue/link.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

/* Independent fixed vectors, including embedded zero and signed int16 payload. */
static const uint8_t golden_wheels[] = {0, 15, 1, 16, 0x44, 0x33, 0x22, 0x11, 0xfe, 0xff, 4,
                                        3, 2,  1, 4,  0x78, 5,    0xa6, 0xff, 0xa8, 0x9a, 0};

static rl_parse_result_t receive(rl_parser_t *parser, const uint8_t *data, size_t len,
                                 rl_frame_t *f)
{
    rl_parse_result_t last = RL_MORE;
    for (size_t i = 0; i < len; ++i)
        last = rl_feed(parser, data[i], f);
    return last;
}

static void test_golden_and_bounds(void)
{
    rl_frame_t f = {.type = RL_WHEELS,
                    .session = 0x11223344,
                    .seq = 0xfffe,
                    .deadline_ms = 0x01020304,
                    .len = 4};
    rl_put_i16(f.payload, 120);
    rl_put_i16(f.payload + 2, -90);
    uint8_t wire[RL_WIRE_MAX] = {0};
    assert(rl_encode(&f, wire, sizeof(golden_wheels) - 1) == 0);
    assert(rl_encode(&f, wire, sizeof(wire)) == sizeof(golden_wheels));
    assert(memcmp(wire, golden_wheels, sizeof(golden_wheels)) == 0);

    rl_parser_t parser = {0};
    rl_frame_t got;
    assert(receive(&parser, wire, sizeof(golden_wheels), &got) == RL_FRAME);
    assert(got.session == f.session && got.seq == f.seq && got.deadline_ms == f.deadline_ms);
    assert(rl_get_i16(got.payload) == 120 && rl_get_i16(got.payload + 2) == -90);
    wire[19] ^= 1u;
    assert(receive(&parser, wire, sizeof(golden_wheels), &got) == RL_BAD);
    for (size_t i = 0; i <= RL_BLOCK_MAX; ++i) {
        rl_parse_result_t rc = rl_feed(&parser, 1, &got);
        assert(rc == (i == RL_BLOCK_MAX ? RL_BAD : RL_MORE));
    }
    assert(receive(&parser, golden_wheels, sizeof(golden_wheels), &got) == RL_FRAME);
    f.len = 3;
    assert(rl_encode(&f, wire, sizeof(wire)) == 0);
    f.type = 0xff;
    assert(!rl_shape_valid(&f));
}

static void test_clock_and_encoding(void)
{
    assert(rl_seq_newer(0, UINT16_MAX));
    assert(!rl_seq_newer(0x8000, 0) && !rl_seq_newer(7, 7));
    assert(!rl_seq_newer(UINT16_MAX, 0));
    assert(rl_deadline_valid(UINT32_MAX - 2u, 0, 3));
    assert(!rl_deadline_valid(10, 10, 150) && !rl_deadline_valid(10, 9, 150));
    assert(!rl_deadline_valid(10, 161, 150));
    assert(!rl_deadline_valid(10, 11, UINT32_MAX));

    rl_status_t s = {.left_counts = INT32_MIN,
                     .right_counts = INT32_MAX,
                     .push_ma = INT16_MIN,
                     .gyro_z_mrad_s = INT16_MAX,
                     .push_error = 0xfa};
    rl_frame_t f = {.session = 11, .seq = 22};
    rl_pack_status(&f, &s);
    assert(f.session == 11 && f.seq == 22 && f.len == 53 && f.type == RL_STATUS);
    assert(rl_get_i32(f.payload + 16) == INT32_MIN && rl_get_i32(f.payload + 20) == INT32_MAX);
    assert(rl_get_i16(f.payload + 44) == INT16_MIN && rl_get_i16(f.payload + 28) == INT16_MAX);
    assert(f.payload[52] == 0xfa);
}

/* Cross-language test fixture: decode arbitrary wire input and re-encode validated frames. */
static int echo_frames(void)
{
    rl_parser_t parser = {0};
    rl_frame_t frame;
    int byte;
    while ((byte = getchar()) != EOF) {
        if (rl_feed(&parser, (uint8_t)byte, &frame) == RL_FRAME) {
            uint8_t wire[RL_WIRE_MAX];
            size_t n = rl_encode(&frame, wire, sizeof(wire));
            if (n == 0 || fwrite(wire, 1, n, stdout) != n)
                return 1;
        }
    }
    return ferror(stdin) || ferror(stdout);
}

int main(int argc, char **argv)
{
    if (argc == 2 && strcmp(argv[1], "--echo") == 0)
        return echo_frames();
    test_golden_and_bounds();
    test_clock_and_encoding();
    return 0;
}
