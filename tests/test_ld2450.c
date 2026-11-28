#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ld2450_parser.h"

#define ASSERT_TRUE(condition) assert_true((condition), #condition, __LINE__)
#define ASSERT_NEAR(actual, expected, tolerance) \
    assert_near((actual), (expected), (tolerance), #actual, __LINE__)

static int callback_count;
static airsoft_radar_frame_t last_frame;

static void capture_frame(const airsoft_radar_frame_t *frame, void *context) {
    (void)context;
    ++callback_count;
    last_frame = *frame;
}

// LD2450 sign-magnitude encoding: bit15 set = positive, else negative.
// Zero encodes as all-zero bits (an empty target slot on the wire).
static uint16_t encode_mm(int32_t mm) {
    const uint32_t magnitude = mm < 0 ? (uint32_t)(-mm) : (uint32_t)mm;
    if (magnitude == 0) {
        return 0;
    }
    if (mm > 0) {
        return (uint16_t)(0x8000u | magnitude);
    }
    return (uint16_t)magnitude;
}

static void put_target(uint8_t *t, int32_t x_mm, int32_t y_mm) {
    const uint16_t x = encode_mm(x_mm);
    const uint16_t y = encode_mm(y_mm);
    t[0] = (uint8_t)(x & 0xFF);
    t[1] = (uint8_t)(x >> 8);
    t[2] = (uint8_t)(y & 0xFF);
    t[3] = (uint8_t)(y >> 8);
    t[4] = 0;  // speed (cm/s), unused
    t[5] = 0;
    t[6] = 0;  // distance resolution, unused
    t[7] = 0;
}

static size_t make_frame(uint8_t *out, const int32_t xs[3], const int32_t ys[3]) {
    out[0] = 0xAA;
    out[1] = 0xFF;
    out[2] = 0x03;
    out[3] = 0x00;
    for (int i = 0; i < 3; ++i) {
        const int32_t x = xs ? xs[i] : 0;
        const int32_t y = ys ? ys[i] : 0;
        put_target(out + 4 + i * 8, x, y);
    }
    out[28] = 0x55;
    out[29] = 0xCC;
    return 30;
}

static void assert_true(bool condition, const char *expression, int line) {
    if (!condition) {
        fprintf(stderr, "line %d: assertion failed: %s\n", line, expression);
        exit(EXIT_FAILURE);
    }
}

static void assert_near(
    float actual,
    float expected,
    float tolerance,
    const char *expression,
    int line) {
    if (fabsf(actual - expected) > tolerance) {
        fprintf(stderr, "line %d: %s was %.4f, expected %.4f +/- %.4f\n",
                line, expression, actual, expected, tolerance);
        exit(EXIT_FAILURE);
    }
}

static ld2450_parser_t fresh_parser(void) {
    ld2450_parser_t parser;
    ld2450_parser_init(&parser, &capture_frame, NULL);
    callback_count = 0;
    memset(&last_frame, 0, sizeof(last_frame));
    return parser;
}

static void test_single_frame_decode_and_signs(void) {
    ld2450_parser_t parser = fresh_parser();
    uint8_t frame[30];
    // bit15 set => positive; clear => negative.
    const int32_t xs[3] = {1200, -750, 0};
    const int32_t ys[3] = {-4000, 2300, 0};

    ld2450_parser_feed(&parser, frame, (size_t)make_frame(frame, xs, ys));
    ASSERT_TRUE(callback_count == 1);
    ASSERT_TRUE(last_frame.count == 2);  // third slot empty
    ASSERT_NEAR(last_frame.targets[0].x_m, 1.2f, 0.0001f);
    ASSERT_NEAR(last_frame.targets[0].y_m, -4.0f, 0.0001f);
    ASSERT_NEAR(last_frame.targets[1].x_m, -0.75f, 0.0001f);
    ASSERT_NEAR(last_frame.targets[1].y_m, 2.3f, 0.0001f);
    ASSERT_TRUE(last_frame.updated_us == 0);  // stamped by the firmware layer
}

static void test_all_empty_slots_still_reports(void) {
    ld2450_parser_t parser = fresh_parser();
    uint8_t frame[30];
    (void)make_frame(frame, NULL, NULL);

    ld2450_parser_feed(&parser, frame, 30);
    ASSERT_TRUE(callback_count == 1);
    ASSERT_TRUE(last_frame.count == 0);
}

static void test_garbage_between_frames_is_discarded(void) {
    ld2450_parser_t parser = fresh_parser();
    uint8_t junk[64];
    for (size_t i = 0; i < sizeof(junk); ++i) {
        junk[i] = (uint8_t)(i * 37 + 5);  // no AA FF 03 00 sequence
    }
    uint8_t frame[30];
    const int32_t xs[3] = {500, 0, 0};
    const int32_t ys[3] = {2000, 0, 0};

    ld2450_parser_feed(&parser, junk, sizeof(junk));
    ASSERT_TRUE(callback_count == 0);

    ld2450_parser_feed(&parser, frame, (size_t)make_frame(frame, xs, ys));
    ASSERT_TRUE(callback_count == 1);
    ASSERT_TRUE(last_frame.count == 1);
    ASSERT_NEAR(last_frame.targets[0].x_m, 0.5f, 0.0001f);
    ASSERT_NEAR(last_frame.targets[0].y_m, 2.0f, 0.0001f);
}

static void test_split_feed_decodes_once(void) {
    ld2450_parser_t parser = fresh_parser();
    uint8_t frame[30];
    const int32_t xs[3] = {-1000, 0, 0};
    const int32_t ys[3] = {3000, 0, 0};
    (void)make_frame(frame, xs, ys);

    ld2450_parser_feed(&parser, frame, 11);      // header + partial target
    ASSERT_TRUE(callback_count == 0);
    ld2450_parser_feed(&parser, frame + 11, 9);  // rest of the target bytes
    ASSERT_TRUE(callback_count == 0);
    ld2450_parser_feed(&parser, frame + 20, 10); // tail targets + footer
    ASSERT_TRUE(callback_count == 1);
    ASSERT_TRUE(last_frame.count == 1);
    ASSERT_NEAR(last_frame.targets[0].x_m, -1.0f, 0.0001f);
    ASSERT_NEAR(last_frame.targets[0].y_m, 3.0f, 0.0001f);
}

static void test_false_header_resyncs(void) {
    ld2450_parser_t parser = fresh_parser();

    // Valid header followed by a wrong footer: must be skipped, not emitted.
    uint8_t bad[30] = {0};
    bad[0] = 0xAA;
    bad[1] = 0xFF;
    bad[2] = 0x03;
    bad[3] = 0x00;
    bad[28] = 0xDE;
    bad[29] = 0xAD;

    uint8_t good[30];
    const int32_t xs[3] = {250, 0, 0};
    const int32_t ys[3] = {1000, 0, 0};
    (void)make_frame(good, xs, ys);

    ld2450_parser_feed(&parser, bad, 30);
    ASSERT_TRUE(callback_count == 0);
    ld2450_parser_feed(&parser, good, 30);
    ASSERT_TRUE(callback_count == 1);
    ASSERT_TRUE(last_frame.count == 1);
    ASSERT_NEAR(last_frame.targets[0].x_m, 0.25f, 0.0001f);
}

static void test_junk_flood_cannot_overflow(void) {
    ld2450_parser_t parser = fresh_parser();
    uint8_t junk[512];
    memset(junk, 0xCC, sizeof(junk));
    ld2450_parser_feed(&parser, junk, sizeof(junk));
    ASSERT_TRUE(callback_count == 0);
    ASSERT_TRUE(parser.len < LD2450_FRAME_LEN);  // never retains a full bogus frame

    // The parser must still decode a valid frame after the flood.
    uint8_t frame[30];
    const int32_t xs[3] = {100, 0, 0};
    const int32_t ys[3] = {400, 0, 0};
    (void)make_frame(frame, xs, ys);
    ld2450_parser_feed(&parser, frame, 30);
    ASSERT_TRUE(callback_count == 1);
    ASSERT_NEAR(last_frame.targets[0].x_m, 0.1f, 0.0001f);
    ASSERT_NEAR(last_frame.targets[0].y_m, 0.4f, 0.0001f);
}

static int ack_count;
static uint16_t last_ack_cmd;
static uint16_t last_ack_status;
static uint8_t last_ack_payload[LD2450_ACK_MAX_PAYLOAD];
static size_t last_ack_len;

static void capture_ack(uint16_t cmd, uint16_t status, const uint8_t *payload, size_t len,
                        void *context) {
    (void)context;
    ++ack_count;
    last_ack_cmd = cmd;
    last_ack_status = status;
    last_ack_len = len;
    memcpy(last_ack_payload, payload, len);
}

static size_t make_ack(uint8_t *out, uint16_t cmd, uint16_t status, const uint8_t *payload,
                       size_t payload_len) {
    static const uint8_t header[4] = {0xFD, 0xFC, 0xFB, 0xFA};
    static const uint8_t footer[4] = {0x04, 0x03, 0x02, 0x01};
    const uint16_t body = (uint16_t)(4 + payload_len);
    const uint16_t word = (uint16_t)(cmd | 0x0100);
    memcpy(out, header, 4);
    out[4] = (uint8_t)(body & 0xFF);
    out[5] = (uint8_t)(body >> 8);
    out[6] = (uint8_t)(word & 0xFF);
    out[7] = (uint8_t)(word >> 8);
    out[8] = (uint8_t)(status & 0xFF);
    out[9] = (uint8_t)(status >> 8);
    if (payload_len) {
        memcpy(out + 10, payload, payload_len);
    }
    memcpy(out + 10 + payload_len, footer, 4);
    return 14 + payload_len;
}

static void test_command_builder_matches_protocol(void) {
    uint8_t buf[32];
    const uint8_t enable[2] = {0x01, 0x00};
    size_t n = ld2450_build_command(LD2450_CMD_ENABLE_CONFIG, enable, 2, buf, sizeof(buf));
    // Documented enable-config frame.
    const uint8_t expected[] = {0xFD, 0xFC, 0xFB, 0xFA, 0x04, 0x00, 0xFF, 0x00,
                                0x01, 0x00, 0x04, 0x03, 0x02, 0x01};
    ASSERT_TRUE(n == sizeof(expected));
    ASSERT_TRUE(memcmp(buf, expected, n) == 0);

    n = ld2450_build_command(LD2450_CMD_MULTI_TARGET, NULL, 0, buf, sizeof(buf));
    const uint8_t multi[] = {0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0x90, 0x00,
                             0x04, 0x03, 0x02, 0x01};
    ASSERT_TRUE(n == sizeof(multi));
    ASSERT_TRUE(memcmp(buf, multi, n) == 0);

    ASSERT_TRUE(ld2450_build_command(LD2450_CMD_BLUETOOTH, enable, 2, buf, 13) == 0);
    ASSERT_TRUE(ld2450_build_command(LD2450_CMD_BLUETOOTH, NULL, 2, buf, sizeof(buf)) == 0);
}

static void test_acks_interleaved_with_target_frames(void) {
    ld2450_parser_t parser;
    ld2450_parser_init(&parser, capture_frame, NULL);
    ld2450_parser_set_ack_callback(&parser, capture_ack);
    callback_count = 0;
    ack_count = 0;

    uint8_t stream[160];
    size_t n = 0;
    const int32_t xs[3] = {500, 0, 0};
    const int32_t ys[3] = {3000, 0, 0};
    n += make_frame(stream + n, xs, ys);
    const uint8_t enable_payload[4] = {0x01, 0x00, 0x40, 0x00};
    n += make_ack(stream + n, LD2450_CMD_ENABLE_CONFIG, 0, enable_payload, 4);
    stream[n++] = 0x13;  // line noise
    // READ_FIRMWARE reply: type 0x0000, major 0x0102, minor 0x22062416
    const uint8_t fw[8] = {0x00, 0x00, 0x02, 0x01, 0x16, 0x24, 0x06, 0x22};
    n += make_ack(stream + n, LD2450_CMD_READ_FIRMWARE, 0, fw, sizeof(fw));
    n += make_ack(stream + n, LD2450_CMD_END_CONFIG, 0, NULL, 0);  // shortest reply
    n += make_frame(stream + n, xs, ys);

    // Byte by byte: replies and frames split at every possible boundary.
    for (size_t i = 0; i < n; ++i) {
        ld2450_parser_feed(&parser, stream + i, 1);
    }
    ASSERT_TRUE(callback_count == 2);
    ASSERT_TRUE(ack_count == 3);
    ASSERT_TRUE(last_ack_cmd == LD2450_CMD_END_CONFIG);
    ASSERT_TRUE(last_ack_status == 0);
    ASSERT_TRUE(last_ack_len == 0);

    // Firmware string from the documented layout.
    char version[24];
    ASSERT_TRUE(ld2450_format_firmware(fw, sizeof(fw), version, sizeof(version)));
    ASSERT_TRUE(strcmp(version, "V1.02.22062416") == 0);
    ASSERT_TRUE(!ld2450_format_firmware(fw, 4, version, sizeof(version)));
    ASSERT_TRUE(!ld2450_format_firmware(fw, sizeof(fw), version, 8));
}

static void test_failed_ack_and_bogus_length(void) {
    ld2450_parser_t parser;
    ld2450_parser_init(&parser, capture_frame, NULL);
    ld2450_parser_set_ack_callback(&parser, capture_ack);
    ack_count = 0;
    callback_count = 0;

    uint8_t buf[64];
    size_t n = make_ack(buf, LD2450_CMD_BLUETOOTH, 1, NULL, 0);
    ld2450_parser_feed(&parser, buf, n);
    ASSERT_TRUE(ack_count == 1 && last_ack_status == 1);

    // A command header with an absurd length must not stall the parser.
    const uint8_t bogus[6] = {0xFD, 0xFC, 0xFB, 0xFA, 0xFF, 0x7F};
    ld2450_parser_feed(&parser, bogus, sizeof(bogus));
    const int32_t xs[3] = {0, -800, 0};
    const int32_t ys[3] = {0, 2000, 0};
    n = make_frame(buf, xs, ys);
    ld2450_parser_feed(&parser, buf, n);
    ASSERT_TRUE(callback_count == 1);
    ASSERT_NEAR(last_frame.targets[0].x_m, -0.8f, 0.001f);
}

static void test_speed_is_decoded(void) {
    ld2450_parser_t parser;
    ld2450_parser_init(&parser, capture_frame, NULL);
    callback_count = 0;
    uint8_t buf[32];
    const int32_t xs[3] = {100, 0, 0};
    const int32_t ys[3] = {2500, 0, 0};
    make_frame(buf, xs, ys);
    // -16 cm/s and +40 cm/s in sign-magnitude encoding.
    const uint16_t speed = encode_mm(-16);
    buf[4 + 4] = (uint8_t)(speed & 0xFF);
    buf[4 + 5] = (uint8_t)(speed >> 8);
    ld2450_parser_feed(&parser, buf, 30);
    ASSERT_TRUE(callback_count == 1);
    ASSERT_NEAR(last_frame.targets[0].speed_mps, -0.16f, 0.001f);
}

int main(void) {
    test_single_frame_decode_and_signs();
    test_all_empty_slots_still_reports();
    test_garbage_between_frames_is_discarded();
    test_split_feed_decodes_once();
    test_false_header_resyncs();
    test_junk_flood_cannot_overflow();
    test_command_builder_matches_protocol();
    test_acks_interleaved_with_target_frames();
    test_failed_ack_and_bogus_length();
    test_speed_is_decoded();
    puts("ld2450 parser tests passed");
    return EXIT_SUCCESS;
}

