// Pure LD2450 frame parser and command builder -- no ESP-IDF dependencies
// (host-testable).
#include <stdio.h>
#include <string.h>

#include "ld2450_parser.h"

static const uint8_t DATA_HEADER[4] = {0xAA, 0xFF, 0x03, 0x00};
static const uint8_t DATA_FOOTER[2] = {0x55, 0xCC};
static const uint8_t CMD_HEADER[4] = {0xFD, 0xFC, 0xFB, 0xFA};
static const uint8_t CMD_FOOTER[4] = {0x04, 0x03, 0x02, 0x01};

typedef enum { HEADER_NONE, HEADER_DATA, HEADER_ACK } header_kind_t;

// LD2450 encodes X/Y/speed as sign-magnitude where bit15 is the sign flag
// (1 = positive, 0 = negative). Returns the signed value (mm, or cm/s).
static int16_t ld2450_signed(uint16_t raw) {
    const int16_t magnitude = (int16_t)(raw & 0x7FFF);
    return (raw & 0x8000) ? magnitude : (int16_t)(-magnitude);
}

static uint16_t le16(const uint8_t *p) {
    return (uint16_t)(p[0] | (p[1] << 8));
}

static void emit_frame(const ld2450_parser_t *parser, const uint8_t *targets) {
    airsoft_radar_frame_t frame = {0};

    uint8_t count = 0;
    for (int i = 0; i < LD2450_TARGETS && count < AIRSOFT_MAX_TARGETS; ++i) {
        const uint8_t *t = targets + i * 8;
        const uint16_t x_raw = le16(t);
        const uint16_t y_raw = le16(t + 2);
        const uint16_t speed_raw = le16(t + 4);
        // bytes 6-7: distance gate resolution (mm) -- not needed here.
        if (x_raw == 0 && y_raw == 0) {
            continue;  // empty target slot
        }
        frame.targets[count].x_m = (float)ld2450_signed(x_raw) / 1000.0f;
        frame.targets[count].y_m = (float)ld2450_signed(y_raw) / 1000.0f;
        frame.targets[count].speed_mps = (float)ld2450_signed(speed_raw) / 100.0f;
        frame.targets[count].valid = true;
        ++count;
    }
    frame.count = count;

    if (parser->callback) {
        parser->callback(&frame, parser->context);
    }
}

static header_kind_t header_at(const uint8_t *buf, size_t len, size_t offset) {
    if (offset + 4 > len) {
        return HEADER_NONE;
    }
    if (memcmp(buf + offset, DATA_HEADER, 4) == 0) {
        return HEADER_DATA;
    }
    if (memcmp(buf + offset, CMD_HEADER, 4) == 0) {
        return HEADER_ACK;
    }
    return HEADER_NONE;
}

static void shift_parser(ld2450_parser_t *parser, size_t count) {
    if (count >= parser->len) {
        parser->len = 0;
        return;
    }
    memmove(parser->buf, parser->buf + count, parser->len - count);
    parser->len -= count;
}

void ld2450_parser_init(
    ld2450_parser_t *parser,
    ld2450_parser_frame_cb_t callback,
    void *context) {
    if (!parser) {
        return;
    }
    memset(parser, 0, sizeof(*parser));
    parser->callback = callback;
    parser->context = context;
}

void ld2450_parser_set_ack_callback(ld2450_parser_t *parser, ld2450_parser_ack_cb_t callback) {
    if (parser) {
        parser->ack_callback = callback;
    }
}

// Try to consume one frame at the start of the buffer. Returns false when
// more bytes are needed.
static bool consume_one(ld2450_parser_t *parser) {
    size_t start = 0;
    header_kind_t kind = HEADER_NONE;
    for (; start + 4 <= parser->len; ++start) {
        kind = header_at(parser->buf, parser->len, start);
        if (kind != HEADER_NONE) {
            break;
        }
    }
    if (kind == HEADER_NONE) {
        // No header yet; keep only a possible partial header tail.
        if (parser->len > 3) {
            shift_parser(parser, parser->len - 3);
        }
        return false;
    }
    if (start > 0) {
        shift_parser(parser, start);
    }

    if (kind == HEADER_DATA) {
        if (parser->len < LD2450_FRAME_LEN) {
            return false;  // wait for the rest of the frame
        }
        if (memcmp(parser->buf + LD2450_FRAME_LEN - 2, DATA_FOOTER, 2) != 0) {
            shift_parser(parser, 4);  // false header, skip past it
            return true;
        }
        emit_frame(parser, parser->buf + 4);
        shift_parser(parser, LD2450_FRAME_LEN);
        return true;
    }

    // Command reply: header | len(2) | cmd(2) | status(2) | payload | footer
    if (parser->len < 6) {
        return false;
    }
    const size_t body = le16(parser->buf + 4);
    if (body < 4 || body > LD2450_ACK_MAX_PAYLOAD + 4) {
        shift_parser(parser, 4);
        return true;
    }
    const size_t total = 4 + 2 + body + 4;
    if (parser->len < total) {
        return false;
    }
    if (memcmp(parser->buf + total - 4, CMD_FOOTER, 4) != 0) {
        shift_parser(parser, 4);
        return true;
    }
    const uint16_t word = le16(parser->buf + 6);
    if ((word & LD2450_ACK_BIT) && parser->ack_callback) {
        parser->ack_callback((uint16_t)(word & ~LD2450_ACK_BIT), le16(parser->buf + 8),
                             parser->buf + 10, body - 4, parser->context);
    }
    shift_parser(parser, total);
    return true;
}

void ld2450_parser_feed(ld2450_parser_t *parser, const uint8_t *data, size_t length) {
    if (!parser || !data) {
        return;
    }
    for (size_t i = 0; i < length; ++i) {
        if (parser->len >= LD2450_PARSER_BUF_SIZE) {
            shift_parser(parser, 1);
        }
        parser->buf[parser->len++] = data[i];
        while (parser->len >= 4 && consume_one(parser)) {
        }
    }
}

size_t ld2450_build_command(
    uint16_t cmd, const uint8_t *value, size_t value_len, uint8_t *out, size_t capacity) {
    const size_t total = 4 + 2 + 2 + value_len + 4;
    if (!out || total > capacity || (value_len > 0 && !value)) {
        return 0;
    }
    memcpy(out, CMD_HEADER, 4);
    const uint16_t body = (uint16_t)(2 + value_len);
    out[4] = (uint8_t)(body & 0xFF);
    out[5] = (uint8_t)(body >> 8);
    out[6] = (uint8_t)(cmd & 0xFF);
    out[7] = (uint8_t)(cmd >> 8);
    if (value_len > 0) {
        memcpy(out + 8, value, value_len);
    }
    memcpy(out + 8 + value_len, CMD_FOOTER, 4);
    return total;
}

bool ld2450_format_firmware(
    const uint8_t *payload, size_t payload_len, char *out, size_t capacity) {
    // payload: firmware type (2) | major (2, LE) | minor (4, LE)
    if (!payload || payload_len < 8 || !out || capacity < 18) {
        return false;
    }
    snprintf(out, capacity, "V%u.%02X.%02X%02X%02X%02X", (unsigned)payload[3],
             (unsigned)payload[2], (unsigned)payload[7], (unsigned)payload[6],
             (unsigned)payload[5], (unsigned)payload[4]);
    return true;
}
