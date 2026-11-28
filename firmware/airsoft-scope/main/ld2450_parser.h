#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "scope_types.h"

// Pure LD2450 byte-stream parser and command builder. Free of ESP-IDF
// dependencies so it can be unit-tested on the host; ld2450.c owns the UART.
#define LD2450_PARSER_BUF_SIZE 256
#define LD2450_FRAME_LEN 30  // AA FF 03 00 | 3x8 target bytes | 55 CC
#define LD2450_TARGETS 3
#define LD2450_ACK_MAX_PAYLOAD 64

// Command words (Hi-Link LD2450 serial protocol). Every command except
// ENABLE_CONFIG must be sent between ENABLE_CONFIG and END_CONFIG; the module
// stops streaming targets while in config mode.
#define LD2450_CMD_ENABLE_CONFIG 0x00FF   // value 01 00
#define LD2450_CMD_END_CONFIG 0x00FE
#define LD2450_CMD_SINGLE_TARGET 0x0080
#define LD2450_CMD_MULTI_TARGET 0x0090
#define LD2450_CMD_QUERY_TRACKING 0x0091  // ack payload: 01 00 single, 02 00 multi
#define LD2450_CMD_READ_FIRMWARE 0x00A0
#define LD2450_CMD_RESTART 0x00A3
#define LD2450_CMD_BLUETOOTH 0x00A4       // value 01 00 on, 00 00 off (needs restart)
#define LD2450_ACK_BIT 0x0100             // set in the command word of every reply

typedef void (*ld2450_parser_frame_cb_t)(const airsoft_radar_frame_t *frame, void *context);

// Reply to a command: cmd is the original command word (ACK bit cleared),
// status 0 = success. payload is what follows the status word.
typedef void (*ld2450_parser_ack_cb_t)(
    uint16_t cmd, uint16_t status, const uint8_t *payload, size_t payload_len, void *context);

typedef struct {
    ld2450_parser_frame_cb_t callback;
    ld2450_parser_ack_cb_t ack_callback;
    void *context;
    uint8_t buf[LD2450_PARSER_BUF_SIZE];
    size_t len;
} ld2450_parser_t;

void ld2450_parser_init(
    ld2450_parser_t *parser,
    ld2450_parser_frame_cb_t callback,
    void *context);

// Receive command replies (optional; same context as the frame callback).
void ld2450_parser_set_ack_callback(ld2450_parser_t *parser, ld2450_parser_ack_cb_t callback);

// Feed raw UART bytes. Target frames and command replies may be interleaved
// and split across calls; garbage between them is skipped. Decoded target
// frames are delivered with updated_us == 0 (the caller stamps the time).
void ld2450_parser_feed(ld2450_parser_t *parser, const uint8_t *data, size_t length);

// Build a command frame (FD FC FB FA | len | cmd | value | 04 03 02 01).
// Returns the frame length, or 0 if it does not fit in `capacity`.
size_t ld2450_build_command(
    uint16_t cmd, const uint8_t *value, size_t value_len, uint8_t *out, size_t capacity);

// Format a READ_FIRMWARE reply payload as e.g. "V1.02.22062416".
bool ld2450_format_firmware(
    const uint8_t *payload, size_t payload_len, char *out, size_t capacity);
