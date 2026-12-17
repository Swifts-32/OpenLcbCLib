/** \copyright
 * Copyright (c) 2026, Jim Kueneman
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *  - Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 *  - Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *  - THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 *  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 *  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 *  ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 *  LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 *  CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 *  SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 *  INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 *  CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 *  ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 * @file openlcb_usb_gridconnect.c
 * @brief Implementation of GridConnect encoding/decoding for OpenLCB messages
 *        over USB-Serial gateway transport.
 *
 * @author Jim Kueneman
 * @date 2026
 */

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#include "openlcb_usb_gridconnect.h"
#include "openlcb_types.h"
#include "openlcb_defines.h"
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
#include <Arduino.h>
#endif
#endif

static uint8_t _gc_state = USB_GC_STATE_SYNC_START;
static uint8_t _gc_index = 0;
static usb_gridconnect_buffer_t _gc_rx_buffer;

/* ---- CAN multi-frame assembly state (for GridConnect decoder) ---- */
/* Two independent assemblies, mirroring CAN RX:
 *  - datagram frames (FIRST/MIDDLE/FINAL in the CAN ID, dest alias in the
 *    ID variable field, payload-only chunks): _dg_*
 *  - addressed standard frames (framing bits in data[0], dest alias in
 *    data[0..1], payload chunks in data[2..7]): _as_* (also used for
 *    PC Event Report with payload, flagged _as_is_pcer). */
static bool _dg_assembling = false;
static uint16_t _dg_dest_alias = 0;
static uint16_t _dg_source_alias = 0;
static uint8_t _dg_body[280];
static uint16_t _dg_body_len = 0;

static bool _as_assembling = false;
static bool _as_is_pcer = false;
static uint16_t _as_mti = 0;
static uint16_t _as_dest_alias = 0;
static uint16_t _as_source_alias = 0;
static uint8_t _as_body[280];
static uint16_t _as_body_len = 0;

static bool _is_valid_hex_char(uint8_t next_byte) {
    return (((next_byte >= '0') && (next_byte <= '9')) ||
            ((next_byte >= 'A') && (next_byte <= 'F')) ||
            ((next_byte >= 'a') && (next_byte <= 'f')));
}

static uint8_t _hex_val(uint8_t c) {
    if (c >= '0' && c <= '9')
        return (uint8_t)(c - '0');
    if (c >= 'A' && c <= 'F')
        return (uint8_t)(c - 'A' + 10);
    return (uint8_t)(c - 'a' + 10);
}

#define GC_CAN_OPENLCB_MSG 0x08000000u
#define GC_CAN_FRAME_STANDARD 0x01000000u
/* Every OpenLCB CAN identifier must carry RESERVED_TOP_BIT (bit 28), exactly
 * as the CAN drivers do (can_tx_message_handler.c).  Without it the
 * GridConnect frame ID comes out as 0x09xxxxxx instead of 0x19xxxxxx and
 * JMRI does not recognise it as an OpenLCB message frame.  The decoder
 * masks only GC_CAN_OPENLCB_MSG, so received JMRI frames (0x19xxxxxx) are
 * unaffected. */
#define GC_RESERVED_TOP_BIT 0x10000000u

static uint16_t _encode_raw_frame(uint32_t can_id,
                                  const uint8_t *data,
                                  uint16_t data_len,
                                  usb_gridconnect_buffer_t *buffer) {
    if (!buffer)
        return 0;

    uint16_t frame_len = (uint16_t)(1 + 1 + 8 + 1 + (data_len * 2) + 1 + 1);
    if (frame_len > MAX_USB_GRIDCONNECT_LEN)
        return 0;

    uint16_t pos = 0;
    (*buffer)[pos++] = ':';
    (*buffer)[pos++] = 'X';

    for (int i = 7; i >= 0; i--)
        (*buffer)[pos++] = (uint8_t)"0123456789ABCDEF"[(can_id >> (i * 4)) & 0x0F];

    (*buffer)[pos++] = 'N';

    for (uint16_t i = 0; i < data_len; i++) {
        uint8_t b = data[i];
        (*buffer)[pos++] = (uint8_t)"0123456789ABCDEF"[(b >> 4) & 0x0F];
        (*buffer)[pos++] = (uint8_t)"0123456789ABCDEF"[b & 0x0F];
    }

    (*buffer)[pos++] = ';';
    (*buffer)[pos] = '\0';

    return pos;
}

uint16_t OpenLcbUsbGridConnect_encode_raw(uint32_t can_id,
                                          const uint8_t *data,
                                          uint16_t data_len,
                                          usb_gridconnect_buffer_t *buffer) {
    return _encode_raw_frame(can_id, data, data_len, buffer);
}

/* Encode one GridConnect frame (single CAN frame) into the buffer at *pos.
 * Returns the number of bytes written, or 0 if the buffer would overflow. */
static uint16_t _encode_one_gc_frame(uint32_t can_id, const uint8_t *data,
                                     uint16_t data_len,
                                     usb_gridconnect_buffer_t *buffer,
                                     uint16_t pos) {
    uint16_t frame_len = (uint16_t)(1 + 1 + 8 + 1 + (data_len * 2) + 1 + 1);
    if ((uint32_t)pos + frame_len > MAX_USB_GRIDCONNECT_LEN)
        return 0;

    uint16_t start_pos = pos;
    (*buffer)[pos++] = ':';
    (*buffer)[pos++] = 'X';

    for (int i = 7; i >= 0; i--)
        (*buffer)[pos++] = (uint8_t)"0123456789ABCDEF"[(can_id >> (i * 4)) & 0x0F];

    (*buffer)[pos++] = 'N';

    for (uint16_t i = 0; i < data_len; i++) {
        uint8_t b = data[i];
        (*buffer)[pos++] = (uint8_t)"0123456789ABCDEF"[(b >> 4) & 0x0F];
        (*buffer)[pos++] = (uint8_t)"0123456789ABCDEF"[b & 0x0F];
    }

    (*buffer)[pos++] = ';';
    /* frame_len includes a spare byte for a NUL terminator that this
     * function does not write; return only the bytes actually written,
     * otherwise the caller leaves a stale/gap byte between frames. */
    (void)frame_len;
    return (uint16_t)(pos - start_pos);
}

/* CAN MTIs for PC Event Report with payload (see can_types.h). */
#define GC_CAN_MTI_PCER_WITH_PAYLOAD_FIRST 0x0F16u
#define GC_CAN_MTI_PCER_WITH_PAYLOAD_MIDDLE 0x0F15u
#define GC_CAN_MTI_PCER_WITH_PAYLOAD_LAST 0x0F14u

/**
 * @brief Encode an openlcb_msg_t into GridConnect-over-CAN frames.
 *
 * Mirrors the CAN drivers (can_tx_message_handler.c) exactly, because
 * JMRI parses these as CAN frames, not as Thread/TCP-style bodies:
 *
 *  - MTI_DATAGRAM: CAN datagram frames. Identifier variable field is the
 *    DESTINATION ALIAS; data is payload only (<=8 bytes/frame),
 *    frame types DATAGRAM_ONLY/FIRST/MIDDLE/FINAL.
 *  - Addressed standard MTIs: identifier carries MTI + SOURCE alias;
 *    data is [dest_alias with framing bits in byte 0][dest_alias lo]
 *    [payload chunk <=6]. Framing: ONLY/FIRST/MIDDLE/FINAL. MTI and
 *    source/dest Node IDs are NOT present in the data.
 *  - Unaddressed standard MTIs: identifier carries MTI + source alias;
 *    data is payload only (<=8). PC Event Report with payload >8 uses
 *    the synthetic CAN MTIs FIRST/MIDDLE/LAST.
 *  - MTI_STREAM_SEND: CAN stream frames (frame type 7). Identifier
 *    variable field is the destination alias; the DID (payload[0])
 *    repeats in data byte 0 of every frame followed by 7 data bytes.
 *
 * @return total GridConnect bytes written (NUL-terminated buffer), or 0
 *         on error (unresolvable dest alias, oversized unaddressed
 *         payload, buffer overflow).
 */
uint16_t OpenLcbUsbGridConnect_encode(const openlcb_msg_t *msg,
                                       usb_gridconnect_buffer_t *buffer) {
    if (!msg || !buffer)
        return 0;

    uint16_t payload_len = msg->payload_count;
    const uint8_t *payload = NULL;
    if (msg->payload)
        payload = *msg->payload;
    if (payload_len > 0 && !payload)
        payload_len = 0;

    const bool has_dest = (msg->mti & MASK_DEST_ADDRESS_PRESENT) != 0;
    uint16_t total_pos = 0;
    uint16_t written = 0;

    if (msg->mti == MTI_DATAGRAM) {
        /* CAN datagram frames: dest alias in ID, payload-only data. */
        if (msg->dest_alias == 0)
            return 0;
        uint16_t num_frames = (payload_len == 0) ? 1 : (uint16_t)((payload_len + 7) / 8);
        for (uint16_t frame = 0; frame < num_frames; frame++) {
            uint16_t offset = (uint16_t)(frame * 8);
            uint16_t remaining = (uint16_t)(payload_len - offset);
            uint32_t can_id;
            uint16_t dlen;
            uint8_t data[8];
            if (num_frames == 1) {
                can_id = GC_RESERVED_TOP_BIT | GC_CAN_OPENLCB_MSG |
                         CAN_FRAME_TYPE_DATAGRAM_ONLY |
                         ((uint32_t)(msg->dest_alias & 0x0FFF) << 12) |
                         (uint32_t)(msg->source_alias & 0x0FFF);
                dlen = payload_len;
            } else if (frame == 0) {
                can_id = GC_RESERVED_TOP_BIT | GC_CAN_OPENLCB_MSG |
                         CAN_FRAME_TYPE_DATAGRAM_FIRST |
                         ((uint32_t)(msg->dest_alias & 0x0FFF) << 12) |
                         (uint32_t)(msg->source_alias & 0x0FFF);
                dlen = 8;
            } else if (frame == num_frames - 1) {
                can_id = GC_RESERVED_TOP_BIT | GC_CAN_OPENLCB_MSG |
                         CAN_FRAME_TYPE_DATAGRAM_FINAL |
                         ((uint32_t)(msg->dest_alias & 0x0FFF) << 12) |
                         (uint32_t)(msg->source_alias & 0x0FFF);
                dlen = remaining;
            } else {
                can_id = GC_RESERVED_TOP_BIT | GC_CAN_OPENLCB_MSG |
                         CAN_FRAME_TYPE_DATAGRAM_MIDDLE |
                         ((uint32_t)(msg->dest_alias & 0x0FFF) << 12) |
                         (uint32_t)(msg->source_alias & 0x0FFF);
                dlen = 8;
            }
            if (dlen > 0)
                memcpy(data, payload + offset, dlen);
            written = _encode_one_gc_frame(can_id, data, dlen, buffer, total_pos);
            if (written == 0)
                return 0;
            total_pos = (uint16_t)(total_pos + written);
        }
    } else if (msg->mti == MTI_STREAM_SEND) {
        /* CAN stream frames (frame type 7), mirroring
         * can_tx_message_handler.c: identifier carries dest alias in the
         * variable field and the source alias; byte 0 of EVERY frame is
         * the DID (payload[0]) followed by up to 7 data bytes. */
        if (msg->dest_alias == 0 || payload_len == 0)
            return 0;
        uint8_t did = payload[0];
        uint16_t data_remaining = (uint16_t)(payload_len - 1);
        uint32_t can_id = GC_RESERVED_TOP_BIT | GC_CAN_OPENLCB_MSG |
                          CAN_FRAME_TYPE_STREAM |
                          ((uint32_t)(msg->dest_alias & 0x0FFF) << 12) |
                          (uint32_t)(msg->source_alias & 0x0FFF);
        uint16_t offset = 1; /* next payload byte to send */
        do {
            uint8_t data[8];
            uint16_t chunk = data_remaining > 7 ? 7 : data_remaining;
            data[0] = did;
            if (chunk > 0)
                memcpy(&data[1], payload + offset, chunk);
            written = _encode_one_gc_frame(can_id, data, (uint16_t)(1 + chunk),
                                           buffer, total_pos);
            if (written == 0)
                return 0;
            total_pos = (uint16_t)(total_pos + written);
            offset = (uint16_t)(offset + chunk);
            data_remaining = (uint16_t)(data_remaining - chunk);
        } while (data_remaining > 0);
    } else if (has_dest) {
        /* Addressed standard frames: dest alias + framing in data[0..1],
         * payload chunks of <=6 bytes in data[2..]. */
        if (msg->dest_alias == 0)
            return 0; /* unresolvable, CAN TX drops these too */
        uint16_t num_frames = (payload_len <= 6) ? 1 : (uint16_t)((payload_len + 5) / 6);
        uint32_t can_id = GC_RESERVED_TOP_BIT | GC_CAN_OPENLCB_MSG |
                          GC_CAN_FRAME_STANDARD |
                          ((uint32_t)(msg->mti & 0x0FFF) << 12) |
                          (uint32_t)(msg->source_alias & 0x0FFF);
        for (uint16_t frame = 0; frame < num_frames; frame++) {
            uint16_t offset = (uint16_t)(frame * 6);
            uint16_t remaining = (uint16_t)(payload_len - offset);
            uint16_t chunk = remaining > 6 ? 6 : remaining;
            uint8_t framing;
            if (num_frames == 1)
                framing = MULTIFRAME_ONLY;
            else if (frame == 0)
                framing = MULTIFRAME_FIRST;
            else if (frame == num_frames - 1)
                framing = MULTIFRAME_FINAL;
            else
                framing = MULTIFRAME_MIDDLE;
            uint8_t data[8];
            data[0] = (uint8_t)(((msg->dest_alias >> 8) & 0x0F) | framing);
            data[1] = (uint8_t)(msg->dest_alias & 0xFF);
            if (chunk > 0)
                memcpy(&data[2], payload + offset, chunk);
            written = _encode_one_gc_frame(can_id, data, (uint16_t)(2 + chunk),
                                           buffer, total_pos);
            if (written == 0)
                return 0;
            total_pos = (uint16_t)(total_pos + written);
        }
    } else if (payload_len > 8) {
        /* Unaddressed payloads >8 exist only as PC Event Report with
         * payload, split across synthetic CAN MTIs. */
        if (msg->mti != MTI_PC_EVENT_REPORT_WITH_PAYLOAD)
            return 0;
        uint16_t num_frames = (uint16_t)((payload_len + 7) / 8);
        for (uint16_t frame = 0; frame < num_frames; frame++) {
            uint16_t offset = (uint16_t)(frame * 8);
            uint16_t remaining = (uint16_t)(payload_len - offset);
            uint16_t dlen = remaining > 8 ? 8 : remaining;
            uint16_t can_mti;
            if (frame == 0)
                can_mti = GC_CAN_MTI_PCER_WITH_PAYLOAD_FIRST;
            else if (frame == num_frames - 1)
                can_mti = GC_CAN_MTI_PCER_WITH_PAYLOAD_LAST;
            else
                can_mti = GC_CAN_MTI_PCER_WITH_PAYLOAD_MIDDLE;
            uint32_t can_id = GC_RESERVED_TOP_BIT | GC_CAN_OPENLCB_MSG |
                              GC_CAN_FRAME_STANDARD |
                              ((uint32_t)can_mti << 12) |
                              (uint32_t)(msg->source_alias & 0x0FFF);
            uint8_t data[8];
            memcpy(data, payload + offset, dlen);
            written = _encode_one_gc_frame(can_id, data, dlen, buffer, total_pos);
            if (written == 0)
                return 0;
            total_pos = (uint16_t)(total_pos + written);
        }
    } else {
        /* Unaddressed standard frame: payload only, single frame. */
        uint32_t can_id = GC_RESERVED_TOP_BIT | GC_CAN_OPENLCB_MSG |
                          GC_CAN_FRAME_STANDARD |
                          ((uint32_t)(msg->mti & 0x0FFF) << 12) |
                          (uint32_t)(msg->source_alias & 0x0FFF);
        uint8_t data[8];
        if (payload_len > 0)
            memcpy(data, payload, payload_len);
        written = _encode_one_gc_frame(can_id, data, payload_len, buffer, total_pos);
        if (written == 0)
            return 0;
        total_pos = (uint16_t)(total_pos + written);
    }

    (*buffer)[total_pos] = '\0';
    return total_pos;
}

bool OpenLcbUsbGridConnect_decode_byte(uint8_t next_byte,
                                       usb_gridconnect_buffer_t *buffer) {
    switch (_gc_state) {
        case USB_GC_STATE_SYNC_START:
            if (next_byte == ':') {
                _gc_index = 0;
                _gc_rx_buffer[_gc_index++] = ':';
                _gc_state = USB_GC_STATE_SYNC_FIND_HEADER;
            }
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.println("[GC] decode_byte: state=SYNC_START -> saw ':' -> SYNC_FIND_HEADER");
#endif
#endif
            break;

        case USB_GC_STATE_SYNC_FIND_HEADER:
            if (_gc_index > 10) {
                _gc_state = USB_GC_STATE_SYNC_START;
                break;
            }
            if (next_byte == ':') {
                /* Restart frame on a new colon delimiter */
                _gc_index = 0;
                _gc_rx_buffer[_gc_index++] = ':';
                break;
            }
            if (_gc_index == 0) {
                /* Expect ':' first — anything else resets */
                _gc_state = USB_GC_STATE_SYNC_START;
                break;
            }
            if (_gc_index == 1) {
                /* Expect 'X'/'x' as second char */
                if ((next_byte == 'X') || (next_byte == 'x')) {
                    _gc_rx_buffer[_gc_index++] = next_byte;
                } else {
                    _gc_state = USB_GC_STATE_SYNC_START;
                    break;
                }
                break;
            }
            /* index >= 2: collect 8 hex chars, then 'N'/'n' */
            if ((next_byte == 'N') || (next_byte == 'n')) {
                if (_gc_index == 10) {
                    _gc_rx_buffer[_gc_index++] = next_byte;
                    _gc_state = USB_GC_STATE_SYNC_FIND_DATA;
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.println("[GC] decode_byte: state=FIND_HEADER -> saw 'N' -> SYNC_FIND_DATA");
#endif
#endif
                } else {
                    _gc_state = USB_GC_STATE_SYNC_START;
                    break;
                }
            } else {
                if (!_is_valid_hex_char(next_byte)) {
                    _gc_state = USB_GC_STATE_SYNC_START;
                    break;
                }
                _gc_rx_buffer[_gc_index++] = next_byte;
            }
            break;

        case USB_GC_STATE_SYNC_FIND_DATA:
            if (next_byte == ';') {
                if ((_gc_index + 1) % 2 != 0) {
                    _gc_state = USB_GC_STATE_SYNC_START;
                    break;
                }
                _gc_rx_buffer[_gc_index++] = ';';
                _gc_rx_buffer[_gc_index] = '\0';
                _gc_state = USB_GC_STATE_SYNC_START;

                for (int i = 0; i < MAX_USB_GRIDCONNECT_LEN; i++)
                    (*buffer)[i] = _gc_rx_buffer[i];

#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] decode_byte: FRAME COMPLETE len=%u\n", (unsigned int)_gc_index);
    Serial.printf("[GC] decode_byte: raw: %.64s\n", (const char *)_gc_rx_buffer);
#endif
#endif
                return true;
            } else {
                if (!_is_valid_hex_char(next_byte)) {
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.println("[GC] decode_byte: FIND_DATA invalid hex, reset to SYNC_START");
#endif
#endif
                    _gc_state = USB_GC_STATE_SYNC_START;
                    break;
                }
                /* Bound check: leave room for ';' and the NUL terminator.
                 * Without this, a long run of hex bytes (garbage input or a
                 * split stream) would overflow _gc_rx_buffer and corrupt
                 * memory. */
                if (_gc_index >= (MAX_USB_GRIDCONNECT_LEN - 2)) {
                    _gc_state = USB_GC_STATE_SYNC_START;
                    _gc_index = 0;
                    break;
                }
                _gc_rx_buffer[_gc_index++] = next_byte;
            }
            break;

        default:
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.println("[GC] decode_byte: default case, reset to SYNC_START");
#endif
#endif
            _gc_state = USB_GC_STATE_SYNC_START;
            break;
    }
    return false;
}

/* ---- CAN reassembly helpers (mirrors can_rx_message_handler) ---- */

static bool _append_bytes(uint8_t *body, uint16_t *body_len, uint16_t body_max,
                          const uint8_t *data, uint16_t data_len) {
    if (data_len == 0)
        return true;
    if ((uint32_t)*body_len + data_len > body_max)
        return false;
    memcpy(body + *body_len, data, data_len);
    *body_len = (uint16_t)(*body_len + data_len);
    return true;
}

/* Fill msg from reassembled CAN fields.  Node IDs are left 0 here; the
 * gateway resolves source/dest Node IDs from its alias map (learned from
 * AMD frames and Thread bridging) after decode. */
static bool _finish_can_msg(openlcb_msg_t *msg, uint16_t mti,
                            uint16_t source_alias, uint16_t dest_alias,
                            const uint8_t *payload, uint16_t payload_len) {
    if (payload_len > LEN_MESSAGE_BYTES_SNIP)
        return false;
    msg->mti = mti;
    msg->source_alias = source_alias;
    msg->dest_alias = dest_alias;
    msg->source_id = 0;
    msg->dest_id = 0;
    msg->payload_count = payload_len;
    msg->hop_limit = 15;
    msg->state.allocated = true;
    msg->state.inprocess = false;
    msg->state.invalid = false;
    msg->state.loopback = false;
    msg->reference_count = 1;
    if (payload_len <= LEN_MESSAGE_BYTES_BASIC)
        msg->payload_type = BASIC;
    else if (payload_len <= LEN_MESSAGE_BYTES_DATAGRAM)
        msg->payload_type = DATAGRAM;
    else
        msg->payload_type = SNIP;
    if (payload_len > 0 && payload && msg->payload)
        memcpy(*msg->payload, payload, payload_len);
    return true;
}

/**
 * @brief Convert one GridConnect CAN frame into an openlcb_msg_t.
 *
 * Parses the frame exactly as the CAN RX handlers do:
 *  - Control frames (OpenLCB-msg bit clear: CID/RID/AMD/AME/AMR) are not
 *    OpenLCB messages: returns false (the gateway driver learns AMD
 *    mappings and answers AME at the raw-frame level).
 *  - Datagram frames (ONLY/FIRST/MIDDLE/FINAL): MTI_DATAGRAM, dest alias
 *    from the identifier variable field, payload reassembled from data.
 *  - Stream frames (type 7): MTI_STREAM_SEND, dest alias from the
 *    identifier variable field, payload = DID + data (one per frame).
 *  - Standard frames: MTI from the identifier; addressed MTIs carry the
 *    dest alias + framing bits in data[0..1] with payload in data[2..]
 *    (reassembled across FIRST/MIDDLE/FINAL); unaddressed MTIs carry
 *    payload only. PC Event Report with payload uses synthetic CAN MTIs.
 *
 * @return true when a complete message was assembled into @p msg.
 */
bool OpenLcbUsbGridConnect_to_openlcb_msg(const usb_gridconnect_buffer_t *buffer,
                                           openlcb_msg_t *msg) {
    if (!buffer || !msg)
        return false;

    const char *str = (const char *)*buffer;
    size_t len = strlen(str);
    if (len < 12)
        return false;
    if (str[0] != ':' || (str[1] != 'X' && str[1] != 'x'))
        return false;

    uint32_t id = 0;
    for (int i = 0; i < 8; i++) {
        if (!_is_valid_hex_char((uint8_t)str[2 + i]))
            return false;
        id = (id << 4) | _hex_val((uint8_t)str[2 + i]);
    }
    if (str[10] != 'N' && str[10] != 'n')
        return false;
    if (str[len - 1] != ';')
        return false;

    /* Parse the (<=8 byte) CAN data section. */
    size_t data_hex_len = len - 11 - 1;
    if (data_hex_len % 2 != 0)
        return false;
    uint16_t data_len = (uint16_t)(data_hex_len / 2);
    if (data_len > 8)
        return false;
    uint8_t data[8];
    for (uint16_t i = 0; i < data_len; i++) {
        char hi = str[11 + (size_t)i * 2];
        char lo = str[12 + (size_t)i * 2];
        if (!_is_valid_hex_char((uint8_t)hi) || !_is_valid_hex_char((uint8_t)lo))
            return false;
        data[i] = (uint8_t)((_hex_val((uint8_t)hi) << 4) | _hex_val((uint8_t)lo));
    }

    const uint32_t frame_type = id & 0x07000000u;
    const uint16_t source_alias = (uint16_t)(id & 0x0FFFu);

    /* Control frames are not OpenLCB messages. */
    if ((id & GC_CAN_OPENLCB_MSG) == 0) {
        _dg_assembling = false;
        _dg_body_len = 0;
        _as_assembling = false;
        _as_body_len = 0;
        return false;
    }

    /* Datagram frames: variable field is dest alias, data is payload. */
    if (frame_type == CAN_FRAME_TYPE_DATAGRAM_ONLY) {
        _dg_assembling = false;
        _dg_body_len = 0;
        return _finish_can_msg(msg, MTI_DATAGRAM, source_alias,
                               (uint16_t)((id >> 12) & 0x0FFFu), data, data_len);
    }
    if (frame_type == CAN_FRAME_TYPE_DATAGRAM_FIRST) {
        _dg_assembling = true;
        _dg_dest_alias = (uint16_t)((id >> 12) & 0x0FFFu);
        _dg_source_alias = source_alias;
        _dg_body_len = 0;
        if (!_append_bytes(_dg_body, &_dg_body_len, sizeof(_dg_body), data, data_len)) {
            _dg_assembling = false;
            return false;
        }
        return false;
    }
    if (frame_type == CAN_FRAME_TYPE_DATAGRAM_MIDDLE) {
        if (!_dg_assembling)
            return false;
        if (!_append_bytes(_dg_body, &_dg_body_len, sizeof(_dg_body), data, data_len)) {
            _dg_assembling = false;
            return false;
        }
        return false;
    }
    if (frame_type == CAN_FRAME_TYPE_DATAGRAM_FINAL) {
        if (!_dg_assembling)
            return false;
        if (!_append_bytes(_dg_body, &_dg_body_len, sizeof(_dg_body), data, data_len)) {
            _dg_assembling = false;
            return false;
        }
        _dg_assembling = false;
        return _finish_can_msg(msg, MTI_DATAGRAM, _dg_source_alias,
                               _dg_dest_alias, _dg_body, _dg_body_len);
    }
    /* Stream frames (type 7): variable field is dest alias, every frame
     * is self-contained with DID in data byte 0 and up to 7 data bytes.
     * Mirrors can_rx_message_handler.c CanRxMessageHandler_stream_frame. */
    if (frame_type == CAN_FRAME_TYPE_STREAM) {
        if (data_len == 0)
            return false;
        _dg_assembling = false;
        _dg_body_len = 0;
        _as_assembling = false;
        _as_body_len = 0;
        return _finish_can_msg(msg, MTI_STREAM_SEND, source_alias,
                               (uint16_t)((id >> 12) & 0x0FFFu), data, data_len);
    }
    if (frame_type != GC_CAN_FRAME_STANDARD) {
        _dg_assembling = false;
        _dg_body_len = 0;
        _as_assembling = false;
        _as_body_len = 0;
        return false;
    }

    /* Standard frames. */
    const uint16_t can_mti = (uint16_t)((id >> 12) & 0x0FFFu);

    /* PC Event Report with payload: synthetic CAN MTIs, payload only. */
    if (can_mti == GC_CAN_MTI_PCER_WITH_PAYLOAD_FIRST ||
        can_mti == GC_CAN_MTI_PCER_WITH_PAYLOAD_MIDDLE ||
        can_mti == GC_CAN_MTI_PCER_WITH_PAYLOAD_LAST) {
        if (can_mti == GC_CAN_MTI_PCER_WITH_PAYLOAD_FIRST) {
            _as_assembling = true;
            _as_is_pcer = true;
            _as_mti = MTI_PC_EVENT_REPORT_WITH_PAYLOAD;
            _as_dest_alias = 0;
            _as_source_alias = source_alias;
            _as_body_len = 0;
            if (!_append_bytes(_as_body, &_as_body_len, sizeof(_as_body), data, data_len)) {
                _as_assembling = false;
                return false;
            }
            return false;
        }
        if (!_as_assembling || !_as_is_pcer)
            return false;
        if (!_append_bytes(_as_body, &_as_body_len, sizeof(_as_body), data, data_len)) {
            _as_assembling = false;
            return false;
        }
        if (can_mti == GC_CAN_MTI_PCER_WITH_PAYLOAD_MIDDLE)
            return false;
        _as_assembling = false;
        return _finish_can_msg(msg, MTI_PC_EVENT_REPORT_WITH_PAYLOAD,
                               _as_source_alias, 0, _as_body, _as_body_len);
    }

    _as_assembling = false;
    _as_is_pcer = false;
    _as_body_len = 0;

    if ((can_mti & MASK_DEST_ADDRESS_PRESENT) == 0) {
        /* Unaddressed: data is payload only (possibly empty). */
        return _finish_can_msg(msg, can_mti, source_alias, 0, data, data_len);
    }

    /* Addressed: data[0..1] = dest alias with framing bits, then payload. */
    if (data_len < 2)
        return false;
    const uint8_t framing = (uint8_t)(data[0] & MASK_MULTIFRAME_BITS);
    const uint16_t dest_alias =
        (uint16_t)(((data[0] & 0x0F) << 8) | data[1]);
    const uint8_t *chunk = &data[2];
    const uint16_t chunk_len = (uint16_t)(data_len - 2);

    switch (framing) {
        case MULTIFRAME_ONLY:
            return _finish_can_msg(msg, can_mti, source_alias, dest_alias,
                                   chunk, chunk_len);
        case MULTIFRAME_FIRST:
            _as_assembling = true;
            _as_is_pcer = false;
            _as_mti = can_mti;
            _as_dest_alias = dest_alias;
            _as_source_alias = source_alias;
            _as_body_len = 0;
            if (!_append_bytes(_as_body, &_as_body_len, sizeof(_as_body), chunk, chunk_len)) {
                _as_assembling = false;
                return false;
            }
            return false;
        case MULTIFRAME_MIDDLE:
            if (!_as_assembling || _as_is_pcer)
                return false;
            if (!_append_bytes(_as_body, &_as_body_len, sizeof(_as_body), chunk, chunk_len)) {
                _as_assembling = false;
                return false;
            }
            return false;
        case MULTIFRAME_FINAL:
            if (!_as_assembling || _as_is_pcer)
                return false;
            if (!_append_bytes(_as_body, &_as_body_len, sizeof(_as_body), chunk, chunk_len)) {
                _as_assembling = false;
                return false;
            }
            _as_assembling = false;
            return _finish_can_msg(msg, _as_mti, _as_source_alias,
                                   _as_dest_alias, _as_body, _as_body_len);
        default:
            return false;
    }
}
