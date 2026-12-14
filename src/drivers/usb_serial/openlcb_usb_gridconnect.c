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

/* ---- Multi-frame CAN assembly state (for GridConnect decoder) ---- */
/* Accumulates body bytes across FIRST/MIDDLE/FINAL GridConnect frames. */
static bool _mf_assembling = false;
static uint8_t _mf_body[280];                 /* Max body: 2 MTI + 6 dest + 6 src + 256 payload = 270 */
static uint16_t _mf_body_len = 0;
static uint16_t _mf_mti = 0;
static uint16_t _mf_source_alias = 0;
static bool _mf_has_dest = false;
static node_id_t _mf_source_id = {0};
static node_id_t _mf_dest_id = {0};
static uint8_t _mf_hop_limit = 15;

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

/* Build the complete OpenLCB-over-CAN body into a flat buffer.
 * Body layout: [MTI_hi, MTI_lo, [dest_id[6] if addressed], source_id[6], payload[...]]
 * Returns body length, or 0 if too large for the supplied buffer. */
static uint16_t _build_body(const openlcb_msg_t *msg, uint8_t *body,
                            uint16_t body_max) {
    if (!msg || !body)
        return 0;

    uint16_t payload_len = msg->payload_count;
    if (payload_len > 0 && !msg->payload)
        payload_len = 0;

    bool has_dest = (msg->mti & MASK_DEST_ADDRESS_PRESENT) != 0;

    uint16_t body_len = (uint16_t)(2 + (has_dest ? 6 : 0) + 6 + payload_len);
    if (body_len > body_max)
        return 0;

    uint16_t pos = 0;
    body[pos++] = (uint8_t)((msg->mti >> 8) & 0xFF);
    body[pos++] = (uint8_t)(msg->mti & 0xFF);

    if (has_dest) {
        for (int i = 5; i >= 0; i--)
            body[pos++] = (uint8_t)(msg->dest_id >> (i * 8));
    }

    for (int i = 5; i >= 0; i--)
        body[pos++] = (uint8_t)(msg->source_id >> (i * 8));

    if (payload_len > 0 && msg->payload) {
        for (uint16_t i = 0; i < payload_len; i++)
            body[pos++] = (*msg->payload)[i];
    }

    return body_len;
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
    return (uint16_t)(frame_len);
}

uint16_t OpenLcbUsbGridConnect_encode(const openlcb_msg_t *msg,
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] encode: entry MTI=0x%04X src_alias=0x%03X\n",
                  (unsigned int)msg->mti, msg->source_alias);
#endif
#endif
                                      usb_gridconnect_buffer_t *buffer) {
    if (!msg || !buffer)
        return 0;

    /* Build the complete message body */
    static uint8_t body[280];
    uint16_t body_len = _build_body(msg, body, sizeof(body));
    if (body_len == 0)
        return 0;
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] encode: entry MTI=0x%04X src_alias=0x%03X body_len=%u\n",
                  (unsigned int)msg->mti, msg->source_alias, (unsigned int)body_len);
#endif
#endif

    /* Determine number of CAN frames needed (max 8 data bytes per frame) */
    uint16_t num_frames = (body_len + 7) / 8;
    if (num_frames == 0)
        num_frames = 1;
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] encode: body_len=%u num_frames=%u can_id_base=0x%08X\n",
                  (unsigned int)body_len, (unsigned int)num_frames, can_id_base);
#endif
#endif

    /* Base CAN ID: OpenLCB message + standard frame type + MTI + alias */
    uint32_t can_id_base = GC_CAN_OPENLCB_MSG |
                           GC_CAN_FRAME_STANDARD |
                           ((uint32_t)(msg->mti & 0x0FFF) << 12) |
                           ((uint32_t)(msg->source_alias & 0x0FFF));

    uint16_t total_pos = 0;

    for (uint16_t frame = 0; frame < num_frames; frame++) {
        uint32_t can_id;
        uint8_t data[8];
        uint16_t dlen;
        uint16_t offset = frame * 8;

        if (num_frames == 1) {
            /* Single frame: standard OpenLCB message, no multi-frame indicator */
            can_id = can_id_base;
            dlen = body_len;
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] encode: SINGLE frame can_id=0x%08X dlen=%u\n", (unsigned int)can_id, (unsigned int)dlen);
#endif
#endif
            memcpy(data, body, dlen);
        } else if (frame == 0) {
            /* First frame of multi-frame sequence */
            can_id = (can_id_base & ~GC_CAN_FRAME_STANDARD) |
                     CAN_FRAME_TYPE_DATAGRAM_FIRST;
            dlen = 8;
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] encode: FIRST frame can_id=0x%08X dlen=%u\n", (unsigned int)can_id, (unsigned int)dlen);
#endif
#endif
            data[0] = (uint8_t)(body[0] | MULTIFRAME_FIRST);
            if (dlen > 1)
                memcpy(&data[1], &body[1], dlen - 1);
        } else if (frame == num_frames - 1) {
            /* Final frame of multi-frame sequence */
            can_id = (can_id_base & ~GC_CAN_FRAME_STANDARD) |
                     CAN_FRAME_TYPE_DATAGRAM_FINAL;
            uint16_t remaining = body_len - offset;
            dlen = remaining;
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] encode: FINAL frame can_id=0x%08X dlen=%u\n", (unsigned int)can_id, (unsigned int)dlen);
#endif
#endif
            data[0] = (uint8_t)(body[offset] | MULTIFRAME_FINAL);
            if (dlen > 1)
                memcpy(&data[1], &body[offset + 1], dlen - 1);
        } else {
            /* Middle frame of multi-frame sequence */
            can_id = (can_id_base & ~GC_CAN_FRAME_STANDARD) |
                     CAN_FRAME_TYPE_DATAGRAM_MIDDLE;
            dlen = 8;
            data[0] = (uint8_t)(body[offset] | MULTIFRAME_MIDDLE);
            memcpy(&data[1], &body[offset + 1], dlen - 1);
        }

        uint16_t written = _encode_one_gc_frame(can_id, data, dlen,
                                                buffer, total_pos);
        if (written == 0)
            return 0; /* buffer overflow */
        total_pos += written;
    }

    (*buffer)[total_pos] = '\0';
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] encode: SUCCESS total_len=%u\n", (unsigned int)total_pos);
#endif
#endif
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

/* Forward declaration: defined at end of file */
static bool _mf_try_complete(openlcb_msg_t *msg);

bool OpenLcbUsbGridConnect_to_openlcb_msg(const usb_gridconnect_buffer_t *buffer,
                                          openlcb_msg_t *msg) {
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] to_openlcb_msg: entry raw=%.64s\n", (const char *)*buffer);
#endif
#endif
    if (!buffer || !msg)
        return false;

    const char *str = (const char *)*buffer;
    size_t len = strlen(str);


#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] to_openlcb_msg: REJECT short frame len=%zu raw=%.64s\n",
                  len, (const char *)*buffer);
#endif
#endif
    if (len < 27)
        return false;
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] to_openlcb_msg: REJECT invalid start delimiter, raw=%.64s\n",
                  (const char *)*buffer);
#endif
#endif
    if (str[0] != ':' || (str[1] != 'X' && str[1] != 'x'))
        return false;

    uint32_t id = 0;
    for (int i = 0; i < 8; i++) {
        if (!_is_valid_hex_char((uint8_t)str[2 + i]))
            return false;
        id = (id << 4) | _hex_val((uint8_t)str[2 + i]);
    }

#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] to_openlcb_msg: REJECT invalid 'N' at offset 10, raw=%.64s\n",
                  (const char *)*buffer);
#endif
#endif
    if (str[10] != 'N' && str[10] != 'n')
        return false;

    /* Extract frame type from CAN ID bits 26-24 */
    uint32_t frame_type = id & 0x07000000u;

    /* Control frames (bit 27 clear): AMD, AME, AMR, CID, RID, etc.
     * These are not OpenLCB messages and are not decoded here. */
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] to_openlcb_msg: control frame (bit27 clear) frame_type=0x%06X, returning false\n",
                  (unsigned int)frame_type);
#endif
#endif
    if ((id & GC_CAN_OPENLCB_MSG) == 0) {
        /* Not a multi-frame OpenLCB message — reset any stale assembly state */
        _mf_assembling = false;
        _mf_body_len = 0;
        /* Handle Alias Mapping Enquiry (AME) - recognize but don't decode */
        if (frame_type == 0x00702000u) {
            /* AME data: 2 bytes = alias being queried (at data offset 11) */
            (void)0; /* Gateway driver handles AME responses externally */
        }
        return false;
    }

    /* Must be a standard OpenLCB message frame type (bits 26-24 == 001) */
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] to_openlcb_msg: FIRST frame mti=0x%04X alias=0x%03X\n",
                  (unsigned int)_mf_mti, _mf_source_alias);
#endif
#endif
    if (frame_type == CAN_FRAME_TYPE_DATAGRAM_FIRST) {
        /* Start multi-frame assembly */
        _mf_assembling = true;
        _mf_body_len = 0;
        _mf_mti = (uint16_t)((id >> 12) & 0x0FFF);
        _mf_source_alias = (uint16_t)(id & 0x0FFF);
        _mf_has_dest = ((_mf_mti & MASK_DEST_ADDRESS_PRESENT) != 0);
        _mf_source_id = 0;
        _mf_dest_id = 0;
        _mf_hop_limit = 15;

        /* Parse first frame body: data[0] has MULTIFRAME_FIRST in bits 5-4 */
        size_t mf_pos = 11;
        if (mf_pos + 4 > len)
            return false;
        /* Byte 0: mask off multi-frame bits (5-4), keep data bits */
        uint8_t b0 = (uint8_t)((_hex_val((uint8_t)str[mf_pos]) << 4) |
                               _hex_val((uint8_t)str[mf_pos + 1]));
        _mf_body[_mf_body_len++] = (uint8_t)(b0 & 0xCF);
        mf_pos += 2;
        /* Byte 1: second byte of MTI */
        if (mf_pos + 2 > len)
            return false;
        _mf_body[_mf_body_len++] =
            (uint8_t)((_hex_val((uint8_t)str[mf_pos]) << 4) |
                      _hex_val((uint8_t)str[mf_pos + 1]));
        mf_pos += 2;

        /* Read remaining 6 bytes of first frame data */
        for (uint16_t i = 0; i < 6; i++) {
            if (mf_pos + 2 > len)
                break;
            _mf_body[_mf_body_len++] =
                (uint8_t)((_hex_val((uint8_t)str[mf_pos]) << 4) |
                          _hex_val((uint8_t)str[mf_pos + 1]));
            mf_pos += 2;
        }

        return false; /* not complete yet */
    } else if (frame_type == CAN_FRAME_TYPE_DATAGRAM_MIDDLE) {
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] to_openlcb_msg: MIDDLE frame mti=0x%04X alias=0x%03X\n",
                  (unsigned int)_mf_mti, _mf_source_alias);
#endif
#endif
        /* Continue multi-frame assembly */
        if (!_mf_assembling)
            return false;

        size_t mf_pos = 11;
        if (mf_pos + 2 > len)
            return false;
        uint8_t b0 = (uint8_t)((_hex_val((uint8_t)str[mf_pos]) << 4) |
                               _hex_val((uint8_t)str[mf_pos + 1]));
        _mf_body[_mf_body_len++] = (uint8_t)(b0 & 0xCF);
        mf_pos += 2;

        /* Read remaining 7 bytes */
        for (uint16_t i = 0; i < 7; i++) {
            if (mf_pos + 2 > len)
                break;
            _mf_body[_mf_body_len++] =
                (uint8_t)((_hex_val((uint8_t)str[mf_pos]) << 4) |
                          _hex_val((uint8_t)str[mf_pos + 1]));
            mf_pos += 2;
        }

        return false; /* not complete yet */
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] to_openlcb_msg: FINAL frame mti=0x%04X alias=0x%03X\n",
                  (unsigned int)_mf_mti, _mf_source_alias);
#endif
#endif
    } else if (frame_type == CAN_FRAME_TYPE_DATAGRAM_FINAL) {
        /* Final frame of multi-frame assembly */
        if (!_mf_assembling)
            return false;

        size_t mf_pos = 11;
        if (mf_pos + 2 > len)
            return false;
        uint8_t b0 = (uint8_t)((_hex_val((uint8_t)str[mf_pos]) << 4) |
                               _hex_val((uint8_t)str[mf_pos + 1]));
        _mf_body[_mf_body_len++] = (uint8_t)(b0 & 0xCF);
        mf_pos += 2;

        /* Read remaining bytes until ';' */
        while (mf_pos + 2 <= len && str[mf_pos] != ';' && str[mf_pos + 1] != ';') {
            _mf_body[_mf_body_len++] =
                (uint8_t)((_hex_val((uint8_t)str[mf_pos]) << 4) |
                          _hex_val((uint8_t)str[mf_pos + 1]));
            mf_pos += 2;
        }

        /* Try to complete the assembly */
        return _mf_try_complete(msg);
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] to_openlcb_msg: unknown frame_type=0x%06X, rejecting\n",
                  (unsigned int)frame_type);
#endif
#endif
    } else if (frame_type != GC_CAN_FRAME_STANDARD) {
        /* Unknown frame type - reject */
        _mf_assembling = false;
        _mf_body_len = 0;
        return false;
    }

#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] to_openlcb_msg: single-frame MTI=0x%04X src_alias=0x%03X\n",
                  (unsigned int)msg->mti, msg->source_alias);
#endif
#endif
    /* A standard (single-frame) OpenLCB message — not part of multi-frame assembly */
    _mf_assembling = false;
    _mf_body_len = 0;

    msg->source_alias = (uint16_t)(id & 0x0FFF);
    msg->dest_alias = 0;

    /* Parse data section starting at position 11 (after :XNNNNNNNNN) */
    size_t pos = 11;

    /* Full MTI (4 hex chars = 2 bytes, big-endian) */
    if (pos + 4 > len)
        return false;
    uint16_t full_mti = 0;
    for (int i = 0; i < 4; i++) {
        if (!_is_valid_hex_char((uint8_t)str[pos + i]))
            return false;
        full_mti = (uint16_t)((full_mti << 4) | _hex_val((uint8_t)str[pos + i]));
    }
    pos += 4;
    msg->mti = full_mti;

    bool has_dest = (msg->mti & MASK_DEST_ADDRESS_PRESENT) != 0;

    /* Destination Node ID (6 bytes = 12 hex chars) if addressed */
    if (has_dest) {
        if (pos + 12 > len)
            return false;
        msg->dest_id = 0;
        for (int i = 0; i < 6; i++) {
            if (!_is_valid_hex_char((uint8_t)str[pos]) ||
                !_is_valid_hex_char((uint8_t)str[pos + 1]))
                return false;
            msg->dest_id =
                (msg->dest_id << 8) |
                (((uint64_t)_hex_val((uint8_t)str[pos]) << 4) |
                 _hex_val((uint8_t)str[pos + 1]));
            pos += 2;
        }
    } else {
        msg->dest_id = 0;
    }

    /* Source Node ID (6 bytes = 12 hex chars) */
    msg->source_id = 0;
    for (int i = 0; i < 6; i++) {
        if (!_is_valid_hex_char((uint8_t)str[pos]) ||
            !_is_valid_hex_char((uint8_t)str[pos + 1]))
            return false;
        msg->source_id =
            (msg->source_id << 8) |
            (((uint64_t)_hex_val((uint8_t)str[pos]) << 4) |
             _hex_val((uint8_t)str[pos + 1]));
        pos += 2;
    }

    /* Remaining hex bytes (before trailing ';') are payload */
    size_t remaining_hex = len - pos - 1;
    if (remaining_hex % 2 != 0)
        return false;
    uint16_t payload_count = (uint16_t)(remaining_hex / 2);

    for (uint16_t i = 0; i < payload_count; i++) {
        size_t hex_pos = pos + (size_t)i * 2;
        if (!_is_valid_hex_char((uint8_t)str[hex_pos]) ||
            !_is_valid_hex_char((uint8_t)str[hex_pos + 1]))
            return false;
    }
    if (str[len - 1] != ';')
        return false;

    msg->payload_count = payload_count;
    msg->state.allocated = true;
    msg->state.inprocess = false;
    msg->state.invalid = false;
    msg->state.loopback = false;
    msg->reference_count = 1;

    /* Set payload type based on decoded payload size so the buffer pool
     * can free the correct buffer type later. */
    if (payload_count <= LEN_MESSAGE_BYTES_BASIC)
        msg->payload_type = BASIC;
    else if (payload_count <= LEN_MESSAGE_BYTES_DATAGRAM)
        msg->payload_type = DATAGRAM;
    else
        msg->payload_type = SNIP;

    if (payload_count > 0 && msg->payload) {
        for (uint16_t i = 0; i < payload_count; i++) {
            size_t hex_pos = pos + (size_t)i * 2;
            (*msg->payload)[i] =
                (uint8_t)((_hex_val((uint8_t)str[hex_pos]) << 4) |
                          _hex_val((uint8_t)str[hex_pos + 1]));
        }
    }

#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] to_openlcb_msg: SUCCESS MTI=0x%04X src_alias=0x%03X src_id=0x%012llX payload_count=%u\n",
                  (unsigned int)msg->mti, msg->source_alias,
                  (unsigned long long)msg->source_id,
                  (unsigned int)msg->payload_count);
#endif
#endif
    return true;
}

/* Attempt to complete a multi-frame assembly from the accumulated body.
 * Returns true if a complete message was assembled and stored in *msg. */
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] _mf_try_complete: entry body_len=%u\n",
                  (unsigned int)_mf_body_len);
#endif
#endif
static bool _mf_try_complete(openlcb_msg_t *msg) {
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.println("[GC] _mf_try_complete: REJECT not assembling");
#endif
#endif
    if (!_mf_assembling || _mf_body_len == 0)
        return false;

    /* The body must contain at least MTI (2) + source_id (6) = 8 bytes */
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] _mf_try_complete: REJECT body_len=%u < 8\n",
                  (unsigned int)_mf_body_len);
#endif
#endif
    if (_mf_body_len < 8)
        return false;

    /* Parse MTI from first two body bytes */
    uint16_t full_mti = (uint16_t)((_mf_body[0] << 8) | _mf_body[1]);

    /* Determine if addressed based on MTI */
    bool has_dest = (full_mti & MASK_DEST_ADDRESS_PRESENT) != 0;

    /* Minimum body: MTI(2) + [dest_id(6)] + source_id(6) */
    size_t min_body = 2 + (has_dest ? 6 : 0) + 6;
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] _mf_try_complete: REJECT body too short len=%u min=%zu\n",
                  (unsigned int)_mf_body_len, min_body);
#endif
#endif
    if (_mf_body_len < min_body)
        return false;

    /* Parse the complete body */
    size_t pos = 0;
    msg->mti = full_mti;
    msg->source_alias = _mf_source_alias;
    msg->dest_alias = 0;
    msg->source_id = _mf_source_id;
    msg->dest_id = _mf_dest_id;

    pos = 2; /* skip MTI */
    if (has_dest) {
        msg->dest_id = 0;
        for (int i = 0; i < 6; i++) {
            msg->dest_id = (msg->dest_id << 8) | _mf_body[pos++];
        }
    } else {
        msg->dest_id = 0;
    }

    /* Source Node ID from body (overrides CAN ID alias) */
    msg->source_id = 0;
    for (int i = 0; i < 6; i++) {
        msg->source_id = (msg->source_id << 8) | _mf_body[pos++];
    }

    /* Remaining bytes are payload */
    uint16_t payload_count = (uint16_t)(_mf_body_len - pos);
    msg->payload_count = payload_count;
    msg->hop_limit = _mf_hop_limit;

    msg->state.allocated = true;
    msg->state.inprocess = false;
    msg->state.invalid = false;
    msg->state.loopback = false;
    msg->reference_count = 1;

    if (payload_count > 0 && msg->payload) {
        for (uint16_t i = 0; i < payload_count; i++) {
            (*msg->payload)[i] = _mf_body[pos + i];
        }
    }

    /* Reset assembly state */
    _mf_assembling = false;
    _mf_body_len = 0;

#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[GC] _mf_try_complete: SUCCESS MTI=0x%04X src_alias=0x%03X payload_count=%u\n",
                  (unsigned int)msg->mti, msg->source_alias,
                  (unsigned int)msg->payload_count);
#endif
#endif
    return true;
}
