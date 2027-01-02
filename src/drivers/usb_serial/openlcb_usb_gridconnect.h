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
 * @file openlcb_usb_gridconnect.h
 * @brief Bidirectional conversion between OpenLCB messages and GridConnect ASCII
 *        frames for USB-Serial gateway transport.
 *
 * @details Encodes an @ref openlcb_msg_t into the GridConnect wire format
 *          (:X<8-hex-ID>N<hex-data>;) and provides a streaming byte-at-a-time
 *          parser for the reverse direction.  No dynamic memory allocation —
 *          all buffers are statically allocated at compile time.
 *
 * @author Jim Kueneman
 * @date 2026
 */

#ifndef __OPENLCB_USB_GRIDCONNECT__
#define __OPENLCB_USB_GRIDCONNECT__

#include <stdbool.h>
#include <stdint.h>

#include "openlcb_types.h"

/* --- GridConnect buffer sizing ------------------------------------------
 *
 * OpenLcbUsbGridConnect_encode() fragments ONE OpenLCB message into CAN
 * frames and accumulates their ":XXXXXXXXN..;" text in a single buffer, so
 * the buffer must hold the largest message the stack can emit:
 *
 *   - STREAM_SEND: DID + (LEN_MESSAGE_BYTES_STREAM - 1) data bytes at
 *     7 data bytes per CAN frame -> 1 + ceil((LEN_MESSAGE_BYTES_STREAM-1)/7)
 *     frames.  With the previous fixed 1024-byte buffer this silently
 *     dropped any stream chunk above 253 payload bytes (1024-byte stream
 *     chunks need 148 frames / 4132 chars), stalling config-mem streaming.
 *   - Addressed standard frames (worst case a full SNIP reply,
 *     LEN_SNIP_STRUCTURE bytes): 6 payload bytes per frame.
 *
 * A full 8-byte CAN frame encodes to 28 chars (":XXXXXXXXN" + 16 hex +
 * ";"); no message's final frame is longer.  Deriving the size from the
 * message limits keeps it correct when USER_DEFINED_STREAM_BUFFER_LEN or
 * the SNIP structure grows. */
#define _USB_GC_FRAMES_STREAM                                                   \
    (1 + (((LEN_MESSAGE_BYTES_STREAM) - 1 + 6) / 7))
#define _USB_GC_FRAMES_STANDARD ((LEN_SNIP_STRUCTURE + 5) / 6)
#define _USB_GC_FRAMES_MAX                                                      \
    ((_USB_GC_FRAMES_STREAM > _USB_GC_FRAMES_STANDARD) ? _USB_GC_FRAMES_STREAM  \
                                                       : _USB_GC_FRAMES_STANDARD)

/** @brief Maximum GridConnect buffer length including null terminator.
 *  Sized for the largest single message the stack can emit (see the sizing
 *  derivation above): a full stream chunk plus margin, and never smaller
 *  than a full SNIP reply in addressed standard frames. */
#define MAX_USB_GRIDCONNECT_LEN (_USB_GC_FRAMES_MAX * 28 + 16)

/** @brief GridConnect start delimiter. */
#define USB_GC_START ':'

/** @brief GridConnect extended frame indicator. */
#define USB_GC_EXTENDED 'X'

/** @brief GridConnect normal priority flag. */
#define USB_GC_NORMAL 'N'

/** @brief GridConnect end delimiter. */
#define USB_GC_END ';'

/** @brief Parser state: waiting for start of frame. */
#define USB_GC_STATE_SYNC_START 0

/** @brief Parser state: collecting 8-char hex identifier. */
#define USB_GC_STATE_SYNC_FIND_HEADER 2

/** @brief Parser state: collecting data bytes until ';'. */
#define USB_GC_STATE_SYNC_FIND_DATA 4

/** @brief Type definition for GridConnect message buffer. */
typedef uint8_t usb_gridconnect_buffer_t[MAX_USB_GRIDCONNECT_LEN];

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Encode an openlcb_msg_t into a GridConnect ASCII frame.
 *
 * Wire format:  :X<8-hex-ID>N<hex-data>;
 *
 * Wire format is OpenLCB-over-CAN (mirrors the CAN drivers), NOT the
 * Thread/TCP message body.  Per CAN frame:
 *   Identifier (8 hex chars, 29-bit extended):
 *     Bit 28:    1 (RESERVED_TOP_BIT)
 *     Bit 27:    1 (OpenLCB message indicator)
 *     Bits 26-24: frame type (001 standard, 010 datagram-only,
 *                 011/100/101 datagram first/middle/final)
 *     Bits 23-12: MTI (standard) or destination alias (datagram)
 *     Bits 11-0:  Source Alias
 *   Data section:
 *     - Datagram frames: payload only (<=8 bytes/frame).
 *     - Addressed standard: [dest_alias | framing bits][dest_alias lo]
 *       [payload chunk <=6]; MTI/source/dest Node IDs are not in the data.
 *     - Unaddressed standard: payload only (<=8 bytes).
 *
 * @param msg     Source OpenLCB message (const).
 * @param buffer  Destination GridConnect buffer (>= MAX_USB_GRIDCONNECT_LEN).
 * @return Length of encoded frame including null terminator, or 0 on error
 *         (e.g. frame too large for buffer).
 */
uint16_t OpenLcbUsbGridConnect_encode(const openlcb_msg_t *msg,
                                      usb_gridconnect_buffer_t *buffer);

/**
 * @brief Feed one byte into the streaming GridConnect parser.
 *
 * @details Uses static state — single context, not thread-safe.
 *          Malformed input resets the parser automatically.
 *
 * @param next_byte  Next byte from the incoming Serial stream.
 * @param buffer     Destination buffer for the completed frame.
 * @return true when a complete, valid GridConnect frame is ready in buffer.
 */
bool OpenLcbUsbGridConnect_decode_byte(uint8_t next_byte,
                                       usb_gridconnect_buffer_t *buffer);

/**
 * @brief Convert a complete GridConnect frame into an openlcb_msg_t.
 *
 * @details The caller must provide a pre-allocated openlcb_msg_t with its
 *          payload pointer already pointing to a valid buffer of sufficient
 *          size (typically obtained from OpenLcbBufferStore_allocate_buffer).
 *
 * @param buffer  Completed GridConnect string (null-terminated).
 * @param msg     Destination OpenLCB message to fill in.
 * @return true on success, false on format error.
 */
bool OpenLcbUsbGridConnect_to_openlcb_msg(const usb_gridconnect_buffer_t *buffer,
                                          openlcb_msg_t *msg);

/**
 * @brief Encode a raw GridConnect frame with a given CAN ID and data bytes.
 * Used for AMD (Alias Map Definition) and other control frames.
 *
 * Wire format:  :X<8-hex-ID>N<hex-data>;\n
 *
 * @param can_id    32-bit CAN identifier (extended).\n
 * @param data      Raw data bytes (will be hex-encoded).\n
 * @param data_len  Number of data bytes.\n
 * @param buffer    Destination GridConnect buffer.\n
 * @return Length of encoded frame including null terminator, or 0 on error.\n
 */
uint16_t OpenLcbUsbGridConnect_encode_raw(uint32_t can_id,
                                          const uint8_t *data,
                                          uint16_t data_len,
                                          usb_gridconnect_buffer_t *buffer);

#ifdef __cplusplus
}
#endif

#endif /* __OPENLCB_USB_GRIDCONNECT__ */
