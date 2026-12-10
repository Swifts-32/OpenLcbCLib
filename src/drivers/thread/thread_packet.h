/* \\copyright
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
 *  SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA OR PROFITS; OR BUSINESS
 *  INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 *  CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 *  ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef __DRIVERS_THREAD_THREAD_PACKET_H__
#define __DRIVERS_THREAD_THREAD_PACKET_H__

#include <stdint.h>
#include <stdbool.h>

#include "thread_types.h"

/** @brief Thread OpenLCB Packet Header Format
 *
 *  Based on OpenLCB Chapter 27, adapted for Thread mesh networking.
 *  Total header size: 23 bytes.
 *
 *  Layout (big-endian):
 *  - Byte 0:   Version (1 byte, must be 0x01)
 * - Byte 1:   Flags (1 byte, see thread_flags_t)
 * - Bytes 2-3: Message Type (2 bytes, big-endian MTI)
 * - Byte 4:   Hop Limit (1 byte, default 15 = link-local/mesh-wide)
 * - Bytes 5-10: Source Node ID (6 bytes, 48-bit)
 * - Bytes 11-16: Destination Node ID (6 bytes, 48-bit, 0 = multicast)
 * - Bytes 17-18: Payload Length (2 bytes, big-endian)
 * - Bytes 19-20: Sequence Number (2 bytes, big-endian)
 * - Bytes 21-22: CRC-16 (2 bytes, big-endian)
 */
#define THREAD_PACKET_HEADER_LEN 23

/** @brief Version byte value for Thread OpenLCB packets */
#define THREAD_PACKET_VERSION 0x01

/** @brief Initialize a Thread packet header */
void thread_packet_init_header(uint8_t *header,
                               uint8_t flags,
                               uint16_t mti,
                               uint8_t hop_limit,
                               node_id_t src_id,
                               node_id_t dst_id,
                               uint16_t payload_len,
                               uint16_t sequence);

/** @brief Encode a Thread packet into a buffer */
uint16_t thread_packet_encode(uint8_t *buf, const uint8_t *header, uint16_t header_len,
                              const uint8_t *payload, uint16_t payload_len);

/** @brief Decode a Thread packet from a buffer */
bool thread_packet_decode(const uint8_t *buf, uint16_t buf_len,
                          uint8_t *header, uint16_t *header_len,
                          uint8_t *payload, uint16_t *payload_len,
                          node_id_t *src_id, node_id_t *dst_id,
                          uint16_t *mti, uint8_t *flags,
                          uint16_t *sequence);

/** @brief Compute CRC-16 over a buffer */
uint16_t thread_packet_compute_crc(const uint8_t *data, uint16_t len);

/** @brief Verify CRC-16 on a received packet */
bool thread_packet_verify_crc(const uint8_t *buf, uint16_t buf_len);

/** @brief Set the BRIDGE flag in a message's flags field */
void thread_set_bridge_flag(openlcb_msg_t *msg);

/** @brief Clear the BRIDGE flag in a message's flags field */
void thread_clear_bridge_flag(openlcb_msg_t *msg);

/** @brief Check if BRIDGE flag is set */
bool thread_is_bridge(const openlcb_msg_t *msg);

/** @brief Set the RELIABLE flag in a message's flags field */
void thread_set_reliable_flag(openlcb_msg_t *msg);

/** @brief Check if RELIABLE flag is set */
bool thread_is_reliable_flag_set(const openlcb_msg_t *msg);

/** @brief Increment and return the sequence number for a source */
uint16_t thread_increment_sequence(node_id_t src_id);

/** @brief Check if a sequence number is a duplicate for a given source */
bool thread_is_duplicate_sequence(node_id_t src_id, uint16_t seq);

/** @brief Get the default hop limit for a message */
uint8_t thread_get_default_hop_limit(void);

#ifdef __cplusplus
extern "C" {
#endif

#endif /* __DRIVERS_THREAD_THREAD_PACKET_H__ */