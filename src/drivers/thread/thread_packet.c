/* \copyright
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

/** @file thread_packet.c
 *  @brief Thread OpenLCB packet encode/decode and CRC-16 implementation.
 */

#include "thread_packet.h"
#include "thread_types.h"

#include <stdint.h>
#include <string.h>

uint16_t thread_packet_compute_crc(const uint8_t *data, uint16_t len) {
    uint16_t crc = 0xFFFF;
    uint16_t i, j;

    for (i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (j = 0; j < 8; j++) {
            if (crc & 0x8000)
                crc = (crc << 1) ^ 0x8005;
            else
                crc = crc << 1;
        }
    }
    return crc;
}

bool thread_packet_verify_crc(const uint8_t *buf, uint16_t buf_len) {
    if (buf_len < THREAD_PACKET_HEADER_LEN + 2)
        return false;

    uint16_t computed = thread_packet_compute_crc(buf, buf_len - 2);
    uint16_t received = ((uint16_t)buf[buf_len - 2] << 8) | (uint16_t)buf[buf_len - 1];

    return computed == received;
}

void thread_packet_init_header(uint8_t *header,
                               uint8_t flags,
                               uint16_t mti,
                               uint8_t hop_limit,
                               node_id_t src_id,
                               node_id_t dst_id,
                               uint16_t payload_len,
                               uint16_t sequence) {
    header[0] = THREAD_PACKET_VERSION;
    header[1] = flags;
    header[2] = (uint8_t)(mti >> 8);
    header[3] = (uint8_t)(mti & 0xFF);
    header[4] = hop_limit;
    header[5] = (uint8_t)(src_id >> 40);
    header[6] = (uint8_t)((src_id >> 32) & 0xFF);
    header[7] = (uint8_t)((src_id >> 24) & 0xFF);
    header[8] = (uint8_t)((src_id >> 16) & 0xFF);
    header[9] = (uint8_t)((src_id >> 8) & 0xFF);
    header[10] = (uint8_t)(src_id & 0xFF);
    header[11] = (uint8_t)(dst_id >> 40);
    header[12] = (uint8_t)((dst_id >> 32) & 0xFF);
    header[13] = (uint8_t)((dst_id >> 24) & 0xFF);
    header[14] = (uint8_t)((dst_id >> 16) & 0xFF);
    header[15] = (uint8_t)((dst_id >> 8) & 0xFF);
    header[16] = (uint8_t)(dst_id & 0xFF);
    header[17] = (uint8_t)(payload_len >> 8);
    header[18] = (uint8_t)(payload_len & 0xFF);
    header[19] = (uint8_t)(sequence >> 8);
    header[20] = (uint8_t)(sequence & 0xFF);

    uint16_t crc = thread_packet_compute_crc(header, THREAD_PACKET_HEADER_LEN - 2);
    header[21] = (uint8_t)(crc >> 8);
    header[22] = (uint8_t)(crc & 0xFF);
}

uint16_t thread_packet_encode(uint8_t *buf, const uint8_t *header, uint16_t header_len,
                              const uint8_t *payload, uint16_t payload_len) {
    uint16_t total_len = header_len + payload_len;

    if (buf && header && header_len >= THREAD_PACKET_HEADER_LEN) {
        memcpy(buf, header, header_len);
        if (payload && payload_len > 0) {
            memcpy(buf + header_len, payload, payload_len);
        }
    }

    return total_len;
}

bool thread_packet_decode(const uint8_t *buf, uint16_t buf_len,
                          uint8_t *header, uint16_t *header_len,
                          uint8_t *payload, uint16_t *payload_len,
                          node_id_t *src_id, node_id_t *dst_id,
                          uint16_t *mti, uint8_t *flags,
                          uint16_t *sequence) {
    if (buf_len < THREAD_PACKET_HEADER_LEN)
        return false;

    if (header) {
        memcpy(header, buf, THREAD_PACKET_HEADER_LEN);
        if (header_len)
            *header_len = THREAD_PACKET_HEADER_LEN;
    }

    if (!thread_packet_verify_crc(buf, buf_len))
        return false;

    if (flags)
        *flags = buf[1];

    if (mti)
        *mti = ((uint16_t)buf[2] << 8) | (uint16_t)buf[3];

    if (src_id)
        *src_id = ((node_id_t)buf[5] << 40) | ((node_id_t)buf[6] << 32) |
                  ((node_id_t)buf[7] << 24) | ((node_id_t)buf[8] << 16) |
                  ((node_id_t)buf[9] << 8) | (node_id_t)buf[10];

    if (dst_id)
        *dst_id = ((node_id_t)buf[11] << 40) | ((node_id_t)buf[12] << 32) |
                  ((node_id_t)buf[13] << 24) | ((node_id_t)buf[14] << 16) |
                  ((node_id_t)buf[15] << 8) | (node_id_t)buf[16];

    if (payload_len)
        *payload_len = ((uint16_t)buf[17] << 8) | (uint16_t)buf[18];

    if (sequence)
        *sequence = ((uint16_t)buf[19] << 8) | (uint16_t)buf[20];

    if (payload && *payload_len > 0 && buf_len > THREAD_PACKET_HEADER_LEN)
        memcpy(payload, buf + THREAD_PACKET_HEADER_LEN, *payload_len);

    return true;
}
