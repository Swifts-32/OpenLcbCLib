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

#include "thread_tx_statemachine.h"
#include "thread_packet.h"
#include "thread_utilities.h"

#include <stdint.h>
#include <string.h>

static uint8_t _tx_buffer[1300]; /* THREAD_PACKET_HEADER_LEN + THREAD_MAX_PAYLOAD_LEN */
static bool _tx_buffer_busy = false;
static const interface_thread_tx_statemachine_t *_tx_interface;

void ThreadTxStatemachine_initialize(const interface_thread_tx_statemachine_t *interface) {
    _tx_interface = interface;
    _tx_buffer_busy = false;
}

bool ThreadTxStatemachine_send_openlcb_message(openlcb_msg_t *msg) {
    if (_tx_buffer_busy)
        return false;

    if (!_tx_interface || !_tx_interface->is_thread_tx_buffer_clear())
        return false;

    _tx_buffer_busy = true;

    /* Determine if we need to fragment */
    uint16_t payload_len = msg->payload_count;
    uint16_t header_len = THREAD_PACKET_HEADER_LEN;
    uint16_t total_len = header_len + payload_len;

    if (total_len > THREAD_MAX_PAYLOAD_LEN + THREAD_PACKET_HEADER_LEN) {
        /* Need to fragment - send first fragment now, rest later */
        uint8_t flags = 0x20; /* FIRST_FRAG */
        if (payload_len > THREAD_MAX_PAYLOAD_LEN) {
            /* Will have more fragments */
        }

        /* Build header */
        thread_packet_init_header(_tx_buffer, flags, msg->mti, msg->hop_limit,
                                  msg->source_id, msg->dest_id,
                                  THREAD_MAX_PAYLOAD_LEN, thread_increment_sequence(msg->source_id));

        /* Copy first chunk of payload */
        memcpy(_tx_buffer + header_len, msg->payload, THREAD_MAX_PAYLOAD_LEN);

        /* Transmit first fragment */
        bool result = _tx_interface->transmit_thread_message(msg);

        _tx_buffer_busy = false;
        return result;
    }

    /* No fragmentation needed - single frame */
    uint8_t flags = 0;
    if (msg->dest_id == 0)
        flags |= 0x08; /* MULTICAST */
    if (msg->hop_limit < 15)
        flags |= 0x01; /* hop limit changed */

    thread_packet_init_header(_tx_buffer, flags, msg->mti, msg->hop_limit,
                              msg->source_id, msg->dest_id,
                                  payload_len, thread_increment_sequence(msg->source_id));

    memcpy(_tx_buffer + header_len, msg->payload, payload_len);

    bool result = _tx_interface->transmit_thread_message(msg);

    _tx_buffer_busy = false;
    return result;
}

bool ThreadTxStatemachine_send_link_control(uint16_t flags, const uint8_t *body, uint16_t body_len) {
    /* Build a link control frame (bit 15 clear) */
    uint8_t ctrl_buf[23];
    ctrl_buf[0] = THREAD_PACKET_VERSION;
    ctrl_buf[1] = flags & 0x7F; /* clear bit 15 */
    /* Encode length */
    uint16_t body_len_val = body_len;
    ctrl_buf[2] = (uint8_t)(body_len_val >> 8);
    ctrl_buf[3] = (uint8_t)(body_len_val & 0xFF);
    /* Source Node ID (6 bytes) - would need from config */
    /* Destination Node ID (6 bytes) - 0 for link control */
    memset(&ctrl_buf[5], 0, 6);
    /* Payload Length (2 bytes) */
    ctrl_buf[11] = (uint8_t)(body_len_val >> 8);
    ctrl_buf[12] = (uint8_t)(body_len_val & 0xFF);
    /* Sequence Number (2 bytes) */
    ctrl_buf[13] = 0;
    ctrl_buf[14] = 0;
    /* CRC-16 */
    uint16_t crc = thread_packet_compute_crc(ctrl_buf, THREAD_PACKET_HEADER_LEN - 2);
    ctrl_buf[21] = (uint8_t)(crc >> 8);
    ctrl_buf[22] = (uint8_t)(crc & 0xFF);

    /* Transmit */
    bool result = _tx_interface->transmit_thread_message((openlcb_msg_t *)ctrl_buf);

    if (result && _tx_interface->on_thread_tx) {
        _tx_interface->on_thread_tx((openlcb_msg_t *)ctrl_buf);
    }

    return result;
}