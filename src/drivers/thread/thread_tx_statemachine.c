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

static const interface_thread_tx_statemachine_t *_tx_interface;

void ThreadTxStatemachine_initialize(const interface_thread_tx_statemachine_t *interface) {
    _tx_interface = interface;
}

bool ThreadTxStatemachine_send_openlcb_message(openlcb_msg_t *msg) {
    if (!msg)
        return false;

    if (!_tx_interface || !_tx_interface->is_thread_tx_buffer_clear())
        return false;

    /* Reject payloads that exceed the Thread maximum payload size.
     * The buffer pool limits messages to LEN_MESSAGE_BYTES_WORKER
     * (256 bytes) which is below THREAD_MAX_PAYLOAD_LEN (1200 bytes),
     * so this is mainly a safety guard. */
    uint16_t header_len = THREAD_PACKET_HEADER_LEN;
    uint16_t total_len = header_len + msg->payload_count;

    if (total_len > THREAD_MAX_PAYLOAD_LEN + THREAD_PACKET_HEADER_LEN) {
        return false;
    }

    /* Assign a sequence number for duplicate detection on receive.
     * The driver builds the complete Thread packet including header,
     * payload, sequence number, and CRC. The statemachine only manages
     * transmit buffer availability and sequence assignment. */
    msg->sequence = thread_increment_sequence(msg->source_id);

    bool result = _tx_interface->transmit_thread_message(msg);

    return result;
}

/** @brief Run fragment continuation (placeholder for future multi-fragment support).
 *
 * Currently no-op since the buffer pool limits payloads to
 * LEN_MESSAGE_BYTES_WORKER (256 bytes), which fits in one Thread packet.
 * When larger buffers are supported, this will drive remaining fragment sends.
 *
 * @return false (no fragments pending)
 */
bool ThreadTxStatemachine_run_fragments(void) {
    return false;
}

bool ThreadTxStatemachine_send_link_control(uint16_t flags, const uint8_t *body, uint16_t body_len) {
    /* Build a link control frame (bit 15 clear) */
    uint8_t ctrl_buf[THREAD_PACKET_HEADER_LEN];
    ctrl_buf[0] = THREAD_PACKET_VERSION;
    ctrl_buf[1] = (uint8_t)(flags & 0x7F); /* clear bit 15 */
    /* Encode length */
    uint16_t body_len_val = body_len;
    ctrl_buf[2] = (uint8_t)(body_len_val >> 8);
    ctrl_buf[3] = (uint8_t)(body_len_val & 0xFF);
    /* Source Node ID (6 bytes) - zero for link control */
    memset(&ctrl_buf[5], 0, 6);
    /* Payload Length (2 bytes) */
    ctrl_buf[11] = (uint8_t)(body_len_val >> 8);
    ctrl_buf[12] = (uint8_t)(body_len_val & 0xFF);
    /* Sequence Number (2 bytes) */
    ctrl_buf[13] = 0;
    ctrl_buf[14] = 0;
    /* Remaining header bytes (15-20) - zero */
    memset(&ctrl_buf[15], 0, 6);
    /* CRC-16 */
    uint16_t crc = thread_packet_compute_crc(ctrl_buf, THREAD_PACKET_HEADER_LEN - 2);
    ctrl_buf[21] = (uint8_t)(crc >> 8);
    ctrl_buf[22] = (uint8_t)(crc & 0xFF);

    /* Transmit raw control frame bytes via the TX callback.
     * The transmit_thread_message callback expects an openlcb_msg_t*,
     * but link control frames are raw bytes. Create a minimal wrapper
     * message so the callback interface is respected. */
    openlcb_msg_t ctrl_msg;
    memset(&ctrl_msg, 0, sizeof(ctrl_msg));
    ctrl_msg.payload = (openlcb_payload_t *)ctrl_buf;
    ctrl_msg.payload_count = body_len;
    ctrl_msg.source_transport = TRANSPORT_THREAD;
    ctrl_msg.dest_transport = TRANSPORT_THREAD;

    bool result = _tx_interface->transmit_thread_message(&ctrl_msg);

    if (result && _tx_interface->on_thread_tx) {
        _tx_interface->on_thread_tx(&ctrl_msg);
    }

    return result;
}