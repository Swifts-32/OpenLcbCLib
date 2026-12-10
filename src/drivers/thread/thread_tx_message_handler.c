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

#include "thread_tx_message_handler.h"
#include "thread_packet.h"

#include <stdint.h>
#include <string.h>

static const interface_thread_tx_message_handler_t *_tx_interface;

bool ThreadTxMessageHandler_initialize(const interface_thread_tx_message_handler_t *interface) {
    _tx_interface = interface;
    return true;
}

bool ThreadTxMessageHandler_addressed_msg_frame(openlcb_msg_t *msg, uint8_t *packet, uint16_t *pkt_len, uint16_t *frag_offset) {
    uint16_t remaining = msg->payload_count - *frag_offset;
    uint16_t chunk = (remaining > 1200) ? 1200 : remaining;
    uint8_t flags = (*frag_offset == 0 && remaining > 1200) ? 0x20 : 0;
    if (remaining > 1200) flags |= 0x40;
    if (remaining <= 1200 && *frag_offset > 0) flags |= 0x10;
    if (remaining <= 1200 && *frag_offset == 0) flags = 0;

    thread_packet_init_header(packet, flags, msg->mti, msg->hop_limit,
                              msg->source_id, msg->dest_id, chunk, thread_get_default_hop_limit());
    thread_packet_encode(packet, packet, THREAD_PACKET_HEADER_LEN,
                         (const uint8_t *)msg->payload + *frag_offset, chunk);

    *pkt_len = THREAD_PACKET_HEADER_LEN + chunk;
    *frag_offset += chunk;

    bool result = _tx_interface->transmit_thread_packet(packet, *pkt_len);
    if (result && _tx_interface->on_transmit) _tx_interface->on_transmit(msg);
    return result;
}

bool ThreadTxMessageHandler_unaddressed_msg_frame(openlcb_msg_t *msg, uint8_t *packet, uint16_t *pkt_len, uint16_t *frag_offset) {
    uint16_t chunk = (msg->payload_count - *frag_offset > 1200) ? 1200 : (msg->payload_count - *frag_offset);
    uint8_t flags = (*frag_offset == 0 && msg->payload_count > 1200) ? 0x20 : 0;
    if (msg->payload_count > 1200) flags |= 0x40;
    if (msg->payload_count <= 1200 && *frag_offset > 0) flags |= 0x10;
    if (msg->payload_count <= 1200 && *frag_offset == 0) flags = 0;

    thread_packet_init_header(packet, flags, msg->mti, msg->hop_limit,
                              msg->source_id, 0, chunk, thread_get_default_hop_limit());
    thread_packet_encode(packet, packet, THREAD_PACKET_HEADER_LEN,
                         (const uint8_t *)msg->payload + *frag_offset, chunk);

    *pkt_len = THREAD_PACKET_HEADER_LEN + chunk;
    *frag_offset += chunk;

    bool result = _tx_interface->transmit_thread_packet(packet, *pkt_len);
    if (result && _tx_interface->on_transmit) _tx_interface->on_transmit(msg);
    return result;
}

bool ThreadTxMessageHandler_datagram_frame(openlcb_msg_t *msg, uint8_t *packet, uint16_t *pkt_len, uint16_t *frag_offset) {
    uint16_t remaining = msg->payload_count - *frag_offset;
    uint16_t chunk = (remaining > 1200) ? 1200 : remaining;
    uint8_t flags = (*frag_offset == 0 && remaining > 1200) ? 0x01 : 0;
    if (remaining > 1200) flags |= 0x02;
    if (remaining <= 1200 && *frag_offset > 0) flags |= 0x04;
    if (remaining <= 1200 && *frag_offset == 0) flags = 0x01;

    thread_packet_init_header(packet, flags, msg->mti, msg->hop_limit,
                              msg->source_id, msg->dest_id, chunk, thread_get_default_hop_limit());
    thread_packet_encode(packet, packet, THREAD_PACKET_HEADER_LEN,
                         (const uint8_t *)msg->payload + *frag_offset, chunk);

    *pkt_len = THREAD_PACKET_HEADER_LEN + chunk;
    *frag_offset += chunk;

    bool result = _tx_interface->transmit_thread_packet(packet, *pkt_len);
    if (result && _tx_interface->on_transmit) _tx_interface->on_transmit(msg);
    return result;
}

bool ThreadTxMessageHandler_stream_frame(openlcb_msg_t *msg, uint8_t *packet, uint16_t *pkt_len, uint16_t *frag_offset) {
    (void)msg;
    return _tx_interface->transmit_thread_packet(packet, *pkt_len);
}

bool ThreadTxMessageHandler_thread_frame(openlcb_msg_t *msg, uint8_t *packet, uint16_t *pkt_len, uint16_t *frag_offset) {
    (void)msg;
    return _tx_interface->transmit_thread_packet(packet, *pkt_len);
}