/** \copyright
 * Copyright (c) 2026, Jim Kueneman
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *  - Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 *
 *  - Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 * @file thread_rx_statemachine.c
 * @brief Implementation of the Thread receive state machine.
 *
 * @details Processes incoming Thread packets from the transport layer,
 * validates the header (version, CRC-16, hop limit), handles
 * fragmentation assembly (FIRST/MIDDLE/LAST), and dispatches complete
 * messages to the receive message handler for buffer allocation and FIFO push.
 *
 * @author Jim Kueneman
 * @date 12 Oct 2026
 */

#include "thread_rx_statemachine.h"
#include "thread_packet.h"
#include "thread_utilities.h"
#include "thread_rx_message_handler.h"
#include "thread_login_message_handler.h"

#include <stdint.h>
#include <string.h>

#include "../../openlcb/openlcb_defines.h"
#include "../../openlcb/openlcb_config.h"
#include "../../openlcb/openlcb_node.h"
#include "../usb_serial/usb_serial_gateway_driver.h"

#ifdef OPENLCB_COMPILE_THREAD

// =========================================================================
// Configuration constants (compile-time static allocation)
// =========================================================================

/** @brief Maximum number of concurrent multi-part message assemblies.
 *
 * Defaults to 8 if not defined in openlcb_user_config.h.
 */
#ifndef USER_DEFINED_THREAD_MAX_MULTIPART_ASSEMBLIES
#define USER_DEFINED_THREAD_MAX_MULTIPART_ASSEMBLIES 8
#endif

/** @brief RX accumulation buffer size (Thread MTU + header overhead). */
#define USER_DEFINED_THREAD_RX_ACCUMULATION_BUFFER_LEN 1500

// =========================================================================
// Module state
// =========================================================================

/** @brief Saved pointer to the dependency-injected receive state machine interface. */
static const interface_thread_rx_statemachine_t *_interface;

/** @brief Accumulation buffer for incoming raw bytes. */
static uint8_t _rx_buffer[USER_DEFINED_THREAD_RX_ACCUMULATION_BUFFER_LEN];
static uint16_t _rx_count;

/** @brief Multi-part assembly table, indexed by source Node ID. */
typedef struct {
    node_id_t originating_node_id;
    openlcb_msg_t *openlcb_msg;
    uint32_t timestamp;  /**< 100ms tick when assembly started, for timeout */
} thread_multipart_entry_t;

static thread_multipart_entry_t _multipart_table[USER_DEFINED_THREAD_MAX_MULTIPART_ASSEMBLIES];

/** @brief Timeout for multi-part assembly in 100ms ticks (5 seconds = 50 ticks). */
#define THREAD_MULTIPART_TIMEOUT_TICKS 50

// =========================================================================
// Internal helpers
// =========================================================================

/**
 * @brief Finds or allocates a multi-part slot for the given originating Node ID.
 *
 * @param node_id   Originating Node ID from the Thread header.
 * @param is_first  true if this is the first fragment (allocates a new slot).
 *
 * @return Pointer to the slot, or NULL if table is full / not found.
 */
static thread_multipart_entry_t *_find_multipart_slot(node_id_t node_id, bool is_first) {
    if (is_first) {
        for (uint8_t i = 0; i < USER_DEFINED_THREAD_MAX_MULTIPART_ASSEMBLIES; i++) {
            if (_multipart_table[i].originating_node_id == 0) {
                _multipart_table[i].originating_node_id = node_id;
                _multipart_table[i].timestamp = OpenLcbConfig_get_global_100ms_tick();
                return &_multipart_table[i];
            }
        }
        return NULL; // Table full
    }

    // Find existing slot for this source
    for (uint8_t i = 0; i < USER_DEFINED_THREAD_MAX_MULTIPART_ASSEMBLIES; i++) {
        if (_multipart_table[i].originating_node_id == node_id) {
            return &_multipart_table[i];
        }
    }
    return NULL; // Not found
}

/**
 * @brief Frees a multi-part slot and its associated message buffer.
 */
static void _free_multipart_slot(thread_multipart_entry_t *slot) {
    if (slot->openlcb_msg) {
        _interface->lock_shared_resources();
        _interface->free_buffer(slot->openlcb_msg);
        _interface->unlock_shared_resources();
        slot->openlcb_msg = NULL;
    }
    slot->originating_node_id = 0;
}

/**
 * @brief Selects the smallest payload type that can hold the given byte count.
 */
static payload_type_enum _select_payload_type(uint16_t byte_count) {
    if (byte_count <= LEN_MESSAGE_BYTES_BASIC)
        return BASIC;
    if (byte_count <= LEN_MESSAGE_BYTES_DATAGRAM)
        return DATAGRAM;
    if (byte_count <= LEN_MESSAGE_BYTES_SNIP)
        return SNIP;
    return STREAM;
}

/**
 * @brief Populates an openlcb_msg_t from a decoded Thread packet body and pushes to FIFO.
 * @param body       Pointer to the message body (after 23-byte Thread header).
 * @param body_len   Length of the body in bytes.
 * @param mti        Message Type Indicator from header.
 * @param src_id     Source Node ID from header.
 * @param dst_id     Destination Node ID from header (0 = multicast).
 * @param hop_limit  Hop limit from header.
 * @param flags      Thread flags byte.
 */
static void _forward_complete_message(const uint8_t *body, uint16_t body_len,
                                      uint16_t mti, node_id_t src_id, node_id_t dst_id,
                                      uint8_t hop_limit, uint8_t flags) {
    (void)flags;
    /* Thread packets carry MTI, source/dest Node IDs in the header; the
     * payload is raw OpenLCB payload only.  Do not re-parse MTI/ids from
     * the body, and do not require a minimum body — data-less frames
     * (e.g. Verify Node ID Global) are valid. */
    payload_type_enum ptype;
    if (body_len <= LEN_MESSAGE_BYTES_BASIC)
        ptype = BASIC;
    else if (body_len <= LEN_MESSAGE_BYTES_DATAGRAM)
        ptype = DATAGRAM;
    else if (body_len <= LEN_MESSAGE_BYTES_SNIP)
        ptype = SNIP;
    else
        ptype = STREAM;

    _interface->lock_shared_resources();
    openlcb_msg_t *msg = _interface->allocate_buffer(ptype);
    _interface->unlock_shared_resources();

    if (!msg)
        return;

    msg->mti = mti;
    msg->source_id = src_id;
    msg->dest_id = dst_id;
    msg->source_alias = 0;
    msg->dest_alias = 0;
    msg->payload_count = 0;
    msg->hop_limit = hop_limit;
    msg->source_transport = TRANSPORT_THREAD;
    msg->dest_transport = TRANSPORT_THREAD;

    if (body_len > 0 && msg->payload) {
        uint16_t max_payload;
        switch (ptype) {
            case BASIC:    max_payload = LEN_MESSAGE_BYTES_BASIC;    break;
            case DATAGRAM: max_payload = LEN_MESSAGE_BYTES_DATAGRAM; break;
            case SNIP:     max_payload = LEN_MESSAGE_BYTES_SNIP;     break;
            default:       max_payload = LEN_MESSAGE_BYTES_STREAM;   break;
        }
        if (body_len > max_payload)
            body_len = max_payload;
        memcpy(msg->payload, body, body_len);
        msg->payload_count = body_len;
    }

    _interface->lock_shared_resources();
    _interface->push_to_fifo(msg);
    _interface->unlock_shared_resources();

    /* Bridge Thread messages to USB-Serial for JMRI visibility */
    UsbSerialGatewayDriver_bridge_from_thread(msg);

    /* Dispatch Verified Node ID replies to the login state machine, but
     * ONLY for our own nodes.  Verify Node ID Global is a broadcast, so
     * every peer also answers; treating a peer's reply as "our" identity
     * made ThreadMainStatemachine_set_local_node_info() overwrite the
     * local node's alias entry (set_local_node_alias) with the peer's
     * Node ID, so all nodes ended up announcing alias 0x001. */
    if (mti == MTI_VERIFIED_NODE_ID) {
        openlcb_node_t *local = OpenLcbNode_get_first(0);
        while (local) {
            if (local->id == src_id) {
                ThreadLogin_handle_verified_node_id(src_id, 0);
                break;
            }
            local = OpenLcbNode_get_next(0);
        }
    }
}

/**
 * @brief Processes one complete Thread packet from the accumulation buffer.
 * @param packet_start  Pointer to the start of the 23-byte header in _rx_buffer.
 * @param total_len     Total bytes consumed (header + payload).
 */
static void _process_thread_packet(const uint8_t *packet_start, uint16_t total_len) {
    // Decode the Thread header
    uint8_t header[THREAD_PACKET_HEADER_LEN];
    uint16_t header_len;
    uint8_t payload[THREAD_MAX_PAYLOAD_LEN];
    uint16_t payload_len;
    node_id_t src_id = 0, dst_id = 0;
    uint16_t mti;
    uint8_t flags;
    uint16_t sequence;

    if (!thread_packet_decode(packet_start, total_len,
                              header, &header_len,
                              payload, &payload_len,
                              &src_id, &dst_id,
                              &mti, &flags, &sequence)) {
        // Decode failed - invalid packet
        return;
    }

    // Extract hop limit from Thread header (byte 4)
    uint8_t hop_limit = header[4];

    // Check for duplicate sequence (after CRC passes)
    if (thread_is_duplicate_sequence(src_id, sequence)) {
        return; // Duplicate, silently drop
    }

    // Decrement hop limit
    if (hop_limit == 0) {
        return; // TTL expired
    }
    hop_limit--;

    // Determine if this is a control frame or OpenLCB message.
    // Control frames: RELIABLE bit (bit 7 / 0x80) clear.
    // OpenLCB messages: RELIABLE bit set.
    bool is_control_frame = (flags & THREAD_FLAG_RELIABLE) == 0;

    if (is_control_frame) {
        // Link control frame - route to link control handler
        if (_interface->handle_link_control) {
            _interface->handle_link_control(flags, payload, payload_len);
        }
    } else {
        // OpenLCB message - check fragmentation flags
        bool is_first = (flags & THREAD_FLAG_FIRST_FRAG) != 0;
        bool is_last = (flags & THREAD_FLAG_LAST_FRAG) != 0;
        bool is_fragmented = (flags & THREAD_FLAG_FRAGMENTED) != 0;

        if (!is_fragmented) {
            // Single frame message
            _forward_complete_message(payload, payload_len, mti, src_id, dst_id, hop_limit, flags);
        } else if (is_first && is_last) {
            // Single fragment marked as both first and last (edge case)
            ThreadRxMessageHandler_single_frame(NULL, 0, _select_payload_type(payload_len));
            _forward_complete_message(payload, payload_len, mti, src_id, dst_id, hop_limit, flags);
        } else if (is_first) {
            // First fragment of multi-part message
            thread_multipart_entry_t *slot = _find_multipart_slot(src_id, true);
            if (!slot)
                return; // No slot available

            // Allocate buffer for assembly (use SNIP for small, STREAM for large)
            payload_type_enum assembly_type = (payload_len <= LEN_MESSAGE_BYTES_SNIP) ? SNIP : STREAM;
            _interface->lock_shared_resources();
            slot->openlcb_msg = _interface->allocate_buffer(assembly_type);
            _interface->unlock_shared_resources();

            if (!slot->openlcb_msg) {
                _free_multipart_slot(slot);
                return;
            }

            // Store header info in message
            slot->openlcb_msg->mti = mti;
            slot->openlcb_msg->source_id = src_id;
            slot->openlcb_msg->dest_id = dst_id;
            slot->openlcb_msg->hop_limit = hop_limit;
            slot->openlcb_msg->source_transport = TRANSPORT_THREAD;
            slot->openlcb_msg->dest_transport = TRANSPORT_THREAD;
            slot->openlcb_msg->state.inprocess = true;
            slot->openlcb_msg->payload_count = 0;

            // Copy first fragment payload
            if (payload_len > 0 && slot->openlcb_msg->payload) {
                uint16_t max_p = LEN_MESSAGE_BYTES_SNIP;
                if (payload_len > max_p) payload_len = max_p;
                memcpy(slot->openlcb_msg->payload, payload, payload_len);
                slot->openlcb_msg->payload_count = payload_len;
            }

            // Call handler for first frame
            ThreadRxMessageHandler_first_frame(slot->openlcb_msg, 0, SNIP);
        } else {
            // Middle or last fragment
            thread_multipart_entry_t *slot = _find_multipart_slot(src_id, false);
            if (!slot || !slot->openlcb_msg)
                return; // No matching assembly in progress

            // Append payload
            if (payload_len > 0 && slot->openlcb_msg->payload) {
                uint16_t max_p;
                switch (slot->openlcb_msg->payload_type) {
                    case SNIP:     max_p = LEN_MESSAGE_BYTES_SNIP;     break;
                    case STREAM:   max_p = LEN_MESSAGE_BYTES_STREAM;   break;
                    default:       max_p = LEN_MESSAGE_BYTES_SNIP;     break;
                }
                uint16_t remaining = (max_p > slot->openlcb_msg->payload_count) ?
                    (max_p - slot->openlcb_msg->payload_count) : 0;
                uint16_t copy_len = (payload_len < remaining) ? payload_len : remaining;

                if (copy_len > 0) {
                    memcpy(&((uint8_t *)slot->openlcb_msg->payload)[slot->openlcb_msg->payload_count],
                           payload, copy_len);
                    slot->openlcb_msg->payload_count += copy_len;
                }
            }

            if (is_last) {
                // Complete the assembly
                slot->openlcb_msg->state.inprocess = false;
                ThreadRxMessageHandler_last_frame(slot->openlcb_msg, 0);

                _interface->lock_shared_resources();
                _interface->push_to_fifo(slot->openlcb_msg);
                _interface->unlock_shared_resources();

                _free_multipart_slot(slot);
            } else {
                // Middle fragment
                ThreadRxMessageHandler_middle_frame(slot->openlcb_msg, 0);
            }
        }
    }
}

// =========================================================================
// Public API
// =========================================================================

void ThreadRxStatemachine_initialize(const interface_thread_rx_statemachine_t *interface) {
    _interface = interface;
    _rx_count = 0;
    memset(_multipart_table, 0, sizeof(_multipart_table));
    for (uint8_t i = 0; i < USER_DEFINED_THREAD_MAX_MULTIPART_ASSEMBLIES; i++) {
        _multipart_table[i].timestamp = 0;
    }
}

void ThreadRxStatemachine_incoming_data(uint8_t *data, uint16_t len) {
    if (!_interface)
        return;

    // Purge timed-out multi-part assemblies (prevents slot exhaustion
    // when middle/last fragments are lost)
    {
        uint8_t now = OpenLcbConfig_get_global_100ms_tick();
        for (uint8_t i = 0; i < USER_DEFINED_THREAD_MAX_MULTIPART_ASSEMBLIES; i++) {
            if (_multipart_table[i].originating_node_id != 0 &&
                _multipart_table[i].openlcb_msg != NULL) {
                uint8_t elapsed = (uint8_t)(now - _multipart_table[i].timestamp);
                if (elapsed >= THREAD_MULTIPART_TIMEOUT_TICKS) {
                    _free_multipart_slot(&_multipart_table[i]);
                }
            }
        }
    }

    // Optional receive notification
    if (_interface->on_rx)
        _interface->on_rx(data, len);

    // Accumulate bytes
    for (uint16_t i = 0; i < len; i++) {
        if (_rx_count >= USER_DEFINED_THREAD_RX_ACCUMULATION_BUFFER_LEN) {
            // Buffer overflow - discard remaining bytes in this call,
            // reset count, and let the next call start fresh.
            // The RX driver should have already drained its socket.
            _rx_count = 0;
            return;  // Don't process partial/corrupted frame
        }
        _rx_buffer[_rx_count++] = data[i];
    }

    // Process complete packets
    while (_rx_count >= THREAD_PACKET_HEADER_LEN) {
        // Check if we have the full packet (header + payload + CRC)
        // Payload length is in bytes 17-18 of header (big-endian)
        uint16_t payload_len = ((uint16_t)_rx_buffer[17] << 8) | _rx_buffer[18];
        /* The transmitter appends a 2-byte CRC-16 after the payload
         * (thread_packet_compute_crc over header+payload).  Without the +2
         * the CRC check in thread_packet_decode() compares against payload
         * bytes and every Thread packet is dropped. */
        uint16_t total_msg_len = THREAD_PACKET_HEADER_LEN + payload_len + 2;

        if (_rx_count < total_msg_len) {
            // Not enough bytes yet
            return;
        }

        // Process the complete packet
        _process_thread_packet(_rx_buffer, total_msg_len);

        // Remove processed bytes from buffer
        uint16_t remaining = _rx_count - total_msg_len;
        if (remaining > 0) {
            memmove(_rx_buffer, &_rx_buffer[total_msg_len], remaining);
        }
        _rx_count = remaining;
    }
}

void ThreadRxStatemachine_reset(void) {
    _rx_count = 0;

    for (uint8_t i = 0; i < USER_DEFINED_THREAD_MAX_MULTIPART_ASSEMBLIES; i++) {
        if (_multipart_table[i].openlcb_msg) {
            _interface->lock_shared_resources();
            _interface->free_buffer(_multipart_table[i].openlcb_msg);
            _interface->unlock_shared_resources();
        }
        _free_multipart_slot(&_multipart_table[i]);
    }
}

#endif /* OPENLCB_COMPILE_THREAD */
