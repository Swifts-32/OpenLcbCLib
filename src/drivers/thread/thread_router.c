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

#include "thread_router.h"
#include "thread_types.h"
#include "thread_packet.h"
#include "thread_utilities.h"

#include <stdint.h>
#include <string.h>

/* Simple per-source sequence tracking for duplicate detection */
#define THREAD_MAX_SEQ_SOURCES 8

typedef struct {
    node_id_t src_id;
    uint16_t last_seq;
} thread_seq_entry_t;

static thread_seq_entry_t _seq_table[THREAD_MAX_SEQ_SOURCES];
static uint8_t _seq_count = 0;

/** @brief Increment and return the sequence number for a source Node ID. */
uint16_t ThreadRouter_increment_sequence(node_id_t src_id) {
    /* Find existing entry */
    for (uint8_t i = 0; i < _seq_count; i++) {
        if (_seq_table[i].src_id == src_id) {
            _seq_table[i].last_seq++;
            if (_seq_table[i].last_seq >= 256)
                _seq_table[i].last_seq = 0;
            return _seq_table[i].last_seq;
        }
    }

    /* Add new entry */
    if (_seq_count < THREAD_MAX_SEQ_SOURCES) {
        _seq_table[_seq_count].src_id = src_id;
        _seq_table[_seq_count].last_seq = 1;
        _seq_count++;
        return 1;
    }

    return 0;
}

/** @brief Check if a sequence number is a duplicate for a given source. */
bool ThreadRouter_is_duplicate_sequence(node_id_t src_id, uint16_t seq) {
    for (uint8_t i = 0; i < _seq_count; i++) {
        if (_seq_table[i].src_id == src_id) {
            if (_seq_table[i].last_seq == seq)
                return true;
        }
    }
    return false;
}

/** @brief Route a received OpenLCB message for local delivery on Thread. */
bool ThreadRouter_route_local_delivery(openlcb_msg_t *msg) {
    /* Check if this message is for a local node */
    /* If source_id matches our node or dest_id matches our node, deliver locally */

    /* Check for multicast (dest_id == 0 or multicast address) */
    if (msg->dest_id == 0) {
        /* Multicast message - deliver to all local nodes */
        /* TODO: Actually deliver to the protocol layer */
        return true;
    }

    /* Check if destination is our node ID */
    /* In a real implementation, we'd compare against the configured node ID */
    /* For now, just return false (not for us) */
    (void)msg;
    return false;
}

/** @brief Route a message from another transport for Thread delivery. */
bool ThreadRouter_route_from_transport(openlcb_msg_t *msg,
                                       transport_type_enum source_transport) {
    /* Adjust the message for Thread transmission */
    /* - Ensure hop_limit is set appropriately */
    /* - Adjust sequence number */
    /* - Set source_transport field */

    if (msg->hop_limit == 0)
        msg->hop_limit = THREAD_DEFAULT_HOP_LIMIT;

    /* Increment sequence for this source */
    msg->sequence = ThreadRouter_increment_sequence(msg->source_id);

    /* Set source transport */
    msg->source_transport = source_transport;
    msg->dest_transport = TRANSPORT_THREAD;

    /* Return success - message is now ready for Thread TX */
    return true;
}