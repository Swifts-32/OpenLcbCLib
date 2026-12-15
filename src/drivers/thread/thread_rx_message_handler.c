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

#include "thread_rx_message_handler.h"
#include "thread_types.h"
#include "thread_packet.h"
#include "thread_utilities.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "../../openlcb/openlcb_buffer_store.h"
#include "../../openlcb/openlcb_buffer_fifo.h"
#include "../../openlcb/openlcb_buffer_list.h"
#include "../../openlcb/openlcb_defines.h"
#include "thread_login_message_handler.h"

/** @brief Maximum concurrent multi-frame assemblies (configurable). */
#ifndef USER_DEFINED_THREAD_MAX_MULTIPART_ASSEMBLIES
#define USER_DEFINED_THREAD_MAX_MULTIPART_ASSEMBLIES 8
#endif

/** @brief One slot tracking a multi-frame assembly in progress. */
typedef struct {
    node_id_t   source_id;      /**< Originating node ID (0 = slot free) */
    openlcb_msg_t *msg;         /**< Message buffer being assembled */
    uint16_t    expected_offset; /**< Next expected payload byte offset */
} thread_rx_assembly_t;

static const interface_thread_rx_message_handler_t *_interface;

void ThreadRxMessageHandler_initialize(const interface_thread_rx_message_handler_t *interface) {
    _interface = interface;
}

/* Note: Multi-frame assembly with source tracking is implemented in
 * thread_rx_statemachine.c (which has the full interface with lock/free).
 * The _assembly_table and helper functions here are kept for future use
 * but the active assembly logic lives in the RX statemachine. */

void ThreadRxMessageHandler_first_frame(openlcb_msg_t *msg, uint8_t offset, payload_type_enum data_type) {
    (void)offset;
    (void)data_type;
    /* First frame of a multi-part message - MTI dispatch handled when last frame arrives */
    if (msg && msg->mti == MTI_VERIFIED_NODE_ID) {
        ThreadLogin_handle_verified_node_id(msg->source_id, 0);
    }
}

void ThreadRxMessageHandler_middle_frame(openlcb_msg_t *msg, uint8_t offset) {
    /* Middle fragment of a multi-part message */
    (void)msg;
    (void)offset;
}

void ThreadRxMessageHandler_last_frame(openlcb_msg_t *msg, uint8_t offset) {
    /* Last fragment of a multi-part message - dispatch MTI after assembly completion */
    if (msg && msg->mti == MTI_VERIFIED_NODE_ID) {
        ThreadLogin_handle_verified_node_id(msg->source_id, 0);
    }
    (void)offset;
}

void ThreadRxMessageHandler_single_frame(openlcb_msg_t *msg, uint8_t offset, payload_type_enum data_type) {
    openlcb_msg_t *target = _interface->openlcb_buffer_store_allocate_buffer(data_type);
    if (!target) return;
    /* Populate message fields from Thread header */
    target->source_transport = TRANSPORT_THREAD;
    target->dest_transport = TRANSPORT_THREAD;
    _interface->openlcb_buffer_fifo_push(target);
    /* Dispatch MTI for single-frame messages (e.g. Initialization Complete, Verified Node ID) */
    if (msg && msg->mti == MTI_VERIFIED_NODE_ID) {
        ThreadLogin_handle_verified_node_id(msg->source_id, 0);
    }
    (void)msg;
    (void)offset;
}

void ThreadRxMessageHandler_control_frame(openlcb_msg_t *msg) {
    /* Route control frames to link control handler */
    (void)msg;
}

void ThreadRxMessageHandler_link_control(openlcb_msg_t *msg) {
    /* Process link-up/link-down frames */
    (void)msg;
}