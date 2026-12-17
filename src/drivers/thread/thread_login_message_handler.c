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

#include "thread_login_message_handler.h"
#include "thread_main_statemachine.h"
#include "thread_types.h"
#include "thread_packet.h"

#include <stdint.h>
#include <string.h>

#include "../../openlcb/openlcb_buffer_store.h"
#include "../../openlcb/openlcb_defines.h"
#include "../../openlcb/openlcb_transport.h"
#include "../../openlcb/transport_registry.h"

/* Login state tracking */
static uint8_t _login_state = 0; /* 0=IDLE, 1=SENT_VERIFY_GLOBAL, 2=WAIT_VERIFIED */
static node_id_t _local_node_id = 0;
static uint16_t _local_rloc16 = 0;

void ThreadLoginMessageHandler_initialize(const interface_thread_login_message_handler_t *interface) {
    _login_state = 0;
    _local_node_id = 0;
    _local_rloc16 = 0;
}

void ThreadLogin_set_local_node_id(node_id_t node_id) {
    _local_node_id = node_id;
}

void ThreadLogin_send_verify_node_id_global(void) {
    /* Allocate a BASIC buffer for the Verify Node ID Global message */
    openlcb_msg_t *msg = OpenLcbBufferStore_allocate_buffer(BASIC);
    if (!msg)
        return;

    /* Build the OpenLCB message */
    msg->mti = MTI_VERIFY_NODE_ID_GLOBAL;
    msg->source_id = _local_node_id;       /* Local node ID (set via ThreadLogin_set_local_node_id) */
    msg->source_alias = 0;
    msg->dest_id = 0;            /* Global/ multicast */
    msg->dest_alias = 0;
    msg->payload_count = 0;
    msg->payload_type = BASIC;
    msg->hop_limit = THREAD_DEFAULT_HOP_LIMIT;
    msg->source_transport = TRANSPORT_THREAD;
    msg->dest_transport = TRANSPORT_THREAD;
    msg->sequence = 0;

    /* Send via the Thread transport */
    if (!TransportRegistry_send(TRANSPORT_THREAD, msg)) {
        OpenLcbBufferStore_free_buffer(msg);
    }

    /* Mark state */
    _login_state = 1; /* SENT_VERIFY_GLOBAL */
}

void ThreadLogin_handle_verified_node_id(node_id_t node_id, uint16_t rloc16) {
    /* Process a Verified Node ID reply */
    _local_node_id = node_id;
    _local_rloc16 = rloc16;

    /* Transition login state */
    _login_state = 2; /* WAIT_VERIFIED */

    /* Notify the Thread main state machine so gateway drivers can emit
     * AMD + Initialization Complete frames to JMRI. */
    ThreadMainStatemachine_set_local_node_info(node_id, rloc16);

    /* After collecting replies for all local nodes, call on_login_complete */
}

uint8_t ThreadLogin_get_state(void) {
    return _login_state;
}