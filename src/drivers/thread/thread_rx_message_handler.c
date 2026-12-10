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

static openlcb_msg_t *_inprogress[8];
static uint8_t _inprogress_count = 0;
static const interface_thread_rx_message_handler_t *_interface;

void ThreadRxMessageHandler_initialize(const interface_thread_rx_message_handler_t *interface) {
    _interface = interface;
    memset(_inprogress, 0, sizeof(_inprogress));
    _inprogress_count = 0;
}

void ThreadRxMessageHandler_first_frame(openlcb_msg_t *msg, uint8_t offset, payload_type_enum data_type) {
    openlcb_msg_t *target = _interface->openlcb_buffer_store_allocate_buffer(data_type);
    if (!target) return;
    target->state.inprocess = true;
    target->timer.assembly_ticks = _interface->get_current_tick();
    if (_inprogress_count < 8) {
        _inprogress[_inprogress_count++] = target;
    }
    /* Simplified: just track one in-progress message per source */
}

void ThreadRxMessageHandler_middle_frame(openlcb_msg_t *msg, uint8_t offset) {
    /* Find and append to in-progress message */
    for (uint8_t i = 0; i < _inprogress_count; i++) {
        if (_inprogress[i]) {
            /* Append payload - simplified */
            return;
        }
    }
}

void ThreadRxMessageHandler_last_frame(openlcb_msg_t *msg, uint8_t offset) {
    /* Find in-progress message, complete assembly, push to FIFO */
    for (uint8_t i = 0; i < _inprogress_count; i++) {
        if (_inprogress[i]) {
            _inprogress[i]->state.inprocess = false;
            _interface->openlcb_buffer_fifo_push(_inprogress[i]);
            _inprogress[i] = NULL;
            _inprogress_count--;
            return;
        }
    }
}

void ThreadRxMessageHandler_single_frame(openlcb_msg_t *msg, uint8_t offset, payload_type_enum data_type) {
    openlcb_msg_t *target = _interface->openlcb_buffer_store_allocate_buffer(data_type);
    if (!target) return;
    /* Populate message fields from Thread header - simplified */
    target->source_transport = TRANSPORT_THREAD;
    target->dest_transport = TRANSPORT_THREAD;
    _interface->openlcb_buffer_fifo_push(target);
}

void ThreadRxMessageHandler_control_frame(openlcb_msg_t *msg) {
    /* Route control frames to link control handler */
    (void)msg;
}

void ThreadRxMessageHandler_link_control(openlcb_msg_t *msg) {
    /* Process link-up/link-down frames */
    (void)msg;
}