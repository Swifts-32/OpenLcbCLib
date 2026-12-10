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

#ifndef __DRIVERS_THREAD_THREAD_RX_MESSAGE_HANDLER__
#define __DRIVERS_THREAD_THREAD_RX_MESSAGE_HANDLER__

#include <stdbool.h>
#include <stdint.h>

#include "openlcb_types.h"

typedef struct {
    openlcb_msg_t *(*openlcb_buffer_store_allocate_buffer)(payload_type_enum payload_type);
    openlcb_msg_t *(*openlcb_buffer_list_find)(uint16_t source_alias, uint16_t dest_alias, uint16_t mti);
    void (*openlcb_buffer_list_release)(openlcb_msg_t *msg);
    openlcb_msg_t *(*openlcb_buffer_fifo_push)(openlcb_msg_t *msg);
    uint8_t (*get_current_tick)(void);
    void (*on_thread_rx)(openlcb_msg_t *msg);
} interface_thread_rx_message_handler_t;

extern void ThreadRxMessageHandler_initialize(const interface_thread_rx_message_handler_t *interface);
extern void ThreadRxMessageHandler_first_frame(openlcb_msg_t *msg, uint8_t offset, payload_type_enum data_type);
extern void ThreadRxMessageHandler_middle_frame(openlcb_msg_t *msg, uint8_t offset);
extern void ThreadRxMessageHandler_last_frame(openlcb_msg_t *msg, uint8_t offset);
extern void ThreadRxMessageHandler_single_frame(openlcb_msg_t *msg, uint8_t offset, payload_type_enum data_type);
extern void ThreadRxMessageHandler_control_frame(openlcb_msg_t *msg);
extern void ThreadRxMessageHandler_link_control(openlcb_msg_t *msg);

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#endif /* __DRIVERS_THREAD_THREAD_RX_MESSAGE_HANDLER__ */