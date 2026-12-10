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

/** @file thread_rx_statemachine.h
 *  @brief Thread receive state machine - decodes and routes incoming Thread packets.
 *
 *  The RX state machine processes incoming Thread packets from the transport
 *  layer, validates the header (version, CRC-16, hop limit), handles
 *  fragmentation assembly (FIRST/MIDDLE/LAST), and dispatches complete
 *  messages to the receive message handler for buffer allocation and FIFO push.
 */

#ifndef __DRIVERS_THREAD_THREAD_RX_STATEMACHINE__
#define __DRIVERS_THREAD_THREAD_RX_STATEMACHINE__

#include <stdbool.h>
#include <stdint.h>

#include "openlcb_types.h"

/** @brief Dependency-injection interface for the Thread receive state machine.
 *
 *  All REQUIRED pointers must be non-NULL.  Provides callbacks for buffer
 *  allocation, FIFO push, link control handling, and shared resource locking.
 *
 *  Frame dispatch rules:
 *  - Control frames (bit 15 clear)    → handle_link_control()
 *  - OpenLCB messages (bit 15 set):
 *    - Single frame                    → ThreadRxMessageHandler_single_frame()
 *    - First fragment                  → ThreadRxMessageHandler_first_frame()
 *    - Middle fragment                 → ThreadRxMessageHandler_middle_frame()
 *    - Last fragment                   → ThreadRxMessageHandler_last_frame()
 */
typedef struct {

    /** @brief REQUIRED. Allocate a message buffer from the OpenLCB store.
     *  Typical: OpenLcbBufferStore_allocate_buffer. */
    openlcb_msg_t *(*allocate_buffer)(payload_type_enum payload_type);

    /** @brief REQUIRED. Free a message buffer back to the OpenLCB store.
     *  Typical: OpenLcbBufferStore_free_buffer. */
    void (*free_buffer)(openlcb_msg_t *msg);

    /** @brief REQUIRED. Push a completed message into the OpenLCB FIFO.
     *  Typical: OpenLcbBufferFifo_push. */
    openlcb_msg_t *(*push_to_fifo)(openlcb_msg_t *msg);

    /** @brief REQUIRED. Handle an incoming link control message.
     *  Typical: ThreadLinkControl_handle. */
    void (*handle_link_control)(uint8_t flags, uint8_t *data, uint16_t len);

    /** @brief REQUIRED. Disable interrupts / acquire mutex. */
    void (*lock_shared_resources)(void);

    /** @brief REQUIRED. Re-enable interrupts / release mutex. */
    void (*unlock_shared_resources)(void);

    /** @brief OPTIONAL. Called when raw bytes arrive, before processing. May be NULL. */
    void (*on_rx)(uint8_t *data, uint16_t len);

} interface_thread_rx_statemachine_t;

/** @brief Registers the dependency-injection interface for this module.
 *  @param interface Pointer to a populated
 *        @ref interface_thread_rx_statemachine_t. Must remain valid for the
 *        lifetime of the application. All REQUIRED pointers must be non-NULL.
 * @warning NOT thread-safe — call during single-threaded initialization only.
 */
extern void ThreadRxStatemachine_initialize(const interface_thread_rx_statemachine_t *interface);

/** @brief Feeds incoming Thread data into the receive state machine.
 *  @details Called from the user's Thread driver receive callback or thread.
 *  Accumulates bytes, parses the 23-byte header, validates CRC-16,
 *  and dispatches to the appropriate message handler.
 *  May be called with any number of bytes (partial messages are buffered
 *  internally).
 *  @param data  Pointer to received bytes.
 *  @param len   Number of bytes received.
 * @warning May be called from an interrupt context or a dedicated receive
 *          thread.  Uses lock_shared_resources/unlock_shared_resources
 *          around buffer allocation and FIFO push.
 */
extern void ThreadRxStatemachine_incoming_data(uint8_t *data, uint16_t len);

/** @brief Resets the receive state machine, clearing the accumulation buffer
 *  and freeing any in-progress multi-part assemblies.
 *  @warning NOT thread-safe — call only when no data is arriving.
 */
extern void ThreadRxStatemachine_reset(void);

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#endif /* __DRIVERS_THREAD_THREAD_RX_STATEMACHINE__ */