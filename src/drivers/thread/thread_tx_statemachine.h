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

/** @file thread_tx_statemachine.h
 *  @brief Thread transmit state machine - converts openlcb_msg_t to Thread packets.
 *
 *  The TX state machine takes OpenLCB messages from the FIFO, determines if
 *  fragmentation is needed, encodes the Thread 23-byte header, and calls the
 *  user's transmit callback to send the packet over the Thread network.
 */

#ifndef __DRIVERS_THREAD_THREAD_TX_STATEMACHINE__
#define __DRIVERS_THREAD_THREAD_TX_STATEMACHINE__

#include <stdbool.h>
#include <stdint.h>

#include "openlcb_types.h"

/** @brief Dependency-injection interface for the Thread transmit state machine.
 *
 *  Provides the hardware transmit callback and buffer availability check.
 *  No fragmentation is needed at the Thread layer in the same way as CAN,
 *  since Thread has a larger MTU, but multi-frame assembly is still supported.
 */
typedef struct {

    /** @brief REQUIRED. Transmit a complete Thread packet.
     *  @param msg Pointer to the message to send. Caller retains ownership.
     *  @return true on success, false if the Thread hardware buffer is busy.
     */
    bool (*transmit_thread_message)(openlcb_msg_t *msg);

    /** @brief REQUIRED. Check if the Thread TX buffer can accept another message.
     *  @return true if the Thread transmit buffer is available, false otherwise.
     */
    bool (*is_thread_tx_buffer_clear)(void);

    /** @brief OPTIONAL. Called after a message is transmitted.
     *  @param msg Transmitted Thread message (for counters/LEDs).
     */
    void (*on_thread_tx)(openlcb_msg_t *msg);

} interface_thread_tx_statemachine_t;

/** @brief Registers the dependency-injection interface for this module.
 *  @param interface Pointer to a populated
 *        @ref interface_thread_tx_statemachine_t. Must remain valid for the
 *        lifetime of the application. All REQUIRED pointers must be non-NULL.
 * @warning NOT thread-safe — call during single-threaded initialization only.
 */
extern void ThreadTxStatemachine_initialize(const interface_thread_tx_statemachine_t *interface);

/** @brief Converts an OpenLCB message to Thread wire format and transmits it.
 *  @details Builds the 23-byte Thread header followed by the message payload.
 *  Handles fragmentation if the payload exceeds THREAD_MAX_PAYLOAD_LEN.
 *  Calls the user's transmit_thread_message() callback with the complete packet.
 *  @param msg Pointer to the message to send. The caller retains ownership
 *           of the buffer (this function does not free it).
 *  @return true on success, false if TX buffer is busy or transmit fails.
 */
extern bool ThreadTxStatemachine_send_openlcb_message(openlcb_msg_t *msg);

/** @brief Sends raw bytes with a Thread OpenLCB preamble (link control).
 *  @details Used by ThreadLinkControl to send link-level messages (status,
 *  drop link). The flags field has bit 15 clear (not an OpenLCB message).
 *  @param flags 16-bit flags (bit 15 = 0 for link control).
 * @param body Pointer to the link control body bytes.
 * @param body_len Number of body bytes.
 * @return true on success, false if transmit fails.
 */
extern bool ThreadTxStatemachine_send_link_control(uint16_t flags, const uint8_t *body, uint16_t body_len);

/** @brief Continue sending any pending fragments of a fragmented message.
 *  @details Call this from the main loop to drive fragmented sends to completion.
 *  Should be called whenever the TX buffer becomes available (e.g. after
 *  transmit_thread_message returns true or the Thread driver signals TX complete).
 *  @return true if fragments are still pending, false if idle or no fragmentation in progress.
 */
extern bool ThreadTxStatemachine_run_fragments(void);

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#endif /* __DRIVERS_THREAD_THREAD_TX_STATEMACHINE__ */