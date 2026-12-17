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
 *    AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 *    IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 *    ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 *    LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 *    CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 *    SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA OR PROFITS; OR BUSINESS
 *    INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 *    CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 *    ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *    POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef __DRIVERS_THREAD_THREAD_LOGIN_MESSAGE_HANDLER__
#define __DRIVERS_THREAD_THREAD_LOGIN_MESSAGE_HANDLER__

#include <stdbool.h>
#include <stdint.h>

#include "openlcb_types.h"

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/** @brief Dependency-injection interface for the Thread login message handler.
 *
 *  Provides callbacks for sending Thread-specific login messages and handling
 *  login state changes.  Thread login uses Verify Node ID Global messages
 *  (multicast) followed by Verified Node ID replies (unicast).
 *
 *  Login state machine flow:
 *  1. LinkUp()    → sends Verify Node ID Global multicast
 *  2. Run()       → collects Verified Node ID replies
 *  3. Complete()  → hands nodes to OpenLCB core login state machine
 */
typedef struct {

    /** @brief REQUIRED. Send a Verify Node ID Global message.
     *  @details Multicast message to all nodes on the Thread network.
     *  This initiates the Thread login sequence. */
    void (*send_verify_node_id_global)(void);

    /** @brief REQUIRED. Drive the login state machine one step.
     *  @return true if work is pending, false if idle.
     *  @note Called from the Thread main state machine run-loop. */
    bool (*run)(void);

    /** @brief OPTIONAL. Get current login state.
     *  @return Current @ref thread_login_state_enum value. */
    uint8_t (*get_state)(void);

    /** @brief OPTIONAL. Called when login completes.
     *  @param node Pointer to the local @ref openlcb_node_TAG that just completed login. */
    void (*on_login_complete)(struct openlcb_node_TAG *node);

} interface_thread_login_message_handler_t;

/** @brief Registers the dependency-injection interface for this module.
 *  @param interface Pointer to a populated
 *        @ref interface_thread_login_message_handler_t. Must remain valid for the
 *        lifetime of the application. All REQUIRED pointers must be non-NULL.
 * @warning NOT thread-safe — call during single-threaded initialization only.
 */
extern void ThreadLoginMessageHandler_initialize(const interface_thread_login_message_handler_t *interface);

/** @brief Sends a Verify Node ID Global message (multicast).
 *  @details This is the Thread-specific login initiation message.  It is
 *  transmitted as a multicast to all nodes on the Thread network.  After
 *  sending this, the login state machine waits for Verified Node ID replies.
 */
extern void ThreadLogin_send_verify_node_id_global(void);

/** @brief Set the local node's 48-bit Node ID for use in login messages.
 *  @details Call before the Thread login sequence begins so that
 *  ThreadLogin_send_verify_node_id_global() populates source_id with the
 *  local node's ID instead of zero.
 *  @param node_id  48-bit Node ID of the local ESP32-C6 node. */
extern void ThreadLogin_set_local_node_id(node_id_t node_id);

/** @brief Handles a Verified Node ID reply message.
 *  @details Processes a Verified Node ID reply received from the network.
 *  This updates the local node's state and advances the login state machine.
 *  @param node_id  48-bit Node ID from the reply.
 *  @param rloc16   Thread RLOC16 of the responding node (0 if unknown). */
extern void ThreadLogin_handle_verified_node_id(node_id_t node_id, uint16_t rloc16);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* __DRIVERS_THREAD_THREAD_LOGIN_MESSAGE_HANDLER__ */
