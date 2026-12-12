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

/** @file thread_login_statemachine.h
 *  @brief Thread login state machine - drives the Thread-specific login sequence.
 *
 *  Thread login is simpler than CAN: no CID/RID/AMD sequence.
 *  Thread nodes go directly from INIT to loading Initialization Complete
 *  via Verify Node ID Global messages.
 *
 *  Login states:
 *  - THREAD_LOGIN_IDLE           : Reset state, no activity
 *  - THREAD_LOGIN_SEND_VERIFY    : Verify Node ID Global sent, waiting for replies
 *  - THREAD_LOGIN_COMPLETE       : Login complete, nodes permitted to operate
 *
 *  Handoff: Once Thread login completes, local nodes are handed off to the
 *  OpenLCB core login state machine (Initialization Complete + identified events).
 */

#ifndef __DRIVERS_THREAD_THREAD_LOGIN_STATEMACHINE__
#define __DRIVERS_THREAD_THREAD_LOGIN_STATEMACHINE__

#include <stdbool.h>
#include <stdint.h>

#include "thread_types.h"

/** @brief Dependency-injection interface for the Thread login state machine.
 *
 *  Provides the core functions for driving the Thread login sequence.
 *  The Thread login is simpler than CAN: only Verify Node ID Global,
 *  no CID/RID/AMD sequence.
 */
typedef struct {

    /** @brief REQUIRED. Run the login state machine one step.
     *  @return true if work is pending, false if idle.
     *  @note Called from the Thread main state machine run-loop. */
    bool (*run)(void);

    /** @brief OPTIONAL. Get current login state.
     *  @return Current @ref thread_login_state_enum value. */
    uint8_t (*get_state)(void);

    /** @brief OPTIONAL. Called when login completes.
     *  @param node Pointer to the local @ref openlcb_node_t that just completed login. */
    void (*on_login_complete)(openlcb_node_t *node);

    /** @brief REQUIRED. Signals that the Thread link is up.
     *  @details Starts the login sequence by sending Verify Node ID Global. */
    void (*link_up)(void);

} interface_thread_login_state_machine_t;

/** @brief Registers the dependency-injection interface for this module.
 *  @param interface Pointer to a populated
 *        @ref interface_thread_login_state_machine_t. Must remain valid for the
 *        lifetime of the application. All REQUIRED pointers must be non-NULL.
 * @warning NOT thread-safe — call during single-threaded initialization only.
 */
extern void ThreadLoginStatemachine_initialize(const interface_thread_login_state_machine_t *interface);

/** @brief Drives the Thread login state machine.
 *  @details Executes one step of the login sequence.  Call repeatedly from
 *  the main loop until run() returns false (idle).
 *  @note The typical sequence is:
 *  - link_up() is called first
 - run() is called in the main loop
 - On first call: sends Verify Node ID Global
 - Subsequent calls: collect Verified Node ID replies
 - When all local nodes are verified: marks nodes permitted, handoff to core login
 *  @return true if work is pending, false if login is complete/idle.
 */
extern bool ThreadLoginStatemachine_run(void);

/** @brief Returns the current login state.
 *  @return Current @ref thread_login_state_enum value. */
extern uint8_t ThreadLoginStatemachine_get_state(void);

/** @brief Signals that the Thread link is up. */
extern void ThreadLoginStatemachine_link_up(void);

/** @brief Acknowledge login completion — transition from COMPLETE to IDLE.
 *  Called by ThreadMainStatemachine after detecting THREAD_LOGIN_COMPLETE
 *  and transitioning the link to RUNNING state.
 */
extern void ThreadLoginStatemachine_acknowledge_complete(void);

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#endif /* __DRIVERS_THREAD_THREAD_LOGIN_STATEMACHINE__ */