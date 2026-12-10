/* \copyright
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
 *
 * @file thread_login_handler.h
 * @brief Thread transport login handler - Verify Node ID Global sequence.
 *
 * @details Implements the Thread-specific login state machine.
 * Thread has no CID/RID/AMD sequence - nodes go directly from INIT
 * to loading Initialization Complete via Verify Node ID Global messages.
 *
 * @author Jim Kueneman
 * @date 12 Sep 2026
 */
#ifndef __DRIVERS_THREAD_THREAD_LOGIN_HANDLER__
#define __DRIVERS_THREAD_THREAD_LOGIN_HANDLER__

#include <stdbool.h>
#include <stdint.h>

#include "thread_types.h"

/** @brief Dependency-injection interface for the Thread login message handler. */
typedef struct {

    /** @brief REQUIRED. Send a Verify Node ID Global message. */
    void (*send_verify_node_id_global)(void);

    /** @brief REQUIRED. Drive the login state machine one step. */
    bool (*run)(void);

    /** @brief OPTIONAL. Get current login state. */
    uint8_t (*get_state)(void);

    /** @brief OPTIONAL. Called when login completes. */
    void (*on_login_complete)(openlcb_node_t *node);

} interface_thread_login_message_handler_t;

/** @brief Registers the dependency-injection interface for this module. */
extern void ThreadLoginMessageHandler_initialize(const interface_thread_login_message_handler_t *interface);

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#endif /* __DRIVERS_THREAD_THREAD_LOGIN_HANDLER__ */
