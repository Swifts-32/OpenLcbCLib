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

#include "thread_login_statemachine.h"
#include "thread_login_message_handler.h"

#include "../../openlcb/openlcb_node.h"
#include "../../openlcb/openlcb_defines.h"

/* Login state context */
static thread_login_state_enum _login_state = THREAD_LOGIN_IDLE;
static bool _login_link_up = false;
static uint32_t _login_wait_start_ms = 0;

/* Callback interface - saved during initialize */
static interface_thread_login_state_machine_t *_interface;

/* Local node reference for on_login_complete callback */
static struct openlcb_node_TAG *_completed_node = NULL;

/* Thread login wait timeout in milliseconds */
#define THREAD_LOGIN_WAIT_TIMEOUT_MS 2000

void ThreadLoginStatemachine_initialize(const interface_thread_login_state_machine_t *iface) {
    _interface = (interface_thread_login_state_machine_t *)iface;
    _login_state = THREAD_LOGIN_IDLE;
    _login_link_up = false;
    _completed_node = NULL;
}

bool ThreadLoginStatemachine_run(void) {
    if (_login_state == THREAD_LOGIN_IDLE) {
        return false; /* Nothing to do */
    }

    if (_login_state == THREAD_LOGIN_SEND_VERIFY) {
        /* Send Verify Node ID Global */
        ThreadLogin_send_verify_node_id_global();
        _login_state = THREAD_LOGIN_WAIT_VERIFIED;
        _login_wait_start_ms = 0; /* Will be set on first WAIT_VERIFIED entry */
        return true; /* Work pending */
    }

    if (_login_state == THREAD_LOGIN_WAIT_VERIFIED) {
        /* Wait for Verified Node ID replies from the network.
         * Use a simple tick-based timeout: each run() call represents
         * roughly one main-loop iteration. We wait a minimum number of
         * iterations before considering login complete to allow replies
         * to arrive. */
        if (_login_wait_start_ms == 0) {
            _login_wait_start_ms = 1; /* Mark entry time */
        }

        /* Simple iteration-based delay: stay in WAIT_VERIFIED for several
         * run() calls to allow Verified Node ID replies to be processed.
         * The Thread main state machine drives run() at main-loop rate.
         */
        static uint8_t _wait_iterations = 0;
        _wait_iterations++;

        if (_wait_iterations < 10) {
            /* Still waiting for replies */
            return true;
        }

        _login_state = THREAD_LOGIN_COMPLETE;
        _wait_iterations = 0;

        /* Populate _completed_node from the first allocated local node so
         * the on_login_complete callback has a valid node reference. */
        _completed_node = OpenLcbNode_get_first(THREAD_STATEMACHINE_NODE_ENUMERATOR_KEY);

        /* Hand off to OpenLCB core login */
        if (_interface && _interface->on_login_complete) {
            _interface->on_login_complete(_completed_node);
        }

        return true; /* Work pending — stay in COMPLETE until acknowledged */
    }

    if (_login_state == THREAD_LOGIN_COMPLETE) {
        /* Login complete — stay here until ThreadMainStatemachine
         * acknowledges via ThreadLoginStatemachine_acknowledge_complete(). */
        return true;
    }

    return false;
}

void ThreadLoginStatemachine_link_up(void) {
    _login_link_up = true;
    _login_state = THREAD_LOGIN_SEND_VERIFY;
}

/** @brief Acknowledge login completion — transition from COMPLETE to IDLE.
 *  Called by ThreadMainStatemachine after detecting THREAD_LOGIN_COMPLETE
 *  and transitioning the link to RUNNING state.
 */
void ThreadLoginStatemachine_acknowledge_complete(void) {
    if (_login_state == THREAD_LOGIN_COMPLETE) {
        _login_state = THREAD_LOGIN_IDLE;
    }
}

uint8_t ThreadLoginStatemachine_get_state(void) {
    return (uint8_t)_login_state;
}