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
 * @file thread_main_statemachine.c
 * @brief Implementation of the Thread main state machine.
 *
 * @details Simpler than the CAN main state machine: no alias management,
 * no duplicate detection. Coordinates Thread link up/down signaling and drives
 * the Thread login sequence (Verify Node ID Global).
 *
 * @author Jim Kueneman
 * @date 12 Sep 2026
 */
#include "thread_main_statemachine.h"
#include "thread_types.h"
#include "thread_login_statemachine.h"
#include "thread_tx_statemachine.h"
#include "thread_router.h"
#include "thread_config.h"

/* Extern the globally-saved config pointer (set by ThreadConfig_initialize) */
extern const thread_config_t *_config;

#include "../../openlcb/openlcb_defines.h"

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#if defined(OPENLCB_COMPILE_THREAD)

// =========================================================================
// Module state
// =========================================================================

static const interface_thread_main_statemachine_t *_interface;
static thread_main_statemachine_info_t _statemachine_info;

/* Cached local node address info.  Set once when Thread login assigns an
 * address; used to fire on_thread_address_change. */
static node_id_t _local_node_id = {0};
static uint16_t _local_rloc16 = 0;
static bool _local_node_info_set = false;

// =========================================================================
// Private helpers
// =========================================================================

/** @brief Hands every node still in RUNSTATE_INIT to the OpenLCB login.
 *
 *  TCP has no alias negotiation, so once the link is running a node
 *  is permitted and goes straight to loading Initialization Complete
 *  (Message Network 3.4.1). This is the Thread counterpart of the CAN
 *  login's final AMD step.
 */
static void _hand_new_nodes_to_openlcb_login(void) {
    openlcb_node_t *node = _interface->openlcb_node_get_first(THREAD_STATEMACHINE_NODE_ENUMERATOR_KEY);
    while (node) {
        if (node->state.run_state == THREAD_RUNSTATE_INIT) {
            node->state.permitted = true;
            /* Hand off to OpenLCB core login state machine: use the OpenLCB
             * core run state (RUNSTATE_LOAD_INITIALIZATION_COMPLETE = 10),
             * not the Thread-specific state value.  The OpenLCB login
             * state machine's process() switch only matches OpenLCB core
             * RUNSTATE_* values; Thread-specific values (1-5) would never
             * be matched, leaving the node stuck at run_state=0. */
            node->state.run_state = RUNSTATE_LOAD_INITIALIZATION_COMPLETE;
        }
        node = _interface->openlcb_node_get_next(THREAD_STATEMACHINE_NODE_ENUMERATOR_KEY);
    }
}

// =========================================================================
// Public API
// =========================================================================

void ThreadMainStatemachine_initialize(const interface_thread_main_statemachine_t *interface) {

    _interface = interface;

    _statemachine_info.openlcb_node = NULL;
    _statemachine_info.link_state = THREAD_LINK_STATE_DISCONNECTED;
    _statemachine_info.login_state = THREAD_LOGIN_IDLE;
    _statemachine_info.current_tick = 0;
    _statemachine_info.pending_status_reply = 0;
    _statemachine_info.pending_drop_reply = 0;

}

void ThreadMainStatemachine_link_up(void) {

    _statemachine_info.link_state = THREAD_LINK_STATE_LOGGING_IN;
    _statemachine_info.pending_status_reply = 0;
    _statemachine_info.pending_drop_reply = 0;

    /* Start the Thread login state machine (Verify Node ID Global) so that
     * new nodes can be handed off to the OpenLCB core login sequence once
     * the link is running. */
    if (_interface->login_link_up)
        _interface->login_link_up();

    if (_interface->on_link_status_changed)
        _interface->on_link_status_changed(true);

}

void ThreadMainStatemachine_link_down(void) {

    _statemachine_info.link_state = THREAD_LINK_STATE_DISCONNECTED;
    _statemachine_info.login_state = THREAD_LOGIN_IDLE;

    _interface->openlcb_node_reset_state();

    if (_interface->on_link_status_changed)
        _interface->on_link_status_changed(false);

}

bool ThreadMainStatemachine_run(void) {

    bool busy = false;

    // Drive login sequence
    if (_statemachine_info.link_state == THREAD_LINK_STATE_LOGGING_IN) {

        bool login_busy = _interface->login_run();

        if (_interface->login_get_state() == THREAD_LOGIN_COMPLETE) {

            _statemachine_info.link_state = THREAD_LINK_STATE_RUNNING;

            /* Acknowledge completion so the login SM can reset to IDLE */
            ThreadLoginStatemachine_acknowledge_complete();

        } else if (login_busy) {

            busy = true;

        }

    }

    if (_statemachine_info.link_state == THREAD_LINK_STATE_RUNNING) {

        _hand_new_nodes_to_openlcb_login();

    }

    // Drive link control pending replies
    if (_interface->link_control_run &&

        _interface->link_control_run(&_statemachine_info)) {

        busy = true;

    }

    return busy;

}

uint8_t ThreadMainStatemachine_get_link_state(void) {

    return _statemachine_info.link_state;

}

thread_main_statemachine_info_t *ThreadMainStatemachine_get_statemachine_info(void) {

    return &_statemachine_info;

}

void ThreadMainStatemachine_set_local_node_info(node_id_t node_id, uint16_t rloc16) {

    memcpy(&_local_node_id, &node_id, 6);
    _local_rloc16 = rloc16;
    _local_node_info_set = true;

    /* Fire the address-change callback so gateway drivers can emit AMD
     * + Initialization Complete frames to JMRI. */
    if (_interface && _interface->on_thread_address_change) {
        _interface->on_thread_address_change(rloc16, node_id);
    }
}

/** @brief Send a Thread OpenLCB message through the TX path.
 *  @param msg Pointer to the message to send.
 *  @return true on success, false if TX buffer is busy.
 */
bool ThreadMainStatemachine_send_thread_message(openlcb_msg_t *msg) {
    if (!_config) return false;
    return _config->send_thread_message(msg);
}

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#endif /* OPENLCB_COMPILE_THREAD */
