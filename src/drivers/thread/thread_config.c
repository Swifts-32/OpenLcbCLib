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
 * @file thread_config.c
 * @brief Library-internal wiring module for Thread bus transport
 *
 * @details Reads from thread_config_t and builds all internal Thread interface
 * structs, then calls all Thread Module_initialize() functions in the correct
 * order. This single file replaces the Thread portion of per-application
 * dependency_injection copies.
 *
 * @author Jim Kueneman
 * @date 12 Sep 2026
 * @see thread_config.h - User-facing Thread configuration struct
 * @see can_config.c - CAN counterpart for reference
 */

#include "thread_config.h"

#ifdef OPENLCB_COMPILE_THREAD

#include <string.h>

// Thread module headers
#include "thread_main_statemachine.h"
#include "thread_rx_message_handler.h"
#include "thread_rx_statemachine.h"
#include "thread_tx_message_handler.h"
#include "thread_tx_statemachine.h"
#include "thread_login_statemachine.h"
#include "thread_login_handler.h"
#include "thread_router.h"
#include "thread_packet.h"
#include "thread_utilities.h"
#include "thread_link_control.h"

// Cross-layer includes
#include "../../openlcb/openlcb_buffer_store.h"
#include "../../openlcb/openlcb_node.h"
#include "../../openlcb/openlcb_config.h"

// ---- Internal storage for built interface structs ----

/** @brief Built interface struct for the receive state machine. */
static interface_thread_rx_statemachine_t _rx_sm;

/** @brief Built interface struct for the transmit message handler. */
static interface_thread_tx_message_handler_t _tx_msg;

/** @brief Built interface struct for the transmit state machine. */
static interface_thread_tx_statemachine_t _tx_sm;

/** @brief Built interface struct for the main state machine. */
static interface_thread_main_statemachine_t _main_sm;

/** @brief Built interface struct for the login state machine. */
static interface_thread_login_state_machine_t _login_sm;

/** @brief Built interface struct for the link control module. */
static interface_thread_link_control_t _link_control;

/** @brief Saved pointer to the user-provided configuration. */
static const thread_config_t *_config;

// ---- Build functions ----

/** @brief Wires the receive state machine interface from user config and library internals. */
static void _build_rx_statemachine(void) {

    memset(&_rx_sm, 0, sizeof(_rx_sm));

    // Library-internal wiring
    _rx_sm.allocate_buffer = &OpenLcbBufferStore_allocate_buffer;
    _rx_sm.free_buffer = &OpenLcbBufferStore_free_buffer;
    _rx_sm.push_to_fifo = NULL; // TODO: wire to OpenLcbBufferFifo_push when available
    _rx_sm.handle_link_control = NULL;
    _rx_sm.lock_shared_resources = _config->lock_shared_resources;
    _rx_sm.unlock_shared_resources = _config->unlock_shared_resources;
    _rx_sm.on_rx = NULL;
    _rx_sm.handle_link_control = &ThreadLinkControl_handle;

}

/** @brief Wires the transmit message handler interface from user config. */
static void _build_tx_message_handler(void) {

    memset(&_tx_msg, 0, sizeof(_tx_msg));

    // User hardware driver (required)
    // transmit_thread_packet takes (uint8_t*, uint16_t) but send_thread_message takes (openlcb_msg_t*)
    // Thread TX statemachine handles the conversion; leave as NULL for now
    _tx_msg.transmit_thread_packet = NULL;
    _tx_msg.on_transmit = _config->on_thread_tx;

}

/** @brief Wires the transmit state machine interface with all message type handlers. */
static void _build_tx_statemachine(void) {

    memset(&_tx_sm, 0, sizeof(_tx_sm));

    // User hardware driver (required)
    _tx_sm.transmit_thread_message = _config->send_thread_message;
    _tx_sm.is_thread_tx_buffer_clear = _config->is_thread_tx_buffer_clear;
    _tx_sm.on_thread_tx = _config->on_thread_tx;

}

/** @brief Wires the main state machine interface from user config and library internals. */
static void _build_main_statemachine(void) {

    memset(&_main_sm, 0, sizeof(_main_sm));

    // Library-internal wiring
    _main_sm.login_link_up = &ThreadLoginStatemachine_link_up;
    _main_sm.login_run = &ThreadLoginStatemachine_run;
    _main_sm.login_get_state = &ThreadLoginStatemachine_get_state;
    _main_sm.link_control_run = NULL; // TODO: wire link control
    _main_sm.get_current_tick = &OpenLcbConfig_get_global_100ms_tick;
    _main_sm.on_link_status_changed = NULL;
    _main_sm.on_thread_address_change = _config->on_thread_address_change;
    _main_sm.openlcb_node_get_first = &OpenLcbNode_get_first;
    _main_sm.openlcb_node_get_next = &OpenLcbNode_get_next;
    _main_sm.openlcb_node_reset_state = &OpenLcbNode_reset_state;

}

/** @brief Wires the login state machine interface with all state handlers. */
static void _build_login_statemachine(void) {

    memset(&_login_sm, 0, sizeof(_login_sm));

    _login_sm.run = &ThreadLoginStatemachine_run;
    _login_sm.get_state = &ThreadLoginStatemachine_get_state;
    _login_sm.on_login_complete = NULL; // Thread login completes differently
    _login_sm.link_up = &ThreadLoginStatemachine_link_up;

}

/** @brief Wires the link control interface with TX send callback and statemachine info. */
static void _build_link_control(void) {

    memset(&_link_control, 0, sizeof(_link_control));

    // User hardware driver (required) - will be wired to ThreadTxStatemachine_send_link_control
    _link_control.send_link_control = NULL; // TODO: wire to ThreadTxStatemachine_send_link_control
    _link_control.get_statemachine_info = NULL; // TODO: wire to ThreadMainStatemachine_get_statemachine_info
    _link_control.on_link_drop_requested = NULL;
    _link_control.on_link_status_changed = NULL;

}

/** @brief Initializes the Thread bus transport layer.
 *
 *  @details Algorithm:
 *  -# Save the user-provided config pointer.
 *  -# Initialize buffer infrastructure (OpenLcbBufferStore).
 *  -# Build all interface structs from user config and library functions.
 *  -# Initialize all Thread modules in dependency order:
 *    RxMessageHandler, RxStatemachine, TxMessageHandler, TxStatemachine,
 *    LoginMessageHandler, LoginStateMachine, MainStatemachine, InternalNodeAliasTable.
 *
 *  @verbatim
 *  @param config  Pointer to @ref thread_config_t configuration. Must remain
 *                 valid for the lifetime of the application.
 *  @endverbatim
 *
 *  @warning NOT thread-safe - call during single-threaded initialization only.
 *  @see openlcb_config.h
 */
void ThreadConfig_initialize(const thread_config_t *config) {

    _config = config;

    // 1. Buffer infrastructure
    OpenLcbBufferStore_initialize();

    // 2. Build all interface structs from user config
    _build_rx_statemachine();
    _build_tx_message_handler();
    _build_tx_statemachine();
    _build_main_statemachine();
    _build_login_statemachine();
    _build_link_control();

    // 3. Initialize modules in dependency order
    ThreadRxStatemachine_initialize(&_rx_sm);

    ThreadTxMessageHandler_initialize(&_tx_msg);
    ThreadTxStatemachine_initialize(&_tx_sm);

    ThreadLoginStatemachine_initialize(&_login_sm);
    ThreadMainStatemachine_initialize(&_main_sm);

    ThreadLinkControl_initialize(&_link_control);

}

#endif /* OPENLCB_COMPILE_THREAD */
