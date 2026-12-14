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
 * @file thread_main_statemachine.h
 * @brief Thread transport main state machine - orchestrates link setup and message dispatch.
 *
 * @details Simpler than the CAN main state machine: no alias management,
 * no duplicate detection. Coordinates Thread link up/down signaling and drives
 * the Thread login sequence (Verify Node ID Global).
 *
 * @author Jim Kueneman
 * @date 12 Sep 2026
 */
#ifndef __DRIVERS_THREAD_THREAD_MAIN_STATEMACHINE__
#define __DRIVERS_THREAD_THREAD_MAIN_STATEMACHINE__

#include <stdbool.h>
#include <stdint.h>

#include "thread_types.h"

/** @brief Dependency-injection interface for the Thread main state machine. */
typedef struct {

    /** @brief REQUIRED. Trigger Thread login (sends Verify Node ID Global). */
    void (*login_link_up)(void);

    /** @brief REQUIRED. Drive the login state machine. */
    bool (*login_run)(void);

    /** @brief REQUIRED. Get current login state. */
    uint8_t (*login_get_state)(void);

    /** @brief REQUIRED. Get the current 100ms tick counter. */
    uint8_t (*get_current_tick)(void);

    /** @brief REQUIRED. Drive the link control run-loop. */
    bool (*link_control_run)(thread_main_statemachine_info_t *info);

    /** @brief OPTIONAL. Called when the link state changes. May be NULL. */
    void (*on_link_status_changed)(bool is_up);

    /** @brief OPTIONAL. Called when the local Thread address/RLOC or Node ID
     *  is finalized.  Fires once when the Thread login assigns an address
     *  so gateway drivers can emit AMD + Initialization Complete frames.
     *  May be NULL. */
    void (*on_thread_address_change)(uint16_t rloc16, node_id_t node_id);

    /** @brief REQUIRED. Get the first allocated node for the given enumerator key. */
    openlcb_node_t *(*openlcb_node_get_first)(uint8_t key);

    /** @brief REQUIRED. Get the next allocated node for the given enumerator key. */
    openlcb_node_t *(*openlcb_node_get_next)(uint8_t key);

    /** @brief REQUIRED. Return every node to RUNSTATE_INIT so it logs in again. */
    void (*openlcb_node_reset_state)(void);

} interface_thread_main_statemachine_t;

/** @brief Set the local Thread node address/RLOC16 and Node ID, and fire
 *  on_thread_address_change if registered.  Called by the Thread login
 *  message handler when a Verified Node ID reply establishes the local
 *  node identity. */
extern void ThreadMainStatemachine_set_local_node_info(node_id_t node_id, uint16_t rloc16);

/** @brief Registers the dependency-injection interface for this module. */
extern void ThreadMainStatemachine_initialize(const interface_thread_main_statemachine_t *interface);

/** @brief Signals that the Thread link is up. */
extern void ThreadMainStatemachine_link_up(void);

/** @brief Signals that the Thread link is down. */
extern void ThreadMainStatemachine_link_down(void);

/** @brief Returns the current link state. */
extern uint8_t ThreadMainStatemachine_get_link_state(void);

/** @brief Drives the Thread main state machine run-loop. */
extern bool ThreadMainStatemachine_run(void);

/** @brief Returns a pointer to the internal statemachine context. */
extern thread_main_statemachine_info_t *ThreadMainStatemachine_get_statemachine_info(void);

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#endif /* __DRIVERS_THREAD_THREAD_MAIN_STATEMACHINE__ */
