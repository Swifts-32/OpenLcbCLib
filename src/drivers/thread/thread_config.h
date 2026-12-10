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
 * @file thread_config.h
 * @brief Thread transport user configuration for OpenLcbCLib.
 *
 * @details Users provide their Thread driver functions here. All Thread-internal
 * wiring is handled automatically by thread_config.c.
 *
 * @see openlcb_types.h - transport_type_enum and openlcb_msg_t fields
 * @see transport_registry.h - Transport registry API
 *
 * @author Jim Kueneman
 * @date 12 Sep 2026
 */
#ifndef __DRIVERS_THREAD_THREAD_CONFIG_H__
#define __DRIVERS_THREAD_THREAD_CONFIG_H__

#include "../../../lib/OpenLcbCLib/src/openlcb/openlcb_types.h"

// Thread transport is always enabled when OPENLCB_COMPILE_THREAD is defined

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/** @brief Thread transport configuration structure.
 *
 *  Users populate this struct with hardware-specific Thread driver functions.
 *  All function pointers must be non-NULL when OPENLCB_COMPILE_THREAD is defined.
 */
typedef struct {
    /** @brief REQUIRED. Send a complete openlcb_msg_t to the Thread network.
     *  @param msg Pointer to the message to send. Caller retains ownership.
     *  @return true on success, false if the Thread hardware buffer is busy or
     *           the Thread stack is not running.
     */
    bool (*send_thread_message)(openlcb_msg_t *msg);

    /** @brief REQUIRED. Check if the Thread TX buffer can accept another message.
     *  @return true if the Thread transmit buffer is available, false otherwise.
     */
    bool (*is_thread_tx_buffer_clear)(void);

    /** @brief REQUIRED. Disable interrupts / acquire mutex for shared resource access.
     *  Same function as openlcb_config_t.lock_shared_resources.
     */
    void (*lock_shared_resources)(void);

    /** @brief REQUIRED. Re-enable interrupts / release mutex. */
    void (*unlock_shared_resources)(void);

    /** @brief OPTIONAL. Called when a Thread frame is received.
     *  @param can_msg Received Thread frame data (already parsed into openlcb_msg_t).
     *  @note May be called from interrupt context.
     */
    void (*on_thread_rx)(openlcb_msg_t *msg);

    /** @brief OPTIONAL. Called when a Thread frame is transmitted.
     *  @param msg Transmitted Thread message (for counters/LEDs).
     */
    void (*on_thread_tx)(openlcb_msg_t *msg);

    /** @brief OPTIONAL. Called when a node's Thread address changes.
     *  @param alias New Thread RLOC16 (0 if detached).
     *  @param node_id New 48-bit Node ID.
     */
    void (*on_thread_address_change)(uint16_t rloc16, node_id_t node_id);

} thread_config_t;

/** @brief Initialize the Thread bus transport layer.
 *
 *  @details Must be called BEFORE OpenLcbConfig_initialize() when OPENLCB_COMPILE_THREAD
 *  is defined. Initializes the Thread OpenStack, UDP sockets, and builds all internal
 *  interface structs, then calls OpenLcbThreadStatemachine_initialize().
 *
 *  @param config Pointer to the thread_config_t configuration. Must remain valid
 *                for the lifetime of the application.
 *  @warning NOT thread-safe - call during single-threaded initialization only.
 *  @see openlcb_config.h
 */
extern void ThreadConfig_initialize(const thread_config_t *config);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* __DRIVERS_THREAD_THREAD_CONFIG_H__ */
