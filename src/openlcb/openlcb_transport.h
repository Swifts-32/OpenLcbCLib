/** \copyright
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
 * @file openlcb_transport.h
 * @brief Transport abstraction interface and registry for OpenLcbCLib.
 *
 * @details Defines the transport interface contract, transport_type_enum,
 * and transport registry API. All transports (CAN, TCP, Thread, USB, etc.)
 * must implement this interface and register with the TransportRegistry.
 *
 * @author Jim Kueneman
 * @date 12 Sep 2026
 */
#ifndef __OPENLCB_OPENLCC_TRANSPORT__
#define __OPENLCB_OPENLCC_TRANSPORT__

#include <stdbool.h>
#include <stdint.h>

#include "openlcb_types.h"

/** @brief Transport interface v1 - all transports must implement this. */
typedef struct transport_interface_v1 {
    /** @brief Version of this interface (currently 1). */
    uint8_t version;

    /** @brief Transport type (CAN, TCP, Thread, USB, etc.). */
    transport_type_enum type;

    /** @brief Human-readable name for debugging/diagnostics. */
    const char *name;

    /** @brief Send an openlcb_msg_t to the transport wire.
     *  @return true on success, false if transport busy/offline.
     *  @note The caller retains ownership of the buffer (reference count unchanged).
     */
    bool (*send_openlcb_msg)(openlcb_msg_t *msg);

    /** @brief Called when the transport link comes up (e.g. TCP connect, Thread start). */
    void (*link_up)(void);

    /** @brief Called when the transport link goes down. */
    void (*link_down)(void);

    /** @brief Returns true if the transport link is currently up/connected. */
    bool (*is_link_up)(void);

    /** @brief Optional: Called when a message is received from the wire.
     *  @note May be called from interrupt context. Uses lock/unlock internally.
     *  @warning Default NULL = message monitoring disabled.
     */
    void (*on_message_received)(openlcb_msg_t *msg);

    /** @brief Optional: Return the maximum transport unit size in bytes.
     *  @note Default 0 = use library default (1536 for Thread, etc.).
     */
    uint16_t (*get_mtu)(void);

    /** @brief Optional: Return true if the transport supports multicast. */
    bool (*supports_multicast)(void);

    /** @brief Optional: Return true if the transport supports reliable delivery. */
    bool (*supports_reliable)(void);
} transport_interface_t;

/** @brief Register a transport interface with the global registry.
 *  @param iface Pointer to a populated transport_interface_t. Must remain valid
 *         for the lifetime of the application.
 *  @return true on success, false if type already registered or registry full.
 *  @warning NOT thread-safe - call during single-threaded initialization only.
 */
bool TransportRegistry_register(const transport_interface_t *iface);

/** @brief Unregister a transport from the registry.
 *  @param type The transport_type_enum to unregister.
 *  @return true on success, false if type not found.
 *  @warning NOT thread-safe - call during single-threaded initialization only.
 */
bool TransportRegistry_unregister(transport_type_enum type);

/** @brief Get a transport interface by type.
 *  @param type The transport_type_enum to look up.
 *  @return Pointer to the transport_interface_t, or NULL if not registered.
 *  @warning NOT thread-safe.
 */
const transport_interface_t *TransportRegistry_get(transport_type_enum type);

/** @brief Get the number of registered transports. */
uint8_t TransportRegistry_get_count(void);

/** @brief Send a message via a specific transport type.
 *  @param type The transport_type_enum to use.
 *  @param msg Pointer to the message to send. Caller retains ownership.
 *  @return true on success, false if transport not registered or send failed.
 */
bool TransportRegistry_send(transport_type_enum type, openlcb_msg_t *msg);

/** @brief Broadcast a message to all transports (or a specific subset).
 *  @param msg Pointer to the message to broadcast.
 *  @param excludes Bitmask of transport_type_enum to exclude from broadcast.
 *  @return Number of transports that attempted to send (0 if none registered).
 */
uint8_t TransportRegistry_broadcast(openlcb_msg_t *msg, transport_type_enum excludes);

/** @brief Internal: Called by transports when a message is received from the wire.
 *  @param msg The received openlcb_msg_t (already assembled from wire format).
 *  @note Transport RX statemachines should call this after assembling the message.
 *  @warning Locking is handled by the caller (transport RX path).
 */
void TransportRegistry_message_received(openlcb_msg_t *msg);

/** @brief Internal: Called by the router when a message is being forwarded
 *  to another transport. Used for bridge flag propagation.
 *  @param msg The message being forwarded.
 *  @param from_transport The transport the message is coming from.
 *  @param to_transport The transport the message should go to.
 */
void TransportRegistry_bridge_message(openlcb_msg_t *msg,
                                     transport_type_enum from_transport,
                                     transport_type_enum to_transport);

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#ifdef __cplusplus
}

#endif /* __cplusplus */

#endif /* __OPENLCB_OPENLCC_TRANSPORT__ */
