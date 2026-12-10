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

/** @file thread_router.h
 *  @brief Thread transport router - bridges Thread to other transports.
 *
 *  The router handles local delivery of messages on the Thread network
 *  and provides transport bridging for messages coming from other transports
 *  (CAN, TCP) that should be delivered to Thread nodes, and vice versa.
 *
 *  Key functions:
 *  - Local delivery: Thread messages delivered to the correct local node
 *  - Transport bridging: Messages from other transports routed to Thread
 *  - Duplicate detection: Prevent threads from looping endlessly
 */
#ifndef __DRIVERS_THREAD_THREAD_ROUTER__
#define __DRIVERS_THREAD_THREAD_ROUTER__

#include <stdbool.h>
#include <stdint.h>

#include "openlcb_types.h"

/** @brief Route a received OpenLCB message for local delivery on Thread.
 *  @param msg Pointer to the received @ref openlcb_msg_t.
 *  @return true if the message was successfully routed (local delivery),
 *          false if it should be forwarded to another transport.
 * @note - If the message is for a local node (our node_id or multicast),
 *         it is delivered locally and returns true.
 * - If the message is for a remote node, it may be forwarded or discarded.
 */
extern bool ThreadRouter_route_local_delivery(openlcb_msg_t *msg);

/** @brief Route a message from another transport for Thread delivery.
 *  @param msg Pointer to the @ref openlcb_msg_t received from another transport.
 *  @param source_transport The transport the message came from
 *                         (TRANSPORT_CAN, TRANSPORT_TCP, etc.).
 * @return true if the message was successfully queued for Thread transmission,
 *          false if it should be discarded or could not be queued.
 * @note - Converts message format as needed for Thread transmission.
 * - May adjust hop limit, sequence numbers, and flags.
 */
extern bool ThreadRouter_route_from_transport(openlcb_msg_t *msg,
                                              transport_type_enum source_transport);

/** @brief Increment the sequence number for a source Node ID.
 *  @param src_id 48-bit source Node ID.
 *  @return The incremented sequence number. */
extern uint16_t ThreadRouter_increment_sequence(node_id_t src_id);

/** @brief Check if a sequence number is a duplicate for a given source.
 *  @param src_id  48-bit source Node ID.
 *  @param seq     Sequence number to check.
 *  @return true if the sequence is a duplicate, false otherwise. */
extern bool ThreadRouter_is_duplicate_sequence(node_id_t src_id, uint16_t seq);

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#endif /* __DRIVERS_THREAD_THREAD_ROUTER__ */