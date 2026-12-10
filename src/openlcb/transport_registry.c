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
 * @file transport_registry.c
 * @brief Transport registry implementation for OpenLcbCLib.
 *
 * @details Maintains a static array of registered transport interfaces.
 * Provides registration, lookup, broadcast, and message routing functions.
 *
 * @author Jim Kueneman
 * @date 12 Sep 2026
 */

#include "openlcb_transport.h"

#define MAX_TRANSPORTS 8

static struct {
    transport_type_enum type;
    transport_interface_t iface;
} registered_transports[MAX_TRANSPORTS];
static uint8_t transport_count = 0;

bool TransportRegistry_register(const transport_interface_t *iface) {
    // Check if already registered
    for (uint8_t i = 0; i < transport_count; i++) {
        if (registered_transports[i].type == iface->type) {
            return false; // Already registered
        }
    }

    // Check capacity
    if (transport_count >= MAX_TRANSPORTS) {
        return false; // Registry full
    }

    // Add to registry
    registered_transports[transport_count].type = iface->type;
    registered_transports[transport_count].iface = *iface;
    transport_count++;

    return true;
}

bool TransportRegistry_unregister(transport_type_enum type) {
    for (uint8_t i = 0; i < transport_count; i++) {
        if (registered_transports[i].type == type) {
            // Shift remaining entries down
            for (uint8_t j = i; j < transport_count - 1; j++) {
                registered_transports[j] = registered_transports[j + 1];
            }
            transport_count--;
            return true;
        }
    }
    return false; // Not found
}

const transport_interface_t *TransportRegistry_get(transport_type_enum type) {
    for (uint8_t i = 0; i < transport_count; i++) {
        if (registered_transports[i].type == type) {
            return &registered_transports[i].iface;
        }
    }
    return NULL;
}

uint8_t TransportRegistry_get_count(void) {
    return transport_count;
}

bool TransportRegistry_send(transport_type_enum type, openlcb_msg_t *msg) {
    const transport_interface_t *iface = TransportRegistry_get(type);
    if (!iface)
        return false;
    return iface->send_openlcb_msg(msg);
}

uint8_t TransportRegistry_broadcast(openlcb_msg_t *msg, transport_type_enum excludes) {
    uint8_t count = 0;
    for (uint8_t i = 0; i < transport_count; i++) {
        if (registered_transports[i].type != excludes) {
            if (TransportRegistry_send(registered_transports[i].type, msg)) {
                count++;
            }
        }
    }
    return count;
}

void TransportRegistry_message_received(openlcb_msg_t *msg) {
    // Set default transport fields for a newly received message
    msg->source_transport = TRANSPORT_NONE; // Will be set by the receiving transport
    msg->dest_transport = TRANSPORT_MAX;
    msg->hop_limit = 15; // Default Thread mesh TTL
    msg->sequence = 0; // Will be set by source
}

void TransportRegistry_bridge_message(openlcb_msg_t *msg,
                                     transport_type_enum from_transport,
                                     transport_type_enum to_transport) {
    // Propagate bridge flag when forwarding between transports
    // The router should set the BRIDGE flag before calling this
    (void)from_transport;
    (void)to_transport;
    // Bridge flag is already set in the message flags field by the router
    // This function can be extended to do additional bridge logic
}
