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
 * @file transport_registry.h
 * @brief Transport registry API declarations for OpenLcbCLib.
 *
 * @author Jim Kueneman
 * @date 12 Sep 2026
 */
#ifndef __OPENLCB_TRANSPORT_REGISTRY_H__
#define __OPENLCB_TRANSPORT_REGISTRY_H__

#include <stdbool.h>
#include <stdint.h>

#include "openlcb_types.h"
#include "openlcb_transport.h"

bool TransportRegistry_register(const transport_interface_t *iface);
bool TransportRegistry_unregister(transport_type_enum type);
const transport_interface_t *TransportRegistry_get(transport_type_enum type);
uint8_t TransportRegistry_get_count(void);
bool TransportRegistry_send(transport_type_enum type, openlcb_msg_t *msg);
uint8_t TransportRegistry_broadcast(openlcb_msg_t *msg, transport_type_enum excludes);
void TransportRegistry_message_received(openlcb_msg_t *msg);
void TransportRegistry_bridge_message(openlcb_msg_t *msg,
                                     transport_type_enum from_transport,
                                     transport_type_enum to_transport);

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#ifdef __cplusplus
}

#endif /* __cplusplus */

#endif /* __OPENLCB_TRANSPORT_REGISTRY_H__ */
