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
 *  SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 *  INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 *  CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 *  ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 * @file usb_serial_gateway_driver.c
 * @brief Implementation of the USB serial gateway driver bridging OpenLCB
 *        Thread UDP with GridConnect serial for JMRI.
 *
 * @author Jim Kueneman
 * @date 2026
 */

#include "usb_serial_gateway_driver.h"
#include "openlcb_usb_gridconnect.h"
#include "openlcb/openlcb_transport.h"
#include "openlcb/openlcb_buffer_store.h"
#include "openlcb/openlcb_buffer_fifo.h"
#include "openlcb/openlcb_defines.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifdef ARDUINO_COMPATIBLE
#include <Arduino.h>
#endif

/* ---- Alias mapping: Node ID <-> 12-bit CAN alias ---- */
#define USB_GW_MAX_ALIASES 16

typedef struct {
    node_id_t node_id;
    uint16_t alias;
    bool valid;
    bool amd_emitted;
} alias_map_entry_t;

static alias_map_entry_t _alias_map[USB_GW_MAX_ALIASES];
static uint16_t _next_alias = 1;

static bool _init_complete_sent = false;

static uint16_t _alias_for_node_locked(node_id_t node_id) {
    for (uint8_t i = 0; i < USB_GW_MAX_ALIASES; i++) {
        if (_alias_map[i].valid && _alias_map[i].node_id == node_id)
            return _alias_map[i].alias;
    }
    return 0;
}

static uint16_t _alias_for_node_locked_assign(node_id_t node_id) {
    uint16_t existing = _alias_for_node_locked(node_id);
    if (existing)
        return existing;
    for (uint8_t i = 0; i < USB_GW_MAX_ALIASES; i++) {
        if (!_alias_map[i].valid) {
            if (_next_alias > 0x0FFF)
                return 0;
            uint16_t alias = _next_alias++;
            _alias_map[i].valid = true;
            _alias_map[i].node_id = node_id;
            _alias_map[i].alias = alias;
            _alias_map[i].amd_emitted = false;
            return alias;
        }
    }
    // Table full: evict the oldest entry that has already had AMD emitted
    // and is not the reserved local-node alias (0x001).
    for (uint8_t i = 1; i < USB_GW_MAX_ALIASES; i++) {
        if (_alias_map[i].valid && _alias_map[i].alias != 1 &&
            _alias_map[i].amd_emitted) {
            _alias_map[i].valid = false;
            _alias_map[i].node_id = node_id;
            _alias_map[i].alias = _alias_map[i].alias; // keep same alias
            _alias_map[i].amd_emitted = false;
            return _alias_map[i].alias;
        }
    }
    return 0; // Table truly full, no evictable entry
}

__attribute__((unused)) static node_id_t _node_for_alias_locked(uint16_t alias) {
    for (uint8_t i = 0; i < USB_GW_MAX_ALIASES; i++) {
        if (_alias_map[i].valid && _alias_map[i].alias == alias)
            return _alias_map[i].node_id;
    }
    return 0;
}

static void _emit_amd_frame(uint16_t alias, node_id_t node_id) {
    if (node_id == 0)
        return; /* Do not emit AMD for an unassigned/zero Node ID */

    uint32_t can_id = 0x00701000u | ((uint32_t)alias & 0x0FFFu);
    static usb_gridconnect_buffer_t gc_buffer = {0};
    uint8_t data[8];
    data[0] = (uint8_t)((alias >> 8) & 0xFF);
    data[1] = (uint8_t)(alias & 0xFF);
    for (int i = 0; i < 6; i++)
        data[2 + i] = (uint8_t)(node_id >> ((5 - i) * 8));
    uint16_t len = OpenLcbUsbGridConnect_encode_raw(can_id, data, 8, &gc_buffer);
    if (len == 0)
        return;
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[USB-GW] _emit_amd_frame: alias=0x%03X node_id=0x%012llX can_id=0x%08X encode_len=%u\n",
                  alias, (unsigned long long)node_id, can_id, (unsigned int)len);
#endif
#endif
#ifdef ARDUINO_COMPATIBLE
    Serial.write((const char *)gc_buffer, len);
    Serial.flush();
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[USB-GW] _emit_amd_frame: wrote %u bytes to Serial\n", (unsigned int)len);
#endif
#endif
#else
    (void)gc_buffer;
    (void)len;
#endif

    /* Mark this alias as having its AMD frame emitted */
    for (uint8_t i = 0; i < USB_GW_MAX_ALIASES; i++) {
        if (_alias_map[i].valid && _alias_map[i].alias == alias) {
            _alias_map[i].amd_emitted = true;
            break;
        }
    }
}

static const usb_serial_gateway_interface_t *_interface = NULL;
static bool _gateway_active = false;

static transport_interface_t _usb_iface;

__attribute__((unused)) static openlcb_msg_t *_alloc(payload_type_enum type) {
    if (_interface && _interface->allocate_buffer)
        return _interface->allocate_buffer(type);
    return NULL;
}

__attribute__((unused)) static openlcb_msg_t *_push(openlcb_msg_t *msg) {
    if (_interface && _interface->push_to_fifo)
        return _interface->push_to_fifo(msg);
    return msg;
}

static void _lock(void) {
    if (_interface && _interface->lock_shared_resources)
        _interface->lock_shared_resources();
}

static void _unlock(void) {
    if (_interface && _interface->unlock_shared_resources)
        _interface->unlock_shared_resources();
}



static bool _usb_send_openlcb_msg(openlcb_msg_t *msg) {
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[USB-GW] _usb_send_openlcb_msg: entry MTI=0x%04X src_alias=0x%03X dest_alias=0x%03X\n",
                  (unsigned int)msg->mti, msg->source_alias, msg->dest_alias);
#endif
#endif
    if (!_gateway_active || !msg)
        return false;

    static usb_gridconnect_buffer_t gc_buffer = {0};
    uint16_t len = OpenLcbUsbGridConnect_encode(msg, &gc_buffer);
    if (len == 0)
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
        Serial.println("[USB-GW] _usb_send_openlcb_msg: OpenLcbUsbGridConnect_encode returned 0");
#endif
#endif
        return false;

#ifdef ARDUINO_COMPATIBLE
    Serial.write((const char *)gc_buffer, len);
    Serial.flush();
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[USB-GW] _usb_send_openlcb_msg: wrote %u bytes to Serial\n", (unsigned int)len);
#endif
#endif
#else
    (void)gc_buffer;
    (void)len;
#endif

    return true;
}

/* Send an Initialization Complete (MTI 0x0100, global) GridConnect frame
 * for the given local node ID and alias.  Called once when the node ID
 * becomes known (Thread login complete). */
static bool _send_initialization_complete(node_id_t node_id, uint16_t alias) {
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[USB-GW] _send_initialization_complete: node_id=0x%012llX alias=0x%03X\n",
                  (unsigned long long)node_id, alias);
#endif
#endif
    if (!_gateway_active || node_id == 0)
        return false;

    openlcb_msg_t *msg = OpenLcbBufferStore_allocate_buffer(BASIC);
    if (!msg)
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
        Serial.println("[USB-GW] _send_initialization_complete: allocate_buffer(BASIC) failed");
#endif
#endif
        return false;

    msg->mti = MTI_INITIALIZATION_COMPLETE;
    msg->source_id = node_id;
    msg->source_alias = alias;
    msg->dest_id = 0;
    msg->dest_alias = 0;
    msg->payload_count = 0;
    msg->payload_type = BASIC;
    msg->hop_limit = 15;

    bool ok = _usb_send_openlcb_msg(msg);

#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[USB-GW] _send_initialization_complete: send result=%d\n", ok ? 1 : 0);
#endif
#endif
    OpenLcbBufferStore_free_buffer(msg);
    return ok;
}

static void _usb_link_up(void) {
    _gateway_active = true;
}

static void _usb_link_down(void) {
    _gateway_active = false;
}

static bool _usb_is_link_up(void) {
    return _gateway_active;
}

void UsbSerialGatewayDriver_initialize(
    const usb_serial_gateway_interface_t *interface) {
    _interface = interface;
    _gateway_active = true;
    _init_complete_sent = false;

    memset(_alias_map, 0, sizeof(_alias_map));
    _next_alias = 1;
    /* Reserve alias 0x001 for the local ESP32-C6 node */
    _alias_map[0].valid = true;
    _alias_map[0].node_id = 0;
    _alias_map[0].alias = 1;
    _alias_map[0].amd_emitted = false;

    memset(&_usb_iface, 0, sizeof(_usb_iface));
    _usb_iface.version = 1;
    _usb_iface.type = TRANSPORT_USB;
    _usb_iface.name = "USB-Serial GridConnect";
    _usb_iface.send_openlcb_msg = &_usb_send_openlcb_msg;
    _usb_iface.link_up = &_usb_link_up;
    _usb_iface.link_down = &_usb_link_down;
    _usb_iface.is_link_up = &_usb_is_link_up;

    TransportRegistry_register(&_usb_iface);
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.println("[USB-GW] UsbSerialGatewayDriver_initialize: TRANSPORT_USB registered; alias 0x001 reserved for local node");
#endif
#endif
}

void UsbSerialGatewayDriver_poll_rx(void) {
#ifdef ARDUINO_COMPATIBLE
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
        if (Serial.available() > 0) {
            Serial.printf("[USB-GW] poll_rx: Serial.available()=%d\n", Serial.available());
        }
#endif
#endif
    while (Serial.available() > 0) {
        int c = Serial.read();
        if (c < 0)
            break;
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
        Serial.printf("[USB-GW] poll_rx: read byte 0x%02X (%c)\n", (uint8_t)c,
                      (c >= 32 && c < 127) ? (char)c : '.');
#endif
#endif

        static usb_gridconnect_buffer_t gc_buffer = {0};
        if (OpenLcbUsbGridConnect_decode_byte((uint8_t)c, &gc_buffer)) {
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
            Serial.printf("[USB-GW] poll_rx: frame complete, len=%u\n",
                          (unsigned int)strlen((const char *)gc_buffer));
            Serial.printf("[USB-GW] poll_rx: raw frame: %.64s\n", (const char *)gc_buffer);
#endif
#endif
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
                Serial.println("[USB-GW] poll_rx: _alloc(SNIP) succeeded");
#endif
#endif
            openlcb_msg_t *msg = _alloc(SNIP);
            if (msg) {
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
                    Serial.printf("[USB-GW] poll_rx: to_openlcb_msg success MTI=0x%04X src_alias=0x%03X\n",
                  (unsigned int)msg->mti, msg->source_alias);
#endif
#endif
                if (OpenLcbUsbGridConnect_to_openlcb_msg(&gc_buffer, msg)) {
                    msg->source_transport = TRANSPORT_USB;
                    msg->dest_transport = TRANSPORT_THREAD;
                    msg->hop_limit = 15;
                    msg->sequence = 0;
                    msg->reference_count = 1;

                    _lock();
                    node_id_t src_node = _node_for_alias_locked(msg->source_alias);
                    if (src_node != 0)
                        msg->source_id = src_node;
                    _push(msg);
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
                    Serial.printf("[USB-GW] poll_rx: pushed to FIFO src_node=0x%012llX\n",
                  (unsigned long long)src_node);
#endif
#endif
                    _unlock();
                } else {
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
                    Serial.println("[USB-GW] poll_rx: to_openlcb_msg failed, freed buffer");
#endif
#endif
                    _free(msg);
                }
            }
        }
    }
#else
    (void)_interface;
#endif
}

bool UsbSerialGatewayDriver_send_msg(openlcb_msg_t *msg) {
    return _usb_send_openlcb_msg(msg);
}

void UsbSerialGatewayDriver_bridge_from_thread(openlcb_msg_t *msg) {
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[USB-GW] bridge_from_thread: entry MTI=0x%04X src_id=0x%012llX dst_id=0x%012llX\n",
                  (unsigned int)msg->mti,
                  (unsigned long long)msg->source_id,
                  (unsigned long long)msg->dest_id);
#endif
#endif
    if (!_gateway_active || !msg)
    {
        return;
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.println("[USB-GW] bridge_from_thread: gateway inactive or msg NULL");
#endif
#endif
    }

    /* Bridge ALL messages (including multicast/global: 0x0100 Init Complete,
     * 0x0490 Verify Node ID Global, PCER, etc.) so JMRI can discover nodes. */

    /* Assign/lookup alias for the source node */
    _lock();
    uint16_t src_alias = _alias_for_node_locked_assign(msg->source_id);
    if (src_alias == 0) {
        _unlock();
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
        Serial.println("[USB-GW] bridge_from_thread: alias assign failed (table full)");
#endif
#endif
        return;
    }
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[USB-GW] bridge_from_thread: assigned src_alias=0x%03X\n", src_alias);
#endif
#endif
    msg->source_alias = src_alias;

    /* Emit AMD only if not already emitted for this alias */
    for (uint8_t i = 0; i < USB_GW_MAX_ALIASES; i++) {
        if (_alias_map[i].valid && _alias_map[i].alias == src_alias &&
            !_alias_map[i].amd_emitted) {
            _emit_amd_frame(src_alias, msg->source_id);
            break;
        }
    }
    _unlock();

    msg->dest_transport = TRANSPORT_USB;

#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[USB-GW] bridge_from_thread: calling _usb_send_openlcb_msg\n");
#endif
#endif
    _usb_send_openlcb_msg(msg);
}

bool UsbSerialGatewayDriver_is_active(void) {
    return _gateway_active;
}

void UsbSerialGatewayDriver_set_local_node_alias(node_id_t node_id,
                                                  uint16_t alias) {
    _lock();
    for (uint8_t i = 0; i < USB_GW_MAX_ALIASES; i++) {
        if (_alias_map[i].valid && _alias_map[i].alias == alias) {
            _alias_map[i].node_id = node_id;
            _unlock();
            if (node_id != 0) {
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[USB-GW] set_local_node_alias: alias=0x%03X node_id=0x%012llX found, emitting AMD\n",
                  alias, (unsigned long long)node_id);
#endif
#endif
                _emit_amd_frame(alias, node_id);
                if (!_init_complete_sent) {
                    _init_complete_sent = true;
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.println("[USB-GW] set_local_node_alias: sending Initialization Complete");
#endif
#endif
                    _send_initialization_complete(node_id, alias);
                }
            }
            return;
        }
    }
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[USB-GW] set_local_node_alias: alias=0x%03X not found in map\n", alias);
#endif
#endif
    _unlock();
}

/** @brief Reset the Initialization Complete sent flag so that a new
 *         Initialization Complete frame will be emitted on the next call to
 *         UsbSerialGatewayDriver_set_local_node_alias() with a non-zero
 *         node ID.  Used after Thread (re-)attach to ensure JMRI sees the
 *         node announcement even if a previous login attempt failed.
 */
void UsbSerialGatewayDriver_reset_init_complete_flag(void) {
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.println("[USB-GW] reset_init_complete_flag: _init_complete_sent = false");
#endif
#endif
    _init_complete_sent = false;
}

