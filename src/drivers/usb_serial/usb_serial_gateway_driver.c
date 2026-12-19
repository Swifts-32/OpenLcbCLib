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
#include "openlcb/openlcb_node.h"
#include "openlcb/openlcb_utilities.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "application_drivers/serial_bridge.h"

/* ---- Alias mapping: Node ID <-> 12-bit CAN alias ---- */
#define USB_GW_MAX_ALIASES 16

/* LRU cache for Identify Events deduplication (source_id + MTI) */
#define USB_GW_IDENTIFY_CACHE_SIZE 16
typedef struct {
    node_id_t source_id;
    uint16_t mti;
    uint32_t timestamp;
    bool valid;
} identify_cache_entry_t;
static identify_cache_entry_t _identify_cache[USB_GW_IDENTIFY_CACHE_SIZE];
static uint8_t _identify_cache_head = 0;

static bool _identify_cache_check_and_add(node_id_t source_id, uint16_t mti, uint32_t tick) {
    /* Check if already in cache */
    for (uint8_t i = 0; i < USB_GW_IDENTIFY_CACHE_SIZE; i++) {
        if (_identify_cache[i].valid &&
            _identify_cache[i].source_id == source_id &&
            _identify_cache[i].mti == mti) {
            return true; /* Already seen */
        }
    }
    /* Add to cache (circular buffer) */
    _identify_cache[_identify_cache_head].source_id = source_id;
    _identify_cache[_identify_cache_head].mti = mti;
    _identify_cache[_identify_cache_head].timestamp = tick;
    _identify_cache[_identify_cache_head].valid = true;
    _identify_cache_head = (_identify_cache_head + 1) % USB_GW_IDENTIFY_CACHE_SIZE;
    return false;
}

/* LRU cache for general message bridging deduplication (MTI + event_id + source_id) */
#define USB_GW_BRIDGE_CACHE_SIZE 32
typedef struct {
    uint16_t mti;
    event_id_t event_id;
    node_id_t source_id;
    uint32_t timestamp;
    bool valid;
} bridge_cache_entry_t;
static bridge_cache_entry_t _bridge_cache[USB_GW_BRIDGE_CACHE_SIZE];
static uint8_t _bridge_cache_head = 0;

static bool _bridge_cache_check_and_add(uint16_t mti, event_id_t event_id, node_id_t source_id, uint32_t tick) {
    /* Only cache event-bearing messages */
    if (event_id == 0)
        return false;
    /* Check if already in cache */
    for (uint8_t i = 0; i < USB_GW_BRIDGE_CACHE_SIZE; i++) {
        if (_bridge_cache[i].valid &&
            _bridge_cache[i].mti == mti &&
            _bridge_cache[i].event_id == event_id &&
            _bridge_cache[i].source_id == source_id) {
            return true; /* Already bridged recently */
        }
    }
    /* Add to cache (circular buffer) */
    _bridge_cache[_bridge_cache_head].mti = mti;
    _bridge_cache[_bridge_cache_head].event_id = event_id;
    _bridge_cache[_bridge_cache_head].source_id = source_id;
    _bridge_cache[_bridge_cache_head].timestamp = tick;
    _bridge_cache[_bridge_cache_head].valid = true;
    _bridge_cache_head = (_bridge_cache_head + 1) % USB_GW_BRIDGE_CACHE_SIZE;
    return false;
}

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

/* Forward declaration - defined later in this file */
static bool _usb_send_openlcb_msg(openlcb_msg_t *msg);

/* Emit Producer Identified events for all nodes when JMRI sends Verify Node ID
 * Global over USB. This ensures JMRI discovers producer events even if it
 * connects after boot and missed the initial login announcements. */
static void _emit_producer_identified_events(void) {
    openlcb_node_t *node = OpenLcbNode_get_first(0);
    while (node) {
        /* Emit Producer Identified for each producer event range */
        for (uint16_t i = 0; i < node->producers.range_count; i++) {
            openlcb_msg_t *msg = OpenLcbBufferStore_allocate_buffer(BASIC);
            if (!msg)
                continue;

            event_id_t event_id = OpenLcbUtilities_generate_event_range_id(
                node->producers.range_list[i].start_base,
                node->producers.range_list[i].event_count);

            OpenLcbUtilities_load_openlcb_message(msg, node->alias, node->id, 0, 0,
                                                   MTI_PRODUCER_RANGE_IDENTIFIED);
            OpenLcbUtilities_copy_event_id_to_openlcb_payload(msg, event_id);
            msg->payload_count = 8;
            msg->hop_limit = 15;

            _usb_send_openlcb_msg(msg);
            OpenLcbBufferStore_free_buffer(msg);
        }

        /* Emit Producer Identified for each normal producer event */
        for (uint16_t i = 0; i < node->producers.count; i++) {
            openlcb_msg_t *msg = OpenLcbBufferStore_allocate_buffer(BASIC);
            if (!msg)
                continue;

            uint16_t mti;
            switch (node->producers.list[i].status) {
                case EVENT_STATUS_SET:
                    mti = MTI_PRODUCER_IDENTIFIED_SET;
                    break;
                case EVENT_STATUS_CLEAR:
                    mti = MTI_PRODUCER_IDENTIFIED_CLEAR;
                    break;
                default:
                    mti = MTI_PRODUCER_IDENTIFIED_UNKNOWN;
                    break;
            }
            event_id_t event_id = node->producers.list[i].event;

            OpenLcbUtilities_load_openlcb_message(msg, node->alias, node->id, 0, 0, mti);
            OpenLcbUtilities_copy_event_id_to_openlcb_payload(msg, event_id);
            msg->payload_count = 8;
            msg->hop_limit = 15;

            _usb_send_openlcb_msg(msg);
            OpenLcbBufferStore_free_buffer(msg);
        }

        node = OpenLcbNode_get_next(0);
    }
}

static void _emit_amd_frame(uint16_t alias, node_id_t node_id) {
    if (node_id == 0)
        return; /* Do not emit AMD for an unassigned/zero Node ID */

    /* AMD is a CAN control frame; like every identifier built by the CAN
     * drivers it must carry RESERVED_TOP_BIT (0x10000000), otherwise JMRI
     * sees :X0701xxxxN... instead of :X10701xxxN... and ignores it.
     *
     * Per S-9.7.2.1.2 the AMD data field contains ONLY the 6-byte Node ID
     * of the source node - the 12-bit alias already lives in the CAN
     * identifier's variable field.  Prefixing the alias into the payload
     * (the previous behaviour) made JMRI learn a bogus Node ID
     * (alias + Node ID concatenated) for every announced node. */
    uint32_t can_id = RESERVED_TOP_BIT | CAN_CONTROL_FRAME_AMD |
                      ((uint32_t)alias & 0x0FFFu);
    static usb_gridconnect_buffer_t gc_buffer = {0};
    uint8_t data[6];
    for (int i = 0; i < 6; i++)
        data[i] = (uint8_t)(node_id >> ((5 - i) * 8));
    uint16_t len = OpenLcbUsbGridConnect_encode_raw(can_id, data, 6, &gc_buffer);
    if (len == 0)
        return;
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[USB-GW] _emit_amd_frame: alias=0x%03X node_id=0x%012llX can_id=0x%08X encode_len=%u\n",
                  alias, (unsigned long long)node_id, can_id, (unsigned int)len);
#endif
#endif
    serial_bridge_write((const char *)gc_buffer, len);
    serial_bridge_flush();
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[USB-GW] _emit_amd_frame: wrote %u bytes to Serial\n", (unsigned int)len);
#endif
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
static bool _vni_global_received = false; /* Track if JMRI sent Verify Node ID Global over USB */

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

__attribute__((unused)) static openlcb_msg_t *_free(openlcb_msg_t *msg) {
    if (_interface && _interface->free_buffer)
        _interface->free_buffer(msg);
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

    serial_bridge_write((const char *)gc_buffer, len);
    serial_bridge_flush();
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[USB-GW] _usb_send_openlcb_msg: wrote %u bytes to Serial\n", (unsigned int)len);
#endif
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
    /* CAN standard frames carry no MTI/source in the data, so the Node ID
     * must be the payload (as the core login handler does).  With an empty
     * payload JMRI derives the node ID from the wrong bytes. */
    OpenLcbUtilities_copy_node_id_to_openlcb_payload(msg, node_id, 0);
    msg->payload_count = 6;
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
    /* Alias 0x001 is reserved for the local node below, so remote nodes
     * bridged from Thread must start allocating at 0x002. */
    _next_alias = 2;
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
    /* Serial byte reading is handled in Esp32SerialGatewayDrivers_poll_rx()
     * (C++ file where Arduino.h is available).  This function is kept as a
     * no-op for API compatibility. */
    (void)_interface;
}

/* Forward a message received from the USB host (JMRI) onto the Thread
 * transport so the rest of the mesh sees it - the USB->Thread half of the
 * gateway (Thread->USB is done by UsbSerialGatewayDriver_bridge_from_thread).
 *
 * Rules:
 *  - Never forward messages addressed to one of our own nodes: the local
 *    OpenLCB stack answers those.
 *  - Only forward global messages (dest 0) or messages whose destination
 *    Node ID is known; an addressed frame whose alias could not be
 *    resolved is dropped rather than mis-sent as a broadcast.
 *  - Control frames (AMD/AME/RID/CID) never reach this function: they are
 *    not decoded as OpenLCB messages (aliases are link-local anyway).
 */
static void _forward_to_thread(openlcb_msg_t *msg) {
    if (!msg)
        return;

    /* Skip forwarding Identify Events (global 0x0970 and dest 0x0968) from USB to Thread.
     * These are handled by the local stack; forwarding to Thread would cause the
     * local node to receive them again via bridge_from_thread, generating duplicate
     * Identified responses. */
    if (msg->mti == MTI_EVENTS_IDENTIFY || msg->mti == MTI_EVENTS_IDENTIFY_DEST) {
        return;
    }

    /* Check if message is addressed to a local node (by ID or alias).
     * The alias map may not yet have the local node's ID populated
     * (node_id=0 initially), so we must check both the node list and
     * the reserved local alias (0x001). */
    bool for_local_node = false;
    if (msg->dest_id != 0) {
        openlcb_node_t *local = OpenLcbNode_get_first(0);
        while (local) {
            if (local->id == msg->dest_id) {
                for_local_node = true;
                break;
            }
            local = OpenLcbNode_get_next(0);
        }
    } else if (msg->dest_alias != 0) {
        /* Check if this alias belongs to a local node. */
        openlcb_node_t *local = OpenLcbNode_get_first(0);
        while (local) {
            if (local->alias == msg->dest_alias) {
                for_local_node = true;
                break;
            }
            local = OpenLcbNode_get_next(0);
        }
    }

    if (for_local_node) {
        return; /* Local stack will handle it */
    }

    if (msg->dest_alias != 0) {
        return; /* addressed but unresolvable - do not broadcast it */
    }

    /* Deduplicate bridged messages to prevent USB <-> Thread echo loops */
    if (_interface && _interface->get_current_tick) {
        event_id_t event_id = 0;
        if (msg->payload_count >= 8 && msg->payload) {
            event_id = OpenLcbUtilities_extract_event_id_from_openlcb_payload(msg);
        }
        if (_bridge_cache_check_and_add(msg->mti, event_id, msg->source_id,
                                        _interface->get_current_tick())) {
            return; /* Already bridged recently */
        }
    }

    payload_type_enum ptype;
    if (msg->payload_count <= LEN_MESSAGE_BYTES_BASIC)
        ptype = BASIC;
    else if (msg->payload_count <= LEN_MESSAGE_BYTES_DATAGRAM)
        ptype = DATAGRAM;
    else if (msg->payload_count <= LEN_MESSAGE_BYTES_SNIP)
        ptype = SNIP;
    else
        return;

    openlcb_msg_t *fwd = _alloc(ptype);
    if (!fwd)
        return;

    fwd->mti = msg->mti;
    fwd->source_id = msg->source_id;
    fwd->dest_id = msg->dest_id;
    fwd->source_alias = msg->source_alias;
    fwd->dest_alias = msg->dest_alias;
    fwd->payload_count = msg->payload_count;
    fwd->hop_limit = msg->hop_limit;
    fwd->source_transport = TRANSPORT_USB;
    fwd->dest_transport = TRANSPORT_THREAD;
    fwd->sequence = 0;
    fwd->reference_count = 1;

    if (msg->payload_count > 0 && msg->payload && fwd->payload) {
        memcpy(*fwd->payload, *msg->payload, msg->payload_count);
    }

    /* Synchronous send: the Thread transport copies into its packet and
     * transmits, so the copy can be released either way. */
    (void)TransportRegistry_send(TRANSPORT_THREAD, fwd);
    _free(fwd);
}

/* Record an alias -> Node ID mapping.  Caller must hold the lock.
 * Removes any stale entry for the same Node ID under a different alias
 * (host reconnected with a new alias), never overwrites a local node's
 * own alias, and marks the AMD as already emitted (we learned it from the
 * host, we must not echo it back as if it were a bridged node). */
static void _learn_alias_locked(uint16_t alias, node_id_t node_id) {
    if (alias == 0 || node_id == 0)
        return;
    openlcb_node_t *ln = OpenLcbNode_get_first(0);
    while (ln) {
        if (ln->alias == alias)
            return;
        ln = OpenLcbNode_get_next(0);
    }
    for (uint8_t i = 0; i < USB_GW_MAX_ALIASES; i++) {
        if (_alias_map[i].valid && _alias_map[i].node_id == node_id &&
            _alias_map[i].alias != alias) {
            _alias_map[i].valid = false;
        }
    }
    for (uint8_t i = 0; i < USB_GW_MAX_ALIASES; i++) {
        if (_alias_map[i].valid && _alias_map[i].alias == alias) {
            _alias_map[i].node_id = node_id;
            _alias_map[i].amd_emitted = true;
            return;
        }
    }
    for (uint8_t i = 0; i < USB_GW_MAX_ALIASES; i++) {
        if (!_alias_map[i].valid) {
            _alias_map[i].valid = true;
            _alias_map[i].alias = alias;
            _alias_map[i].node_id = node_id;
            _alias_map[i].amd_emitted = true;
            return;
        }
    }
}

/* Learn an alias -> Node ID mapping from an incoming AMD control frame
 * (:X1<07 01><alias>N<node-id>;).  Per S-9.7.2.1.2 the AMD data field is
 * ONLY the 6-byte Node ID - the alias lives in the CAN identifier, so the
 * alias is taken from the identifier and the Node ID from the payload.
 * JMRI announces its own alias this way at connect time; without learning
 * it, addressed replies to JMRI would carry dest_id 0 and an unresolvable
 * dest alias.  Returns true if the frame was an AMD. */
static bool _try_learn_amd(const char *frame) {
    if (!frame || frame[0] != ':' || (frame[1] != 'X' && frame[1] != 'x'))
        return false;
    /* Parse the 8 hex identifier chars up front so the payload length can
     * be validated before reading Node ID bytes off the end of the frame. */
    size_t len = strlen(frame);
    if (len < 11 + 12 + 1)
        return false; /* too short for ':' X 8hex 'N' 12hex ';' */
    uint32_t id = 0;
    for (int i = 0; i < 8; i++) {
        char c = frame[2 + i];
        uint32_t v;
        if (c >= '0' && c <= '9')
            v = (uint32_t)(c - '0');
        else if (c >= 'A' && c <= 'F')
            v = (uint32_t)(c - 'A' + 10);
        else if (c >= 'a' && c <= 'f')
            v = (uint32_t)(c - 'a' + 10);
        else
            return false;
        id = (id << 4) | v;
    }
    if ((id & 0x00FFF000u) != (uint32_t)CAN_CONTROL_FRAME_AMD)
        return false;
    uint16_t alias = (uint16_t)(id & 0x0FFFu);
    /* Data: 6-byte Node ID (12 hex chars) starting at offset 11. */
    node_id_t node_id = 0;
    for (int i = 0; i < 6; i++) {
        char hi = frame[11 + i * 2];
        char lo = frame[12 + i * 2];
        uint32_t vhi, vlo;
        if (hi >= '0' && hi <= '9') vhi = (uint32_t)(hi - '0');
        else if (hi >= 'A' && hi <= 'F') vhi = (uint32_t)(hi - 'A' + 10);
        else if (hi >= 'a' && hi <= 'f') vhi = (uint32_t)(hi - 'a' + 10);
        else return false;
        if (lo >= '0' && lo <= '9') vlo = (uint32_t)(lo - '0');
        else if (lo >= 'A' && lo <= 'F') vlo = (uint32_t)(lo - 'A' + 10);
        else if (lo >= 'a' && lo <= 'f') vlo = (uint32_t)(lo - 'a' + 10);
        else return false;
        node_id = (node_id << 8) | ((vhi << 4) | vlo);
    }
    if (node_id == 0 || alias == 0)
        return true;
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[USB-GW] learn AMD alias=0x%03X node=0x%012llX\n", alias,
                  (unsigned long long)node_id);
#endif
#endif
    _lock();
    _learn_alias_locked(alias, node_id);
    _unlock();
    return true;
}

/* Answer an Alias Map Enquiry (AME) control frame for a known alias.
 * GridConnect_to_openlcb_msg() rejects control frames (bit 27 clear), so
 * AMEs arriving from JMRI must be recognised here at the raw-frame level:
 * :X1<07 02><alias>N<alias-hex>;  (CAN_CONTROL_FRAME_AME = 0x00702000).
 * Responds with an AMD frame if the queried alias belongs to a local node
 * or a bridged Thread node.  Returns true if the frame was an AME. */
static bool _try_answer_ame(const char *frame) {
    if (!frame || frame[0] != ':' || (frame[1] != 'X' && frame[1] != 'x'))
        return false;
    uint32_t id = 0;
    for (int i = 0; i < 8; i++) {
        char c = frame[2 + i];
        uint32_t v;
        if (c >= '0' && c <= '9')
            v = (uint32_t)(c - '0');
        else if (c >= 'A' && c <= 'F')
            v = (uint32_t)(c - 'A' + 10);
        else if (c >= 'a' && c <= 'f')
            v = (uint32_t)(c - 'a' + 10);
        else
            return false;
        id = (id << 4) | v;
    }
    if ((id & 0x00FFF000u) != (uint32_t)CAN_CONTROL_FRAME_AME)
        return false;
    uint16_t queried_alias = (uint16_t)(id & 0x0FFFu);
    /* Local node? */
    openlcb_node_t *local_node = OpenLcbNode_get_first(0);
    while (local_node) {
        if (local_node->alias == queried_alias && local_node->id != 0) {
            _emit_amd_frame(queried_alias, local_node->id);
            return true;
        }
        local_node = OpenLcbNode_get_next(0);
    }
    /* Bridged Thread node? */
    for (uint8_t i = 0; i < USB_GW_MAX_ALIASES; i++) {
        if (_alias_map[i].valid && _alias_map[i].alias == queried_alias &&
            _alias_map[i].node_id != 0) {
            _emit_amd_frame(queried_alias, _alias_map[i].node_id);
            return true;
        }
    }
    return true; /* Was an AME, just not for a known alias */
}

/* Process one byte from the USB Serial stream through the GridConnect parser.
 * Called from Esp32SerialGatewayDrivers_poll_rx() (C++ context) for each
 * byte read from Serial.  Runs the GridConnect decoder and, when a complete
 * frame is assembled, converts it to an openlcb_msg_t and pushes it into the
 * OpenLCB receive FIFO with source_transport = TRANSPORT_USB and
 * dest_transport = TRANSPORT_THREAD. */
void usb_gw_process_byte(uint8_t byte) {
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.printf("[USB-GW] process_byte: byte 0x%02X (%c)\n", byte,
                  (byte >= 32 && byte < 127) ? (char)byte : '.');
#endif
#endif

    static usb_gridconnect_buffer_t gc_buffer = {0};
    if (OpenLcbUsbGridConnect_decode_byte(byte, &gc_buffer)) {
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
        Serial.printf("[USB-GW] process_byte: frame complete, len=%u\n",
                      (unsigned int)strlen((const char *)gc_buffer));
        Serial.printf("[USB-GW] process_byte: raw frame: %.64s\n",
                      (const char *)gc_buffer);
#endif
#endif
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
        Serial.println("[USB-GW] process_byte: _alloc(SNIP) succeeded");
#endif
#endif
        openlcb_msg_t *msg = _alloc(SNIP);
        if (msg) {
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
            Serial.printf("[USB-GW] process_byte: to_openlcb_msg success MTI=0x%04X src_alias=0x%03X\n",
                      (unsigned int)msg->mti, msg->source_alias);
#endif
#endif
            if (OpenLcbUsbGridConnect_to_openlcb_msg(&gc_buffer, msg)) {
                msg->source_transport = TRANSPORT_USB;
                msg->dest_transport = TRANSPORT_MAX; /* Broadcast to all transports so USB replies reach JMRI */
                msg->hop_limit = 15;
                msg->sequence = 0;
                msg->reference_count = 1;

                /* Track if JMRI sent Verify Node ID Global over USB, so we can
                 * re-emit Producer Identified events for nodes that connect
                 * after boot and missed the initial login announcements. */
                if (msg->mti == MTI_VERIFY_NODE_ID_GLOBAL) {
                    _vni_global_received = true;
                }

                _lock();
                /* Learn the host's alias -> Node ID from its self-Verified
                 * frame.  JMRI sends Verified at connect; without learning
                 * it here, host traffic forwarded onto Thread carries
                 * source_id 0 and peer replies addressed to it cannot be
                 * encoded back (dest_alias 0), silently dropping them. */
                if ((msg->mti == MTI_VERIFIED_NODE_ID ||
                     msg->mti == MTI_VERIFIED_NODE_ID_SIMPLE) &&
                    msg->payload_count >= 6 && msg->payload &&
                    msg->source_alias != 0) {
                    node_id_t verified_id = 0;
                    for (int i = 0; i < 6; i++) {
                        verified_id =
                            (verified_id << 8) | (node_id_t)(*msg->payload)[i];
                    }
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
                    Serial.printf("[USB-GW] learn Verified alias=0x%03X node=0x%012llX\n",
                                  msg->source_alias,
                                  (unsigned long long)verified_id);
#endif
#endif
                    _learn_alias_locked(msg->source_alias, verified_id);
                }
                node_id_t src_node = _node_for_alias_locked(msg->source_alias);
                if (src_node != 0)
                    msg->source_id = src_node;
                if (msg->dest_alias != 0 && msg->dest_id == 0) {
                    node_id_t dst_node =
                        _node_for_alias_locked(msg->dest_alias);
                    if (dst_node != 0)
                        msg->dest_id = dst_node;
                }
                /* If the FIFO is full _push() returns NULL and the
                 * message would leak from the buffer pool forever; free
                 * it in that case. */
                bool queued = (_push(msg) != NULL);
                if (!queued) {
                    _free(msg);
                }
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
                Serial.printf("[USB-GW] process_byte: pushed to FIFO src_node=0x%012llX\n",
                      (unsigned long long)src_node);
#endif
#endif
                _unlock();

                /* Gateway behaviour: propagate host (JMRI) traffic onto the
                 * Thread mesh.  The message is still owned by the FIFO (same
                 * task context), so read it here but make an independent copy
                 * for the Thread transport. */
                if (queued) {
                    _forward_to_thread(msg);
                }

                /* Re-emit boot announcements (AMD + Initialization Complete +
                 * Producer Identified) when JMRI sends Verify Node ID Global
                 * over USB. This ensures JMRI discovers the node even if it
                 * connects after boot and missed the initial login
                 * announcements.
                 *
                 * NOTE: the announcements must describe the LOCAL node(s),
                 * never the incoming message's source.  JMRI's own VNI
                 * Global is a data-less CAN frame, so msg->source_id is 0
                 * here and using it previously made this handler a no-op. */
                if (msg->mti == MTI_VERIFY_NODE_ID_GLOBAL) {
                    _vni_global_received = true;
                    openlcb_node_t *local_node = OpenLcbNode_get_first(0);
                    while (local_node) {
                        uint16_t local_alias = local_node->alias;
                        if (local_alias == 0) {
                            local_alias =
                                _alias_for_node_locked(local_node->id);
                        }
                        if (local_node->id != 0 && local_alias != 0) {
                            _emit_amd_frame(local_alias, local_node->id);
                            _send_initialization_complete(local_node->id,
                                                          local_alias);
                        }
                        local_node = OpenLcbNode_get_next(0);
                    }
                    /* Remote nodes bridged over the Thread mesh must also
                     * re-announce themselves on VNI Global.  JMRI learns a
                     * node's alias only from the AMD frame; without this, a
                     * node first seen at boot (which JMRI misses) can never
                     * be addressed here, so SNIP/PIP/CDI silently fail on
                     * it.  Emit an unconditional AMD for every known remote
                     * alias. */
                    for (uint8_t i = 0; i < USB_GW_MAX_ALIASES; i++) {
                        if (!_alias_map[i].valid || _alias_map[i].node_id == 0)
                            continue;
                        /* Skip the host's own mapping (the source of this
                         * VNI): JMRI already knows that alias and emitting
                         * a self-AMD is duplicate/confusing noise. */
                        if (_alias_map[i].alias == msg->source_alias)
                            continue;
                        /* Skip local nodes (already announced above). */
                        bool already_local = false;
                        openlcb_node_t *ln = OpenLcbNode_get_first(0);
                        while (ln) {
                            if (ln->id == _alias_map[i].node_id &&
                                ln->alias == _alias_map[i].alias) {
                                already_local = true;
                                break;
                            }
                            ln = OpenLcbNode_get_next(0);
                        }
                        if (already_local)
                            continue;
                        _emit_amd_frame(_alias_map[i].alias,
                                        _alias_map[i].node_id);
                    }
                    _emit_producer_identified_events();
                }
            } else {
                /* Control frames (AMD/AME/RID/CID...) are not OpenLCB
                 * messages; learn AMD mappings and answer AME for known
                 * aliases, then drop the buffer. */
                _try_learn_amd((const char *)gc_buffer);
                _try_answer_ame((const char *)gc_buffer);
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
                Serial.println("[USB-GW] process_byte: to_openlcb_msg failed, freed buffer");
#endif
#endif
                _free(msg);
            }
        }
    }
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

    /* Thread messages carry dest_id but no dest alias; a CAN addressed
     * frame needs the destination alias in its data, so resolve/assign
     * it from the same alias map (this finds JMRI's learned alias for
     * messages addressed to JMRI). */
    if (msg->dest_id != 0 && msg->dest_alias == 0) {
        msg->dest_alias = _alias_for_node_locked_assign(msg->dest_id);
    }

    /* Emit AMD only if not already emitted for this alias.
     * Decided under the lock, emitted AFTER unlocking: _emit_amd_frame()
     * does blocking serial I/O and the shared-resource lock is an
     * interrupts-off critical section (doing USB TX inside it can starve
     * the USB ISR and trip the interrupt watchdog). */
    bool emit_amd = false;
    for (uint8_t i = 0; i < USB_GW_MAX_ALIASES; i++) {
        if (_alias_map[i].valid && _alias_map[i].alias == src_alias &&
            !_alias_map[i].amd_emitted) {
            _alias_map[i].amd_emitted = true;
            emit_amd = true;
            break;
        }
    }
    _unlock();

    if (emit_amd) {
        _emit_amd_frame(src_alias, msg->source_id);
    }

    msg->dest_transport = TRANSPORT_USB;

    /* Deduplicate bridged messages to prevent Thread <-> USB echo loops */
    if (_interface && _interface->get_current_tick) {
        event_id_t event_id = 0;
        if (msg->payload_count >= 8 && msg->payload) {
            event_id = OpenLcbUtilities_extract_event_id_from_openlcb_payload(msg);
        }
        if (_bridge_cache_check_and_add(msg->mti, event_id, msg->source_id,
                                        _interface->get_current_tick())) {
            return; /* Already bridged recently */
        }
    }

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
 *         node announcement even if a previous login attempt failed. */
void UsbSerialGatewayDriver_reset_init_complete_flag(void) {
#if ENABLE_DEBUG_TEXT_LOGS
#ifdef ARDUINO_COMPATIBLE
    Serial.println("[USB-GW] reset_init_complete_flag: _init_complete_sent = false");
#endif
#endif
    _init_complete_sent = false;
}
