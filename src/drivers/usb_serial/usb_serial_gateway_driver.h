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
 * @file usb_serial_gateway_driver.h
 * @brief Gateway state/routing driver bridging OpenLCB Thread UDP with
 *        GridConnect serial (USB-Serial/JTAG) for JMRI.
 *
 * @details Implements the TRANSPORT_USB interface for the OpenLCB transport
 *          registry.  Encodes/decodes openlcb_msg_t to/from GridConnect ASCII
 *          frames over USB-Serial.  No dynamic memory allocation — all state
 *          is statically allocated at compile time.
 *
 * @author Jim Kueneman
 * @date 2026
 */

#ifndef __USB_SERIAL_GATEWAY_DRIVER__
#define __USB_SERIAL_GATEWAY_DRIVER__

#include <stdbool.h>
#include <stdint.h>

#include "openlcb_types.h"

/**
 * @brief Dependency-injection interface for the USB serial gateway driver.
 *
 * The application provides buffer management and locking callbacks.  The
 * gateway driver uses these to allocate/free OpenLCB message buffers, push
 * received messages into the OpenLCB FIFO, and protect shared resources.
 */
typedef struct {
    openlcb_msg_t *(*allocate_buffer)(payload_type_enum payload_type);
    void (*free_buffer)(openlcb_msg_t *msg);
    openlcb_msg_t *(*push_to_fifo)(openlcb_msg_t *msg);
    void (*lock_shared_resources)(void);
    void (*unlock_shared_resources)(void);
    uint8_t (*get_current_tick)(void);
} usb_serial_gateway_interface_t;

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize the USB serial gateway driver.
 *
 * Registers TRANSPORT_USB with the OpenLCB transport registry so that
 * OpenLcbConfig_run() can route messages to/from USB-Serial (JMRI).
 *
 * @param interface  Pointer to a populated usb_serial_gateway_interface_t.
 *                   Must remain valid for the lifetime of the application.
 */
void UsbSerialGatewayDriver_initialize(
    const usb_serial_gateway_interface_t *interface);

/**
 * @brief Poll for incoming GridConnect bytes from Serial.
 *
 * Reads Serial.available() bytes, feeds them into the streaming GridConnect
 * parser, and when a complete frame is assembled, converts it to an
 * openlcb_msg_t and pushes it into the OpenLCB receive FIFO with
 * source_transport = TRANSPORT_USB and dest_transport = TRANSPORT_THREAD.
 *
 * Call cooperatively from loop() alongside Esp32ThreadDrivers_poll_rx().
 */
void UsbSerialGatewayDriver_poll_rx(void);

/**
 * @brief Send an openlcb_msg_t as a GridConnect frame over Serial.
 *
 * This is the send_openlcb_msg callback for TRANSPORT_USB.  Encodes the
 * message to GridConnect ASCII and writes it to Serial.  Caller retains
 * ownership of the message buffer.
 *
 * @param msg  Pointer to the message to send.
 * @return true on success, false if the gateway is inactive or encoding fails.
 */
bool UsbSerialGatewayDriver_send_msg(openlcb_msg_t *msg);

/**
 * @brief Bridge a message received from Thread to USB-Serial (JMRI).
 *
 * Called when a Thread message is destined for a remote node (not local,
 * not multicast) and should be forwarded to JMRI over GridConnect serial.
 *
 * @param msg  Pointer to the message to bridge.
 */
void UsbSerialGatewayDriver_bridge_from_thread(openlcb_msg_t *msg);

/**
 * @brief Check if the USB serial gateway is active.
 *
 * @return true if the gateway has been initialized and is active.
 */
bool UsbSerialGatewayDriver_is_active(void);

/** @brief Set the local node's alias and emit AMD frame to JMRI.
 *
 * @param node_id  48-bit Node ID of the local ESP32-C6 node.
 * @param alias    12-bit CAN alias assigned to the local node.
 */
void UsbSerialGatewayDriver_set_local_node_alias(node_id_t node_id,
                                                  uint16_t alias);

/** @brief Reset the Initialization Complete sent flag so that a new
 *         Initialization Complete frame will be emitted on the next call to
 *         UsbSerialGatewayDriver_set_local_node_alias() with a non-zero
 *         node ID.  Used after Thread (re-)attach to ensure JMRI sees the
 *         node announcement even if a previous login attempt failed.
 */
void UsbSerialGatewayDriver_reset_init_complete_flag(void);

#ifdef __cplusplus
}
#endif

#endif /* __USB_SERIAL_GATEWAY_DRIVER__ */
