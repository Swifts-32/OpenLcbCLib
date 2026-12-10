/* \copyright
 * Copyright (c) 2026, Jim Kueneman
 * All rights reserved.
 */

#ifndef __DRIVERS_THREAD_THREAD_TYPES_H__
#define __DRIVERS_THREAD_THREAD_TYPES_H__

#include <stdbool.h>
#include <stdint.h>

#include "../openlcb/openlcb_types.h"

#define THREAD_PACKET_HEADER_LEN 23
#define THREAD_PACKET_VERSION 0x01
typedef enum {
    THREAD_FLAG_RELIABLE     = 0x80,
    THREAD_FLAG_FRAGMENTED   = 0x40,
    THREAD_FLAG_FIRST_FRAG   = 0x20,
    THREAD_FLAG_LAST_FRAG    = 0x10,
    THREAD_FLAG_MULTICAST   = 0x08,
    THREAD_FLAG_BRIDGE      = 0x04,
    THREAD_FLAG_RESERVED3   = 0x02,
    THREAD_FLAG_RESERVED2   = 0x01,
} thread_flags_enum;
#define THREAD_FLAGS(rel, frag, first, last, mcast, bridge)     ((uint8_t)(rel << 7 | frag << 6 | first << 5 | last << 4 | mcast << 3 | bridge << 2))
#define THREAD_MTI_INITIALIZATION_COMPLETE      0x0100
#define THREAD_MTI_INITIALIZATION_COMPLETE_SIMPLE 0x0101
#define THREAD_MTI_VERIFY_NODE_ID_ADDRESSED     0x0488
#define THREAD_MTI_VERIFY_NODE_ID_GLOBAL        0x0490
#define THREAD_MTI_VERIFIED_NODE_ID             0x0170
#define THREAD_MTI_OPTIONAL_INTERACTION_REJECTED 0x0068
#define THREAD_MTI_TERMINATE_DUE_TO_ERROR       0x00A8
#define THREAD_MTI_PROTOCOL_SUPPORT_INQUIRY     0x0828
#define THREAD_MTI_PROTOCOL_SUPPORT_REPLY       0x0668
#define THREAD_DEFAULT_HOP_LIMIT 15
#define THREAD_MAX_PAYLOAD_LEN 1200
#define THREAD_MULTICAST_ADDRESS 0x0100
#define THREAD_ROUTERS_MULTICAST_ADDRESS 0x0200
#define THREAD_SEQ_WINDOW 256
#define THREAD_DISCOVERY_TIMEOUT_TICKS 1200
#define THREAD_JOINER_PSK_MAX_LEN 72
typedef enum {
    THREAD_LINK_STATE_DISCONNECTED = 0,
    THREAD_LINK_STATE_LOGGING_IN   = 1,
    THREAD_LINK_STATE_RUNNING      = 2,
} thread_link_state_enum;
typedef enum {
    THREAD_LOGIN_IDLE            = 0,
    THREAD_LOGIN_SEND_VERIFY     = 1,
    THREAD_LOGIN_WAIT_VERIFIED   = 2,
    THREAD_LOGIN_COMPLETE        = 3,
} thread_login_state_enum;

/** @brief Thread run states (simpler than CAN: no alias negotiation). */
typedef enum {
    THREAD_RUNSTATE_INIT             = 0,  /**< Node not yet logged in */
    THREAD_RUNSTATE_LOADING_INIT_COMPLETE = 1,  /**< Sending Initialization Complete */
    THREAD_RUNSTATE_LOAD_PRODUCER_EVENTS = 2,   /**< Sending Producer Identified events */
    THREAD_RUNSTATE_LOAD_CONSUMER_EVENTS = 3,   /**< Sending Consumer Identified events */
    THREAD_RUNSTATE_LOGIN_COMPLETE   = 4,   /**< Login fully complete */
    THREAD_RUNSTATE_RUN              = 5,   /**< Normal operation */
} thread_runstate_enum;

#define THREAD_STATEMACHINE_NODE_ENUMERATOR_KEY 0x10

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/** @brief Thread main state machine info */
typedef struct {
    openlcb_node_t *openlcb_node;
    uint8_t link_state;
    uint8_t login_state;
    uint32_t current_tick;
    uint8_t pending_status_reply;
    uint8_t pending_drop_reply;
} thread_main_statemachine_info_t;

/** @brief Initialize a Thread packet header */
void thread_packet_init_header(uint8_t *header,
                               uint8_t flags,
                               uint16_t mti,
                               uint8_t hop_limit,
                               node_id_t src_id,
                               node_id_t dst_id,
                               uint16_t payload_len,
                               uint16_t sequence);

/** @brief Encode a Thread packet into a buffer */
uint16_t thread_packet_encode(uint8_t *buf, const uint8_t *header, uint16_t header_len,
                              const uint8_t *payload, uint16_t payload_len);

/** @brief Decode a Thread packet from a buffer */
bool thread_packet_decode(const uint8_t *buf, uint16_t buf_len,
                          uint8_t *header, uint16_t *header_len,
                          uint8_t *payload, uint16_t *payload_len,
                          node_id_t *src_id, node_id_t *dst_id,
                          uint16_t *mti, uint8_t *flags,
                          uint16_t *sequence);

/** @brief Compute CRC-16 over a buffer */
uint16_t thread_packet_compute_crc(const uint8_t *data, uint16_t len);

/** @brief Verify CRC-16 on a received packet */
bool thread_packet_verify_crc(const uint8_t *buf, uint16_t buf_len);

/** @brief Set the BRIDGE flag in a message's flags field */
void thread_set_bridge_flag(openlcb_msg_t *msg);

/** @brief Clear the BRIDGE flag in a message's flags field */
void thread_clear_bridge_flag(openlcb_msg_t *msg);

/** @brief Check if BRIDGE flag is set */
bool thread_is_bridge(const openlcb_msg_t *msg);

/** @brief Set the RELIABLE flag in a message's flags field */
void thread_set_reliable_flag(openlcb_msg_t *msg);

/** @brief Check if RELIABLE flag is set */
bool thread_is_reliable_flag_set(const openlcb_msg_t *msg);

/** @brief Increment and return the sequence number for a source */
uint16_t thread_increment_sequence(node_id_t src_id);

/** @brief Check if a sequence number is a duplicate for a given source */
bool thread_is_duplicate_sequence(node_id_t src_id, uint16_t seq);

/** @brief Get the default hop limit for a message */
uint8_t thread_get_default_hop_limit(void);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* __DRIVERS_THREAD_THREAD_TYPES_H__ */
