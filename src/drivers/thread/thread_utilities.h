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
 *  - THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS \"AS IS\"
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

/** @file thread_utilities.h
 *  @brief Thread transport utilities: sequence numbers, duplicate detection,
 *  and hop limit management.
 */

#ifndef __DRIVERS_THREAD_THREAD_UTILITIES_H__
#define __DRIVERS_THREAD_THREAD_UTILITIES_H__

#include <stdint.h>
#include <stdbool.h>

#include "../../openlcb/openlcb_types.h"

/** @brief Thread sequence window (powers of 2 for wrap-around detection) */
#define THREAD_SEQ_WINDOW 256

/** @brief Increment and return the sequence number for a given source Node ID.
 *  @param src_id  48-bit source Node ID.
 *  @return        The incremented sequence number (wraps at THREAD_SEQ_WINDOW).
 */
uint16_t thread_increment_sequence(node_id_t src_id);

/** @brief Check if a sequence number is a duplicate for a given source Node ID.
 *  @param src_id  48-bit source Node ID.
 *  @param seq     Sequence number to check.
 *  @return        true if the sequence is a duplicate (within the window),
 *                 false otherwise.
 */
bool thread_is_duplicate_sequence(node_id_t src_id, uint16_t seq);

/** @brief Get the default hop limit for a Thread message.
 *  @return  Default hop limit (15 = link-local/mesh-wide).
 */
uint8_t thread_get_default_hop_limit(void);

/** @brief Decrement the hop limit of a received message.
 *  @param msg  Pointer to the @ref openlcb_msg_t whose hop_limit will be
 *              decremented.
 *  @return     The new hop limit value (0 if it was 1).
 */
uint8_t thread_decrement_hop_limit(openlcb_msg_t *msg);

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#endif /* __DRIVERS_THREAD_THREAD_UTILITIES_H__ */