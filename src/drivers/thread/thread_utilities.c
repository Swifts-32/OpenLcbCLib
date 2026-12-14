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
 */

/** @file thread_utilities.c
 *  @brief Thread transport utilities implementation.
 */

#include "thread_utilities.h"
#include "thread_types.h"

#include <stdint.h>
#include <string.h>

/* Static context for per-source sequence tracking */
#define THREAD_MAX_SEQ_SOURCES 8

typedef struct {
    node_id_t src_id;
    uint16_t last_seq;
} thread_seq_context_t;

static thread_seq_context_t _seq_contexts[THREAD_MAX_SEQ_SOURCES];
static uint8_t _seq_context_count = 0;

uint16_t thread_increment_sequence(node_id_t src_id) {
    uint16_t new_seq = 1; /* Sequence 0 is reserved */
    
    /* Find existing context or add new one */
    for (uint8_t i = 0; i < _seq_context_count; i++) {
        if (_seq_contexts[i].src_id == src_id) {
            /* Increment and wrap */
            _seq_contexts[i].last_seq++;
            if (_seq_contexts[i].last_seq >= THREAD_SEQ_WINDOW)
                _seq_contexts[i].last_seq = 0;
            return _seq_contexts[i].last_seq;
        }
    }
    
    /* Add new context */
    if (_seq_context_count < THREAD_MAX_SEQ_SOURCES) {
        _seq_contexts[_seq_context_count].src_id = src_id;
        _seq_contexts[_seq_context_count].last_seq = 1;
        /* Wrap at init */
        if (1 >= THREAD_SEQ_WINDOW)
            _seq_contexts[_seq_context_count].last_seq = 0;
        _seq_context_count++;
        return 1;
    }
    
    /* Fallback: just return 1 */
    return 1;
}

bool thread_is_duplicate_sequence(node_id_t src_id, uint16_t seq) {
    /* Simple check: if seq is 0, it's not a valid sequence */
    if (seq == 0)
        return false;
    
    /* Find context for this source */
    for (uint8_t i = 0; i < _seq_context_count; i++) {
        if (_seq_contexts[i].src_id == src_id) {
            /* A sequence is a duplicate if it equals the last seen sequence
             * or falls behind it within the window. Sequence numbers wrap
             * at THREAD_SEQ_WINDOW (256). Use signed 16-bit difference to
             * handle wrap-around: if diff is 0, it's a duplicate; if diff
             * is negative (wrapped behind), treat as duplicate too.
             */
            int16_t diff = (int16_t)seq - (int16_t)_seq_contexts[i].last_seq;
            if (diff <= 0) {
                return true; /* Duplicate or out-of-order */
            }

            /* New sequence - update last_seen */
            _seq_contexts[i].last_seq = seq;
            return false;
        }
    }

    /* No context for this source - add one and accept */
    if (_seq_context_count < THREAD_MAX_SEQ_SOURCES) {
        _seq_contexts[_seq_context_count].src_id = src_id;
        _seq_contexts[_seq_context_count].last_seq = seq;
        _seq_context_count++;
    }
    return false;
}

uint8_t thread_get_default_hop_limit(void) {
    return THREAD_DEFAULT_HOP_LIMIT;
}

uint8_t thread_decrement_hop_limit(openlcb_msg_t *msg) {
    if (msg->hop_limit > 0) {
        msg->hop_limit--;
    }
    return msg->hop_limit;
}
