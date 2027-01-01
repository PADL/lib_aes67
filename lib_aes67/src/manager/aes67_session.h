// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

#pragma once

#include "aes67_internal.h"

/*
 * The manager's receivers and senders: which session each has, and what a host is told of
 * them. aes67_manager.xc has the parts that use interfaces.
 */

#define AES67_SAP_PORT 9875
#define AES67_SAP_MAX_LEN (AES67_SDP_MAX_LEN + 64)
#define AES67_SAP_PERIODIC_TIME (10 * XS1_TIMER_HZ)
#define AES67_SAP_TIMEOUT 360   // periods, so an hour (RFC 2974 Section 4)

#ifdef __XC__
extern "C" {
#endif

typedef struct _aes67_receiver_slot {
    aes67_session_name_t subscription;  // the session wanted, or ""
    uint8_t has_session;
    uint8_t is_permanent;       // given by a host, rather than found by SAP
    uint8_t is_joined;          // to dest_addr
    uint8_t reserved;
    uint32_t last_seen;         // in periods
    aes67_core_session_t session;
} aes67_receiver_slot_t;

typedef struct _aes67_sender_slot {
    uint8_t is_advertising;
    uint8_t is_streaming;       // the IO task has it
    uint8_t reserved[2];
    aes67_core_session_t session;
} aes67_sender_slot_t;

// whether a session can be received, and if not, why
aes67_status_t aes67_session_check(AES67_PTR(const aes67_core_session_t) session);

aes67_status_t aes67_session_parse(AES67_PTR(const char) sdp, uint32_t length,
                                   AES67_PTR(aes67_core_session_t) session);

// whether they are received alike, though what else they say may differ
int32_t aes67_session_is_same_stream(AES67_PTR(const aes67_core_session_t) a,
                                     AES67_PTR(const aes67_core_session_t) b);

aes67_status_t aes67_sender_slot_init(AES67_PTR(aes67_sender_slot_t) slot,
                                      AES67_PTR(const char) name, AES67_PTR(const uint8_t) dest_addr,
                                      uint32_t sample_size, uint32_t channel_count,
                                      uint32_t sample_rate, uint32_t session_id);
// what may change while it is advertised. true if anything did
int32_t aes67_sender_slot_update(AES67_PTR(aes67_sender_slot_t) slot, uint32_t sample_rate,
                                 AES67_PTR(const uint8_t) src_addr,
                                 AES67_PTR(const aes67_time_source_info_t) time_source);

void aes67_session_to_endpoint_info(AES67_PTR(const aes67_core_session_t) session, uint8_t state,
                                    AES67_PTR(const char) name,
                                    AES67_PTR(aes67_stream_endpoint_info_t) info);
void aes67_session_to_announcement(AES67_PTR(const aes67_core_session_t) session,
                                   aes67_sap_message_type_t message_type,
                                   AES67_PTR(aes67_sap_announcement_t) announcement);

/*
 * Fast connect: a copy of the receivers' sessions and link offset in flash, with which to start.
 */

#define AES67_FAST_CONNECT_MAGIC 0x41455334 // changes with the layout

typedef struct _aes67_fast_connect_image {
    uint32_t magic;
    uint32_t size;
    uint32_t checksum;          // of what follows
    uint32_t link_offset_us;
    aes67_receiver_slot_t slots[NUM_AES67_RECEIVERS];
} aes67_fast_connect_image_t;

#define AES67_FAST_CONNECT_PAGES                                                                   \
    ((sizeof(aes67_fast_connect_image_t) + AES67_FLASH_PAGE_SIZE - 1) / AES67_FLASH_PAGE_SIZE)

void aes67_fast_connect_save(AES67_PTR(const aes67_receiver_slot_t) slots, uint32_t link_offset_us,
                             AES67_PTR(aes67_fast_connect_image_t) image);
void aes67_fast_connect_set_link_offset(AES67_PTR(aes67_fast_connect_image_t) image, uint32_t link_offset_us);
// false if there is no image, or it is damaged
int32_t aes67_fast_connect_is_valid(AES67_PTR(const aes67_fast_connect_image_t) image);

#ifdef __XC__
}
#endif
