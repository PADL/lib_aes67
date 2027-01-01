// SPDX-License-Identifier: MIT
// Copyright (c) 2025 PADL Software Pty Ltd. All rights reserved.

#pragma once

#include <debug_print.h>
#include <xtcp.h>
#include <ethernet.h>
#include <xccompat.h>
#include <stdint.h>

#include "aes67.h"

#define AES67_RTP_PORT 5004

#define COMPILER_BARRIER() asm volatile("" ::: "memory")

#ifndef AES67_DANTE_DSCP_COMPAT
#define AES67_DANTE_DSCP_COMPAT 0
#endif

#ifndef AES67_FAST_CONNECT_ENABLED
#define AES67_FAST_CONNECT_ENABLED 0
#endif

#ifndef AES67_METERING
#define AES67_METERING 0
#endif

#define AES67_FLASH_PAGE_SIZE (256)

#define BIT(_x) (1 << (_x))

#define AES67_DEFAULT_SAMPLE_RATE 48000

// RTP's IP TTL, which the SDP's c= line states (RFC 4566 Section 5.7): 1 in the local network
// control block 224.0.0.0/24, which is never forwarded (RFC 5771 Section 4), else 32
#define AES67_LINK_LOCAL_MULTICAST_TTL 1
#define AES67_MULTICAST_TTL 32

#ifndef __XC__
static inline uint8_t aes67_multicast_ttl(const uint8_t group[4]) {
    if (group[0] == 224 && group[1] == 0 && group[2] == 0)
        return AES67_LINK_LOCAL_MULTICAST_TTL;
    return AES67_MULTICAST_TTL;
}
#endif

#define DSCP_AF41 34 // media traffic
#define DSCP_EF 46 // PTPv2 (AES67), audio (Dante)
#define DSCP_CS7 56 // PTPv2 (Dante)

#if AES67_DANTE_DSCP_COMPAT
#define DSCP_PTP_EVENT DSCP_CS7
#define DSCP_PTP_GENERAL DSCP_EF
#define DSCP_RTP DSCP_EF
#else
#define DSCP_PTP_EVENT DSCP_EF
#define DSCP_PTP_GENERAL DSCP_EF
#define DSCP_RTP DSCP_AF41
#endif // AES67_DANTE_DSCP_COMPAT

static inline int is_valid_receiver_id(int32_t id) {
    return id >= 0 && id < NUM_AES67_RECEIVERS;
}

static inline int is_valid_sender_id(int32_t id) {
    return id >= 0 && id < NUM_AES67_SENDERS;
}

// RTP packets are received and sent as Ethernet frames, two octets into a buffer so that
// what follows the Ethernet header is aligned
#define AES67_FRAME_MAX 1514
#define AES67_FRAME_BUFFER_WORDS ((AES67_FRAME_MAX + 2 + 3) / 4)

#ifndef __XC__
#include "audio_ring.h"
#endif

#ifdef __XC__
extern "C" {
#endif

/*
 * Receivers, which share the memory of the IO task
 */

// by the IO task; a null session stops it
void aes67_receiver_configure(int32_t id, AES67_PTR(const aes67_core_session_t) session);
uint8_t aes67_receiver_state(int32_t id);
void aes67_receivers_set_link_offset(uint32_t link_offset_us);
#ifdef __XC__
uint32_t aes67_rx_ring_max_link_offset(uint32_t rate); // audio_ring.h is not for XC
#endif

// by the receiver task
#define AES67_RECEIVER_POLL_TIME (XS1_TIMER_KHZ) // 1 ms
void aes67_receivers_poll(uint32_t now);
void aes67_receivers_handle_frame(AES67_PTR(const uint8_t) frame, uint32_t length, uint32_t now);

/*
 * Senders, which do not
 */

#define AES67_SENDER_POLL_TIME (XS1_TIMER_KHZ / 8) // 125 us
#define AES67_SENDER_CONTROL_POLLS 80              // 10 ms

void aes67_sender_configure(int32_t id, AES67_PTR(const aes67_core_session_t) session,
                            AES67_PTR(const uint8_t) mac_addr, uint32_t random);
// a clock map read from the IO task's tile, in a call made and returned at these times
void aes67_sender_set_clock(AES67_PTR(aes67_clock_map_t) map, uint32_t server_now,
                            uint32_t called, uint32_t returned);
// the length of the next packet's frame, or 0
uint32_t aes67_sender_next_frame(int32_t id, AES67_PTR(uint8_t) frame);

#ifdef __XC__
}
#endif
