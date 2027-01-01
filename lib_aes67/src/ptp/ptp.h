// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

#pragma once

/*
 * An IEEE 1588-2008 ordinary clock with the end-to-end delay mechanism, over UDP: the
 * parts that AES67's media profile needs. It has no hardware clock to steer, but keeps
 * the relation of PTP time to the tile's timer.
 *
 * This is C, with neither ports nor sockets, so that it can be tested on a host. All
 * timestamps passed to it are of the same timer, of 100 MHz.
 */

#include <stddef.h>
#include <stdint.h>

#include "media_clock.h"

#ifdef __XC__
extern "C" {
#endif

#define PTP_EVENT_PORT 319
#define PTP_GENERAL_PORT 320
#define PTP_MULTICAST_ADDR {224, 0, 1, 129}

#define PTP_MESSAGE_MAX 64  // of those sent; the TLVs of others are not needed
#define PTP_MAX_CANDIDATES 5 // the fewest that IEEE 1588-2008 Clause 9.3.2.4.5 allows

typedef enum _ptp_state {
    PTP_LISTENING,          // for a master
    PTP_MASTER,
    PTP_SLAVE
} ptp_state_t;

typedef struct _ptp_message {
    uint32_t is_event;      // report the time it was sent with ptp_sent()
    uint32_t length;
    uint8_t data[PTP_MESSAGE_MAX];
} ptp_message_t;

// a master that we do not follow, but might
typedef struct _ptp_candidate {
    uint8_t port_id[10];
    uint8_t rank[14];
    uint16_t sequence;
    int8_t log_interval;
    uint8_t announce_count;         // zero if unused, two once it has qualified
    uint32_t announce_ts;
} ptp_candidate_t;

// PTP time is in nanoseconds since the epoch
typedef struct _ptp_clock {
    ptp_state_t state;
    uint8_t is_follower_only;
    uint8_t domain;
    uint32_t state_since;
    uint8_t port_id[10];
    uint8_t rank[14];               // ours, as master_rank

    // PTP time at a time of the timer
    uint32_t reference_ts;
    int32_t adjust;                 // rate of PTP time to that of the timer, less one, Q30
    uint64_t reference;

    // the best master, or ourselves
    uint8_t master_port_id[10];
    uint8_t master_rank[14];        // from its Announce, lower is better
    uint32_t announce_ts;
    uint32_t announce_timeout;
    ptp_candidate_t candidates[PTP_MAX_CANDIDATES];

    // from Sync and Follow_Up, which may arrive in either order
    uint32_t sync_ts;
    uint32_t has_sync;
    uint32_t has_follow_up;
    uint32_t sync_sequence;
    int64_t sync_correction;
    uint64_t sync_origin;

    // rate
    uint32_t has_previous;
    uint32_t has_adjust;
    uint32_t previous_ts;
    uint64_t previous;
    uint32_t is_locked;
    uint32_t stable_count;
    uint32_t unstable_count;
    uint32_t last_sync_ts;

    // path delay, ns
    uint32_t has_delay;
    uint32_t delay;
    uint32_t reference_delay;       // which the reference includes
    uint32_t delay_request_ts;
    uint32_t delay_request_interval;
    uint32_t has_delay_request;     // sent, and its time known

    // sending
    uint32_t sent_type;             // of the event message whose time is awaited
    uint32_t follow_up_ts;
    uint32_t has_to_follow_up;
    uint32_t announced_ts;
    uint32_t synced_ts;
    uint32_t requested_ts;
    uint16_t announce_sequence;
    uint16_t synced_sequence;
    uint16_t request_sequence;
    uint8_t has_to_respond;         // to a Delay_Req
    uint8_t reserved;
    uint32_t request_ts;
    uint8_t request[34];            // its header
} ptp_clock_t;

void ptp_init(AES67_PTR(ptp_clock_t) ptp, AES67_PTR(const uint8_t) mac_addr,
              int32_t is_follower_only, uint32_t now);
// Starts again if this is a change; only one of domain loses the lock
void ptp_configure(AES67_PTR(ptp_clock_t) ptp, uint8_t domain, int32_t is_follower_only, uint32_t now);
// the network has changed
void ptp_restart(AES67_PTR(ptp_clock_t) ptp, uint32_t now);

void ptp_receive(AES67_PTR(ptp_clock_t) ptp, AES67_PTR(const uint8_t) data, uint32_t length,
                 uint32_t ts);
// True if there is a message to send. Call this at least every millisecond or so, until
// there is not.
int32_t ptp_poll(AES67_PTR(ptp_clock_t) ptp, uint32_t now, AES67_PTR(ptp_message_t) message);
void ptp_sent(AES67_PTR(ptp_clock_t) ptp, uint32_t ts);

// True if there is a PTP time to follow: that of a master to which we are locked, or were,
// or our own if there is no other.
int32_t ptp_is_valid(AES67_PTR(const ptp_clock_t) ptp, uint32_t now);
void ptp_get_reference(AES67_PTR(const ptp_clock_t) ptp, AES67_PTR(aes67_ptp_reference_t) reference);
void ptp_get_grandmaster(AES67_PTR(const ptp_clock_t) ptp, AES67_PTR(uint8_t) id);

#ifdef __XC__
}
#endif
