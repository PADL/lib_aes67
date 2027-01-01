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

typedef struct _ptp_message {
    uint32_t is_event;      // report the time it was sent with ptp_sent()
    uint32_t length;
    uint8_t data[PTP_MESSAGE_MAX];
} ptp_message_t;

// of padl::ptp::OrdinaryClock, and more than it is on XS2A, as a host's is larger: see core/aes67_ptp.cpp
#define PTP_CLOCK_SIZE 864

typedef struct _ptp_clock {
    uint8_t domain;
    uint32_t last_ts;               // the timer when last polled, and the nanoseconds that it stood for
    int64_t last_ns;
    int64_t storage[PTP_CLOCK_SIZE / 8];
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
