// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

#pragma once

/*
 * The media clock: which sample of the PTP timescale a word clock edge is, and the
 * reference that steers the word clock onto it.
 *
 *  - The IO task publishes a map from the tile's timer to the sample index, that
 *    is, seconds since the PTP epoch times the sample rate (AES67-2018 Clause 7.4).
 *  - The task that sees the word clock calls aes67_media_clock_edge() at each edge
 *    of it, which numbers the edge. Streams are read and written by that number;
 *    the clock does not depend on there being any.
 *  - The servo compares the time of an edge with the map, and adjusts the reference
 *    frequency given to the PLL that makes the word clock, so that edges fall
 *    where samples do.
 *
 * This is C, with neither ports nor timers, so that it can be tested on a host. A
 * media clock belongs to a tile, and has one task publishing and one numbering.
 */

#include <stddef.h>
#include <stdint.h>

#ifdef __XC__
#define AES67_PTR(type) type *unsafe
#define AES67_SHARED        // XC has no volatile members, and leaves these to C
extern "C" {
#else
#define AES67_PTR(type) type *
#define AES67_SHARED volatile
#endif

#define AES67_TICKS_PER_SECOND 100000000

// Local time to sample index; words only, as it crosses tiles.
typedef struct _aes67_clock_map {
    uint32_t local_ts;      // tile timer
    uint32_t index_hi;      // sample index at local_ts
    uint32_t index_lo;
    uint32_t fraction;      // Q32
    uint32_t increment;     // samples per tick, Q41
    uint32_t rate;
    uint32_t valid;         // there is a PTP time to follow
} aes67_clock_map_t;

// PTP time at a local time; adjust is the rate of PTP time to that of the timer, less one
typedef struct _aes67_ptp_reference {
    uint32_t local_ts;
    uint32_t seconds_hi;
    uint32_t seconds_lo;
    uint32_t nanoseconds;
    int32_t adjust;         // Q30
} aes67_ptp_reference_t;

void aes67_clock_map_init(AES67_PTR(aes67_clock_map_t) map,
                          AES67_PTR(const aes67_ptp_reference_t) reference,
                          uint32_t rate, uint32_t now, int32_t is_valid);

typedef struct _aes67_media_clock {
    // written by the publisher
    aes67_clock_map_t maps[2];
    AES67_SHARED uint32_t current;      // the map to use, while the other is written
    // written at each edge
    AES67_SHARED uint32_t index;        // of the latest edge
    AES67_SHARED uint32_t index_hi;
    AES67_SHARED uint32_t edge_ts;
    AES67_SHARED uint32_t edge_count;
    AES67_SHARED uint32_t running;      // index is valid
    AES67_SHARED uint32_t generation;   // changes when the index jumps
    uint32_t mismatches;
    uint32_t offsets;
} aes67_media_clock_t;

// this tile's
#ifndef __XC__
extern aes67_media_clock_t aes67_media_clock;
#endif
AES67_PTR(aes67_media_clock_t) aes67_media_clock_get(void);

void aes67_media_clock_publish(AES67_PTR(aes67_media_clock_t) media_clock,
                               AES67_PTR(const aes67_clock_map_t) map);

// The sample index now, whether or not there are edges. False if there is no PTP time.
int32_t aes67_media_clock_now(AES67_PTR(const aes67_media_clock_t) media_clock, uint32_t local_ts,
                              AES67_PTR(uint32_t) index_hi, AES67_PTR(uint32_t) index_lo);

// Numbers the word clock edge at `local_ts`. True if the clock is running.
int32_t aes67_media_clock_number_edge(AES67_PTR(aes67_media_clock_t) media_clock, uint32_t local_ts);

/*
 * The reference is 1/50 of 48 kHz (or of 44.1 kHz) whatever the sample rate, so that
 * the PLL needs no reconfiguration.
 */
#define AES67_PLL_REFERENCE_DIVIDER 50

typedef struct _aes67_clock_servo {
    // reference half period: ticks, and a fraction of one, Q32
    uint32_t half_period;
    uint32_t half_period_fraction;
    // status
    uint32_t is_locked;
    uint32_t lock_counter;
    uint32_t unlock_counter;
    int32_t phase_error;            // of a sample, Q32, averaged: positive if edges are late
    int32_t correction;             // of the frequency, Q30, beside PTP's own
    // state
    int32_t integral;               // Q30, with 8 further bits
    uint32_t last_edge_count;
    uint32_t good_updates;
    uint32_t bad_updates;
} aes67_clock_servo_t;

// ticks between updates, about 21 ms
#define AES67_SERVO_PERIOD (1 << 21)

void aes67_clock_servo_init(AES67_PTR(aes67_clock_servo_t) servo, uint32_t rate);

// `adjust` is that of the PTP reference from which the clock's map was made
void aes67_clock_servo_update(AES67_PTR(aes67_clock_servo_t) servo,
                              AES67_PTR(const aes67_media_clock_t) media_clock, int32_t adjust);

#ifdef __XC__
}
#endif
