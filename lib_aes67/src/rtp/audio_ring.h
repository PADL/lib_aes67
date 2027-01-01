// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

#pragma once

/*
 * Audio addressed by the media clock: a frame's place in the ring is its sample
 * index, so neither lost nor reordered packets move the others, and nothing need be
 * kept in step. Each ring has one task writing and one reading.
 */

#include <stddef.h>
#include <stdint.h>

#include "media_clock.h"

#ifdef __XC__
extern "C" {
#endif

// powers of two
#ifndef AES67_RX_RING_FRAMES
#define AES67_RX_RING_FRAMES 1024
#endif
#define AES67_TX_RING_FRAMES 256 // at 96 kHz, 2.6 ms
#define AES67_RING_CHANNELS 8

typedef struct _aes67_rx_ring {
    // written by the receiver
    volatile uint32_t channel_count;    // 0: silent
    volatile uint32_t cleared;          // the generation of the clock this is valid for
    uint32_t late;                      // frames
    uint32_t early;
    uint32_t first_metered;             // of the next packet's frames
    // each frame is zeroed once read, so that what does not arrive is silent
    int32_t frames[AES67_RX_RING_FRAMES][AES67_RING_CHANNELS];
} aes67_rx_ring_t;

// A link offset is counted from when a packet is complete, one of less than 1 ms counting as
// 1 ms. This is how many frames after its own time a sample is then heard, which is no more than
// the ring can hold.
uint32_t aes67_rx_ring_link_offset(uint32_t link_offset_us, uint32_t packet_time_us, uint32_t rate);
// The longest that the ring can hold of packets of up to 1 ms, in microseconds.
uint32_t aes67_rx_ring_max_link_offset(uint32_t rate);

// Silences the ring, and readies it for the clock's generation.
void aes67_rx_ring_clear(AES67_PTR(aes67_rx_ring_t) ring, uint32_t generation);

// Writes a packet's audio, to be read link_offset frames after its own time. The
// peak of each channel is accumulated, from one frame in four, if `peaks` is not null.
void aes67_rx_ring_write(AES67_PTR(aes67_rx_ring_t) ring, AES67_PTR(const aes67_media_clock_t) clock,
                         uint32_t timestamp, uint32_t link_offset,
                         AES67_PTR(const uint8_t) payload, uint32_t frame_count,
                         uint32_t channel_count, uint32_t encoding, AES67_PTR(int32_t) peaks);

// The frame for the clock's latest edge; what the stream lacks is zeroed. Returns the
// number of channels it has.
size_t aes67_rx_ring_read(AES67_PTR(aes67_rx_ring_t) ring, AES67_PTR(const aes67_media_clock_t) clock,
                          uint32_t link_offset, AES67_PTR(int32_t) samples, size_t len);

typedef struct _aes67_tx_ring {
    volatile uint32_t channel_count;    // 0: not sending
    volatile uint32_t next;             // index after the last frame written
    volatile uint32_t written;          // frames written consecutively up to it, saturating
    int32_t frames[AES67_TX_RING_FRAMES][AES67_RING_CHANNELS];
} aes67_tx_ring_t;

void aes67_tx_ring_write(AES67_PTR(aes67_tx_ring_t) ring, AES67_PTR(const aes67_media_clock_t) clock,
                         AES67_PTR(const int32_t) samples, size_t len);

typedef struct _aes67_tx_cursor {
    uint32_t next;                      // timestamp of the next packet
    uint32_t running;
} aes67_tx_cursor_t;

// Reads the next packet's audio, once it has all been written. Packets start at
// multiples of their length on the media clock. Returns true if there is one, and its
// timestamp; a ring that was overrun, or has stopped, is resumed at the latest.
int32_t aes67_tx_ring_read(AES67_PTR(const aes67_tx_ring_t) ring, AES67_PTR(aes67_tx_cursor_t) cursor,
                           uint32_t frame_count, uint32_t channel_count, uint32_t encoding,
                           AES67_PTR(uint8_t) payload, AES67_PTR(uint32_t) timestamp);

#ifdef __XC__
}
#endif
