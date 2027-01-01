// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

#include <string.h>

#include "aes67_core.h"
#include "audio_ring.h"

#define BARRIER() __asm__ volatile("" ::: "memory")

/*
 * Samples are left justified in 32 bits.
 */

static inline int32_t
decode(const uint8_t *p, uint32_t encoding) {
    switch (encoding) {
    case AES67_CORE_L16:
        return (int32_t)((uint32_t)p[0] << 24 | (uint32_t)p[1] << 16);
    case AES67_CORE_L24:
        return (int32_t)((uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8);
    case AES67_CORE_L32:
        return (int32_t)((uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]);
    default: // AM824: a label, then 24 bits
        return (int32_t)((uint32_t)p[1] << 24 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 8);
    }
}

static inline uint32_t
sample_size(uint32_t encoding) {
    return encoding == AES67_CORE_L16 ? 2 : encoding == AES67_CORE_L24 ? 3 : 4;
}

#define LEAST_PACKET_TIME 1000 // microseconds, as far as the link offset goes

// This leaves a third of a millisecond for a sender whose clock is ahead of ours.
static uint32_t
max_link_offset_frames(uint32_t rate) {
    return AES67_RX_RING_FRAMES - rate / 3000;
}

uint32_t
aes67_rx_ring_link_offset(uint32_t link_offset_us, uint32_t packet_time_us, uint32_t rate) {
    const uint32_t delay_us = link_offset_us + (packet_time_us > LEAST_PACKET_TIME ? packet_time_us : LEAST_PACKET_TIME);
    const uint32_t frames = rate / 100 * delay_us / 10000, max_frames = max_link_offset_frames(rate);

    return frames < max_frames ? frames : max_frames;
}

uint32_t
aes67_rx_ring_max_link_offset(uint32_t rate) {
    return max_link_offset_frames(rate) * 10000 / (rate / 100) - LEAST_PACKET_TIME;
}

void
aes67_rx_ring_clear(aes67_rx_ring_t *ring, uint32_t generation) {
    ring->channel_count = 0;
    BARRIER();
    memset(ring->frames, 0, sizeof(ring->frames));
    BARRIER();
    ring->cleared = generation;
}

// Frames that are contiguous in the ring. As decode() is inlined, there is a loop for each
// encoding.
static inline void
write_frames(int32_t *restrict frame,
             const uint8_t *restrict payload,
             uint32_t frame_count,
             uint32_t channel_count,
             uint32_t encoding) {
    const uint32_t size = sample_size(encoding);
    const uint32_t channels = channel_count > AES67_RING_CHANNELS ? AES67_RING_CHANNELS : channel_count;

    for (; frame_count != 0; frame_count--, frame += AES67_RING_CHANNELS, payload += size * channel_count) {
        const uint8_t *p = payload;

        for (uint32_t ch = 0; ch < channels; ch++, p += size)
            frame[ch] = decode(p, encoding);
    }
}

// As write_frames(), for the most common encoding, when the payload is aligned and each frame
// is whole words: four samples are three words.
static void
write_frames_l24_words(int32_t *restrict frame,
                       const uint32_t *restrict p,
                       uint32_t frame_count,
                       uint32_t channels) {
    for (; frame_count != 0; frame_count--, frame += AES67_RING_CHANNELS - channels) {
        for (uint32_t ch = 0; ch < channels; ch += 4, p += 3, frame += 4) {
            const uint32_t a = __builtin_bswap32(p[0]), b = __builtin_bswap32(p[1]), c = __builtin_bswap32(p[2]);

            frame[0] = (int32_t)(a & ~0xffu);
            frame[1] = (int32_t)(a << 24 | (b >> 16) << 8);
            frame[2] = (int32_t)(b << 16 | (c >> 24) << 8);
            frame[3] = (int32_t)(c << 8);
        }
    }
}

// One frame in so many is metered, as more would take a third of the receiver's time. Each
// packet starts at the next of them, so that no frequency can always be missed.
#define METER_INTERVAL 4

// The complement of a negative sample stands for its magnitude: it is one less, but there is
// always one.
static void
meter_frames(const int32_t *restrict frame,
             uint32_t first,
             uint32_t frame_count,
             uint32_t channels,
             int32_t *restrict peaks) {
    for (uint32_t ch = 0; ch < channels; ch++) {
        const int32_t *p = &frame[first * AES67_RING_CHANNELS + ch];
        int32_t peak = peaks[ch];

        for (uint32_t i = first; i < frame_count; i += METER_INTERVAL, p += METER_INTERVAL * AES67_RING_CHANNELS) {
            const int32_t magnitude = *p ^ (*p >> 31);

            if (magnitude > peak)
                peak = magnitude;
        }
        peaks[ch] = peak;
    }
}

static void
write_contiguous(int32_t *frame,
                 const uint8_t *payload,
                 uint32_t frame_count,
                 uint32_t channel_count,
                 uint32_t encoding,
                 uint32_t first_metered,
                 int32_t *peaks) {
    switch (encoding) {
    case AES67_CORE_L16:
        write_frames(frame, payload, frame_count, channel_count, AES67_CORE_L16);
        break;
    case AES67_CORE_L24:
        if (((uintptr_t)payload & 3) == 0 && (channel_count == 4 || channel_count == 8))
            write_frames_l24_words(frame, (const uint32_t *)(const void *)payload, frame_count, channel_count);
        else
            write_frames(frame, payload, frame_count, channel_count, AES67_CORE_L24);
        break;
    case AES67_CORE_L32:
        write_frames(frame, payload, frame_count, channel_count, AES67_CORE_L32);
        break;
    default:
        write_frames(frame, payload, frame_count, channel_count, AES67_CORE_AM824);
        break;
    }
    if (peaks != NULL)
        meter_frames(frame, first_metered, frame_count,
                     channel_count > AES67_RING_CHANNELS ? AES67_RING_CHANNELS : channel_count, peaks);
}

void
aes67_rx_ring_write(aes67_rx_ring_t *ring,
                    const aes67_media_clock_t *clock,
                    uint32_t timestamp,
                    uint32_t link_offset,
                    const uint8_t *payload,
                    uint32_t frame_count,
                    uint32_t channel_count,
                    uint32_t encoding,
                    int32_t *peaks) {
    if (!clock->running || ring->cleared != clock->generation)
        return;

    // The frame being read, and the next, which may be by the time this is written,
    // are too late. A slot is free once the frame a ring's length earlier is read.
    const uint32_t first = clock->index - link_offset + 2;
    int32_t skip = (int32_t)(first - timestamp);

    if (skip > 0) {
        if ((uint32_t)skip > frame_count)
            skip = (int32_t)frame_count;
        ring->late += (uint32_t)skip;
        timestamp += (uint32_t)skip;
        payload += (uint32_t)skip * channel_count * sample_size(encoding);
        frame_count -= (uint32_t)skip;
    }

    const int32_t room = (int32_t)(first + AES67_RX_RING_FRAMES - 3 - timestamp);

    if (room < (int32_t)frame_count) {
        const uint32_t fit = room > 0 ? (uint32_t)room : 0;

        ring->early += frame_count - fit;
        frame_count = fit;
    }

    // to the end of the ring, then from its start
    while (frame_count != 0) {
        const uint32_t start = timestamp % AES67_RX_RING_FRAMES;
        const uint32_t rest = AES67_RX_RING_FRAMES - start;
        const uint32_t count = frame_count < rest ? frame_count : rest;

        write_contiguous(ring->frames[start], payload, count, channel_count, encoding, ring->first_metered, peaks);
        timestamp += count;
        payload += count * channel_count * sample_size(encoding);
        frame_count -= count;
    }
    ring->first_metered = (ring->first_metered + 1) % METER_INTERVAL;
}

size_t
aes67_rx_ring_read(aes67_rx_ring_t *ring,
                   const aes67_media_clock_t *clock,
                   uint32_t link_offset,
                   int32_t *samples,
                   size_t len) {
    size_t channels = 0, ch;

    if (clock->running && ring->cleared == clock->generation) {
        int32_t *frame = ring->frames[(clock->index - link_offset) % AES67_RX_RING_FRAMES];

        channels = ring->channel_count;
        for (ch = 0; ch < len && ch < channels; ch++)
            samples[ch] = frame[ch];
        for (size_t i = 0; i < AES67_RING_CHANNELS; i++)
            frame[i] = 0;
    }
    for (ch = channels; ch < len; ch++)
        samples[ch] = 0;

    return channels;
}

void
aes67_tx_ring_write(aes67_tx_ring_t *ring, const aes67_media_clock_t *clock, const int32_t *samples, size_t len) {
    const uint32_t index = clock->index;

    if (!clock->running || ring->channel_count == 0) {
        ring->written = 0;
        return;
    }

    int32_t *frame = ring->frames[index % AES67_TX_RING_FRAMES];

    for (size_t ch = 0; ch < AES67_RING_CHANNELS; ch++)
        frame[ch] = ch < len ? samples[ch] : 0;

    if (index != ring->next)
        ring->written = 0;
    BARRIER();
    ring->next = index + 1;
    if (ring->written < AES67_TX_RING_FRAMES)
        ring->written++;
}

int32_t
aes67_tx_ring_read(const aes67_tx_ring_t *ring,
                   aes67_tx_cursor_t *cursor,
                   uint32_t frame_count,
                   uint32_t channel_count,
                   uint32_t encoding,
                   uint8_t *payload,
                   uint32_t *timestamp) {
    // in this order: the writer changes `next` first
    const uint32_t written = ring->written;
    BARRIER();
    const uint32_t next = ring->next;
    const uint32_t size = sample_size(encoding);

    if (written < frame_count)
        return 0;

    uint32_t ahead = next - cursor->next;

    // half the ring is left for the writer to go on while this packet is copied
    if (!cursor->running || ahead > AES67_TX_RING_FRAMES / 2 + frame_count || ahead > written) {
        cursor->next = next - next % frame_count;
        cursor->running = 1;
        return 0;
    }
    if (ahead < frame_count)
        return 0;

    for (uint32_t i = 0; i < frame_count; i++) {
        const int32_t *frame = ring->frames[(cursor->next + i) % AES67_TX_RING_FRAMES];

        for (uint32_t ch = 0; ch < channel_count; ch++) {
            const uint32_t sample = ch < AES67_RING_CHANNELS ? (uint32_t)frame[ch] : 0;

            for (uint32_t octet = 0; octet < size; octet++)
                *payload++ = (uint8_t)(sample >> (24 - 8 * octet));
        }
    }

    *timestamp = cursor->next;
    cursor->next += frame_count;
    return 1;
}
