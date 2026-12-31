// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

#include <string.h>
#include <xs1.h>

#include "aes67_internal.h"

#if AES67_METERING
extern int32_t aes67_input_peaks[AES67_NUM_MEDIA_INPUTS];
#endif

void
aes67_media_clock_edge(uint32_t local_ts) {
    aes67_media_clock_number_edge(&aes67_media_clock, local_ts);
}

#if NUM_AES67_SENDERS != 0

#define RTP_HEADER_LENGTH 12

typedef struct _sender {
    aes67_core_session_t session;   // its sample rate is 0 if there is none
    aes67_core_sender_t headers;
    aes67_tx_cursor_t cursor;
    uint32_t ssrc;
    uint16_t sequence;
    aes67_tx_ring_t ring;
} sender_t;

static sender_t senders[NUM_AES67_SENDERS];

void
aes67_sender_configure(int32_t id, const aes67_core_session_t *session, const uint8_t *mac_addr, uint32_t random) {
    sender_t *sender = &senders[id];
    const int was_active = sender->session.sample_rate != 0;

    sender->session = *session;
    if (session->sample_rate == 0 ||
        !aes67_core_sender_init(&sender->headers, session, mac_addr, session->src_addr, DSCP_RTP)) {
        sender->session.sample_rate = 0;
        sender->ring.channel_count = 0;
        return;
    }
    if (!was_active) {
        // RFC 3550 Section 5.1: these should be random
        sender->ssrc = random * 0x9e3779b9u;
        sender->sequence = (uint16_t)(sender->ssrc >> 8);
    }
    sender->cursor.running = 0;
    sender->ring.channel_count = session->channel_count;
}

void
aes67_sender_set_clock(aes67_clock_map_t *map, uint32_t server_now, uint32_t called, uint32_t returned) {
    static uint32_t offset, shortest = UINT32_MAX;
    const uint32_t elapsed = returned - called;

    // the tiles' timers have one source but started at different times. the server read
    // its own about halfway through the call; the quickest one says best when
    if (elapsed < shortest) {
        shortest = elapsed;
        offset = called + elapsed / 2 - server_now;
    }
    map->local_ts += offset;
    aes67_media_clock_publish(&aes67_media_clock, map);
}

static inline void
write_32(uint8_t *p, uint32_t value) {
    p[0] = (uint8_t)(value >> 24);
    p[1] = (uint8_t)(value >> 16);
    p[2] = (uint8_t)(value >> 8);
    p[3] = (uint8_t)value;
}

uint32_t
aes67_sender_next_frame(int32_t id, uint8_t *frame) {
    sender_t *sender = &senders[id];
    const aes67_core_session_t *session = &sender->session;
    const aes67_media_clock_t *clock = &aes67_media_clock;
    uint8_t *rtp = &frame[sender->headers.length - RTP_HEADER_LENGTH];
    uint32_t timestamp;

    if (session->sample_rate == 0 || session->sample_rate != clock->maps[clock->current & 1].rate)
        return 0;
    if (!aes67_tx_ring_read(&sender->ring, &sender->cursor, session->frames_per_packet, session->channel_count,
                            session->encoding, &rtp[RTP_HEADER_LENGTH], &timestamp))
        return 0;

    memcpy(frame, sender->headers.headers, sender->headers.length);
    timestamp += session->clock_offset;
    rtp[2] = (uint8_t)(sender->sequence >> 8);
    rtp[3] = (uint8_t)sender->sequence;
    write_32(&rtp[4], timestamp);
    write_32(&rtp[8], sender->ssrc);
    sender->sequence++;

    return sender->headers.length + session->frames_per_packet * session->channel_count * session->sample_size;
}

void
aes67_submit_sender_samples(int32_t id, const int32_t *samples, size_t len) {
    if (!is_valid_sender_id(id))
        return;

    aes67_tx_ring_write(&senders[id].ring, &aes67_media_clock, samples, len);
#if AES67_METERING
    int32_t *peaks = &aes67_input_peaks[id * AES67_MAX_CHANNELS_PER_SENDER];

    for (size_t ch = 0; ch < len && ch < AES67_MAX_CHANNELS_PER_SENDER; ch++) {
        const int32_t sample = samples[ch];
        const int32_t magnitude = sample == INT32_MIN ? INT32_MAX : sample < 0 ? -sample : sample;

        if (magnitude > peaks[ch])
            peaks[ch] = magnitude;
    }
#endif
}

#endif // NUM_AES67_SENDERS != 0
