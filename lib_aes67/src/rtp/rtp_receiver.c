// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

#include <string.h>
#include <xs1.h>

#include "aes67_internal.h"

#if AES67_METERING
extern int32_t aes67_output_peaks[AES67_NUM_MEDIA_OUTPUTS];
#endif

#if NUM_AES67_RECEIVERS != 0

// without a packet for this long, a stream has stopped
#define STREAM_TIMEOUT (XS1_TIMER_HZ / 10)

typedef struct _receiver {
    // written by the IO task; odd while it does so
    volatile uint32_t version;
    aes67_core_session_t session;   // its sample rate is 0 if there is none
    // written by the receiver
    volatile uint32_t state;        // aes67_stream_state_t
    volatile uint32_t link_offset;  // frames
    uint32_t link_offset_us;        // that which link_offset was made from
    uint32_t seen_version;
    uint32_t active;
    uint32_t last_packet;
    aes67_core_session_t current;
    aes67_core_receiver_t core;
    aes67_rx_ring_t ring;
} receiver_t;

static receiver_t receivers[NUM_AES67_RECEIVERS];
// written by the IO task
static volatile uint32_t link_offset_us = AES67_LINK_OFFSET_US;

void
aes67_receiver_configure(int32_t id, const aes67_core_session_t *session) {
    receiver_t *receiver = &receivers[id];

    receiver->version++;
    COMPILER_BARRIER();
    if (session != NULL)
        receiver->session = *session;
    else
        memset(&receiver->session, 0, sizeof(receiver->session));
    COMPILER_BARRIER();
    receiver->version++;
}

uint8_t
aes67_receiver_state(int32_t id) {
    const receiver_t *receiver = &receivers[id];

    return receiver->version == receiver->seen_version ? receiver->state : AES67_STREAM_STATE_UPDATING;
}

void
aes67_receivers_set_link_offset(uint32_t new_link_offset_us) {
    link_offset_us = new_link_offset_us;
}

// The ring's generation is made one the clock does not have, so nothing is read or written
// until aes67_receivers_poll() has cleared it.
static void
silence(receiver_t *receiver) {
    receiver->ring.channel_count = 0;
    receiver->ring.cleared = aes67_media_clock.generation - 1;
}

static void
update_link_offset(receiver_t *receiver) {
    const aes67_core_session_t *session = &receiver->current;

    receiver->link_offset_us = link_offset_us;
    receiver->link_offset =
        aes67_rx_ring_link_offset(receiver->link_offset_us, session->packet_time_us, session->sample_rate);
}

static void
update_session(receiver_t *receiver) {
    const uint32_t version = receiver->version;

    if (version == receiver->seen_version || (version & 1))
        return;

    COMPILER_BARRIER();
    receiver->current = receiver->session;
    COMPILER_BARRIER();
    if (receiver->version != version)
        return; // it changed again; the next poll will find it

    aes67_core_session_t *session = &receiver->current;

    silence(receiver);
    receiver->active = session->sample_rate != 0;

    if (receiver->active) {
        aes67_core_receiver_init(&receiver->core, session);
        update_link_offset(receiver);
        receiver->state = AES67_STREAM_STATE_POTENTIAL;
    } else {
        receiver->state = AES67_STREAM_STATE_DISABLED;
    }
    receiver->seen_version = version;
}

void
aes67_receivers_poll(uint32_t now) {
    for (size_t id = 0; id < NUM_AES67_RECEIVERS; id++) {
        receiver_t *receiver = &receivers[id];
        const uint32_t generation = aes67_media_clock.generation;

        update_session(receiver);
        if (!receiver->active)
            continue;
        if (receiver->link_offset_us != link_offset_us) {
            silence(receiver);
            update_link_offset(receiver);
        }

        // what was received by a clock that has since jumped is in the wrong place
        if (receiver->ring.cleared != generation) {
            const uint32_t channels = receiver->current.channel_count;

            aes67_rx_ring_clear(&receiver->ring, generation);
            receiver->ring.channel_count =
                channels > AES67_MAX_CHANNELS_PER_RECEIVER ? AES67_MAX_CHANNELS_PER_RECEIVER : channels;
        }
        if (receiver->state == AES67_STREAM_STATE_ENABLED && now - receiver->last_packet > STREAM_TIMEOUT)
            receiver->state = AES67_STREAM_STATE_POTENTIAL;
    }
}

// Whether a frame may be the session's. The core checks everything, but takes some microseconds
// to, and all the streams' frames come to each receiver. Rather than be exact, this leaves what
// is not plain IPv4 to the core.
static inline int
may_match(const aes67_core_session_t *session, const uint8_t *frame) {
    const uint8_t *dest_addr = &frame[14 + 16], *dest_port = &frame[14 + 20 + 2];

    if (frame[12] != 0x08 || frame[13] != 0x00 || frame[14] != 0x45)
        return 1;
    return dest_addr[3] == session->dest_addr[3] && dest_addr[2] == session->dest_addr[2] &&
           dest_addr[1] == session->dest_addr[1] && dest_addr[0] == session->dest_addr[0] &&
           (dest_port[0] << 8 | dest_port[1]) == session->dest_port;
}

void
aes67_receivers_handle_frame(const uint8_t *frame, uint32_t length, uint32_t now) {
    const aes67_media_clock_t *clock = &aes67_media_clock;
    const uint32_t rate = clock->maps[clock->current & 1].rate;
    uint32_t index_hi, index_lo;

    if (length < AES67_CORE_HEADERS_MAX - 4)
        return;
    // a stream is heard only once there is a clock to place it by
    if (!aes67_media_clock_now(clock, now, &index_hi, &index_lo))
        return;

    // two receivers may have the same stream
    for (size_t id = 0; id < NUM_AES67_RECEIVERS; id++) {
        receiver_t *receiver = &receivers[id];
        const aes67_core_session_t *session = &receiver->current;
        aes67_core_packet_t packet;

        if (!receiver->active || session->sample_rate != rate || !may_match(session, frame))
            continue;
        if (!aes67_core_receive(&receiver->core, frame, length, index_hi, index_lo, &packet))
            continue;

        receiver->last_packet = now;
        receiver->state = AES67_STREAM_STATE_ENABLED;
        aes67_rx_ring_write(&receiver->ring, clock, packet.timestamp, receiver->link_offset,
                            &frame[packet.payload_offset], packet.frame_count, session->channel_count,
                            session->encoding,
#if AES67_METERING
                            &aes67_output_peaks[id * AES67_MAX_CHANNELS_PER_RECEIVER]
#else
                            NULL
#endif
        );
    }
}

size_t
aes67_get_receiver_samples(int32_t id, int32_t *samples, size_t len) {
    receiver_t *receiver = &receivers[id];

    if (!is_valid_receiver_id(id)) {
        for (size_t ch = 0; ch < len; ch++)
            samples[ch] = 0;
        return 0;
    }

    return aes67_rx_ring_read(&receiver->ring, &aes67_media_clock, receiver->link_offset, samples, len);
}

#endif // NUM_AES67_RECEIVERS != 0
