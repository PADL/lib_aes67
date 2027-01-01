// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

/*
 * When a receiver's samples are heard, from the packets to the word clock's edges, as the link
 * offset changes. Host only, with the XMOS headers stubbed.
 */

#include <stdio.h>
#include <string.h>
#include <xs1.h>

#include "aes67_internal.h"

static int failures;

#define CHECK(condition, ...)                                                  \
    do {                                                                       \
        if (!(condition)) {                                                    \
            failures++;                                                        \
            printf("FAILED %s:%d: ", __func__, __LINE__);                      \
            printf(__VA_ARGS__);                                               \
            printf("\n");                                                      \
        }                                                                      \
    } while (0)

#define START_SECONDS 1000
#define TRANSIT (XS1_TIMER_KHZ / 10) // 100 us, a switch or two

static aes67_core_session_t session;
static aes67_core_sender_t sender;
static uint32_t ticks_hi;  // not zero, so that the timer wraps
static uint64_t frame;     // since the start
static uint16_t sequence;

// the tile's timer at a frame
static uint32_t timer_at(uint64_t at) {
    return ticks_hi + (uint32_t)(at * XS1_TIMER_HZ / session.sample_rate);
}

static uint32_t index_at(uint64_t at) {
    return (uint32_t)((uint64_t)START_SECONDS * session.sample_rate + at);
}

static void publish_clock(void) {
    const uint64_t nanoseconds = frame * 1000000000 / session.sample_rate;
    const aes67_ptp_reference_t reference = {
        .local_ts = timer_at(frame),
        .seconds_lo = START_SECONDS + (uint32_t)(nanoseconds / 1000000000),
        .nanoseconds = (uint32_t)(nanoseconds % 1000000000),
    };
    aes67_clock_map_t map;

    aes67_clock_map_init(&map, &reference, session.sample_rate, reference.local_ts, 1);
    aes67_media_clock_publish(&aes67_media_clock, &map);
}

// Each sample is its own index, less the top bit, and is never zero.
static void receive_packet(uint64_t first) {
    uint8_t packet[AES67_FRAME_MAX];
    uint8_t *p = packet + sender.length;
    const uint32_t timestamp = index_at(first);

    memcpy(packet, sender.headers, sender.length);
    uint8_t *rtp = p - 12;
    rtp[2] = (uint8_t)(sequence >> 8);
    rtp[3] = (uint8_t)sequence;
    sequence++;
    for (int i = 0; i < 4; i++)
        rtp[4 + i] = (uint8_t)(timestamp >> (24 - 8 * i));
    for (uint32_t i = 0; i < session.frames_per_packet; i++)
        for (uint32_t ch = 0; ch < session.channel_count; ch++)
            for (int shift = 16; shift >= 0; shift -= 8)
                *p++ = (uint8_t)((timestamp + i) >> shift);
    aes67_receivers_handle_frame(packet, (uint32_t)(p - packet), timer_at(frame) + TRANSIT);
}

// Runs for some frames. Every sample heard must be `latency` frames late. Returns how many
// frames were silent, and where the last of them was.
static uint32_t run(uint32_t frames, uint32_t latency, uint32_t *last_silent) {
    uint32_t silent = 0, wrong = 0;

    *last_silent = 0;
    for (uint32_t i = 0; i < frames; i++, frame++) {
        int32_t samples[2];

        if (frame % (session.sample_rate / 100) == 0)
            publish_clock();
        aes67_media_clock_number_edge(&aes67_media_clock, timer_at(frame));
        aes67_get_receiver_samples(0, samples, 2);
        if (samples[0] == 0) {
            silent++;
            *last_silent = i;
        } else if (((uint32_t)samples[0] >> 8) != ((index_at(frame) - latency) & 0xffffff) || samples[1] != samples[0]) {
            wrong++;
        }
        if (frame % (session.sample_rate / 1000) == 0)
            aes67_receivers_poll(timer_at(frame));
        // a packet is sent when it is complete
        if ((frame + 1) % session.frames_per_packet == 0)
            receive_packet(frame + 1 - session.frames_per_packet);
    }
    CHECK(wrong == 0, "%u Hz %u us: %u of %u frames were not %u late", session.sample_rate, session.packet_time_us,
          wrong, frames, latency);
    return silent;
}

static void test_link_offsets(uint32_t rate, const char *packet_time, uint32_t packet_time_us,
                              const uint32_t *offsets, size_t count) {
    static const uint8_t mac[6] = {2, 0, 0, 0, 0, 1};
    const uint32_t ms = rate / 1000, packet_ms = packet_time_us > 1000 ? packet_time_us / 1000 : 1;
    uint32_t last_silent;
    char sdp[512];

    const int length = snprintf(sdp, sizeof(sdp),
                                "v=0\r\no=- 1 1 IN IP4 10.0.0.5\r\ns=x\r\nc=IN IP4 239.1.2.3/32\r\nt=0 0\r\n"
                                "m=audio 5004 RTP/AVP 97\r\na=rtpmap:97 L24/%u/2\r\na=ptime:%s\r\n"
                                "a=ts-refclk:ptp=IEEE1588-2008:00-01-02-FF-FE-03-04-05:0\r\na=mediaclk:direct=0\r\n",
                                rate, packet_time);
    CHECK(aes67_core_parse_sdp(sdp, (uint32_t)length, &session) == AES67_CORE_OK, "parse");
    CHECK(session.packet_time_us == packet_time_us, "%u us", session.packet_time_us);
    CHECK(aes67_core_sender_init(&sender, &session, mac, session.src_addr, 34), "sender");

    frame = 0;
    ticks_hi = 0xff000000;
    memset(&aes67_media_clock, 0, sizeof(aes67_media_clock));
    aes67_receivers_set_link_offset(offsets[0]);
    aes67_receiver_configure(0, &session);

    for (size_t i = 0; i < count; i++) {
        const uint32_t latency = (offsets[i] / 1000 + packet_ms) * ms;

        aes67_receivers_set_link_offset(offsets[i]);
        aes67_receivers_poll(timer_at(frame));
        // the silence lasts until what has since come is heard
        const uint32_t silent = run(rate / 5, latency, &last_silent);
        CHECK(silent != 0 && last_silent <= latency + 2 * packet_ms * ms, "%u Hz %s ms to %u us: silent until %u ms",
              rate, packet_time, offsets[i], last_silent / ms);
        // and no more is lost
        CHECK(run(rate, latency, &last_silent) == 0, "%u Hz %s ms at %u us: silence", rate, packet_time, offsets[i]);
        CHECK(aes67_receiver_state(0) == AES67_STREAM_STATE_ENABLED, "state %u", aes67_receiver_state(0));
    }
    aes67_receiver_configure(0, NULL);
    aes67_receivers_poll(timer_at(frame));
}

int main(void) {
    static const uint32_t at_48k[] = {3000, 20000, 6000, 20000, 3000}, at_96k[] = {3000, 6000, 9000, 3000};

    test_link_offsets(48000, "1", 1000, at_48k, 5);
    test_link_offsets(48000, "0.25", 250, at_48k, 5);
    test_link_offsets(48000, "4", 4000, at_48k, 1);
    test_link_offsets(96000, "1", 1000, at_96k, 4);
    test_link_offsets(96000, "0.25", 250, at_96k, 4);

    // what can be set, and that longer packets do not overrun the ring
    CHECK(aes67_rx_ring_max_link_offset(48000) == 20000, "%u", aes67_rx_ring_max_link_offset(48000));
    CHECK(aes67_rx_ring_max_link_offset(96000) == 9333, "%u", aes67_rx_ring_max_link_offset(96000));
    CHECK(aes67_rx_ring_max_link_offset(44100) >= 20000, "%u", aes67_rx_ring_max_link_offset(44100));
    CHECK(aes67_rx_ring_link_offset(20000, 1000, 48000) == 1008, "%u", aes67_rx_ring_link_offset(20000, 1000, 48000));
    CHECK(aes67_rx_ring_link_offset(20000, 4000, 48000) == 1008, "%u", aes67_rx_ring_link_offset(20000, 4000, 48000));
    CHECK(aes67_rx_ring_link_offset(20000, 1000, 96000) == 992, "%u", aes67_rx_ring_link_offset(20000, 1000, 96000));

    printf("%d failures\n", failures);
    return failures != 0;
}
