// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

/*
 * The manager's sessions, and fast connect. Host only, with the XMOS headers stubbed.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "aes67_session.h"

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

static const uint8_t group[4] = {239, 69, 1, 2}, address[4] = {10, 0, 0, 5};
static const aes67_time_source_info_t source = {{0, 1, 2, 0xff, 0xfe, 3, 4, 5}, 0, 1, 0};

// what we send, we can receive, with the longest packets that fit
static void test_senders(void) {
    static const uint32_t rates[] = {44100, 48000, 88200, 96000, 176400, 192000};

    for (int r = 0; r < 6; r++)
        for (uint32_t bits = 16; bits <= 32; bits += 8)
            for (uint32_t channels = 1; channels <= AES67_MAX_CHANNELS_PER_SENDER; channels++) {
                aes67_sender_slot_t slot;
                aes67_core_session_t session;
                char sdp[512];
                aes67_status_t status = aes67_sender_slot_init(&slot, "a sender", group, bits, channels, rates[r], 77);

                if (rates[r] > 96000 && bits == 32 && channels == 8) { // too much for 250 us in a frame
                    CHECK(status == AES67_STATUS_BAD_PACKET_LENGTH && !slot.is_advertising, "status %d", status);
                    continue;
                }
                CHECK(status == AES67_STATUS_OK, "%u Hz %u bits %u channels: %d", rates[r], bits, channels, status);
                CHECK(aes67_sender_slot_update(&slot, rates[r], address, &source), "no change");
                CHECK(slot.session.session_version == 78, "version %u", slot.session.session_version);
                CHECK(!aes67_sender_slot_update(&slot, rates[r], address, &source), "a change");

                const uint32_t frames = slot.session.frames_per_packet, multiple = rates[r] / 44100;
                const uint32_t size = frames * channels * (bits / 8) + AES67_CORE_HEADERS_MAX;

                CHECK(size <= AES67_FRAME_MAX, "%u octets", size);
                CHECK(frames == 48 * multiple || frames == 12 * multiple, "%u frames", frames);

                const uint32_t length = aes67_core_write_sdp(&slot.session, sdp, sizeof(sdp));

                CHECK(length && aes67_session_parse(sdp, length, &session) == AES67_STATUS_OK, "parse");
                CHECK(aes67_session_check(&session) == AES67_STATUS_OK, "check");
                CHECK(session.frames_per_packet == frames && session.channel_count == channels &&
                          session.sample_rate == rates[r] && session.sample_size == bits / 8,
                      "%u Hz %u bits %u channels: %u frames, not %u", rates[r], bits, channels,
                      session.frames_per_packet, frames);

                // another rate, of the same sender
                CHECK(aes67_sender_slot_update(&slot, 48000, address, &source) == (rates[r] != 48000), "rate");
            }

    aes67_sender_slot_t slot;
    CHECK(aes67_sender_slot_init(&slot, "x", group, 20, 2, 48000, 1) == AES67_STATUS_INVALID_SAMPLE_SIZE, "20 bits");
    CHECK(aes67_sender_slot_init(&slot, "x", group, 24, 0, 48000, 1) == AES67_STATUS_INVALID_CHANNEL_COUNT, "0");
    CHECK(aes67_sender_slot_init(&slot, "x", address, 24, 2, 48000, 1) == AES67_STATUS_INVALID_SDP_ADDRESS, "unicast");
    CHECK(!slot.is_advertising, "advertising");
}

static const char sdp_format[] = "v=0\r\no=- 1 1 IN IP4 10.0.0.5\r\ns=%s\r\nc=IN IP4 %s/32\r\nt=0 0\r\n"
                                 "m=audio 5004 RTP/AVP 97\r\na=rtpmap:97 L24/%d/%d\r\n%s%s";
#define DIRECT "a=ts-refclk:ptp=IEEE1588-2008:00-01-02-FF-FE-03-04-05:0\r\na=mediaclk:direct=0\r\n"

static aes67_status_t check(const char *address, int rate, const char *clock) {
    char sdp[1024];
    aes67_core_session_t session;
    const int length = snprintf(sdp, sizeof(sdp), sdp_format, "x", address, rate, 2, "a=ptime:1\r\n", clock);
    const aes67_status_t status = aes67_session_parse(sdp, (uint32_t)length, &session);

    return status == AES67_STATUS_OK ? aes67_session_check(&session) : status;
}

static void test_checks(void) {
    CHECK(check("239.1.2.3", 48000, DIRECT) == AES67_STATUS_OK, "good");
    CHECK(check("10.1.2.3", 48000, DIRECT) == AES67_STATUS_INVALID_SDP_ADDRESS, "unicast");
    CHECK(check("239.1.2.3", 32000, DIRECT) == AES67_STATUS_INVALID_SAMPLE_RATE, "rate");
    CHECK(check("239.1.2.3", 48000, "") == AES67_STATUS_INVALID_SESSION_DESCRIPTION, "no clock");
}

// the channels and packet time are those the description gives
static void test_formats(void) {
    static const struct {
        const char *text;
        uint32_t us;
        aes67_status_t status;
    } times[] = {
        {"", 1000, AES67_STATUS_OK}, // the default
        {"a=ptime:1\r\n", 1000, AES67_STATUS_OK},
        {"a=ptime:0.25\r\n", 250, AES67_STATUS_OK},
        {"a=ptime:0.333\r\n", 333, AES67_STATUS_OK},
        {"a=ptime:4\r\n", 4000, AES67_STATUS_OK},
        {"a=ptime:0.125\r\n", 125, AES67_STATUS_BAD_PACKET_LENGTH},
    };

    for (size_t i = 0; i < sizeof(times) / sizeof(times[0]); i++)
        for (int channels = 1; channels <= 8; channels++) {
            char sdp[1024];
            aes67_core_session_t session;
            const int length = snprintf(sdp, sizeof(sdp), sdp_format, "x", "239.1.2.3", 48000, channels,
                                        times[i].text, DIRECT);

            CHECK(aes67_session_parse(sdp, (uint32_t)length, &session) == AES67_STATUS_OK, "parse");
            CHECK(session.channel_count == channels && session.packet_time_us == times[i].us &&
                      session.frames_per_packet == (times[i].us * 48 + 500) / 1000,
                  "%d channels, %u us: %u, %u frames", channels, times[i].us, session.packet_time_us,
                  session.frames_per_packet);
            const int fits = session.frames_per_packet * (uint32_t)channels * 3 <= AES67_FRAME_MAX;
            CHECK(aes67_session_check(&session) == (fits ? times[i].status : AES67_STATUS_BAD_PACKET_LENGTH),
                  "%d channels, %u us: %d", channels, times[i].us, aes67_session_check(&session));
        }
}

static void test_same_stream(void) {
    aes67_core_session_t a = {.name = "a", .session_version = 1, .sample_rate = 48000, .channel_count = 2}, b = a;

    b.session_version = 2;
    b.gm_id[3] = 9;
    CHECK(aes67_session_is_same_stream(&a, &b), "a new version, with another master");
    b.channel_count = 4;
    CHECK(!aes67_session_is_same_stream(&a, &b), "more channels");
    b = a;
    b.dest_addr[3] = 1;
    CHECK(!aes67_session_is_same_stream(&a, &b), "another group");
}

static void test_fast_connect(void) {
    aes67_receiver_slot_t slots[NUM_AES67_RECEIVERS];
    aes67_fast_connect_image_t image, again;

    memset(slots, 0, sizeof(slots));
    for (int id = 0; id < NUM_AES67_RECEIVERS; id += 2) {
        slots[id].has_session = slots[id].is_joined = 1;
        slots[id].is_permanent = id == 0;
        slots[id].last_seen = 12;
        slots[id].session.sample_rate = 48000 + (uint32_t)id;
        strcpy(slots[id].subscription, "a stream");
    }
    // one with a subscription that has not been met
    strcpy(slots[1].subscription, "another");

    aes67_fast_connect_save(slots, 6000, &image);
    CHECK(aes67_fast_connect_is_valid(&image), "not valid");
    CHECK(image.link_offset_us == 6000, "link offset %u", image.link_offset_us);
    for (int id = 0; id < NUM_AES67_RECEIVERS; id++) {
        CHECK(image.slots[id].has_session == slots[id].has_session && !image.slots[id].is_joined &&
                  image.slots[id].is_permanent == slots[id].is_permanent &&
                  memcmp(&image.slots[id].session, &slots[id].session, sizeof(slots[id].session)) == 0,
              "slot %d", id);
    }

    // the flash is only written if this differs
    slots[0].last_seen++;
    aes67_fast_connect_save(slots, 6000, &again);
    CHECK(memcmp(&image, &again, sizeof(image)) == 0, "a needless change");
    aes67_fast_connect_save(slots, 3000, &again);
    CHECK(memcmp(&image, &again, sizeof(image)) != 0, "the same");
    image.link_offset_us = 3000;
    CHECK(!aes67_fast_connect_is_valid(&image), "another link offset");
    aes67_fast_connect_set_link_offset(&image, 3000);
    CHECK(aes67_fast_connect_is_valid(&image), "not valid");
    CHECK(memcmp(&image, &again, sizeof(image)) == 0, "more than the link offset changed");

    // damaged, or erased
    ((uint8_t *)&image)[sizeof(image) - 5] ^= 1;
    CHECK(!aes67_fast_connect_is_valid(&image), "damaged");
    memset(&image, 0xff, sizeof(image));
    CHECK(!aes67_fast_connect_is_valid(&image), "erased");
}

int main(void) {
    test_senders();
    test_checks();
    test_formats();
    test_same_stream();
    test_fast_connect();
    printf("%d failures\n", failures);
    return failures != 0;
}
