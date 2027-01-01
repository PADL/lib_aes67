// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

/*
 * The media clock and the audio rings, with a simulated PLL and PTP. Host only.
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "aes67_core.h"
#include "audio_ring.h"
#include "media_clock.h"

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

static double gaussian(void) {
    double sum = 0;
    for (int i = 0; i < 12; i++)
        sum += rand() / (double)RAND_MAX;
    return sum - 6;
}

// against 128 bit arithmetic, at times including today's
static void test_map(void) {
    static const uint32_t rates[] = {44100, 48000, 88200, 96000, 176400, 192000};
    static const uint64_t times[] = {1, 1000, 1800000000, 4294967295u, 5000000000};

    for (size_t i = 0; i < 6; i++)
        for (size_t j = 0; j < 5; j++)
            for (int k = 0; k < 2000; k++) {
                const int32_t elapsed = (rand() - RAND_MAX / 2) % 500000000;
                const int32_t adjust = (rand() - RAND_MAX / 2) % 200000;
                const uint32_t ns = (uint32_t)rand() % 1000000000, local = (uint32_t)rand() * 2u;
                const aes67_ptp_reference_t reference = {local, times[j] >> 32, (uint32_t)times[j], ns, adjust};
                aes67_clock_map_t map;

                if (times[j] == 1 && elapsed < -50000000)
                    continue;
                aes67_clock_map_init(&map, &reference, rates[i], local + (uint32_t)elapsed, 1);
                const __int128 e = (__int128)elapsed * 10;
                const __int128 t = (__int128)times[j] * 1000000000 + ns + e + ((e * adjust) >> 30);
                const uint64_t index = (uint64_t)(t * rates[i] / 1000000000);
                const uint64_t got = (uint64_t)map.index_hi << 32 | map.index_lo;
                const uint32_t fraction = (uint32_t)(((t * rates[i] % 1000000000) << 32) / 1000000000);
                CHECK(got == index && fraction == map.fraction, "rate %u: %llu, not %llu", rates[i],
                      (unsigned long long)got, (unsigned long long)index);
                const double increment = rates[i] / 1e8 * (1 + adjust / 1073741824.0);
                CHECK(fabs(map.increment / 2199023255552.0 / increment - 1) < 5e-9, "increment");
            }
}

/*
 * The whole loop: a tile whose oscillator is wrong, a PTP master with jitter, a PLL
 * that follows the reference with a bandwidth of 14 Hz and an unknown phase, and its
 * word clock's edges.
 */
typedef struct {
    double ppm;             // of the tile's oscillator
    double jitter;          // of Sync, seconds
    uint32_t rate;
    double step_at;         // a new master, whose time differs, or 0
    double gap_at;          // no edges for half a second
} scenario_t;

static void test_loop(const char *name, scenario_t s) {
    static aes67_media_clock_t clock;
    aes67_clock_servo_t servo;
    aes67_ptp_reference_t reference = {0};
    const double tick = 1e-8 / (1 + s.ppm * 1e-6);  // true seconds per tick
    const double duration = 90, base = s.rate % 44100 ? 48000 : 44100;
    const double divider = AES67_PLL_REFERENCE_DIVIDER * (s.rate / base);
    double epoch = 1800000000.25;   // PTP time at true time 0
    double pll_phase = 0.37, pll_speed = 1;   // of the word clock, in samples
    double reference_phase = 0;     // in samples of the word clock
    double next_sync = 0.1, next_publish = 0, next_servo = 0, last_sync = 0;
    double adjust = 0, offset = 0, worst = 0, settled = 0, sum = 0, slowest = 1, fastest = 1;
    const double step = 1 / (double)s.rate;
    uint32_t jumps = 0, last_generation = 0, wrong = 0, measured = 0;
    int have_sync = 0;

    memset(&clock, 0, sizeof(clock));
    aes67_clock_servo_init(&servo, s.rate);
    double t = 0;
    while (t < duration) {
        // one period of the word clock at a time
        t += step / pll_speed;
        if (s.step_at && t >= s.step_at && epoch < 1800000001)
            epoch += 3600.000123;
        const uint32_t now = (uint32_t)(uint64_t)(t / tick);
        if (t >= next_sync) {
            const double noise = s.jitter * gaussian();
            const double raw = (tick * 1e8 - 1) + (noise - offset) / (t - last_sync);
            adjust = have_sync > 1 ? adjust + (raw - adjust) / 32 : have_sync ? raw : 0;
            offset = noise;
            last_sync = t;
            have_sync++;
            const double ptp = t + noise;
            const double whole = floor(ptp);
            // epoch apart, to keep a double's precision
            const double fraction = ptp - whole + (epoch - floor(epoch));
            reference.local_ts = now;
            reference.seconds_lo = (uint32_t)(floor(epoch) + whole + floor(fraction));
            reference.nanoseconds = (uint32_t)((fraction - floor(fraction)) * 1e9);
            reference.adjust = (int32_t)(adjust * 1073741824.0);
            next_sync += 0.125;
        }
        if (t >= next_publish) {
            aes67_clock_map_t map;
            aes67_clock_map_init(&map, &reference, s.rate, now, have_sync > 8);
            aes67_media_clock_publish(&clock, &map);
            next_publish += 0.01;
        }
        if (t >= next_servo) {
            aes67_clock_servo_update(&servo, &clock, reference.adjust);
            next_servo += AES67_SERVO_PERIOD * tick;
        }
        // the reference's phase, and a second order PLL following it
        const double half = servo.half_period + servo.half_period_fraction / 4294967296.0;
        const double speed = divider / s.rate / (2 * half * tick);
        const double dt = step;
        const double w = 2 * M_PI * 14;
        reference_phase += s.rate * speed * dt;
        pll_phase += s.rate * pll_speed * dt;
        const double lag = (reference_phase + 0.37 - pll_phase) / s.rate;
        static double integral;
        if (t < 2 * step)
            integral = 0;
        integral += w * w / 4 * lag * dt;
        pll_speed = 1 + w * lag + integral;
        // where the edge truly is, against the grid of samples
        const double position = (t + (epoch - floor(epoch))) * s.rate;
        const double phase = position - floor(position + 0.5);
        if (!(s.gap_at && t > s.gap_at && t < s.gap_at + 0.5))
            aes67_media_clock_number_edge(&clock, now);
        if (clock.generation != last_generation) {
            last_generation = clock.generation;
            jumps++;
        }
        const double since = s.step_at && t > s.step_at ? t - s.step_at : t;
        if (since > 25) {
            const uint32_t expected =
                (uint32_t)((uint64_t)floor(epoch) * s.rate + (uint64_t)(int64_t)floor(position + 0.5));
            measured++;
            if (fabs(phase) > worst)
                worst = fabs(phase);
            sum += phase * phase;
            const int in_gap = s.gap_at && t > s.gap_at && t < s.gap_at + 0.5 + 8 * step;
            if (clock.index != expected && !in_gap)
                wrong++;
            if (speed < slowest)
                slowest = speed;
            if (speed > fastest)
                fastest = speed;
        } else if (since > 1 && fabs(phase) > 1 / 8.0) {
            settled = since;
        }
    }
    const double us = 1e6 / s.rate;
    printf("%-22s settles in %4.1f s, then %5.2f us rms, %5.2f us worst; wander %.2f ppm; %u jumps; locks %u unlocks %u\n",
           name, settled, sqrt(sum / measured) * us, worst * us, (fastest - slowest) * 1e6, jumps, servo.lock_counter,
           servo.unlock_counter);
    CHECK(settled < 20, "%s: settled after %.1f s", name, settled);
    CHECK(worst < 0.4, "%s: %.2f samples off", name, worst);
    CHECK(wrong == 0, "%s: %u edges misnumbered", name, wrong);
    CHECK(servo.is_locked, "%s: not locked", name);
    CHECK(jumps == 1 + (s.step_at != 0) + (s.gap_at != 0), "%s: %u jumps", name, jumps);
}

static void clock_at(aes67_media_clock_t *clock, uint32_t index) {
    clock->running = 1;
    clock->index = index;
}

static void put_packet(uint8_t *payload, uint32_t index, uint32_t frames, uint32_t channels) {
    for (uint32_t i = 0; i < frames; i++)
        for (uint32_t ch = 0; ch < channels; ch++) {
            const uint32_t value = ((index + i) << 3 | ch) & 0xffffff;
            *payload++ = (uint8_t)(value >> 16);
            *payload++ = (uint8_t)(value >> 8);
            *payload++ = (uint8_t)value;
        }
}

static void test_rx_ring(void) {
    static aes67_rx_ring_t ring;
    aes67_media_clock_t clock = {0};
    uint8_t payload[48 * 8 * 3];
    int32_t samples[10], peaks[8] = {0};
    const uint32_t link = 144, start = 0xfffffc00;
    uint32_t heard = 0, silent = 0;

    clock.generation = 3;
    clock_at(&clock, start);
    CHECK(aes67_rx_ring_read(&ring, &clock, link, samples, 10) == 0, "not cleared");
    aes67_rx_ring_clear(&ring, 3);
    ring.channel_count = 8;

    for (uint32_t now = start; now != start + 48000; now++) {
        clock_at(&clock, now);
        aes67_rx_ring_read(&ring, &clock, link, samples, 10);
        const uint32_t playing = now - link, packet = (playing - start) / 48;
        for (uint32_t ch = 0; ch < 10; ch++) {
            const int32_t expected =
                (int32_t)(playing - start) < 0 || packet % 10 == 7 || ch >= 8 ? 0 : (int32_t)(playing << 11 | ch << 8);
            CHECK(samples[ch] == expected, "at %u channel %u: %x, not %x", now - start, ch, samples[ch], expected);
            if (ch < 8 && expected)
                heard++;
            else
                silent++;
        }
        // a packet is sent when it is complete; some are lost, others change places
        if ((now + 1 - start) % 48 == 0) {
            uint32_t index = now + 1 - 48;
            const uint32_t n = (index - start) / 48;
            if (n % 10 == 3)
                index += 48;
            else if (n % 10 == 4)
                index -= 48;
            if (n % 10 != 7) {
                put_packet(payload, index, 48, 8);
                aes67_rx_ring_write(&ring, &clock, index, link, payload, 48, 8, AES67_CORE_L24, peaks);
            }
        }
    }
    CHECK(ring.late == 0 && ring.early == 0, "late %u early %u", ring.late, ring.early);
    CHECK(heard > 300000 && silent != 0, "heard %u", heard);
    CHECK(peaks[0] > 0x5b00000, "peak %x", peaks[0]);

    // at and beyond both ends of the ring
    aes67_rx_ring_clear(&ring, 3);
    clock_at(&clock, 5000);
    put_packet(payload, 5000 - link - 46, 48, 8);
    aes67_rx_ring_write(&ring, &clock, 5000 - link - 46, link, payload, 48, 8, AES67_CORE_L24, NULL);
    CHECK(ring.late == 48, "late %u", ring.late);
    aes67_rx_ring_write(&ring, &clock, 5000 - link - 45, link, payload, 48, 8, AES67_CORE_L24, NULL);
    CHECK(ring.late == 48 + 47, "late %u", ring.late);
    aes67_rx_ring_write(&ring, &clock, 5000 - link + 1023 - 40, link, payload, 48, 8, AES67_CORE_L24, NULL);
    CHECK(ring.early == 48 - 40, "early %u", ring.early);
    aes67_rx_ring_write(&ring, &clock, 5000 + 100000, link, payload, 48, 8, AES67_CORE_L24, NULL);
    CHECK(ring.early == 48 + 48 - 40, "early %u", ring.early);

    // one frame in four is metered, so a peak in any place is found within four packets
    for (uint32_t at = 0; at < 48; at++) {
        uint32_t found = 0;

        memset(payload, 0, sizeof(payload));
        payload[(at * 8 + 5) * 3] = 0x40;
        for (uint32_t n = 0; n < 4; n++) {
            memset(peaks, 0, sizeof(peaks));
            aes67_rx_ring_write(&ring, &clock, 5000, link, payload, 48, 8, AES67_CORE_L24, peaks);
            found += peaks[5] == 0x40000000;
            CHECK(peaks[4] == 0 && peaks[6] == 0, "another channel's peak");
        }
        CHECK(found == 1, "a peak at %u found %u times", at, found);
    }

    // every encoding
    static const uint8_t octets[] = {0x81, 0x23, 0x45, 0x67, 0x80, 0, 0, 0};
    static const struct {
        uint32_t encoding;
        int32_t first;
    } encodings[] = {{AES67_CORE_L16, (int32_t)0x81230000},
                     {AES67_CORE_L24, (int32_t)0x81234500},
                     {AES67_CORE_L32, (int32_t)0x81234567},
                     {AES67_CORE_AM824, 0x23456700}};
    for (size_t i = 0; i < 4; i++) {
        aes67_rx_ring_clear(&ring, 3);
        ring.channel_count = 2;
        ring.first_metered = 0;
        memset(peaks, 0, sizeof(peaks));
        clock_at(&clock, 100);
        aes67_rx_ring_write(&ring, &clock, 50, 100, octets, 1, 2, encodings[i].encoding, peaks);
        clock_at(&clock, 150);
        CHECK(aes67_rx_ring_read(&ring, &clock, 100, samples, 2) == 2 && samples[0] == encodings[i].first, "%x",
              samples[0]);
        // of a negative sample, one less
        CHECK(peaks[0] == (encodings[i].first ^ (encodings[i].first >> 31)), "peak %x", peaks[0]);
        aes67_rx_ring_read(&ring, &clock, 100, samples, 2);
        CHECK(samples[0] == 0, "read twice");
    }
}

static void test_tx_ring(void) {
    static aes67_tx_ring_t ring;
    aes67_media_clock_t clock = {0};
    aes67_tx_cursor_t cursor = {0};
    uint8_t payload[48 * 2 * 3], expected[48 * 2 * 3];
    uint32_t timestamp, last = 0, packets = 0, gaps = 0, index = 0xffffe000;

    ring.channel_count = 2;
    for (uint32_t i = 0; i < 100000; i++, index++) {
        if (i == 50000)
            index += 12345; // the clock jumped
        clock_at(&clock, index);
        const int32_t samples[2] = {(int32_t)(index << 11), (int32_t)(index << 11 | 1 << 8)};
        aes67_tx_ring_write(&ring, &clock, samples, 2);
        // polled irregularly, once not at all for longer than the ring is
        if (i % 7 != 0 || (i > 80000 && i < 80400))
            continue;
        while (aes67_tx_ring_read(&ring, &cursor, 48, 2, AES67_CORE_L24, payload, &timestamp)) {
            if (packets == 0)
                CHECK(timestamp % 48 == 0, "timestamp %u", timestamp);
            put_packet(expected, timestamp, 48, 2);
            CHECK(memcmp(payload, expected, sizeof(payload)) == 0, "packet at %u (%u)", timestamp, i);
            if (packets++ && timestamp != last + 48)
                gaps++;
            last = timestamp;
        }
    }
    CHECK(gaps == 3 || gaps == 2, "%u gaps", gaps);
    CHECK(packets > 2050, "%u packets", packets);
}

int main(void) {
    test_map();
    test_rx_ring();
    test_tx_ring();
    test_loop("48 kHz", (scenario_t){.ppm = 0, .jitter = 0, .rate = 48000});
    test_loop("+80 ppm, 100 ns jitter", (scenario_t){.ppm = 80, .jitter = 100e-9, .rate = 48000});
    test_loop("-80 ppm, 1 us jitter", (scenario_t){.ppm = -80, .jitter = 1e-6, .rate = 48000});
    test_loop("96 kHz, 1 us jitter", (scenario_t){.ppm = 30, .jitter = 1e-6, .rate = 96000});
    test_loop("44.1 kHz", (scenario_t){.ppm = 30, .jitter = 100e-9, .rate = 44100});
    test_loop("new master at 30 s", (scenario_t){.ppm = 30, .jitter = 100e-9, .rate = 48000, .step_at = 30});
    test_loop("no edges at 40 s", (scenario_t){.ppm = 30, .jitter = 100e-9, .rate = 48000, .gap_at = 40});
    printf("clock_test: %d failures\n", failures);
    return failures != 0;
}
