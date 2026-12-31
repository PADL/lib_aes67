// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

#include "media_clock.h"

#define NS_PER_SECOND 1000000000

#define BARRIER() __asm__ volatile("" ::: "memory")

aes67_media_clock_t aes67_media_clock;

aes67_media_clock_t *
aes67_media_clock_get(void) {
    return &aes67_media_clock;
}

void
aes67_clock_map_init(aes67_clock_map_t *map,
                     const aes67_ptp_reference_t *reference,
                     uint32_t rate,
                     uint32_t now,
                     int32_t is_valid) {
    // the reference is never more than a few seconds old, so this does not overflow
    const int64_t elapsed = (int64_t)(int32_t)(now - reference->local_ts) * 10;
    int64_t ns = reference->nanoseconds + elapsed + ((elapsed * reference->adjust) >> 30);
    int64_t seconds = (int64_t)((uint64_t)reference->seconds_hi << 32 | reference->seconds_lo);

    while (ns < 0) {
        ns += NS_PER_SECOND;
        seconds--;
    }
    while (ns >= NS_PER_SECOND) {
        ns -= NS_PER_SECOND;
        seconds++;
    }

    // seconds and nanoseconds apart, as the product of the whole would overflow
    const uint64_t samples = (uint64_t)ns * rate;
    const uint64_t index = (uint64_t)seconds * rate + samples / NS_PER_SECOND;
    // 2^41 / 10^8 = 21990.23255552
    const uint64_t nominal = ((uint64_t)rate << 41) / AES67_TICKS_PER_SECOND;

    map->local_ts = now;
    map->index_hi = (uint32_t)(index >> 32);
    map->index_lo = (uint32_t)index;
    map->fraction = (uint32_t)(((samples % NS_PER_SECOND) << 32) / NS_PER_SECOND);
    map->increment = (uint32_t)(nominal + (((int64_t)nominal * reference->adjust) >> 30));
    map->rate = rate;
    map->valid = is_valid && rate != 0;
}

// The index at a time near the map's, Q32
static inline int64_t
interpolate(const aes67_clock_map_t *map, uint32_t local_ts) {
    const int32_t elapsed = (int32_t)(local_ts - map->local_ts);

    return (int64_t)map->fraction + (((int64_t)elapsed * map->increment) >> 9);
}

void
aes67_media_clock_publish(aes67_media_clock_t *clock, const aes67_clock_map_t *map) {
    const uint32_t next = clock->current ^ 1;

    // publishing is so rare that a reader is done with this one
    clock->maps[next] = *map;
    BARRIER();
    clock->current = next;
}

int32_t
aes67_media_clock_now(const aes67_media_clock_t *clock, uint32_t local_ts, uint32_t *index_hi, uint32_t *index_lo) {
    const aes67_clock_map_t *map = &clock->maps[clock->current & 1];
    const uint64_t index =
        ((uint64_t)map->index_hi << 32 | map->index_lo) + (uint64_t)(interpolate(map, local_ts) >> 32);

    *index_hi = (uint32_t)(index >> 32);
    *index_lo = (uint32_t)index;
    return map->valid;
}

// a jump must be seen at this many edges, and an offset of one sample for longer: it
// may be noise while the servo is settling
#define JUMP_EDGES 8
#define OFFSET_EDGES 65536

int32_t
aes67_media_clock_number_edge(aes67_media_clock_t *clock, uint32_t local_ts) {
    const aes67_clock_map_t *map = &clock->maps[clock->current & 1];

    if (!map->valid) {
        clock->running = 0;
        clock->edge_ts = local_ts;
        clock->edge_count++;
        return 0;
    }

    const int64_t position = interpolate(map, local_ts) + 0x80000000;
    const uint32_t expected = map->index_lo + (uint32_t)(position >> 32);
    uint32_t index = clock->index + 1;
    const int32_t difference = (int32_t)(expected - index);

    if (difference == 0 && clock->running) {
        clock->mismatches = 0;
        clock->offsets = 0;
    } else if (!clock->running) {
        index = expected;
        clock->mismatches = 0;
        clock->offsets = 0;
        clock->generation++;
    } else if (difference > 1 || difference < -1) {
        if (++clock->mismatches >= JUMP_EDGES) {
            index = expected;
            clock->mismatches = 0;
            clock->generation++;
        }
    } else {
        clock->mismatches = 0;
        if (++clock->offsets >= OFFSET_EDGES) {
            index = expected;
            clock->offsets = 0;
        }
    }

    // the high word is that of the index nearest the map's
    const uint64_t base = (uint64_t)map->index_hi << 32 | map->index_lo;
    clock->index_hi = (uint32_t)((base + (int32_t)(index - map->index_lo)) >> 32);
    clock->index = index;
    clock->edge_ts = local_ts;
    clock->edge_count++;
    BARRIER();
    clock->running = 1;
    return 1;
}

/*
 * A proportional and integral controller. The phase settles exponentially, over a
 * time constant long enough that the PLL (whose loop bandwidth is above 10 Hz) is
 * at rest in comparison, and that jitter in the arrival of Sync messages is
 * averaged.
 *
 * The error is a fraction of a sample, so its gain depends on the rate. With e in
 * seconds, the frequency is changed by e / PHASE_TIME plus the integral of
 * e / (PHASE_TIME * INTEGRAL_TIME).
 */
#define PHASE_TIME 2        // seconds
#define INTEGRAL_TIME 20    // seconds
#define UPDATE_RATE 48      // per second: 10^8 / 2^21, rounded

#define INTEGRAL_BITS 8
#define INTEGRAL_MAX (((1 << 30) / 10000 * 2) << INTEGRAL_BITS)    // 200 ppm

#define LOCK_ERROR (1 << 28)        // 1/16 of a sample, averaged
#define UNLOCK_ERROR (1 << 30)      // 1/4 of a sample
#define LOCK_UPDATES UPDATE_RATE
#define UNLOCK_UPDATES 5

static void
set_half_period(aes67_clock_servo_t *servo, uint32_t base_rate, int32_t speed) {
    // ticks, Q32
    const uint64_t nominal = ((uint64_t)AES67_TICKS_PER_SECOND * AES67_PLL_REFERENCE_DIVIDER << 31) / base_rate;
    // a faster clock has a shorter period; the square of the speed is negligible
    const uint64_t half_period = nominal - (((int64_t)(nominal >> 10) * speed) >> 20);

    servo->half_period = (uint32_t)(half_period >> 32);
    servo->half_period_fraction = (uint32_t)half_period;
}

static uint32_t
base_rate(uint32_t rate) {
    return rate != 0 && rate % 44100 == 0 ? 44100 : 48000;
}

void
aes67_clock_servo_init(aes67_clock_servo_t *servo, uint32_t rate) {
    servo->is_locked = 0;
    servo->lock_counter = 0;
    servo->unlock_counter = 0;
    servo->phase_error = 0;
    servo->correction = 0;
    servo->integral = 0;
    servo->last_edge_count = 0;
    servo->good_updates = 0;
    servo->bad_updates = 0;
    set_half_period(servo, base_rate(rate), 0);
}

void
aes67_clock_servo_update(aes67_clock_servo_t *servo, const aes67_media_clock_t *clock, int32_t adjust) {
    const aes67_clock_map_t *map = &clock->maps[clock->current & 1];
    const uint32_t edge_count = clock->edge_count;
    const int is_measured = map->valid && edge_count != servo->last_edge_count;
    int32_t proportional = 0;

    servo->last_edge_count = edge_count;

    if (is_measured) {
        // how far past a sample's time the edge was, or, if negative, before it
        const int32_t error = (int32_t)(uint32_t)interpolate(map, clock->edge_ts);
        // Q32 of a sample to Q30 of a second
        const int32_t seconds = error / (int32_t)(map->rate * 4);

        // Sync's jitter must not look like the loss of lock
        servo->phase_error += (error >> 4) - (servo->phase_error >> 4);
        // seconds is less than 2^14 at any rate, so there are bits to spare
        proportional = seconds / PHASE_TIME;
        servo->integral += (seconds * (1 << INTEGRAL_BITS)) / (PHASE_TIME * INTEGRAL_TIME * UPDATE_RATE);
        if (servo->integral > INTEGRAL_MAX)
            servo->integral = INTEGRAL_MAX;
        else if (servo->integral < -INTEGRAL_MAX)
            servo->integral = -INTEGRAL_MAX;
    }

    const int32_t magnitude = servo->phase_error < 0 ? -servo->phase_error : servo->phase_error;

    if (!servo->is_locked) {
        servo->bad_updates = 0;
        servo->good_updates = is_measured && magnitude < LOCK_ERROR ? servo->good_updates + 1 : 0;
        if (servo->good_updates >= LOCK_UPDATES) {
            servo->is_locked = 1;
            servo->lock_counter++;
        }
    } else {
        servo->good_updates = 0;
        servo->bad_updates = !is_measured || magnitude > UNLOCK_ERROR ? servo->bad_updates + 1 : 0;
        if (servo->bad_updates >= UNLOCK_UPDATES) {
            servo->is_locked = 0;
            servo->unlock_counter++;
        }
    }

    servo->correction = proportional + (servo->integral >> INTEGRAL_BITS);
    // samples are made at the rate of PTP time, not the tile's
    set_half_period(servo, base_rate(map->rate), adjust + servo->correction);
}
