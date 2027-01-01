// SPDX-License-Identifier: MIT
// Copyright (c) 2027 PADL Software Pty Ltd. All rights reserved.

/*
 * ptp.h's interface to statusbar-aes67's PTP clock, which counts nanoseconds in 64 bits and not ticks of
 * the timer in 32
 */

#include <stddef.h>
#include <stdint.h>

extern "C" {
#include "ptp.h"
}

#include "padl/ptp/ptp_clock.hpp"

#include <algorithm>
#include <cstring>
#include <memory>
#include <new>

using Clock = padl::ptp::OrdinaryClock<padl::ptp::AveragingEstimator>;

static_assert(sizeof(Clock) <= sizeof(ptp_clock_t::storage));
static_assert(alignof(Clock) <= alignof(ptp_clock_t));

static constexpr int32_t NS_PER_TICK = 10;

static Clock &
clock_of(ptp_clock_t *ptp) {
    return *std::launder(reinterpret_cast<Clock *>(ptp->storage));
}

static const Clock &
clock_of(const ptp_clock_t *ptp) {
    return *std::launder(reinterpret_cast<const Clock *>(ptp->storage));
}

// within 21 s of the last time passed to advance()
static int64_t
to_ns(const ptp_clock_t *ptp, uint32_t ts) {
    return ptp->last_ns + int64_t{(int32_t)(ts - ptp->last_ts)} * NS_PER_TICK;
}

static int64_t
advance(ptp_clock_t *ptp, uint32_t now) {
    ptp->last_ns = to_ns(ptp, now);
    ptp->last_ts = now;
    return ptp->last_ns;
}

void
ptp_init(ptp_clock_t *ptp, const uint8_t *mac_addr, int32_t is_follower_only, uint32_t now) {
    padl::ptp::ClockConfig config{.is_follower_only = is_follower_only != 0, .is_ptp_timescale = true};
    std::array<uint8_t, 6> address;

    std::copy_n(mac_addr, address.size(), address.begin());
    config.identity = padl::ptp::make_clock_identity(address);
    std::memset(ptp, 0, sizeof(*ptp));
    ptp->last_ts = now;
    std::construct_at(reinterpret_cast<Clock *>(ptp->storage), config, 0);
}

void
ptp_configure(ptp_clock_t *ptp, uint8_t domain, int32_t is_follower_only, uint32_t now) {
    clock_of(ptp).configure(domain, is_follower_only != 0, advance(ptp, now));
    ptp->domain = domain;
}

void
ptp_restart(ptp_clock_t *ptp, uint32_t now) {
    clock_of(ptp).restart(advance(ptp, now));
}

void
ptp_receive(ptp_clock_t *ptp, const uint8_t *data, uint32_t length, uint32_t ts) {
    clock_of(ptp).receive({data, length}, to_ns(ptp, ts));
}

int32_t
ptp_poll(ptp_clock_t *ptp, uint32_t now, ptp_message_t *message) {
    const auto out = clock_of(ptp).poll(advance(ptp, now));

    if (!out)
        return 0;
    static_assert(sizeof(out->data) <= sizeof(message->data));
    message->is_event = out->is_event;
    message->length = (uint32_t)out->size;
    std::memcpy(message->data, out->data.data(), sizeof(out->data));
    return 1;
}

void
ptp_sent(ptp_clock_t *ptp, uint32_t ts) {
    clock_of(ptp).sent(to_ns(ptp, ts));
}

int32_t
ptp_is_valid(const ptp_clock_t *ptp, uint32_t) {
    // at the time that ptp_get_reference() gives
    return clock_of(ptp).time(ptp->last_ns).has_value();
}

void
ptp_get_reference(const ptp_clock_t *ptp, aes67_ptp_reference_t *reference) {
    const auto map = clock_of(ptp).time(ptp->last_ns).value_or(padl::ptp::TimeMap{.local = ptp->last_ns});
    const auto time = padl::ptp::to_timestamp(map.at(ptp->last_ns));

    reference->local_ts = ptp->last_ts;
    reference->seconds_hi = time.seconds_high;
    reference->seconds_lo = time.seconds_low;
    reference->nanoseconds = time.nanoseconds;
    reference->adjust = map.rate >> (padl::ptp::TimeMap::RATE_BITS - 30);
}

void
ptp_get_grandmaster(const ptp_clock_t *ptp, uint8_t *id) {
    std::ranges::copy(clock_of(ptp).grandmaster(), id);
}
