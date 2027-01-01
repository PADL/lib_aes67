// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

#include <string.h>

#include "ptp.h"

#define NS_PER_SECOND 1000000000
#define SECOND AES67_TICKS_PER_SECOND

#define ANNOUNCE_INTERVAL SECOND
#define ANNOUNCE_TIMEOUTS 3
// a master is followed after two Announces within so many intervals
#define ANNOUNCE_WINDOW 4
// The timer wraps after 43 s, and only an age of less than half of that is told from a time
// yet to come. This is less than two of the longest intervals, 16 s.
#define ANNOUNCE_TICKS_MAX (20 * SECOND)
#define SYNC_LOG_INTERVAL (-3)
#define SYNC_INTERVAL (SECOND / 8)
#define DELAY_REQUEST_INTERVAL SECOND

// others follow us once it is clear that there is no better master
#define MASTER_SETTLE_TIME (5 * SECOND)

// a master whose time differs from ours by more than this is on another timescale
#define STEP_NS 1000000
#define MAX_DELAY_NS 100000000

// weights of the averages of rate and path delay
#define ADJUST_WEIGHT 32
#define DELAY_WEIGHT 32

// lock is had, or lost, after so many Syncs whose rate is within, or beyond, 2^-10
#define STABLE_ADJUST (1 << 20)
#define STABLE_COUNT 6

// The offset of the reference must fit in 32 bits, with room
#define REFERENCE_MAX_AGE (5 * SECOND)

enum {
    TYPE_SYNC = 0x0,
    TYPE_DELAY_REQ = 0x1,
    TYPE_FOLLOW_UP = 0x8,
    TYPE_DELAY_RESP = 0x9,
    TYPE_ANNOUNCE = 0xb,
    TYPE_NONE = 0xff
};

// IEEE 1588-2008 Clause 13.3
enum {
    HEADER_LENGTH = 34,
    OFFSET_LENGTH = 2,
    OFFSET_DOMAIN = 4,
    OFFSET_FLAGS = 6,
    OFFSET_CORRECTION = 8,
    OFFSET_PORT_ID = 20,
    OFFSET_SEQUENCE = 30,
    OFFSET_CONTROL = 32,
    OFFSET_LOG_INTERVAL = 33,
    OFFSET_TIMESTAMP = HEADER_LENGTH,
    SYNC_LENGTH = HEADER_LENGTH + 10,       // Delay_Req and Follow_Up too
    OFFSET_REQUESTING_PORT_ID = HEADER_LENGTH + 10,
    DELAY_RESP_LENGTH = HEADER_LENGTH + 20,
    OFFSET_RANK = HEADER_LENGTH + 13,       // priority1 to grandmasterIdentity
    OFFSET_STEPS_REMOVED = HEADER_LENGTH + 27,
    OFFSET_TIME_SOURCE = HEADER_LENGTH + 29,
    ANNOUNCE_LENGTH = HEADER_LENGTH + 30
};

#define FLAG_ALTERNATE_MASTER 0x01 // first octet
#define FLAG_TWO_STEP 0x02      // first
#define FLAG_PTP_TIMESCALE 0x08 // second

/*
 * Wire format
 */

static uint32_t
read_16(const uint8_t *p) {
    return (uint32_t)p[0] << 8 | p[1];
}

static uint32_t
read_32(const uint8_t *p) {
    return read_16(p) << 16 | read_16(&p[2]);
}

static void
write_16(uint8_t *p, uint32_t value) {
    p[0] = (uint8_t)(value >> 8);
    p[1] = (uint8_t)value;
}

static void
write_32(uint8_t *p, uint32_t value) {
    write_16(p, value >> 16);
    write_16(&p[2], value);
}

// from units of 2^-16 ns
static int64_t
read_correction(const uint8_t *p) {
    return (int64_t)((uint64_t)read_32(p) << 32 | read_32(&p[4])) >> 16;
}

// False if it is not a time, or one that we could not hold
static int32_t
read_timestamp(const uint8_t *p, uint64_t *time) {
    const uint64_t seconds = (uint64_t)read_16(p) << 32 | read_32(&p[2]);
    const uint32_t ns = read_32(&p[6]);

    if (seconds > INT64_MAX / NS_PER_SECOND - 1 || ns >= NS_PER_SECOND)
        return 0;
    *time = seconds * NS_PER_SECOND + ns;
    return 1;
}

static void
write_timestamp(uint8_t *p, uint64_t time) {
    const uint64_t seconds = time / NS_PER_SECOND;

    write_16(p, (uint32_t)(seconds >> 32));
    write_32(&p[2], (uint32_t)seconds);
    write_32(&p[6], (uint32_t)(time % NS_PER_SECOND));
}

// ticks of a logMessageInterval, within reason
static uint32_t
interval_ticks(uint8_t octet) {
    const int32_t log = (int8_t)octet;

    if (log < -7 || log > 4)
        return SECOND;
    return log < 0 ? (uint32_t)SECOND >> -log : (uint32_t)SECOND << log;
}

// so many of a master's Announce intervals, as far as the timer allows
static uint32_t
announce_ticks(int8_t log_interval, uint32_t count) {
    const uint32_t interval = interval_ticks((uint8_t)log_interval);

    return interval < ANNOUNCE_TICKS_MAX / count ? count * interval : ANNOUNCE_TICKS_MAX;
}

/*
 * Time
 */

static uint64_t
time_at(const ptp_clock_t *ptp, uint32_t ts) {
    // negative for a time before the reference, such as that of a request sent before the
    // latest Sync
    const int64_t elapsed = (int64_t)(int32_t)(ts - ptp->reference_ts) * 10;

    return ptp->reference + (uint64_t)(elapsed + ((elapsed * ptp->adjust) >> 30));
}

static void
set_reference(ptp_clock_t *ptp, uint32_t ts, uint64_t time) {
    ptp->reference = time;
    ptp->reference_ts = ts;
}

static int32_t
absolute(int64_t value) {
    if (value < 0)
        value = -value;
    return value > INT32_MAX ? INT32_MAX : (int32_t)value;
}

static void
lose_lock(ptp_clock_t *ptp) {
    ptp->is_locked = 0;
    ptp->has_previous = 0;
    ptp->has_adjust = 0;
    ptp->stable_count = 0;
    ptp->unstable_count = 0;
}

static void
update_rate(ptp_clock_t *ptp, uint64_t origin, uint32_t ts) {
    const int64_t ours = (int64_t)(int32_t)(ts - ptp->previous_ts) * 10;
    const int64_t theirs = (int64_t)(origin - ptp->previous);
    const int32_t had_previous = ptp->has_previous;

    ptp->previous = origin;
    ptp->previous_ts = ts;
    ptp->has_previous = 1;
    // less than 2^34, so that the difference may be shifted
    if (!had_previous || ours <= 0 || theirs <= 0 || theirs > 16ll * NS_PER_SECOND)
        return;

    const int64_t difference = theirs - ours;

    if (absolute(difference) > ours >> 9) {
        // no oscillator is so far out: something was lost or delayed
        if (++ptp->unstable_count >= STABLE_COUNT)
            lose_lock(ptp);
        return;
    }

    const int32_t adjust = (int32_t)(difference * (1 << 30) / ours);

    if (!ptp->has_adjust) {
        ptp->adjust = adjust;
        ptp->has_adjust = 1;
        return;
    }
    if (absolute((int64_t)adjust - ptp->adjust) < STABLE_ADJUST) {
        ptp->unstable_count = 0;
        if (!ptp->is_locked && ++ptp->stable_count >= STABLE_COUNT)
            ptp->is_locked = 1;
    } else {
        ptp->stable_count = 0;
        if (++ptp->unstable_count >= STABLE_COUNT) {
            lose_lock(ptp);
            return;
        }
    }
    ptp->adjust += (adjust - ptp->adjust) / ADJUST_WEIGHT;
}

// Once both have arrived: `sync_origin` is the master's time when it sent the Sync that
// arrived at `sync_ts`
static void
apply_sync(ptp_clock_t *ptp) {
    const uint64_t origin = ptp->sync_origin + (uint64_t)ptp->sync_correction;
    const uint32_t delay = ptp->has_delay ? ptp->delay : 0;

    ptp->has_sync = 0;
    ptp->has_follow_up = 0;

    // on another timescale than the last master's
    if (absolute((int64_t)(origin + delay - time_at(ptp, ptp->sync_ts))) > STEP_NS)
        lose_lock(ptp);

    update_rate(ptp, origin, ptp->sync_ts);
    set_reference(ptp, ptp->sync_ts, origin + delay);
    ptp->reference_delay = delay;
    ptp->last_sync_ts = ptp->sync_ts;
}

static void
update_delay(ptp_clock_t *ptp, uint64_t received, int64_t correction) {
    // The master received our request when we sent it, plus the delay. Our idea of when we
    // sent it is off by the difference between the delay it includes and the true one.
    const int64_t apparent = (int64_t)(received - time_at(ptp, ptp->delay_request_ts)) - correction;
    int64_t delay = (apparent + ptp->reference_delay) / 2;

    if (delay > MAX_DELAY_NS || delay < -MAX_DELAY_NS)
        return;
    if (delay < 0)
        delay = 0; // jitter may exceed a short delay
    if (ptp->has_delay)
        ptp->delay += ((int32_t)delay - (int32_t)ptp->delay) / DELAY_WEIGHT;
    else
        ptp->delay = (uint32_t)delay;
    ptp->has_delay = 1;
}

/*
 * State
 */

static void
set_state(ptp_clock_t *ptp, ptp_state_t state, uint32_t now) {
    ptp->state = state;
    ptp->state_since = now;
    ptp->has_sync = 0;
    ptp->has_follow_up = 0;
    ptp->has_previous = 0;
    ptp->has_delay = 0;
    ptp->has_delay_request = 0;
    ptp->has_to_follow_up = 0;
    ptp->has_to_respond = 0;
    ptp->sent_type = TYPE_NONE;
    // at once
    ptp->announced_ts = now - ANNOUNCE_INTERVAL;
    ptp->synced_ts = now - SYNC_INTERVAL;
    ptp->requested_ts = now - DELAY_REQUEST_INTERVAL;
    ptp->delay_request_interval = DELAY_REQUEST_INTERVAL;
    ptp->last_sync_ts = now;
}

static void
follow_ourselves(ptp_clock_t *ptp, ptp_state_t state, uint32_t now) {
    memcpy(ptp->master_rank, ptp->rank, sizeof(ptp->master_rank));
    memcpy(ptp->master_port_id, ptp->port_id, sizeof(ptp->master_port_id));
    set_state(ptp, state, now);
}

void
ptp_restart(ptp_clock_t *ptp, uint32_t now) {
    memset(ptp->candidates, 0, sizeof(ptp->candidates));
    follow_ourselves(ptp, PTP_LISTENING, now);
}

static void
set_follower_only(ptp_clock_t *ptp, int32_t is_follower_only) {
    // The order is that of the best master clock algorithm: priority1, class, accuracy,
    // variance, priority2 and identity (IEEE 1588-2008 Clause 9.3.4). Our clock is a free
    // running one of unknown accuracy, and few others are worse.
    static const uint8_t rank[6] = {250, 248, 0xfe, 0xff, 0xff, 248};

    ptp->is_follower_only = is_follower_only != 0;
    memcpy(ptp->rank, rank, sizeof(rank));
    memcpy(&ptp->rank[6], ptp->port_id, 8);
    if (ptp->is_follower_only) {
        ptp->rank[0] = 255;
        ptp->rank[1] = 255;
    }
}

void
ptp_init(ptp_clock_t *ptp, const uint8_t *mac_addr, int32_t is_follower_only, uint32_t now) {
    memset(ptp, 0, sizeof(*ptp));
    memcpy(&ptp->port_id[0], &mac_addr[0], 3);
    ptp->port_id[3] = 0xff;
    ptp->port_id[4] = 0xfe;
    memcpy(&ptp->port_id[5], &mac_addr[3], 3);
    ptp->port_id[9] = 1;
    set_follower_only(ptp, is_follower_only);
    ptp->reference_ts = now;
    ptp_restart(ptp, now);
}

void
ptp_configure(ptp_clock_t *ptp, uint8_t domain, int32_t is_follower_only, uint32_t now) {
    if (domain == ptp->domain && (is_follower_only != 0) == ptp->is_follower_only)
        return;
    if (domain != ptp->domain) {
        // its time has nothing to do with that of the other
        ptp->domain = domain;
        lose_lock(ptp);
    }
    set_follower_only(ptp, is_follower_only);
    ptp_restart(ptp, now);
}

// False if more than so many of its Announce intervals have gone since the last
static int32_t
is_recent(const ptp_candidate_t *candidate, uint32_t now, uint32_t count) {
    const uint32_t age = now - candidate->announce_ts;

    return age < announce_ticks(candidate->log_interval, count) || (int32_t)age < 0;
}

// Returns how many are left
static uint32_t
expire_candidates(ptp_clock_t *ptp, uint32_t now) {
    uint32_t count = 0;

    for (uint32_t i = 0; i < PTP_MAX_CANDIDATES; i++) {
        ptp_candidate_t *candidate = &ptp->candidates[i];

        if (candidate->announce_count && !is_recent(candidate, now, ANNOUNCE_WINDOW))
            candidate->announce_count = 0;
        count += candidate->announce_count != 0;
    }
    return count;
}

static void
follow_candidate(ptp_clock_t *ptp, ptp_candidate_t *candidate, uint32_t now) {
    memcpy(ptp->master_port_id, candidate->port_id, sizeof(ptp->master_port_id));
    memcpy(ptp->master_rank, candidate->rank, sizeof(ptp->master_rank));
    ptp->announce_ts = candidate->announce_ts;
    ptp->announce_timeout = announce_ticks(candidate->log_interval, ANNOUNCE_TIMEOUTS);
    candidate->announce_count = 0;
    // we remain locked, and coast, if the new master keeps the same time
    set_state(ptp, PTP_SLAVE, now);
}

// The best of those that have qualified, if it is better than `rank`, or if that is NULL
static ptp_candidate_t *
best_candidate(ptp_clock_t *ptp, const uint8_t *rank, uint32_t now) {
    ptp_candidate_t *best = NULL;

    for (uint32_t i = 0; i < PTP_MAX_CANDIDATES; i++) {
        ptp_candidate_t *candidate = &ptp->candidates[i];

        // one that we would leave at once is of no use
        if (candidate->announce_count < 2 || !is_recent(candidate, now, ANNOUNCE_TIMEOUTS))
            continue;
        if (!rank || memcmp(candidate->rank, rank, sizeof(candidate->rank)) < 0) {
            best = candidate;
            rank = candidate->rank;
        }
    }
    return best;
}

// Notes an Announce of a master that we do not follow. Returns it if it has qualified, with a
// second Announce within the window. Each has a place of its own, and the best are kept: one
// that announces too seldom to qualify must not keep the others out.
static ptp_candidate_t *
note_candidate(ptp_clock_t *ptp, const uint8_t *data, int32_t is_usable, uint32_t ts) {
    const uint8_t *port_id = &data[OFFSET_PORT_ID], *rank = &data[OFFSET_RANK];
    const uint16_t sequence = (uint16_t)read_16(&data[OFFSET_SEQUENCE]);
    ptp_candidate_t *place = NULL;

    for (uint32_t i = 0; i < PTP_MAX_CANDIDATES; i++) {
        ptp_candidate_t *candidate = &ptp->candidates[i];

        if (candidate->announce_count && memcmp(candidate->port_id, port_id, sizeof(candidate->port_id)) == 0) {
            if (candidate->sequence == sequence)
                return NULL; // the network repeated it
            place = candidate;
            break;
        }
        // else one that is unused, or the worst
        if (!place || (place->announce_count && (!candidate->announce_count ||
                                                 memcmp(candidate->rank, place->rank, sizeof(place->rank)) > 0)))
            place = candidate;
    }

    const int32_t is_known = place->announce_count && memcmp(place->port_id, port_id, sizeof(place->port_id)) == 0;

    // if it is worse than us, we would rather be master
    if (!is_usable || (!ptp->is_follower_only && memcmp(rank, ptp->rank, sizeof(ptp->rank)) > 0)) {
        if (is_known)
            place->announce_count = 0;
        return NULL;
    }
    if (!is_known) {
        if (place->announce_count && memcmp(rank, place->rank, sizeof(place->rank)) >= 0)
            return NULL;
        memcpy(place->port_id, port_id, sizeof(place->port_id));
        place->announce_count = 0;
    }
    memcpy(place->rank, rank, sizeof(place->rank));
    place->sequence = sequence;
    place->log_interval = (int8_t)data[OFFSET_LOG_INTERVAL];
    place->announce_ts = ts;
    if (place->announce_count < 2)
        place->announce_count++;
    return place->announce_count == 2 ? place : NULL;
}

static void
receive_announce(ptp_clock_t *ptp, const uint8_t *data, uint32_t ts) {
    const uint8_t *port_id = &data[OFFSET_PORT_ID], *rank = &data[OFFSET_RANK];
    const int32_t is_slave = ptp->state == PTP_SLAVE;
    // one that stands by, or that follows us, is no master
    const int32_t is_usable = !(data[OFFSET_FLAGS] & FLAG_ALTERNATE_MASTER) &&
                              memcmp(&rank[6], ptp->port_id, 8) != 0 &&
                              read_16(&data[OFFSET_STEPS_REMOVED]) < 255;
    ptp_candidate_t *candidate;

    if (!is_slave || memcmp(port_id, ptp->master_port_id, sizeof(ptp->master_port_id)) != 0) {
        candidate = note_candidate(ptp, data, is_usable, ts);
        if (candidate && (!is_slave || memcmp(rank, ptp->master_rank, sizeof(ptp->master_rank)) < 0))
            follow_candidate(ptp, candidate, ts);
        return;
    }
    if (!is_usable)
        return;

    memcpy(ptp->master_rank, rank, sizeof(ptp->master_rank));
    ptp->announce_ts = ts;
    ptp->announce_timeout = announce_ticks((int8_t)data[OFFSET_LOG_INTERVAL], ANNOUNCE_TIMEOUTS);

    // it may now be worse than another, or than us
    candidate = best_candidate(ptp, rank, ts);
    if (candidate) {
        follow_candidate(ptp, candidate, ts);
    } else if (!ptp->is_follower_only && memcmp(rank, ptp->rank, sizeof(ptp->rank)) > 0) {
        follow_ourselves(ptp, PTP_MASTER, ts);
    }
}

void
ptp_receive(ptp_clock_t *ptp, const uint8_t *data, uint32_t length, uint32_t ts) {
    if (length < HEADER_LENGTH || (data[1] & 0xf) != 2 || (data[0] & 0xf0) != 0 || data[OFFSET_DOMAIN] != ptp->domain)
        return;
    // it may be padded
    if (read_16(&data[OFFSET_LENGTH]) < length)
        length = read_16(&data[OFFSET_LENGTH]);

    const uint8_t *port_id = &data[OFFSET_PORT_ID];
    const uint32_t sequence = read_16(&data[OFFSET_SEQUENCE]);
    const int32_t is_master = ptp->state == PTP_SLAVE && memcmp(port_id, ptp->master_port_id, 10) == 0;

    if (memcmp(port_id, ptp->port_id, 8) == 0)
        return; // our own

    switch (data[0] & 0xf) {
    case TYPE_ANNOUNCE:
        if (length >= ANNOUNCE_LENGTH)
            receive_announce(ptp, data, ts);
        break;

    case TYPE_SYNC:
    case TYPE_FOLLOW_UP:
        if (!is_master || length < SYNC_LENGTH)
            break;
        if (ptp->sync_sequence != sequence) {
            ptp->has_sync = 0;
            ptp->has_follow_up = 0;
            ptp->sync_sequence = sequence;
        }
        if (!ptp->has_sync && !ptp->has_follow_up)
            ptp->sync_correction = 0;

        const int32_t is_sync = (data[0] & 0xf) == TYPE_SYNC;

        if (is_sync) {
            if (ptp->has_sync)
                break;
            ptp->sync_ts = ts;
            ptp->has_sync = 1;
        }
        if (!is_sync || !(data[OFFSET_FLAGS] & FLAG_TWO_STEP)) {
            if (ptp->has_follow_up || !read_timestamp(&data[OFFSET_TIMESTAMP], &ptp->sync_origin))
                break;
            ptp->has_follow_up = 1;
        }
        // what transparent clocks added to either
        ptp->sync_correction += read_correction(&data[OFFSET_CORRECTION]);
        if (ptp->has_sync && ptp->has_follow_up)
            apply_sync(ptp);
        break;

    case TYPE_DELAY_REQ:
        // if there are two at once, one asks again
        if (ptp->state == PTP_MASTER && length >= SYNC_LENGTH && !ptp->has_to_respond) {
            memcpy(ptp->request, data, sizeof(ptp->request));
            ptp->request_ts = ts;
            ptp->has_to_respond = 1;
        }
        break;

    case TYPE_DELAY_RESP: {
        uint64_t received;

        if (!is_master || length < DELAY_RESP_LENGTH || !ptp->has_delay_request || sequence != ptp->request_sequence ||
            memcmp(&data[OFFSET_REQUESTING_PORT_ID], ptp->port_id, 10) != 0 ||
            !read_timestamp(&data[OFFSET_TIMESTAMP], &received))
            break;
        ptp->has_delay_request = 0;
        ptp->delay_request_interval = interval_ticks(data[OFFSET_LOG_INTERVAL]);
        if (ptp->delay_request_interval < DELAY_REQUEST_INTERVAL)
            ptp->delay_request_interval = DELAY_REQUEST_INTERVAL;
        // without a Sync from this master there is nothing to compare with
        if (ptp->has_previous)
            update_delay(ptp, received, read_correction(&data[OFFSET_CORRECTION]));
        break;
    }
    default:
        break;
    }
}

/*
 * Sending
 */

static void
start_message(const ptp_clock_t *ptp, ptp_message_t *message, uint8_t type, uint32_t length, uint32_t sequence) {
    // PTPv1's idea of the type
    static const uint8_t controls[16] = {
        [TYPE_SYNC] = 0, [TYPE_DELAY_REQ] = 1, [TYPE_FOLLOW_UP] = 2, [TYPE_DELAY_RESP] = 3, [TYPE_ANNOUNCE] = 5};
    uint8_t *data = message->data;

    memset(message, 0, sizeof(*message));
    message->is_event = type < 8;
    message->length = length;
    data[0] = type;
    data[1] = 2;
    write_16(&data[OFFSET_LENGTH], length);
    data[OFFSET_DOMAIN] = ptp->domain;
    memcpy(&data[OFFSET_PORT_ID], ptp->port_id, sizeof(ptp->port_id));
    write_16(&data[OFFSET_SEQUENCE], sequence);
    data[OFFSET_CONTROL] = controls[type];
}

static int32_t
is_due(uint32_t now, uint32_t *last, uint32_t interval) {
    if (now - *last < interval)
        return 0;
    // keep to the interval, unless we are far behind
    *last = now - *last < 2 * interval ? *last + interval : now;
    return 1;
}

static int32_t
poll_master(ptp_clock_t *ptp, uint32_t now, ptp_message_t *message) {
    uint8_t *data = message->data;

    if (ptp->has_to_follow_up) {
        ptp->has_to_follow_up = 0;
        start_message(ptp, message, TYPE_FOLLOW_UP, SYNC_LENGTH, ptp->synced_sequence);
        data[OFFSET_LOG_INTERVAL] = (uint8_t)SYNC_LOG_INTERVAL;
        write_timestamp(&data[OFFSET_TIMESTAMP], time_at(ptp, ptp->follow_up_ts));
        return 1;
    }
    if (ptp->has_to_respond) {
        ptp->has_to_respond = 0;
        start_message(ptp, message, TYPE_DELAY_RESP, DELAY_RESP_LENGTH, read_16(&ptp->request[OFFSET_SEQUENCE]));
        // the requester subtracts what the network added to its request
        memcpy(&data[OFFSET_CORRECTION], &ptp->request[OFFSET_CORRECTION], 8);
        write_timestamp(&data[OFFSET_TIMESTAMP], time_at(ptp, ptp->request_ts));
        memcpy(&data[OFFSET_REQUESTING_PORT_ID], &ptp->request[OFFSET_PORT_ID], 10);
        return 1;
    }
    if (is_due(now, &ptp->announced_ts, ANNOUNCE_INTERVAL)) {
        start_message(ptp, message, TYPE_ANNOUNCE, ANNOUNCE_LENGTH, ++ptp->announce_sequence);
        data[OFFSET_FLAGS + 1] = FLAG_PTP_TIMESCALE;
        memcpy(&data[OFFSET_RANK], ptp->master_rank, sizeof(ptp->master_rank));
        data[OFFSET_TIME_SOURCE] = 0xa0; // internal oscillator
        return 1;
    }
    if (is_due(now, &ptp->synced_ts, SYNC_INTERVAL)) {
        start_message(ptp, message, TYPE_SYNC, SYNC_LENGTH, ++ptp->synced_sequence);
        data[OFFSET_FLAGS] = FLAG_TWO_STEP;
        data[OFFSET_LOG_INTERVAL] = (uint8_t)SYNC_LOG_INTERVAL;
        ptp->sent_type = TYPE_SYNC;
        return 1;
    }
    return 0;
}

int32_t
ptp_poll(ptp_clock_t *ptp, uint32_t now, ptp_message_t *message) {
    if (now - ptp->reference_ts > REFERENCE_MAX_AGE && (int32_t)(now - ptp->reference_ts) > 0)
        set_reference(ptp, now, time_at(ptp, now));

    const uint32_t count = expire_candidates(ptp, now);

    switch (ptp->state) {
    case PTP_LISTENING:
        // the second Announce of a better master may yet come, but we do not wait for ever
        if (!ptp->is_follower_only &&
            now - ptp->state_since >= ANNOUNCE_TIMEOUTS * ANNOUNCE_INTERVAL + (count ? (uint32_t)ANNOUNCE_TICKS_MAX : 0))
            set_state(ptp, PTP_MASTER, now);
        return 0;

    case PTP_MASTER:
        // once settled we remain so, although the timer wraps
        if (now - ptp->state_since > MASTER_SETTLE_TIME && (int32_t)(now - ptp->state_since) > 0)
            ptp->state_since = now - MASTER_SETTLE_TIME;
        return poll_master(ptp, now, message);

    case PTP_SLAVE:
        if (now - ptp->announce_ts > ptp->announce_timeout && (int32_t)(now - ptp->announce_ts) > 0) {
            // it is gone. if there is no other, others will follow us, at its time
            ptp_candidate_t *candidate = best_candidate(ptp, NULL, now);

            if (candidate)
                follow_candidate(ptp, candidate, now);
            else
                follow_ourselves(ptp, PTP_LISTENING, now);
            return 0;
        }
        if (ptp->is_locked && now - ptp->last_sync_ts > 10 * SECOND && (int32_t)(now - ptp->last_sync_ts) > 0)
            lose_lock(ptp);
        if (!is_due(now, &ptp->requested_ts, ptp->delay_request_interval))
            return 0;
        ptp->has_delay_request = 0;
        start_message(ptp, message, TYPE_DELAY_REQ, SYNC_LENGTH, ++ptp->request_sequence);
        message->data[OFFSET_LOG_INTERVAL] = 0x7f;
        ptp->sent_type = TYPE_DELAY_REQ;
        return 1;
    }
    return 0;
}

void
ptp_sent(ptp_clock_t *ptp, uint32_t ts) {
    if (ptp->sent_type == TYPE_SYNC) {
        ptp->follow_up_ts = ts;
        ptp->has_to_follow_up = 1;
    } else if (ptp->sent_type == TYPE_DELAY_REQ) {
        ptp->delay_request_ts = ts;
        ptp->has_delay_request = 1;
    }
    ptp->sent_type = TYPE_NONE;
}

int32_t
ptp_is_valid(const ptp_clock_t *ptp, uint32_t now) {
    return ptp->is_locked || (ptp->state == PTP_MASTER && now - ptp->state_since >= MASTER_SETTLE_TIME);
}

void
ptp_get_reference(const ptp_clock_t *ptp, aes67_ptp_reference_t *reference) {
    const uint64_t seconds = ptp->reference / NS_PER_SECOND;

    reference->local_ts = ptp->reference_ts;
    reference->seconds_hi = (uint32_t)(seconds >> 32);
    reference->seconds_lo = (uint32_t)seconds;
    reference->nanoseconds = (uint32_t)(ptp->reference % NS_PER_SECOND);
    reference->adjust = ptp->adjust;
}

void
ptp_get_grandmaster(const ptp_clock_t *ptp, uint8_t *id) {
    memcpy(id, &ptp->master_rank[6], 8);
}
