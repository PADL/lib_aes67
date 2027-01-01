// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

/*
 * PTP clocks on a simulated network, each with a timer of its own speed. Host only.
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ptp.h"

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

#define MAX_NODES 3
#define MAX_PACKETS 64

typedef struct node {
    ptp_clock_t ptp;
    double ppm, start;      // of its timer
    double link_ns;         // to the switch
    int is_up;
    int sent[16];
} node_t;

typedef struct packet {
    double due;             // ns
    int to;
    ptp_message_t message;
} packet_t;

static node_t nodes[MAX_NODES];
static packet_t packets[MAX_PACKETS];
static int node_count, packet_count;
static double now_ns, jitter_ns, residence_ns, loss;
static int is_transparent, is_one_step, is_reordered;

static uint32_t timer_at(const node_t *node, double ns) {
    return (uint32_t)(uint64_t)(node->start + ns / 10 * (1 + node->ppm * 1e-6));
}

static double uniform(void) {
    return rand() / (RAND_MAX + 1.0);
}

static void add_node(double ppm, double link_ns, int is_follower_only) {
    node_t *node = &nodes[node_count];
    const uint8_t mac_addr[6] = {2, 0, 0, 0, 0, (uint8_t)(node_count + 1)};

    memset(node, 0, sizeof(*node));
    node->ppm = ppm;
    node->start = 4.2e9 - node_count * 1e8; // soon to wrap
    node->link_ns = link_ns;
    node->is_up = 1;
    ptp_init(&node->ptp, mac_addr, is_follower_only, timer_at(node, now_ns));
    node_count++;
}

static void reset(unsigned seed) {
    srand(seed);
    node_count = packet_count = 0;
    now_ns = jitter_ns = residence_ns = loss = 0;
    is_transparent = is_one_step = is_reordered = 0;
}

static void add_correction(uint8_t *p, double ns) {
    uint64_t value = 0;

    for (int i = 0; i < 8; i++)
        value = value << 8 | p[8 + i];
    value += (uint64_t)(ns * 65536);
    for (int i = 0; i < 8; i++)
        p[8 + i] = (uint8_t)(value >> (56 - 8 * i));
}

static void send_message(int from, const ptp_message_t *message, double extra) {
    for (int to = 0; to < node_count; to++) {
        if (to == from || !nodes[to].is_up || uniform() < loss)
            continue;
        if (packet_count == MAX_PACKETS)
            abort();
        packet_t *packet = &packets[packet_count++];
        const double residence = residence_ns * uniform();

        packet->to = to;
        packet->message = *message;
        packet->due = now_ns + nodes[from].link_ns + nodes[to].link_ns + residence + extra +
                      jitter_ns * uniform();
        if (message->is_event && is_transparent)
            add_correction(packet->message.data, residence);
    }
}

static void step(void) {
    now_ns += 250000;
    for (int i = 0; i < node_count; i++) {
        ptp_message_t message;
        node_t *node = &nodes[i];

        if (!node->is_up || !ptp_poll(&node->ptp, timer_at(node, now_ns), &message))
            continue;
        CHECK(message.length <= sizeof(message.data) && message.length == (uint32_t)(message.data[2] << 8 | message.data[3]),
              "length %u", message.length);
        node->sent[message.data[0]]++;
        if (message.is_event) {
            ptp_sent(&node->ptp, timer_at(node, now_ns));
            if (is_one_step && message.data[0] == 0) {
                ptp_message_t follow_up;

                // make one of the two
                CHECK(ptp_poll(&node->ptp, timer_at(node, now_ns), &follow_up), "no Follow_Up");
                message.data[6] = 0;
                memcpy(&message.data[34], &follow_up.data[34], 10);
            }
        }
        send_message(i, &message, is_reordered && message.data[0] == 0 ? 400000 : 0);
    }
    for (int i = 0; i < packet_count;) {
        if (packets[i].due > now_ns) {
            i++;
            continue;
        }
        const packet_t packet = packets[i];
        node_t *node = &nodes[packet.to];

        packets[i] = packets[--packet_count];
        if (node->is_up)
            ptp_receive(&node->ptp, packet.message.data, packet.message.length, timer_at(node, packet.due));
    }
}

// in ns; a double would not hold it
static int64_t time_of(const node_t *node) {
    aes67_ptp_reference_t reference;

    ptp_get_reference(&node->ptp, &reference);
    const int64_t elapsed = (int64_t)(int32_t)(timer_at(node, now_ns) - reference.local_ts) * 10;

    return ((int64_t)reference.seconds_hi << 32 | reference.seconds_lo) * 1000000000 + reference.nanoseconds +
           elapsed + (elapsed * reference.adjust >> 30);
}

static void run(double seconds) {
    const double end = now_ns + seconds * 1e9;

    while (now_ns < end)
        step();
}

// the most that a slave is away from the master
static double worst(int master, int slave, double seconds) {
    const double end = now_ns + seconds * 1e9;
    double most = 0;

    while (now_ns < end) {
        step();
        most = fmax(most, fabs((double)(time_of(&nodes[slave]) - time_of(&nodes[master]))));
        if (!ptp_is_valid(&nodes[slave].ptp, timer_at(&nodes[slave], now_ns)))
            return INFINITY;
    }
    return most;
}

// node 0 has the lowest identity, so it is the best
static void test_follow(const char *name, double jitter, double residence, int transparent, int one_step,
                        int reordered, double losses, double limit) {
    reset(1);
    add_node(40, 500, 0);
    add_node(-60, 25000, 0);
    jitter_ns = jitter;
    residence_ns = residence;
    is_transparent = transparent;
    is_one_step = one_step;
    is_reordered = reordered;
    loss = losses;
    run(60);
    // since 1970 until about now
    nodes[0].ptp.reference += 1798761600ull * 1000000000;
    run(60);

    CHECK(nodes[0].ptp.state == PTP_MASTER && nodes[1].ptp.state == PTP_SLAVE, "%s: states %d %d", name,
          nodes[0].ptp.state, nodes[1].ptp.state);
    const double error = worst(0, 1, 60);
    CHECK(error < limit, "%s: %.0f ns away", name, error);
    printf("%-28s at most %7.0f ns away, delay %u ns\n", name, error, nodes[1].ptp.delay);
    CHECK(nodes[0].sent[1] == 0 && nodes[1].sent[1] > 100, "%s: Delay_Req %d %d", name, nodes[0].sent[1],
          nodes[1].sent[1]);
}

// Ours is valid once it has settled, and remains so for longer than the timer takes to wrap
static void test_master_alone(void) {
    reset(3);
    add_node(10, 1000, 0);
    run(10);
    for (int i = 0; i < 1000; i++) {
        run(0.1);
        if (nodes[0].ptp.state != PTP_MASTER || !ptp_is_valid(&nodes[0].ptp, timer_at(&nodes[0], now_ns))) {
            CHECK(0, "master is not valid after %.1f s", now_ns / 1e9);
            return;
        }
    }
}

static void test_masters(void) {
    uint8_t id[8];

    reset(2);
    add_node(10, 1000, 0);
    add_node(-20, 1000, 0);
    add_node(30, 1000, 1);
    nodes[0].is_up = 0;
    run(20);
    CHECK(nodes[1].ptp.state == PTP_MASTER && nodes[2].ptp.state == PTP_SLAVE, "states %d %d", nodes[1].ptp.state,
          nodes[2].ptp.state);
    CHECK(ptp_is_valid(&nodes[1].ptp, timer_at(&nodes[1], now_ns)), "master is not valid");
    ptp_get_grandmaster(&nodes[2].ptp, id);
    CHECK(memcmp(id, nodes[1].ptp.port_id, 8) == 0, "grandmaster");

    // a better one, with another time
    nodes[0].is_up = 1;
    ptp_restart(&nodes[0].ptp, timer_at(&nodes[0], now_ns));
    nodes[0].ptp.state = PTP_MASTER;
    nodes[0].ptp.reference += 77000000000;
    run(20);
    CHECK(nodes[0].ptp.state == PTP_MASTER && nodes[1].ptp.state == PTP_SLAVE, "states %d %d", nodes[0].ptp.state,
          nodes[1].ptp.state);
    CHECK(worst(0, 1, 5) < 1000 && worst(0, 2, 5) < 1000, "do not follow the new master");

    // it goes: the other keeps its time, and the third follows without a break
    nodes[0].is_up = 0;
    const int64_t before = time_of(&nodes[1]);
    const double at = now_ns;
    run(30);
    CHECK(nodes[1].ptp.state == PTP_MASTER && nodes[2].ptp.state == PTP_SLAVE, "states %d %d", nodes[1].ptp.state,
          nodes[2].ptp.state);
    // at its speed too
    const double drift = (double)(time_of(&nodes[1]) - before) - (now_ns - at) * (1 + 10e-6);
    CHECK(fabs(drift) < 5000, "time went %.0f ns away", drift);
    CHECK(worst(1, 2, 5) < 1000, "do not follow");

    // a slave never becomes master
    nodes[1].is_up = 0;
    run(30);
    CHECK(nodes[2].ptp.state == PTP_LISTENING && nodes[2].sent[0] + nodes[2].sent[8] + nodes[2].sent[11] == 0,
          "a slave sent");

    // a master that becomes worse than us is left
    nodes[0].is_up = nodes[1].is_up = 1;
    ptp_restart(&nodes[0].ptp, timer_at(&nodes[0], now_ns));
    ptp_restart(&nodes[1].ptp, timer_at(&nodes[1], now_ns));
    run(20);
    CHECK(nodes[1].ptp.state == PTP_SLAVE, "state %d", nodes[1].ptp.state);
    nodes[0].ptp.rank[1] = nodes[0].ptp.master_rank[1] = 251;
    run(5);
    CHECK(nodes[1].ptp.state == PTP_MASTER && nodes[0].ptp.state == PTP_SLAVE, "states %d %d", nodes[0].ptp.state,
          nodes[1].ptp.state);
}

// A master that sends what it is told to, with the true time, and hears nothing
typedef struct source {
    uint8_t id, priority;
    int8_t log_interval;    // of its Announces
    uint8_t flags, domain;
    double interval;        // between them, seconds
    double next_announce, next_sync;
    uint16_t announce_sequence, sync_sequence;
} source_t;

static source_t make_source(uint8_t id, uint8_t priority, int8_t log_interval, double first) {
    source_t source = {.id = id, .priority = priority, .log_interval = log_interval};

    source.interval = pow(2, log_interval);
    source.next_announce = now_ns + first * 1e9;
    source.next_sync = now_ns;
    return source;
}

static void deliver(const source_t *source, uint8_t *data, uint8_t type, uint8_t length, uint16_t sequence) {
    data[0] = type;
    data[1] = 2;
    data[3] = length;
    data[4] = source->domain;
    data[27] = source->id;
    data[29] = 1;
    data[30] = (uint8_t)(sequence >> 8);
    data[31] = (uint8_t)sequence;
    for (int i = 0; i < node_count; i++)
        ptp_receive(&nodes[i].ptp, data, length, timer_at(&nodes[i], now_ns));
}

static void send_announce(source_t *source) {
    uint8_t data[64] = {0};

    data[6] = source->flags;
    data[33] = (uint8_t)source->log_interval;
    data[47] = source->priority;
    data[48] = 6;
    data[60] = source->id;
    deliver(source, data, 0xb, 64, source->announce_sequence++);
}

static void send_sync(source_t *source) {
    const uint64_t time = (uint64_t)now_ns;
    const uint32_t seconds = (uint32_t)(time / 1000000000), ns = (uint32_t)(time % 1000000000);
    uint8_t data[44] = {0};

    for (int i = 0; i < 4; i++) {
        data[36 + i] = (uint8_t)(seconds >> (24 - 8 * i));
        data[40 + i] = (uint8_t)(ns >> (24 - 8 * i));
    }
    deliver(source, data, 0, 44, source->sync_sequence++);
}

static void step_sources(source_t *sources, int count) {
    step();
    for (int i = 0; i < count; i++) {
        if (now_ns >= sources[i].next_announce) {
            sources[i].next_announce += sources[i].interval * 1e9;
            send_announce(&sources[i]);
        }
        if (now_ns >= sources[i].next_sync) {
            sources[i].next_sync += 125e6;
            send_sync(&sources[i]);
        }
    }
}

static void run_sources(double seconds, source_t *sources, int count) {
    const double end = now_ns + seconds * 1e9;

    while (now_ns < end)
        step_sources(sources, count);
}

static int follows(const node_t *node, const source_t *source) {
    return node->ptp.state == PTP_SLAVE && node->ptp.master_port_id[7] == source->id;
}

// A master is kept between its Announces, and missed when it goes, whatever their interval
static void test_timeout(void) {
    for (int log_interval = -3; log_interval <= 4; log_interval++) {
        reset(4);
        add_node(50, 1000, 1);
        source_t master = make_source(20, 100, (int8_t)log_interval, 0.1);

        run_sources(2 * master.interval + 1, &master, 1);
        for (double end = now_ns + 100e9; now_ns < end;) {
            step_sources(&master, 1);
            if (!follows(&nodes[0], &master)) {
                CHECK(0, "left a master with an interval of %g s", master.interval);
                break;
            }
        }
        const double last = now_ns;
        while (nodes[0].ptp.state == PTP_SLAVE && now_ns < last + 100e9)
            step();
        CHECK(now_ns - last < fmin(3 * master.interval, 20) * 1e9 + 1e7, "missed one with an interval of %g s after %.1f s",
              master.interval, (now_ns - last) / 1e9);
    }
}

// One Announce moves nothing, whether we are listening, master ourselves, or follow another
static void test_stray(void) {
    reset(5);
    add_node(20, 1000, 0);
    add_node(-20, 1000, 1);
    source_t master = make_source(20, 100, 0, 0), stray = make_source(10, 1, 0, 0);

    send_announce(&stray);
    run(2);
    CHECK(nodes[0].ptp.state == PTP_LISTENING && nodes[1].ptp.state == PTP_LISTENING, "followed at the start");
    run(60);
    CHECK(nodes[0].ptp.state == PTP_MASTER, "state %d", nodes[0].ptp.state);
    send_announce(&stray);
    run(5);
    CHECK(nodes[0].ptp.state == PTP_MASTER, "a master gave way");

    master.next_announce = master.next_sync = now_ns;
    run_sources(20, &master, 1);
    // each later than the window of the last, some by all that the timer holds
    for (int i = 0; i < 12; i++) {
        send_announce(&stray);
        run_sources(i % 4 == 3 ? 42.95 : 4.01, &master, 1);
        for (int j = 0; j < 2; j++)
            CHECK(follows(&nodes[j], &master) && nodes[j].ptp.is_locked, "%d left its master", j);
    }

    // one that the network repeats is still one
    send_announce(&stray);
    stray.announce_sequence--;
    send_announce(&stray);
    CHECK(follows(&nodes[0], &master), "followed a repeated Announce");
    // but the next counts, though there were losses between them
    run_sources(3.9, &master, 1);
    send_announce(&stray);
    CHECK(follows(&nodes[0], &stray) && follows(&nodes[1], &stray), "did not follow the second");
}

// of every interval, and wherever in it we start
static void test_start(void) {
    for (int log_interval = -3; log_interval <= 4; log_interval++) {
        const double interval = pow(2, log_interval);

        for (int is_follower_only = 0; is_follower_only < 2; is_follower_only++) {
            double most = 0, sum = 0;
            int was_master = 0;

            for (int phase = 0; phase < 8; phase++) {
                reset(6);
                add_node(50, 1000, is_follower_only);
                source_t master = make_source(20, 100, (int8_t)log_interval, interval * (phase + 0.5) / 8);

                while (!nodes[0].ptp.is_locked && now_ns < 100e9) {
                    step_sources(&master, 1);
                    was_master |= nodes[0].ptp.state == PTP_MASTER;
                }
                most = fmax(most, now_ns / 1e9);
                sum += now_ns / 1e9;
            }
            CHECK(most < 2 * interval + 1.2, "%.1f s to lock at an interval of %g s", most, interval);
            // if it was heard in time
            CHECK(interval > 2 || !was_master, "became master at an interval of %g s", interval);
            if (is_follower_only)
                printf("Announces every %5g s: lock after %4.1f s, at most %4.1f s\n", interval, sum / 8, most);
        }
    }
}

// of masters that keep the same time, without a loss of lock
static void test_change(int is_follower_only) {
    const node_t *node = &nodes[0];

    reset(7);
    add_node(30, 1000, is_follower_only);
    source_t sources[3] = {make_source(20, 100, 1, 0.1), make_source(21, 110, 1, 0.7)};

    run_sources(30, sources, 2);
    CHECK(follows(node, &sources[0]) && node->ptp.is_locked, "does not follow the better of two");

    // a better one still, from its second Announce
    sources[2] = make_source(10, 50, 1, 1);
    for (int i = 0; i < 2; i++) {
        CHECK(!follows(node, &sources[2]), "followed the first Announce");
        for (double end = now_ns + 2e9; now_ns < end;) {
            step_sources(sources, 3);
            CHECK(node->ptp.is_locked, "lost lock");
        }
    }
    CHECK(follows(node, &sources[2]), "does not follow a better one");

    // it goes: we change at once to the better of those left
    for (double end = now_ns + 10.1e9; now_ns < end;) {
        step_sources(sources, 2);
        CHECK(node->ptp.is_locked && node->ptp.state == PTP_SLAVE, "state %d", node->ptp.state);
    }
    CHECK(follows(node, &sources[0]), "does not follow the better of those left");

    // it becomes worse than the other, if not than us too, and we never become master
    for (int i = 0; i < 2; i++) {
        sources[i].priority = i ? 255 : 120;
        for (double end = now_ns + 2.1e9; now_ns < end;) {
            step_sources(sources, 2);
            CHECK(node->ptp.is_locked && node->ptp.state == PTP_SLAVE, "state %d", node->ptp.state);
        }
        CHECK(follows(node, &sources[!i]), "does not leave one that is worse");
        sources[i].priority = 100;
        sources[!i].priority = i ? 100 : 110;
        if (!i)
            run_sources(10, sources, 2);
    }
    // and then both become worse than us
    sources[0].priority = 255;
    sources[1].priority = 254;
    run_sources(4, sources, 2);
    CHECK(is_follower_only ? follows(node, &sources[1]) : node->ptp.state == PTP_MASTER, "state %d", node->ptp.state);
    CHECK(node->ptp.is_locked, "lost lock");
}

// none keeps another from being followed
static void test_many(void) {
    // in turn
    reset(8);
    add_node(0, 1000, 1);
    source_t turns[3] = {make_source(20, 100, 0, 0.1), make_source(21, 30, 0, 0.4), make_source(22, 20, 0, 0.7)};
    uint8_t last = nodes[0].ptp.master_port_id[7];
    int changes = 0;

    while (now_ns < 20e9) {
        step_sources(turns, 3);
        changes += nodes[0].ptp.master_port_id[7] != last;
        last = nodes[0].ptp.master_port_id[7];
    }
    CHECK(follows(&nodes[0], &turns[2]), "does not follow the best of those in turn");
    CHECK(changes <= 3, "%d changes", changes);

    // those of NIST IR 8002, test PWR.c.3.3 part B: the best of them announces too seldom
    for (int is_follower_only = 0; is_follower_only < 2; is_follower_only++) {
        static const double intervals[5] = {0.8, 1, 1.3, 2, 4.001};
        source_t sources[5];

        reset(9);
        add_node(0, 1000, is_follower_only);
        for (int i = 0; i < 5; i++) {
            sources[i] = make_source((uint8_t)(20 + i), (uint8_t)(100 - i), 0, 0.01 * (5 - i));
            sources[i].interval = intervals[i];
        }
        run_sources(10, sources, 5);
        CHECK(follows(&nodes[0], &sources[3]), "follows %d", nodes[0].ptp.master_port_id[7]);

        // nor does that one keep us from becoming master
        run_sources(30, &sources[4], 1);
        CHECK(nodes[0].ptp.state == (is_follower_only ? PTP_LISTENING : PTP_MASTER), "state %d", nodes[0].ptp.state);
    }
}

// Those that announce too seldom to qualify, in turn, do not keep us from becoming master
static void test_seldom(void) {
    reset(11);
    add_node(0, 1000, 0);
    source_t sources[2] = {make_source(20, 100, 0, 0.5), make_source(21, 90, 0, 3)};

    sources[0].interval = sources[1].interval = 5;
    run_sources(24, sources, 2);
    CHECK(nodes[0].ptp.state == PTP_MASTER, "state %d", nodes[0].ptp.state);
}

// One that was heard once before our master went needs but one Announce more
static void test_heard_once(void) {
    for (int log_interval = 3; log_interval <= 4; log_interval++) {
        for (int is_follower_only = 0; is_follower_only < 2; is_follower_only++) {
            reset(12);
            add_node(0, 1000, is_follower_only);
            source_t master = make_source(20, 100, 0, 0.1), other = make_source(10, 50, (int8_t)log_interval, 21);

            while (now_ns < (21.1 + other.interval) * 1e9) {
                step();
                if (now_ns >= other.next_announce) {
                    other.next_announce += other.interval * 1e9;
                    send_announce(&other);
                }
                if (now_ns < 20e9)
                    step_sources(&master, 1);
                CHECK(nodes[0].ptp.state != PTP_MASTER, "became master");
            }
            CHECK(follows(&nodes[0], &other), "state %d at an interval of %g s", nodes[0].ptp.state, other.interval);
        }
    }
}

// More masters than there are places: the best is found, and there is always another
static void test_crowd(void) {
    source_t sources[8];

    reset(13);
    add_node(0, 1000, 0);
    for (int i = 0; i < 8; i++)
        sources[i] = make_source((uint8_t)(20 + i), (uint8_t)(100 - i), 0, 0.1 * (i + 1));
    for (int count = 8; count > 0; count--) {
        run_sources(6, sources, count);
        CHECK(follows(&nodes[0], &sources[count - 1]), "follows %d of %d", nodes[0].ptp.master_port_id[7] - 20, count);
    }
}

static void test_alternate(void) {
    reset(10);
    add_node(0, 1000, 1);
    source_t sources[2] = {make_source(20, 100, 0, 0.1), make_source(10, 50, 0, 0.2)};

    sources[1].flags = 1;
    run_sources(20, &sources[1], 1);
    CHECK(nodes[0].ptp.state == PTP_LISTENING, "followed an alternate master");
    run_sources(20, sources, 2);
    CHECK(follows(&nodes[0], &sources[0]), "does not follow the master");
    // they change places
    sources[0].flags = 1;
    sources[1].flags = 0;
    run_sources(2.1, sources, 2);
    CHECK(follows(&nodes[0], &sources[1]), "does not follow the new master");
    // the other stands by, and then our master goes
    run_sources(3, sources, 2);
    run_sources(5, sources, 1);
    CHECK(nodes[0].ptp.state == PTP_LISTENING, "followed one that had changed to an alternate");
    run_sources(3, sources, 2);
    // both stand by
    sources[1].flags = 1;
    run_sources(5, sources, 2);
    CHECK(nodes[0].ptp.state == PTP_LISTENING && nodes[0].ptp.is_locked, "state %d", nodes[0].ptp.state);
}

static void configure(int node, uint8_t domain, int is_follower_only) {
    ptp_configure(&nodes[node].ptp, domain, is_follower_only, timer_at(&nodes[node], now_ns));
}

static void test_configure(void) {
    ptp_clock_t *ptp = &nodes[0].ptp;

    reset(14);
    add_node(20, 1000, 0);
    source_t sources[2] = {make_source(20, 100, 0, 0.1), make_source(21, 100, 0, 0.3)};

    sources[1].domain = 127;
    run_sources(10, sources, 2);
    CHECK(follows(&nodes[0], &sources[0]) && ptp->is_locked, "state %d in domain 0", ptp->state);

    const ptp_clock_t before = *ptp;
    configure(0, 0, 0);
    CHECK(memcmp(&before, ptp, sizeof(before)) == 0, "the same settings changed something");

    // another domain's time is not this one's
    configure(0, 127, 0);
    CHECK(ptp->state == PTP_LISTENING && !ptp->is_locked, "state %d after a change of domain", ptp->state);
    run_sources(4, sources, 2);
    CHECK(follows(&nodes[0], &sources[1]) && ptp->is_locked, "state %d in domain 127", ptp->state);

    // in the same domain we remain locked
    configure(0, 127, 1);
    for (double end = now_ns + 4e9; now_ns < end;) {
        step_sources(sources, 2);
        CHECK(ptp->is_locked, "lost lock");
    }
    CHECK(follows(&nodes[0], &sources[1]), "state %d as a follower only", ptp->state);

    // and alone, are master or not as we are told
    run(20);
    CHECK(ptp->state == PTP_LISTENING, "state %d without a master", ptp->state);
    configure(0, 127, 0);
    run(4);
    CHECK(ptp->state == PTP_MASTER, "state %d when allowed to be master", ptp->state);
    configure(0, 127, 1);
    run(20);
    CHECK(ptp->state == PTP_LISTENING, "state %d when not allowed", ptp->state);

    // two of us meet only in the same domain
    reset(15);
    add_node(20, 1000, 0);
    add_node(-20, 1000, 0);
    configure(1, 127, 0);
    run(20);
    CHECK(nodes[0].ptp.state == PTP_MASTER && nodes[1].ptp.state == PTP_MASTER, "domains 0 and 127 mix");
    configure(0, 127, 0);
    run(20);
    CHECK((nodes[0].ptp.state == PTP_MASTER) != (nodes[1].ptp.state == PTP_MASTER), "states %d %d in domain 127",
          nodes[0].ptp.state, nodes[1].ptp.state);
}

// what others send that is not for us, or is damaged
static void test_foreign(void) {
    uint8_t data[64];

    reset(3);
    add_node(0, 1000, 0);
    add_node(0, 1000, 0);
    run(20);
    const ptp_clock_t before = nodes[1].ptp;
    ptp_message_t announce = {0};

    announce.length = 64;
    announce.data[0] = 0xb;
    announce.data[1] = 2;
    announce.data[3] = 64;
    announce.data[27] = 9;
    memset(&announce.data[47], 1, 14); // the best there could be

    announce.data[4] = 1; // but of another domain
    ptp_receive(&nodes[1].ptp, announce.data, 64, 0);
    announce.data[4] = 0;
    announce.data[0] = 0x1b; // or 802.1AS
    ptp_receive(&nodes[1].ptp, announce.data, 64, 0);
    announce.data[0] = 0xb;
    announce.data[1] = 1; // or version 1
    ptp_receive(&nodes[1].ptp, announce.data, 64, 0);
    announce.data[1] = 2;
    ptp_receive(&nodes[1].ptp, announce.data, 63, 0); // or cut short
    CHECK(memcmp(&before, &nodes[1].ptp, sizeof(before)) == 0, "a foreign message was used");

    // a Sync that is not from our master
    announce.data[0] = 0;
    announce.data[3] = 44;
    ptp_receive(&nodes[1].ptp, announce.data, 44, 0);
    CHECK(memcmp(&before, &nodes[1].ptp, sizeof(before)) == 0, "a foreign Sync was used");

    // for the sanitizers
    for (int i = 0; i < 2000000; i++) {
        const uint32_t length = (uint32_t)rand() % 65;

        for (uint32_t j = 0; j < sizeof(data); j++)
            data[j] = (uint8_t)(rand() >> 8);
        data[0] &= 0xf;
        data[1] = 2;
        data[2] = 0;
        data[3] = 64;
        data[4] = 0;
        if (i % 4)
            memcpy(&data[20], nodes[1].ptp.master_port_id, 10);
        if (i % 3 == 0)
            memcpy(&data[34], "\0\0\x6b", 3); // a plausible time
        uint8_t *exact = malloc(length ? length : 1);
        memcpy(exact, data, length);
        ptp_receive(&nodes[1].ptp, exact, length, (uint32_t)rand() * 2u);
        free(exact);
        if (i % 16 == 0) {
            ptp_message_t message;

            if (ptp_poll(&nodes[1].ptp, (uint32_t)rand() * 2u, &message) && message.is_event)
                ptp_sent(&nodes[1].ptp, (uint32_t)rand() * 2u);
        }
    }
}

int main(void) {
    test_follow("quiet", 0, 0, 0, 0, 0, 0, 100);
    test_follow("one step", 0, 0, 0, 1, 0, 0, 100);
    test_follow("Follow_Up before Sync", 0, 0, 0, 0, 1, 0, 250000);
    test_follow("jitter of 1 us", 1000, 0, 0, 0, 0, 0, 2000);
    test_follow("transparent switch", 0, 50000, 1, 0, 0, 0, 200);
    test_follow("transparent, one step", 0, 50000, 1, 1, 0, 0, 200);
    test_follow("one in ten lost", 0, 0, 0, 0, 0, 0.1, 100);
    test_master_alone();
    test_masters();
    test_timeout();
    test_stray();
    test_start();
    test_change(0);
    test_change(1);
    test_many();
    test_seldom();
    test_heard_once();
    test_crowd();
    test_alternate();
    test_configure();
    test_foreign();
    printf("%d failures\n", failures);
    return failures != 0;
}
