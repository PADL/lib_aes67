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

static void add_node(double ppm, double link_ns, int is_slave_only) {
    node_t *node = &nodes[node_count];
    const uint8_t mac_addr[6] = {2, 0, 0, 0, 0, (uint8_t)(node_count + 1)};

    memset(node, 0, sizeof(*node));
    node->ppm = ppm;
    node->start = 4.2e9 - node_count * 1e8; // soon to wrap
    node->link_ns = link_ns;
    node->is_up = 1;
    ptp_init(&node->ptp, mac_addr, is_slave_only, timer_at(node, now_ns));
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
    nodes[0].ptp.master_rank[1] = 251;
    run(5);
    CHECK(nodes[1].ptp.state == PTP_MASTER && nodes[0].ptp.state == PTP_SLAVE, "states %d %d", nodes[0].ptp.state,
          nodes[1].ptp.state);
}

// A master that sends what it is told to, with the true time, and hears nothing
typedef struct source {
    uint8_t id, priority;
    int8_t log_interval;    // of its Announces
    uint8_t flags;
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
    test_foreign();
    printf("%d failures\n", failures);
    return failures != 0;
}
