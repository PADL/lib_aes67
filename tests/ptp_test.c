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

// Only a master sends these
static int is_master(int node) {
    nodes[node].sent[0] = 0;
    run(1);
    return nodes[node].sent[0] != 0;
}

// that it says it follows, as in its clock identity
static int grandmaster_of(int node) {
    uint8_t id[8];

    ptp_get_grandmaster(&nodes[node].ptp, id);
    return id[7] - 1;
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
    run(120);

    CHECK(is_master(0) && !is_master(1) && grandmaster_of(1) == 0, "%s: not followed", name);
    const double error = worst(0, 1, 60);
    CHECK(error < limit, "%s: %.0f ns away", name, error);
    printf("%-28s at most %7.0f ns away\n", name, error);
    CHECK(nodes[0].sent[1] == 0 && nodes[1].sent[1] > 100, "%s: Delay_Req %d %d", name, nodes[0].sent[1],
          nodes[1].sent[1]);
}

// Ours is valid once it has settled, and remains so for longer than the timer takes to wrap
static void test_master_alone(void) {
    int was_valid = 0;

    for (unsigned seed = 0; seed < 100; seed++) {
        reset(seed);
        add_node(10, 1000, 0);
        for (was_valid = 0; now_ns < 12e9;) {
            step();
            // asked between polls, which are not quite regular
            now_ns += 50000 * uniform();
            const int is_valid = ptp_is_valid(&nodes[0].ptp, timer_at(&nodes[0], now_ns));
            CHECK(!is_valid || time_of(&nodes[0]) > 4000000000, "valid without a time");
            CHECK(is_valid || !was_valid, "no longer valid");
            was_valid = is_valid;
        }
        CHECK(was_valid && is_master(0), "is not master");
    }
    for (int i = 0; i < 1000; i++) {
        const int64_t before = time_of(&nodes[0]);

        run(0.1);
        const int64_t elapsed = time_of(&nodes[0]) - before;
        if (!ptp_is_valid(&nodes[0].ptp, timer_at(&nodes[0], now_ns)) || llabs(elapsed - 100000000) > 260000) {
            CHECK(0, "%lld ns in 0.1 s, after %.1f s", (long long)elapsed, now_ns / 1e9);
            return;
        }
    }
}

static void test_masters(void) {
    reset(2);
    add_node(10, 1000, 0);
    add_node(-20, 1000, 0);
    add_node(30, 1000, 1);
    nodes[0].is_up = 0;
    run(20);
    CHECK(is_master(1) && !is_master(2) && grandmaster_of(2) == 1, "the second is not followed");
    CHECK(ptp_is_valid(&nodes[1].ptp, timer_at(&nodes[1], now_ns)), "master is not valid");

    // a better one
    nodes[0].is_up = 1;
    ptp_restart(&nodes[0].ptp, timer_at(&nodes[0], now_ns));
    run(30);
    CHECK(grandmaster_of(0) == grandmaster_of(1) && grandmaster_of(1) == grandmaster_of(2), "follow %d %d %d",
          grandmaster_of(0), grandmaster_of(1), grandmaster_of(2));
    CHECK(worst(0, 1, 5) < 1000 && worst(0, 2, 5) < 1000, "do not agree");

    // it goes: the other keeps its time, and the third follows without a break
    nodes[0].is_up = 0;
    run(30);
    CHECK(is_master(1) && grandmaster_of(2) == 1, "the second does not take over");
    CHECK(worst(1, 2, 5) < 1000, "do not follow");

    // a follower only never becomes master, but keeps the time
    nodes[1].is_up = 0;
    run(30);
    CHECK(nodes[2].sent[0] + nodes[2].sent[8] + nodes[2].sent[9] + nodes[2].sent[11] == 0, "a follower only sent");
    CHECK(ptp_is_valid(&nodes[2].ptp, timer_at(&nodes[2], now_ns)), "lost the time");
}

static void configure(int node, uint8_t domain, int is_follower_only) {
    ptp_configure(&nodes[node].ptp, domain, is_follower_only, timer_at(&nodes[node], now_ns));
    CHECK(nodes[node].ptp.domain == domain, "domain %d", nodes[node].ptp.domain);
}

static void test_configure(void) {
    reset(15);
    add_node(20, 1000, 0);
    add_node(-20, 1000, 0);
    configure(1, 127, 0);
    run(20);
    CHECK(is_master(0) && is_master(1), "domains 0 and 127 mix");

    // another domain's time is not this one's
    configure(0, 127, 1);
    CHECK(!ptp_is_valid(&nodes[0].ptp, timer_at(&nodes[0], now_ns)), "valid after a change of domain");
    run(20);
    CHECK(!is_master(0) && grandmaster_of(0) == 1, "does not follow in domain 127");
    CHECK(worst(1, 0, 5) < 1000, "does not agree in domain 127");

    // in the same domain we remain locked, and are master as we are told
    configure(0, 127, 0);
    CHECK(ptp_is_valid(&nodes[0].ptp, timer_at(&nodes[0], now_ns)), "lost the time");
    run(20);
    CHECK(is_master(0) != is_master(1), "%d masters in domain 127", is_master(0) + is_master(1));
    nodes[1].is_up = 0;
    run(20);
    CHECK(is_master(0), "not master when alone");
    configure(0, 127, 1);
    run(20);
    CHECK(!is_master(0), "master when not allowed to be");
}

// what is damaged
static void test_foreign(void) {
    uint8_t data[64];

    reset(3);
    add_node(0, 1000, 0);
    add_node(0, 1000, 0);
    run(20);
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
            memcpy(&data[20], "\x02\0\0\xff\xfe\0\0\x01\0\x01", 10); // as from node 0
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
    test_configure();
    test_foreign();
    printf("%d failures\n", failures);
    return failures != 0;
}
