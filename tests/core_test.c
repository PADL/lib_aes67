// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

/*
 * Exercises the C++ core. The output must be the same on the host, where the core
 * is compiled normally, and on XS2A (in xsim), where it is the generated assembly.
 * Lines starting with "#" are measurements, which differ.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "aes67_core.h"

#ifdef __XS2A__
#include <xs1.h>
static unsigned now(void) {
    unsigned t;
    asm volatile("gettime %0" : "=r"(t));
    return t;
}
// paints the stack below the caller, and finds how much of it was used
#define PAINT_WORDS 1500
static unsigned *sp(void) {
    unsigned *p;
    asm volatile("ldaw %0, sp[0]" : "=r"(p));
    return p;
}
#define MEASURE(name, call)                                                    \
    do {                                                                       \
        unsigned *top = sp(), used = PAINT_WORDS, t0, t1;                      \
        for (unsigned i = 8; i < PAINT_WORDS; i++)                             \
            *(volatile unsigned *)(top - i) = 0xa5a5a5a5;                      \
        t0 = now();                                                            \
        call;                                                                  \
        t1 = now();                                                            \
        while (used > 8 && top[-(int)used + 1] == 0xa5a5a5a5)                  \
            used--;                                                            \
        printf("# %s: %u stack words, %u ticks\n", name, used, t1 - t0);       \
    } while (0)
#else
#define MEASURE(name, call) call
#endif

static const char stage[] =
    "v=0\r\no=- 1311738121 1311738121 IN IP4 192.168.1.1\r\ns=Stage left I/O\r\n"
    "c=IN IP4 239.0.0.1/32\r\nt=0 0\r\nm=audio 5004 RTP/AVP 96\r\ni=Channels 1-8\r\n"
    "a=rtpmap:96 L24/48000/8\r\na=recvonly\r\na=ptime:1\r\n"
    "a=ts-refclk:ptp=IEEE1588-2008:39-A7-94-FF-FE-07-CB-D0:0\r\n"
    "a=mediaclk:direct=963214424\r\n";
static const char dante[] =
    "v=0\r\no=- 12345678 12345679 IN IP4 10.10.32.7\r\ns=AVIOUSBC-1 : 1\r\n"
    "c=IN IP4 239.69.1.2/32\r\nt=0 0\r\na=keywds:Dante\r\nm=audio 5004 RTP/AVP 97\r\n"
    "i=2 channels: Left, Right\r\na=recvonly\r\na=rtpmap:97 L24/48000/2\r\na=ptime:1\r\n"
    "a=ts-refclk:ptp=IEEE1588-2008:00-1D-C1-FF-FE-12-34-56:0\r\na=mediaclk:direct=0\r\n";
static const char odd[] =
    "v=0\no=user 99 100 IN IP4 mixer.example\ns=A name that is much longer than thirty-one\nt=0 0\n"
    "m=audio 6000 RTP/AVP 98 99 100\nc=IN IP4 239.1.2.3\na=rtpmap:98 L16/48000/2\n"
    "a=rtpmap:99 L24/48000/2\na=rtpmap:100 opus/48000/2\na=ptime:0.125\n"
    "a=source-filter: incl IN IP4 239.1.2.3 10.0.0.9\na=ts-refclk:ptp=IEEE1588-2008:traceable\na=mediaclk:sender\n";
static const char opus[] =
    "v=0\r\no=- 1 1 IN IP4 10.0.0.1\r\ns=x\r\nc=IN IP4 239.0.0.1/32\r\nt=0 0\r\n"
    "m=audio 5004 RTP/AVP 96\r\na=rtpmap:96 opus/48000/2\r\n";

static void print_session(const aes67_core_session_t *s) {
    printf("  \"%s\" key %08x%08x id %u version %u rate %u ptime %u frames %u offset %u channels %u port %u encoding %u size %u "
           "pt %u flags %u origin %u.%u.%u.%u src %u.%u.%u.%u dest %u.%u.%u.%u/%u domain %u gm",
           s->name, (unsigned)s->key[0], (unsigned)s->key[1], (unsigned)s->session_id,
           (unsigned)s->session_version, (unsigned)s->sample_rate,
           (unsigned)s->packet_time_us, (unsigned)s->frames_per_packet, (unsigned)s->clock_offset, s->channel_count,
           s->dest_port, s->encoding, s->sample_size, s->payload_type, s->flags, s->origin_addr[0], s->origin_addr[1],
           s->origin_addr[2], s->origin_addr[3], s->src_addr[0], s->src_addr[1], s->src_addr[2], s->src_addr[3],
           s->dest_addr[0], s->dest_addr[1], s->dest_addr[2], s->dest_addr[3], s->ttl, s->ptp_domain);
    for (int i = 0; i < 8; i++)
        printf("%c%02x", i ? '-' : ' ', s->gm_id[i]);
    printf("\n");
}

static void test_sdp(const char *name, const char *text) {
    static char written[1024];
    static uint8_t packet[1100];
    aes67_core_session_t session, again;
    aes67_core_sap_t sap;
    int32_t result = -1;
    uint32_t length = 0, size = 0;

    MEASURE("parse_sdp", result = aes67_core_parse_sdp(text, strlen(text), &session));
    printf("%s: %d\n", name, (int)result);
    if (result != AES67_CORE_OK)
        return;
    print_session(&session);

    MEASURE("write_sdp", length = aes67_core_write_sdp(&session, written, sizeof(written)));
    printf("%s", written);
    printf("  again %d\n", (int)aes67_core_parse_sdp(written, length, &again));
    print_session(&again);
    // every size that is too small
    for (uint32_t i = 0; i <= length; i++)
        if (aes67_core_write_sdp(&session, written, i) != 0)
            printf("overflow at %u\n", (unsigned)i);

    MEASURE("write_sap", size = aes67_core_write_sap(0, session.origin_addr, text, strlen(text), packet, sizeof(packet)));
    MEASURE("parse_sap", result = aes67_core_parse_sap(packet, size, &sap));
    printf("  announcement of %u: %d key %d sdp %d deletion %d\n", (unsigned)size, (int)result,
           memcmp(sap.key, session.key, sizeof(sap.key)) == 0,
           sap.sdp_length == strlen(text) && memcmp(&packet[sap.sdp_offset], text, sap.sdp_length) == 0,
           sap.is_deletion);
    size = aes67_core_write_sap(1, session.origin_addr, text, strlen(text), packet, sizeof(packet));
    result = aes67_core_parse_sap(packet, size, &sap);
    printf("  deletion of %u: %d key %d deletion %d\n", (unsigned)size, (int)result,
           memcmp(sap.key, session.key, sizeof(sap.key)) == 0, sap.is_deletion);
}

static uint32_t seed = 1;
static uint32_t next_random(void) { return seed = seed * 1103515245 + 12345; }

// Input from the network must never do worse than be refused.
static void test_damage(unsigned rounds) {
    static uint8_t packet[1100], damaged[1100];
    unsigned accepted = 0, sum = 0;
    aes67_core_session_t session;
    aes67_core_sap_t sap;
    const uint8_t origin[4] = {10, 10, 32, 7};
    const uint32_t size = aes67_core_write_sap(0, origin, dante, strlen(dante), packet, sizeof(packet));

    for (unsigned i = 0; i < rounds; i++) {
        uint32_t length = i % 3 ? size : (next_random() >> 8) % (size + 1);
        memcpy(damaged, packet, size);
        for (unsigned j = 0; j < 1 + i % 4; j++)
            damaged[(next_random() >> 8) % (i % 5 ? size : 30)] = (uint8_t)(next_random() >> 16);
        if (aes67_core_parse_sap(damaged, length, &sap) != AES67_CORE_OK)
            continue;
        if ((uint32_t)sap.sdp_offset + sap.sdp_length > length)
            printf("sdp outside the packet\n");
        accepted++;
        sum += aes67_core_parse_sdp((char *)&damaged[sap.sdp_offset], sap.sdp_length, &session) + session.sample_rate % 97;
    }
    printf("damaged packets: %u accepted, sum %u\n", accepted, sum);
}

static uint8_t frame[2 + 1514];

static uint32_t make_frame(const aes67_core_sender_t *sender, uint32_t payload, uint16_t sequence, uint32_t timestamp) {
    uint8_t *p = &frame[2], *rtp = &p[sender->length - 12];

    memcpy(p, sender->headers, sender->length);
    rtp[2] = sequence >> 8;
    rtp[3] = (uint8_t)sequence;
    for (int i = 0; i < 4; i++) {
        rtp[4 + i] = (uint8_t)(timestamp >> (24 - 8 * i));
        rtp[8 + i] = 0x11 * (i + 1);
    }
    for (uint32_t i = 0; i < payload; i++)
        p[sender->length + i] = (uint8_t)i;
    return sender->length + payload;
}

static void test_stream(void) {
    static aes67_core_receiver_t receiver;
    // in order, late, duplicate, a gap, a jump that must be confirmed
    static const uint16_t sequences[] = {65533, 65534, 0, 65535, 65535, 1, 5, 6, 20000, 20001, 20002};
    const uint8_t mac[6] = {2, 0, 0, 1, 2, 3}, addr[4] = {192, 168, 1, 1}, other[4] = {239, 0, 0, 2};
    aes67_core_session_t session;
    aes67_core_sender_t sender;
    aes67_core_packet_t packet = {0};
    aes67_core_counters_t counters;
    uint32_t length, payload;
    int32_t result = 0;

    aes67_core_parse_sdp(stage, strlen(stage), &session);
    payload = session.frames_per_packet * session.channel_count * session.sample_size;
    MEASURE("sender_init", result = aes67_core_sender_init(&sender, &session, mac, addr, 34));
    printf("sender %d headers:", (int)result);
    for (int i = 0; i < sender.length; i++)
        printf(" %02x", sender.headers[i]);
    printf("\n");

    MEASURE("receiver_init", aes67_core_receiver_init(&receiver, &session));
    for (unsigned i = 0; i < sizeof(sequences) / sizeof(*sequences); i++) {
        const uint32_t index = 0xffffff00u + 48 * i;
        length = make_frame(&sender, payload, sequences[i], index + session.clock_offset);
        MEASURE("receive", result = aes67_core_receive(&receiver, &frame[2], length, 25, index + 100, &packet));
        printf("sequence %u: %d", sequences[i], (int)result);
        if (result)
            printf(" timestamp %08x frames %u at %u", (unsigned)packet.timestamp, (unsigned)packet.frame_count,
                   (unsigned)packet.payload_offset);
        printf("\n");
    }

    // not the stream's
    length = make_frame(&sender, payload, 20003, 0);
    frame[2 + 14 + 10] ^= 1;
    printf("bad checksum %d\n", (int)aes67_core_receive(&receiver, &frame[2], length, 25, 0, &packet));
    frame[2 + 14 + 10] ^= 1;
    for (uint32_t i = 0; i < length; i += 7)
        if (aes67_core_receive(&receiver, &frame[2], i, 25, 0, &packet))
            printf("accepted %u octets\n", (unsigned)i);
    length = make_frame(&sender, payload - 1, 20003, 0);
    printf("bad size %d\n", (int)aes67_core_receive(&receiver, &frame[2], length, 25, 0, &packet));
    memcpy(session.dest_addr, other, 4);
    aes67_core_sender_init(&sender, &session, mac, addr, 34);
    length = make_frame(&sender, payload, 20003, 0);
    printf("other group %d\n", (int)aes67_core_receive(&receiver, &frame[2], length, 25, 0, &packet));

    aes67_core_receiver_counters(&receiver, &counters);
    printf("packets %u lost %u dropped %u ssrc %08x\n", (unsigned)counters.packets, (unsigned)counters.lost,
           (unsigned)counters.dropped, (unsigned)counters.ssrc);
}

int main(int argc, char **argv) {
    if (argc > 1) { // on the host, with sanitizers
        test_damage((unsigned)atoi(argv[1]));
        return 0;
    }
    test_sdp("stage", stage);
    test_sdp("dante", dante);
    test_sdp("odd", odd);
    test_sdp("opus", opus);
    test_sdp("empty", "");
    test_stream();
    test_damage(12);
    return 0;
}
