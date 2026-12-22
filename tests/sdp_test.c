// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd

// The SDP writer and parser, built for a host with the device's string limits.

#include <stdio.h>
#include <string.h>

#include "sap.h"
#include "aes67_utils.h"

static int failures;

#define EXPECT(cond)                                                           \
    do {                                                                       \
        if (!(cond)) {                                                         \
            fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #cond);         \
            failures++;                                                        \
        }                                                                      \
    } while (0)

#define EXPECT_CONTAINS(text, needle) EXPECT(strstr(text, needle) != NULL)

static void make_sender(aes67_sdp_t *sdp) {
    static const uint8_t origin[4] = {10, 10, 32, 8};
    static const uint8_t group[4] = {239, 69, 1, 2};
    static const uint8_t gmid[8] = {0x00, 0x1d, 0xc1, 0xff,
                                    0xfe, 0x12, 0x34, 0x56};

    aes67_sdp_set_defaults(sdp);
    aes67_sdp_set_session_id(sdp, 1234567890);
    aes67_sdp_set_ipv4_session_origin(sdp, origin);
    aes67_sdp_set_ipv4_address(sdp, group);
    strcpy(sdp->session_name, "Monitor Two : 1");
    strcpy(sdp->information, "Output 1");
    aes67_sdp_set_payload_type(sdp, 96);
    aes67_sdp_set_encoding(sdp, AES67_ENCODING_L24);
    sdp->sample_rate = 48000;
    sdp->channel_count = 8;
    sdp->packet_duration = 1.0;
    aes67_sdp_set_ptp_gmid(sdp, gmid);
    aes67_sdp_set_ptp_domain(sdp, 0);
    sdp->clock_offset = 0;
}

static void a_sender_sdp_carries_the_ravenna_attributes(void) {
    static const char expected[] =
        "v=0\r\n"
        "o=- 1234567890 1234567890 IN IP4 10.10.32.8\r\n"
        "s=Monitor Two : 1\r\n"
        "c=IN IP4 239.69.1.2/32\r\n"
        "t=0 0\r\n"
        "a=clock-domain:PTPv2 0\r\n"
        "a=keywds:XMOS\r\n"
        "m=audio 5004 RTP/AVP 96\r\n"
        "i=Output 1\r\n"
        "a=sendonly\r\n"
        "a=rtpmap:96 L24/48000/8\r\n"
        "a=ptime:1.000000\r\n"
        "a=ts-refclk:ptp=IEEE1588-2008:00-1d-c1-ff-fe-12-34-56\r\n"
        "a=mediaclk:direct=0\r\n"
        "a=clock-domain:PTPv2 0\r\n"
        "a=sync-time:0\r\n"
        "a=framecount:48\r\n";
    aes67_sdp_t sdp;
    char text[AES67_SDP_MAX_LEN];

    make_sender(&sdp);
    EXPECT(aes67_sdp_to_string(&sdp, text, sizeof(text)) == AES67_STATUS_OK);
    EXPECT(strcmp(text, expected) == 0);
    if (strcmp(text, expected) != 0)
        fprintf(stderr, "%s", text);
}

static void a_written_sdp_parses_back_and_rewrites_the_same(void) {
    aes67_sdp_t sdp, parsed;
    char text[AES67_SDP_MAX_LEN], again[AES67_SDP_MAX_LEN];

    make_sender(&sdp);
    aes67_sdp_set_ptp_domain(&sdp, 3);
    sdp.clock_offset = 3000000000u;
    sdp.packet_duration = 0.125;
    EXPECT(aes67_sdp_to_string(&sdp, text, sizeof(text)) == AES67_STATUS_OK);
    EXPECT_CONTAINS(text, "t=0 0\r\na=clock-domain:PTPv2 3\r\n");
    EXPECT_CONTAINS(text, "a=ts-refclk:ptp=IEEE1588-2008:00-1d-c1-ff-fe-12-34-56:3\r\n");
    EXPECT_CONTAINS(text, "a=mediaclk:direct=3000000000\r\n"
                          "a=clock-domain:PTPv2 3\r\n"
                          "a=sync-time:3000000000\r\n"
                          "a=framecount:6\r\n");

    EXPECT(aes67_sdp_parse_string(text, &parsed) == AES67_STATUS_OK);
    EXPECT(strcmp(parsed.address, "239.69.1.2") == 0);
    EXPECT(strcmp(parsed.port, "5004") == 0);
    EXPECT(strcmp(parsed.session_name, "Monitor Two : 1") == 0);
    EXPECT(parsed.channel_count == 8 && parsed.sample_rate == 48000);
    EXPECT(parsed.ptp_domain == 3);
    EXPECT(parsed.clock_offset == 3000000000u);
    EXPECT(parsed.sync_time == parsed.clock_offset);
    EXPECT(parsed.framecount == 6);

    EXPECT(aes67_sdp_to_string(&parsed, again, sizeof(again)) == AES67_STATUS_OK);
    EXPECT(strcmp(text, again) == 0);
}

static void the_ttl_follows_the_groups_scope(void) {
    static const uint8_t local_control[4] = {224, 0, 0, 107};
    static const uint8_t internetwork_control[4] = {224, 0, 1, 129};
    static const uint8_t administered[4] = {239, 69, 1, 2};
    aes67_sdp_t sdp;
    char text[AES67_SDP_MAX_LEN];

    // RFC 5771 Section 4: 224.0.0.0/24 is never forwarded
    EXPECT(aes67_multicast_ttl(local_control) == 1);
    EXPECT(aes67_multicast_ttl(internetwork_control) == 32);
    EXPECT(aes67_multicast_ttl(administered) == 32);

    make_sender(&sdp);
    aes67_sdp_set_ipv4_address(&sdp, local_control);
    EXPECT(aes67_sdp_to_string(&sdp, text, sizeof(text)) == AES67_STATUS_OK);
    EXPECT_CONTAINS(text, "c=IN IP4 224.0.0.107/1\r\n");
    aes67_sdp_set_ipv4_address(&sdp, internetwork_control);
    EXPECT(aes67_sdp_to_string(&sdp, text, sizeof(text)) == AES67_STATUS_OK);
    EXPECT_CONTAINS(text, "c=IN IP4 224.0.1.129/32\r\n");
}

static void a_session_is_announced_with_its_own_ttl(void) {
    static const uint8_t local_control[4] = {224, 0, 0, 107};
    static const uint8_t administered[4] = {239, 69, 1, 2};
    static const uint8_t host[4] = {10, 10, 32, 9};
    aes67_sdp_t sdp;

    // RFC 2974 Section 3: a SAP announcement goes as far as its session
    make_sender(&sdp);
    aes67_sdp_set_ipv4_address(&sdp, local_control);
    EXPECT(aes67_sap_ttl(&sdp) == 1);
    aes67_sdp_set_ipv4_address(&sdp, administered);
    EXPECT(aes67_sap_ttl(&sdp) == 32);
    aes67_sdp_set_ipv4_address(&sdp, host);
    EXPECT(aes67_sap_ttl(&sdp) == AES67_MULTICAST_TTL);
}

static void a_unicast_or_ipv6_connection_has_no_ttl(void) {
    static const uint8_t host[4] = {10, 10, 32, 9};
    aes67_sdp_t sdp;
    char text[AES67_SDP_MAX_LEN];

    make_sender(&sdp);
    aes67_sdp_set_ipv4_address(&sdp, host);
    EXPECT(aes67_sdp_to_string(&sdp, text, sizeof(text)) == AES67_STATUS_OK);
    EXPECT_CONTAINS(text, "c=IN IP4 10.10.32.9\r\n");

    aes67_sdp_set_address(&sdp, "ff02::1:2");
    EXPECT(aes67_sdp_to_string(&sdp, text, sizeof(text)) == AES67_STATUS_OK);
    EXPECT_CONTAINS(text, "c=IN IP6 ff02::1:2\r\n");
}

static void a_parsed_ttl_is_not_part_of_the_address(void) {
    static const char dante[] =
        "v=0\r\n"
        "o=- 1 2 IN IP4 10.10.32.20\r\n"
        "s=Dante : 1\r\n"
        "c=IN IP4 239.69.20.1/32\r\n"
        "t=0 0\r\n"
        "m=audio 5004 RTP/AVP 97\r\n"
        "a=rtpmap:97 L24/48000/2\r\n"
        "a=ptime:1\r\n"
        "a=ts-refclk:ptp=IEEE1588-2008:00-1d-c1-ff-fe-00-00-01:0\r\n"
        "a=mediaclk:direct=1266592257\r\n";
    aes67_sdp_t parsed;

    EXPECT(aes67_sdp_parse_string(dante, &parsed) == AES67_STATUS_OK);
    EXPECT(strcmp(parsed.address, "239.69.20.1") == 0);
    EXPECT(parsed.clock_offset == 1266592257u);
    EXPECT(parsed.sync_time == 0 && parsed.framecount == 0);
}

static void a_withdrawn_sender_writes_only_its_origin(void) {
    aes67_sdp_t sdp;
    char text[AES67_SDP_MAX_LEN];

    make_sender(&sdp);
    sdp.payload_type = 0;
    EXPECT(aes67_sdp_to_string(&sdp, text, sizeof(text)) == AES67_STATUS_OK);
    EXPECT(strcmp(text, "v=0\r\no=- 1234567890 1234567890 IN IP4 10.10.32.8\r\n") == 0);
}

static void the_longest_sender_sdp_fits_every_sdp_buffer(void) {
    aes67_sdp_t sdp;
    char text[AES67_SDP_MAX_LEN];
    size_t len;

    make_sender(&sdp);
    memset(sdp.session_id, '9', sizeof(sdp.session_id) - 1);
    sdp.session_id[sizeof(sdp.session_id) - 1] = '\0';
    strcpy(sdp.session_origin, "255.255.255.255");
    memset(sdp.session_name, 'S', sizeof(sdp.session_name) - 1);
    sdp.session_name[sizeof(sdp.session_name) - 1] = '\0';
    memset(sdp.information, 'I', sizeof(sdp.information) - 1);
    sdp.information[sizeof(sdp.information) - 1] = '\0';
    strcpy(sdp.address, "239.255.255.255");
    strcpy(sdp.port, "65535");
    sdp.payload_type = 127;
    sdp.channel_count = 100;
    sdp.sample_rate = 192000;
    sdp.packet_duration = 20.0;
    aes67_sdp_set_ptp_domain(&sdp, 127);
    sdp.clock_offset = 4294967295u;

    EXPECT(aes67_sdp_to_string(&sdp, text, sizeof(text)) == AES67_STATUS_OK);
    len = strlen(text);
    // the SAP packet, the manager's copies and the host's chunked transfer
    // all hold AES67_SDP_MAX_LEN bytes including the terminator
    EXPECT(len < AES67_SDP_MAX_LEN);
    EXPECT(len + 1 + AES67_SAP_MAX_HEADER <= AES67_SAP_MAX_LEN);
    printf("longest sender SDP: %zu of %d bytes\n", len, AES67_SDP_MAX_LEN);
}

int main(void) {
    a_sender_sdp_carries_the_ravenna_attributes();
    a_written_sdp_parses_back_and_rewrites_the_same();
    the_ttl_follows_the_groups_scope();
    a_session_is_announced_with_its_own_ttl();
    a_unicast_or_ipv6_connection_has_no_ttl();
    a_parsed_ttl_is_not_part_of_the_address();
    a_withdrawn_sender_writes_only_its_origin();
    the_longest_sender_sdp_fits_every_sdp_buffer();

    if (failures) {
        fprintf(stderr, "%d failure(s)\n", failures);
        return 1;
    }
    printf("sdp_test: all passed\n");
    return 0;
}
