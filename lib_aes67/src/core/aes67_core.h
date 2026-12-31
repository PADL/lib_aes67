// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

#pragma once

/*
 * The C interface to the statusbar AES67 library (core/aes67_core.cpp).
 *
 * The implementation is C++23, which xcc cannot compile. core/generate.sh
 * compiles it with upstream clang and writes generated/ (assembly for XS2A), so
 * it must not depend on the configuration of the firmware. The two compilers
 * align 64-bit types differently: there must be none here, other than by value.
 */

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef __XC__
#define AES67_CORE_PTR(type) type *unsafe
#else
#define AES67_CORE_PTR(type) type *
#endif

#define AES67_CORE_NAME_MAX 32

enum aes67_core_encoding {
    AES67_CORE_L16,
    AES67_CORE_L24,
    AES67_CORE_L32,
    AES67_CORE_AM824
};

enum aes67_core_result {
    AES67_CORE_OK,
    AES67_CORE_INVALID,             // not a session description, or not a usable one
    AES67_CORE_UNKNOWN_ENCODING,
    AES67_CORE_NO_SPACE
};

// the timestamps follow PTP (a=mediaclk:direct); others cannot be placed
#define AES67_CORE_FLAG_DIRECT_CLOCK 0x1
// only packets from src_addr belong to the stream (RFC 4570)
#define AES67_CORE_FLAG_SOURCE_FILTER 0x2

// what an SDP says of its first audio stream
typedef struct _aes67_core_session {
    char name[AES67_CORE_NAME_MAX]; // truncated, always terminated
    uint32_t key[2];                // identifies the session, across its versions
    uint32_t session_id;            // the low words, if longer
    uint32_t session_version;
    uint32_t sample_rate;
    uint32_t packet_time_us;
    uint32_t frames_per_packet;
    uint32_t clock_offset;
    uint16_t channel_count;
    uint16_t dest_port;
    uint8_t encoding;               // aes67_core_encoding
    uint8_t sample_size;            // bytes per sample
    uint8_t payload_type;
    uint8_t flags;
    uint8_t origin_addr[4];         // o=, or zero if that is a host name
    uint8_t src_addr[4];            // the source filter's, else origin_addr
    uint8_t dest_addr[4];
    uint8_t ttl;                    // of dest_addr, if it is multicast
    uint8_t ptp_domain;
    uint8_t reserved[2];
    uint8_t gm_id[8];
} aes67_core_session_t;

typedef struct _aes67_core_sap {
    uint32_t key[2];                // of the session in the o= line
    uint16_t sdp_offset;            // into the packet
    uint16_t sdp_length;
    uint8_t is_deletion;
    uint8_t reserved[3];
} aes67_core_sap_t;

int32_t aes67_core_parse_sdp(AES67_CORE_PTR(const char) text, uint32_t length,
                             AES67_CORE_PTR(aes67_core_session_t) session);
int32_t aes67_core_parse_sap(AES67_CORE_PTR(const uint8_t) packet, uint32_t length,
                             AES67_CORE_PTR(aes67_core_sap_t) sap);

// These return the length written, or 0 if it does not fit. The SDP is terminated;
// its length does not count that.
uint32_t aes67_core_write_sdp(AES67_CORE_PTR(const aes67_core_session_t) session,
                              AES67_CORE_PTR(char) text, uint32_t size);
// a deletion carries only the SDP's o= line
uint32_t aes67_core_write_sap(int32_t is_deletion, AES67_CORE_PTR(const uint8_t) origin,
                              AES67_CORE_PTR(const char) sdp, uint32_t sdp_length,
                              AES67_CORE_PTR(uint8_t) packet, uint32_t size);

/*
 * A receiver: which frames carry the stream's packets, and in what order.
 */

#define AES67_CORE_RECEIVER_WORDS 88

typedef struct _aes67_core_receiver {
    uint32_t words[AES67_CORE_RECEIVER_WORDS];
} aes67_core_receiver_t;

typedef struct _aes67_core_packet {
    uint32_t timestamp;             // of the first frame, on the media clock
    uint32_t frame_count;
    uint32_t payload_offset;        // into the Ethernet frame
} aes67_core_packet_t;

typedef struct _aes67_core_counters {
    uint32_t packets;
    uint32_t lost;                  // sample frames
    uint32_t dropped;               // packets
    uint32_t ssrc;
} aes67_core_counters_t;

void aes67_core_receiver_init(AES67_CORE_PTR(aes67_core_receiver_t) receiver,
                              AES67_CORE_PTR(const aes67_core_session_t) session);
// True if the Ethernet frame is the stream's next packet. `now` is the media clock.
int32_t aes67_core_receive(AES67_CORE_PTR(aes67_core_receiver_t) receiver,
                           AES67_CORE_PTR(const uint8_t) frame, uint32_t length,
                           uint32_t now_hi, uint32_t now_lo,
                           AES67_CORE_PTR(aes67_core_packet_t) packet);
void aes67_core_receiver_counters(AES67_CORE_PTR(const aes67_core_receiver_t) receiver,
                                  AES67_CORE_PTR(aes67_core_counters_t) counters);

/*
 * A sender: the headers of its packets.
 */

#define AES67_CORE_HEADERS_MAX 58

typedef struct _aes67_core_sender {
    uint8_t headers[AES67_CORE_HEADERS_MAX];
    uint8_t length;
    uint8_t reserved;
} aes67_core_sender_t;

// Prepares the Ethernet, IPv4, UDP and RTP headers; false if a packet would not fit.
int32_t aes67_core_sender_init(AES67_CORE_PTR(aes67_core_sender_t) sender,
                               AES67_CORE_PTR(const aes67_core_session_t) session,
                               AES67_CORE_PTR(const uint8_t) src_mac,
                               AES67_CORE_PTR(const uint8_t) src_addr, uint8_t dscp);

#ifdef __cplusplus
}
#endif
