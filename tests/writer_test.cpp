// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

// The core's own SDP writer must write what statusbar's does (host only).

#include "aes67_core.h"
#include "padl/sdp/sdp_session.hpp"

#include <cstdio>
#include <cstring>

int
main() {
    int failures = 0, count = 0;

    for (const uint32_t micros : {125, 250, 333, 1000, 4000}) {
        for (const uint8_t encoding : {AES67_CORE_L16, AES67_CORE_L24, AES67_CORE_L32}) {
            for (const uint8_t domain : {0, 127}) {
                for (const char *name : {"Mixer: 1", "", "a\r\nb=c"}) {
                    aes67_core_session_t in{.session_id = 4000000000,
                                            .session_version = 7,
                                            .sample_rate = 96000,
                                            .packet_time_us = micros,
                                            .clock_offset = 4294967295,
                                            .channel_count = 8,
                                            .dest_port = 5004,
                                            .encoding = encoding,
                                            .payload_type = 98,
                                            .origin_addr = {10, 10, 32, 240},
                                            .dest_addr = {239, 69, 83, 1},
                                            .ttl = 32,
                                            .ptp_domain = domain,
                                            .gm_id = {0, 0x1d, 0xc1, 0xff, 0xfe, 0x12, 0x34, 0xab}};
                    char text[1024];
                    std::strcpy(in.name, name);
                    const auto length = aes67_core_write_sdp(&in, text, sizeof(text));
                    const auto session = padl::sdp::parse({text, length});
                    const auto expected = session ? padl::sdp::to_string(*session) : "(does not parse)";
                    count++;
                    if (expected != text) {
                        failures++;
                        std::printf("wrote:\n%sexpected:\n%s\n", text, expected.c_str());
                    }
                }
            }
        }
    }
    std::printf("SDP writer: %d of %d differ\n", failures, count);
    return failures != 0;
}
