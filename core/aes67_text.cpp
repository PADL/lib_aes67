// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

/*
 * SDP and SAP
 */

#include "convert.hpp"

#include "padl/sap/sap_packet.hpp"
#include "padl/sdp/sdp_error.hpp"

#include <algorithm>
#include <charconv>
#include <cstring>
#include <span>
#include <string_view>

// FNV-1a over what identifies a session (RFC 8866 Section 5.2): a different
// version of it has the same key
static void
make_key(uint32_t (&key)[2], const sdp::Session &session) {
    uint64_t hash = 0xcbf29ce484222325;
    const auto add = [&hash](uint8_t octet) { hash = (hash ^ octet) * 0x100000001b3; };

    std::ranges::for_each(session.username, add);
    add(0);
    for (size_t i = 0; i < 8; i++)
        add((uint8_t)(session.session_id >> (8 * i)));
    std::ranges::for_each(session.origin_address, add);
    key[0] = (uint32_t)(hash >> 32);
    key[1] = (uint32_t)hash;
}

/*
 * SDP and SAP
 */

int32_t
aes67_core_parse_sdp(const char *text, uint32_t length, aes67_core_session_t *out) {
    const auto parsed = sdp::parse({text, length});

    std::memset(out, 0, sizeof(*out));
    if (!parsed)
        return parsed.error() == sdp::SdpError::unsupported_encoding ? AES67_CORE_UNKNOWN_ENCODING : AES67_CORE_INVALID;
    const auto &session = *parsed;
    if (session.media.empty())
        return AES67_CORE_INVALID;

    // of the formats offered, take the one that loses nothing in the least space
    auto media = session.media.front();
    if (!media.prefer(sdp::Encoding::l24))
        (void)media.prefer(sdp::Encoding::l16);
    const auto encoding = to_core(media.encoding);
    const auto connection = session.effective_connection(media);
    const auto frames = media.frames_per_packet();
    if (!connection || !encoding || media.channels == 0 || frames == 0 || media.sample_rate == 0)
        return AES67_CORE_INVALID;

    const auto name = std::string_view{session.name}.substr(0, sizeof(out->name) - 1);
    std::ranges::copy(name, out->name);
    make_key(out->key, session);
    out->session_id = (uint32_t)session.session_id;
    out->session_version = (uint32_t)session.session_version;
    out->sample_rate = media.sample_rate;
    out->packet_time_us = media.packet_time_us;
    out->frames_per_packet = frames;
    out->channel_count = media.channels;
    out->dest_port = media.port;
    out->encoding = (uint8_t)*encoding;
    out->sample_size = (uint8_t)sdp::bytes_per_sample(media.encoding);
    out->payload_type = media.payload_type;
    if (const auto offset = session.effective_media_clock_offset(media)) {
        out->clock_offset = *offset;
        out->flags |= AES67_CORE_FLAG_DIRECT_CLOCK;
    }
    if (const auto origin = statusbar::ip::parse_ipv4(session.origin_address)) {
        copy_address(out->origin_addr, *origin);
        copy_address(out->src_addr, *origin);
    }
    copy_address(out->dest_addr, connection->address);
    out->ttl = connection->address.is_multicast() ? connection->effective_ttl() : 0;
    const auto filter = session.effective_source_filter(media);
    if (filter && (!filter->destination || *filter->destination == connection->address)) {
        copy_address(out->src_addr, filter->source);
        out->flags |= AES67_CORE_FLAG_SOURCE_FILTER;
    }
    if (const auto clocks = session.effective_clocks(media); !clocks.empty()) {
        out->ptp_domain = clocks.front().domain;
        if (clocks.front().grandmaster) {
            const uint64_t id = clocks.front().grandmaster->to_uint64();
            for (size_t i = 0; i < 8; i++)
                out->gm_id[i] = (uint8_t)(id >> (56 - 8 * i));
        }
    } else {
        out->ptp_domain = session.effective_clock_domain(media).value_or(0);
    }
    return AES67_CORE_OK;
}

int32_t
aes67_core_parse_sap(const uint8_t *packet, uint32_t length, aes67_core_sap_t *out) {
    const auto message = sap::parse_sap_packet({packet, length});

    std::memset(out, 0, sizeof(*out));
    if (!message || (!message->payload_type.empty() && message->payload_type != sap::SAP_PAYLOAD_TYPE))
        return AES67_CORE_INVALID;

    // a deletion need not carry more than this line
    auto line = sap::origin_line(message->sdp);
    while (!line.empty() && (line.back() == '\r' || line.back() == '\n'))
        line.remove_suffix(1);
    sdp::Session session;
    if (line.empty() || !sdp::parse_origin_line(line.substr(2), session))
        return AES67_CORE_INVALID;

    make_key(out->key, session);
    out->sdp_offset = (uint16_t)((const uint8_t *)message->sdp.data() - packet);
    out->sdp_length = (uint16_t)message->sdp.size();
    out->is_deletion = message->deletion;
    return AES67_CORE_OK;
}

// Appends to a buffer, and remembers whether everything fitted. sdp::to_string()
// is not used because std::format would take a fifth of the tile's memory; the
// tests compare the two.
class Writer {
public:
    explicit Writer(std::span<char> out) : out{out} {}

    Writer &operator<<(std::string_view text) {
        if (text.size() >= out.size() - length)
            isFull = true;
        if (!isFull) {
            std::ranges::copy(text, &out[length]);
            length += text.size();
        }
        return *this;
    }
    Writer &operator<<(uint32_t value) {
        char digits[10];
        const auto end = std::to_chars(digits, digits + sizeof(digits), value).ptr;
        return *this << std::string_view{digits, end};
    }
    Writer &operator<<(const uint8_t (&address)[4]) {
        for (size_t i = 0; i < 4; i++)
            *this << (i == 0 ? "" : ".") << (uint32_t)address[i];
        return *this;
    }
    Writer &hex(uint8_t octet) {
        const char digits[] = {"0123456789ABCDEF"[octet >> 4], "0123456789ABCDEF"[octet & 15]};
        return *this << std::string_view{digits, 2};
    }
    uint32_t finish() {
        out[isFull ? 0 : length] = '\0';
        return isFull ? 0 : (uint32_t)length;
    }

private:
    const std::span<char> out;
    size_t length{0};
    bool isFull{false};
};

uint32_t
aes67_core_write_sdp(const aes67_core_session_t *session, char *text, uint32_t size) {
    if (size == 0)
        return 0;

    Writer out{{text, size}};
    const uint32_t payloadType = session->payload_type;
    // no line may break, and a name must not be empty
    char name[AES67_CORE_NAME_MAX];
    std::ranges::copy(session->name, name);
    name[sizeof(name) - 1] = '\0';
    std::ranges::replace_if(name, [](char c) { return c == '\r' || c == '\n'; }, ' ');

    out << "v=0\r\no=- " << session->session_id << " " << session->session_version << " IN IP4 " << session->origin_addr
        << "\r\ns=" << (name[0] ? name : "-") << "\r\nt=0 0\r\nm=audio " << (uint32_t)session->dest_port << " RTP/AVP "
        << payloadType << "\r\nc=IN IP4 " << session->dest_addr;
    if (session->ttl != 0)
        out << "/" << (uint32_t)session->ttl;
    out << "\r\na=sendonly\r\na=rtpmap:" << payloadType << " " << sdp::encoding_name(from_core(session->encoding)) << "/"
        << session->sample_rate << "/" << (uint32_t)session->channel_count << "\r\na=ptime:" << session->packet_time_us / 1000;
    if (uint32_t micros = session->packet_time_us % 1000; micros != 0) {
        out << ".";
        for (uint32_t scale = 100; micros != 0; micros %= scale, scale /= 10)
            out << micros / scale;
    }
    out << "\r\na=ts-refclk:ptp=IEEE1588-2008:";
    for (size_t i = 0; i < 8; i++)
        (out << (i == 0 ? "" : "-")).hex(session->gm_id[i]);
    out << ":" << (uint32_t)session->ptp_domain << "\r\na=mediaclk:direct=" << session->clock_offset << "\r\n";
    return out.finish();
}

uint32_t
aes67_core_write_sap(
    int32_t is_deletion, const uint8_t *origin, const char *text, uint32_t length, uint8_t *packet, uint32_t size) {
    const std::string_view sdp{text, length};
    uint32_t hash = 0;
    sap::SapHeader header{};

    // tells receivers whether they have seen this version of the session before
    for (const char c : sdp)
        hash = hash * 31 + (uint8_t)c;
    hash = (hash >> 16) ^ (hash & 0xffff);
    header.init(is_deletion != 0, hash == 0 ? 1 : (uint16_t)hash, to_address(origin));
    const auto written =
        sap::serialize_sap_packet(header, is_deletion ? sap::origin_line(sdp) : sdp, {packet, size});
    return written ? (uint32_t)*written : 0;
}
