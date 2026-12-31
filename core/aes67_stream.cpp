// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

/*
 * Packets
 */

#include "convert.hpp"

#include "padl/aes67/aes67_depacketizer.hpp"
#include "padl/rtp/rtp_frame.hpp"

#include <algorithm>
#include <new>
#include <span>

/*
 * Receivers
 */

namespace {

struct Receiver {
    explicit Receiver(const aes67_core_session_t &session)
        : depacketizer{{.encoding = from_core(session.encoding),
                        .channels = session.channel_count,
                        .sample_rate = session.sample_rate,
                        .frames_per_packet = session.frames_per_packet}},
          destination{to_address(session.dest_addr)}, port{session.dest_port}, offset{session.clock_offset} {
        depacketizer.set_stream(session.payload_type, session.frames_per_packet);
        if (session.flags & AES67_CORE_FLAG_SOURCE_FILTER)
            depacketizer.set_source_filter(to_address(session.src_addr));
    }

    aes67::Depacketizer depacketizer;
    IPv4Address destination;
    uint16_t port;
    uint32_t offset;
};

static_assert(sizeof(Receiver) <= sizeof(aes67_core_receiver_t));

} // namespace

void
aes67_core_receiver_init(aes67_core_receiver_t *receiver, const aes67_core_session_t *session) {
    new (receiver->words) Receiver{*session};
}

int32_t
aes67_core_receive(aes67_core_receiver_t *opaque,
                   const uint8_t *data,
                   uint32_t length,
                   uint32_t now_hi,
                   uint32_t now_lo,
                   aes67_core_packet_t *out) {
    auto &receiver = *std::launder(reinterpret_cast<Receiver *>(opaque->words));
    const uint64_t now = (uint64_t)now_hi << 32 | now_lo;
    const auto udp = rtp::parse_udp_frame({data, length});

    if (!udp || udp->addressing.destination_address != receiver.destination ||
        udp->addressing.destination_port != receiver.port)
        return false; // another receiver's

    const auto packet = rtp::parse_rtp(udp->datagram);
    if (!packet) {
        receiver.depacketizer.drop(aes67::DropReason::not_rtp);
        return false;
    }
    const auto frames = receiver.depacketizer.admit(*packet, udp->addressing.source_address, now);
    if (!frames) {
        receiver.depacketizer.drop(frames.error());
        return false;
    }
    out->timestamp = packet->header.timestamp.get() - receiver.offset;
    out->frame_count = *frames;
    out->payload_offset = (uint32_t)(packet->payload.data() - data);
    receiver.depacketizer.delivered(*frames);
    return true;
}

void
aes67_core_receiver_counters(const aes67_core_receiver_t *opaque, aes67_core_counters_t *out) {
    const auto &depacketizer = std::launder(reinterpret_cast<const Receiver *>(opaque->words))->depacketizer;
    const auto &counters = depacketizer.counters();

    out->packets = (uint32_t)counters.packets;
    out->lost = (uint32_t)counters.lost;
    out->dropped = (uint32_t)counters.dropped;
    out->ssrc = depacketizer.ssrc().value_or(0);
}

/*
 * Senders
 */

int32_t
aes67_core_sender_init(aes67_core_sender_t *sender,
                       const aes67_core_session_t *session,
                       const uint8_t *src_mac,
                       const uint8_t *src_addr,
                       uint8_t dscp) {
    const rtp::FrameAddressing addressing{
        .destination_mac = rtp::multicast_mac(to_address(session->dest_addr)),
        .source_mac = {src_mac[0], src_mac[1], src_mac[2], src_mac[3], src_mac[4], src_mac[5]},
        .source_address = to_address(src_addr),
        .destination_address = to_address(session->dest_addr),
        .source_port = session->dest_port,
        .destination_port = session->dest_port,
        .ttl = session->ttl,
        .dscp = dscp,
    };
    const size_t payload = (size_t)session->frames_per_packet * session->channel_count * session->sample_size;
    const auto headers = rtp::frame_header_template(addressing, session->payload_type, payload);

    static_assert(AES67_CORE_HEADERS_MAX == rtp::FrameHeaderTemplate::CAPACITY);
    if (!headers || payload == 0 || !addressing.destination_address.is_multicast())
        return false;
    std::ranges::copy(headers->bytes, sender->headers);
    sender->length = (uint8_t)headers->length;
    return true;
}
