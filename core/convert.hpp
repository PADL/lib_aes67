// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

#pragma once

#include "../lib_aes67/src/core/aes67_core.h"

#include "padl/sdp/sdp_session.hpp"

#include <optional>

using namespace padl;
using statusbar::ip::IPv4Address;

inline void
copy_address(uint8_t (&out)[4], const IPv4Address &address) {
    for (size_t i = 0; i < 4; i++)
        out[i] = address.octet(i);
}

inline IPv4Address
to_address(const uint8_t *octets) {
    return IPv4Address{octets[0], octets[1], octets[2], octets[3]};
}

inline std::optional<aes67_core_encoding>
to_core(sdp::Encoding encoding) {
    switch (encoding) {
    case sdp::Encoding::l16:
        return AES67_CORE_L16;
    case sdp::Encoding::l24:
        return AES67_CORE_L24;
    case sdp::Encoding::l32:
        return AES67_CORE_L32;
    case sdp::Encoding::am824:
        return AES67_CORE_AM824;
    }
    return std::nullopt;
}

inline sdp::Encoding
from_core(uint8_t encoding) {
    switch (encoding) {
    case AES67_CORE_L16:
        return sdp::Encoding::l16;
    case AES67_CORE_L32:
        return sdp::Encoding::l32;
    case AES67_CORE_AM824:
        return sdp::Encoding::am824;
    default:
        return sdp::Encoding::l24;
    }
}
