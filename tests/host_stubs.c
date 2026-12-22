// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd

// The lwIP function lib_aes67 links against on the device.

#include <stdio.h>

#include "aes67_internal.h"

int ip4addr_aton(const char *cp, ip4_addr_t *addr) {
    unsigned a, b, c, d;
    char end;

    if (sscanf(cp, "%u.%u.%u.%u%c", &a, &b, &c, &d, &end) != 4 || a > 255 ||
        b > 255 || c > 255 || d > 255)
        return 0;
    addr->addr = htonl((a << 24) | (b << 16) | (c << 8) | d);
    return 1;
}
