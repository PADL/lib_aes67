// SPDX-License-Identifier: MIT
// Copyright (c) 2025-2026 PADL Software Pty Ltd. All rights reserved.

#include <string.h>

#include "aes67_internal.h"

#if AES67_METERING

#if NUM_AES67_SENDERS != 0
int32_t aes67_input_peaks[AES67_NUM_MEDIA_INPUTS];
#endif
#if NUM_AES67_RECEIVERS != 0
int32_t aes67_output_peaks[AES67_NUM_MEDIA_OUTPUTS];
#endif

static int32_t *
get_peaks(enum aes67_meter_type_t type, size_t *count) {
    *count = 0;
    switch (type) {
#if NUM_AES67_SENDERS != 0
    case AES67_METER_INPUT:
        *count = AES67_NUM_MEDIA_INPUTS;
        return aes67_input_peaks;
#endif
#if NUM_AES67_RECEIVERS != 0
    case AES67_METER_OUTPUT:
        *count = AES67_NUM_MEDIA_OUTPUTS;
        return aes67_output_peaks;
#endif
    default:
        return NULL;
    }
}

void
aes67_meter_init(enum aes67_meter_type_t type) {
    size_t count;
    int32_t *peaks = get_peaks(type, &count);

    if (count != 0)
        memset(peaks, 0, count * sizeof(*peaks));
}

int
aes67_meter_get(enum aes67_meter_type_t type, size_t index, int32_t *peak) {
    size_t count;
    int32_t *peaks = get_peaks(type, &count);

    *peak = 0;
    if (index >= count)
        return 0;
    *peak = peaks[index];
    peaks[index] = 0;
    return 1;
}

#endif // AES67_METERING
