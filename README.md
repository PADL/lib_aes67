# lib\_aes67

An AES67 audio-over-IP stack for XMOS xCORE-200 (XS2A) processors: a receiver of up to four streams of eight channels, a sender, PTP, SAP and SDP. It uses `lib_ethernet` and `lib_xtcp` (with lwIP).

This version has received several streams at 48 kHz on a board. At 96 kHz, and for the sender, it has only been run in the XMOS simulator and in tests on a host.

## What it does

- **Streams:** 1 to 8 channels of L16, L24, L32 or AM824, at multiples of 44.1 and 48 kHz.
- **Packet times:** a received stream's is that which its SDP gives, or 1 ms if it gives none. It may be 250 µs or longer, and a packet must fit in an Ethernet frame. We send 1 ms packets, or if those would not fit, 250 µs: eight channels of L24 at 96 kHz need that.
- **Clock:** the media clock is derived from PTP (IEEE 1588-2008 over UDP, with end-to-end delays) whether or not there is a stream. `aes67_io_task()` outputs a square wave of 960 Hz (882 Hz for multiples of 44.1 kHz) for a PLL to multiply up to the word clock, and steers it so that the word clock's edges fall where PTP has them.
- **PTP domain:** 0 to begin with. `set_ptp_config()` changes it at run time, for SMPTE ST 2110 to 127 for instance, and can keep us from ever being the master.
- **Link offset:** a sample is heard this long after its packet is complete, a packet of less than 1 ms counting as 1 ms. At the 3 ms to begin with, that is 4 ms after the sample's own time. `set_link_offset()` changes it for every receiver: to at most 20 ms at 48 kHz, or 9.3 ms at 96 kHz, unless `AES67_RX_RING_FRAMES` is made larger. With fast connect, it is remembered.
- **Discovery:** sessions are announced and found by SAP. A subscription is by session name.

## Tasks

| Task | Tile |
|---|---|
| `aes67_manager()` | any |
| `aes67_io_task()` | that of the port of the PLL reference |
| `aes67_rtp_receiver()` | that of `aes67_io_task()` |
| `aes67_rtp_sender()` | any |

The application's audio tasks run on the tile of the receiver, the sender or both. At each edge of the word clock, such a task gives the time to the library, and then reads or writes that frame:

```c
aes67_media_clock_edge(now);                      // needed even if there is no stream
aes67_get_receiver_samples(0, output, channels);  // zeroes what there is not
aes67_submit_sender_samples(0, input, channels);
```

Samples are 32 bits, left justified. No task waits for another here: the rings are indexed by the media clock.

See [aes67.h](lib_aes67/api/aes67.h) for the API and the options, and the examples for how it goes together.

## Examples

`examples/app_aes67_i2s` and `examples/app_aes67_tdm` run on XMOS's xCORE-200 Multichannel Audio Platform (XR-AUDIO-216-MC), with its CS4384 DAC, CS5368 ADC and CS2100-CP PLL, as `lib_avb`'s AN00202 and AN00203 do. Each receives a session of up to eight channels and sends its eight inputs as another. They get an address by DHCP.

```sh
export XMOS_MODULE_PATH=/path/to/modules:$PWD/examples   # what has lib_aes67, lib_xtcp, lib_i2s...
cd examples/app_aes67_i2s
xmake SUBSCRIBE_TO="Stage left"
```

`SAMPLE_RATE=44100` changes the rate from 48 kHz. There is no equivalent of AN01032: its XS1 sliceKIT cannot run XS2A code, and has too little memory.

## The C++ core

Packets, SDP and SAP are parsed by [statusbar-aes67](https://github.com/PADL/statusbar-aes67) and [statusbar-core](https://github.com/PADL/statusbar-core), submodules in `external`, behind the C interface in `lib_aes67/src/core/aes67_core.h`. They are C++23, which `xcc` cannot compile, so `core/generate.sh` compiles them with upstream clang 20's XCore backend, and `core/xs2a_asm.py` turns its XS1 assembly into XS2A assembly that `xcc` can link, with the stack use of each function.

The result is in `lib_aes67/src/core/generated`, and is committed, so that only the XMOS tools are needed to build an application. After a change to `core` or `external`, run:

```sh
git submodule update --init
core/generate.sh
```

## Licenses

This is under the MIT license, in `COPYING.MIT`. So is the code of others that is compiled into `lib_aes67/src/core/generated`, but for two parts:

| Code | License |
|---|---|
| statusbar-core, by Jeff Koftinoff | MIT: `COPYING.MIT` |
| `inplace_vector` of [SG14](https://github.com/Quuxplusone/SG14), which is in statusbar-core | Boost 1.0: `COPYING.Boost` |
| LLVM's libc++ | Apache 2.0 with LLVM's exception, which asks nothing of compiled code |

Keep both files with any copy of this library, or of the generated assembly. The XMOS libraries that it uses, such as `lib_ethernet` and `lib_xtcp`, are not included, and have their own licenses.

## Tests

`tests/run.sh` needs clang 20. It tests the core, the clock and rings, PTP and the session logic on the host, with sanitizers. If the XMOS tools are there, it also tests the core and the PLL reference on XS2A in `xsim`.
