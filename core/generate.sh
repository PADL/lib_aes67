#!/bin/bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.
#
# Compiles the C++ core to assembly for XS2A, in lib_aes67/src/core/generated.
# Run this after changing anything in core/ or external/. It needs clang 20 with
# the XCore backend, its libc++ headers, and the XMOS tools (source SetEnv first)
# for their C library headers.
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
aes67=${STATUSBAR_AES67:-$here/../external/statusbar-aes67}
core=${STATUSBAR_CORE:-$here/../external/statusbar-core}
clang=${CLANG:-clang-20}
llvm=${LLVM_PREFIX:-$(dirname "$(dirname "$(readlink -f "$(command -v "$clang")")")")}
libc=${XMOS_LIBC:-$(dirname "$(dirname "$(command -v xcc)")")/target/include}
out=${1:-$here/../lib_aes67/src/core/generated}

# those that run for each packet are built for speed
fast=(
  "$here/aes67_stream.cpp"
  "$aes67"/padl/aes67/aes67_depacketizer.cpp
  "$aes67"/padl/rtp/rtp_{frame,header}.cpp
)
small=(
  "$here/aes67_ptp.cpp"
  "$aes67"/padl/ptp/ptp_{best_master,clock,estimator,message}.cpp
  "$here/aes67_text.cpp"
  "$here/libcxx.cpp"
  "$aes67"/padl/sap/sap_packet.cpp
  "$aes67"/padl/sdp/sdp_{error,parser}.cpp
  "$core"/statusbar/buffer/buffer_error.cpp
  "$core"/statusbar/ieee/ieee_ethernet.cpp
  "$core"/statusbar/ip/ip_ipv4.cpp
)

tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

# libc++'s configuration, but for what there is no system for here
mkdir "$tmp/include"
config=$tmp/include/__config_site
cp "$llvm/include/c++/v1/__config_site" "$config"
for feature in THREADS MONOTONIC_CLOCK TERMINAL FILESYSTEM RANDOM_DEVICE LOCALIZATION UNICODE TIME_ZONE_DATABASE; do
  sed -i.orig "s/^\(#define _LIBCPP_HAS_$feature\) 1\$/\1 0/" "$config"
  grep -q "^#define _LIBCPP_HAS_$feature 0\$" "$config" || { echo "cannot turn off libc++'s $feature" >&2; exit 1; }
done
sed -i.orig 's/^#define _LIBCPP_PSTL_BACKEND_.*/#define _LIBCPP_PSTL_BACKEND_SERIAL/' "$config"

# wchar_t is as in the XMOS C library. Nothing runs at exit, and the XMOS atexit()
# traps on functions that xcc did not compile. See libcxx.cpp too.
flags=(
  -target xcore -std=c++23 -DNDEBUG
  -fno-exceptions -fno-rtti -fno-c++-static-destructors -fno-threadsafe-statics
  -Xclang -fwchar-type=int -Xclang -fno-signed-wchar
  -nostdinc -include stdio.h -include time.h
  -I"$here/shim" -isystem "$tmp/include"
  -isystem "$llvm/include/c++/v1" -isystem "$("$clang" -print-resource-dir)/include" -isystem "$libc"
  -I"$aes67" -I"$core" -I"$here/../lib_aes67/src/ptp" -I"$here/../lib_aes67/src/clock"
)

mkdir -p "$out"
jobs=()
compile() {
  local name
  name=$(basename "$2" .cpp)
  # The backend assumes that everything on the stack is aligned to a word. It rounds down the
  # address of anything that is not, which can then overlap its neighbour.
  "$clang" "${flags[@]}" "$1" -S -emit-llvm "$2" -o "$tmp/$name.in.ll"
  sed -E 's/^( *%[^ ]+ = alloca .*, align )[12]($|,)/\14\2/' "$tmp/$name.in.ll" >"$tmp/$name.ll"
  if grep -E ' = alloca ' "$tmp/$name.ll" | grep -vqE ', align ([48]|[1-9][0-9]+)($|,)'; then
    echo "$name: an object on the stack is not aligned to a word" >&2
    return 1
  fi
  "$clang" -target xcore "$1" -Xclang -disable-llvm-passes -S "$tmp/$name.ll" -o "$tmp/$name.s"
  python3 "$here/xs2a_asm.py" "$tmp/$name.s" "$tmp/$name.S"
}
for source in "${fast[@]}"; do compile -O2 "$source" & jobs+=($!); done
for source in "${small[@]}"; do compile -Oz "$source" & jobs+=($!); done
for job in "${jobs[@]}"; do wait "$job"; done
rm -f "$out"/*.S
cp "$tmp"/*.S "$out"
