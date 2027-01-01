#!/bin/bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.
#
# Runs the tests on the host, and those of the C++ core and the PLL reference on XS2A in xsim too. The
# latter needs the XMOS tools (source SetEnv first).
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
lib=$here/../lib_aes67/src
aes67=${STATUSBAR_AES67:-$here/../external/statusbar-aes67}
core=${STATUSBAR_CORE:-$here/../external/statusbar-core}
CC=${CC:-clang-20}
CXX=${CXX:-clang++-20}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

sanitize=(-g -O1 -fsanitize=address,undefined -fno-sanitize-recover=undefined)
cxx=(-std=c++23 -stdlib=libc++ "${sanitize[@]}" -I"$lib/core" -I"$aes67" -I"$core")
statusbar=("$aes67"/padl/aes67/aes67_depacketizer.cpp "$aes67"/padl/rtp/rtp_{frame,header}.cpp
  "$aes67"/padl/sap/sap_packet.cpp "$aes67"/padl/sdp/sdp_{error,parser,writer}.cpp
  "$core"/statusbar/buffer/buffer_error.cpp "$core"/statusbar/ieee/ieee_ethernet.cpp "$core"/statusbar/ip/ip_ipv4.cpp)

core_on_host() {
  echo "== C++ core, on the host"
  mkdir "$tmp/host" && cd "$tmp/host"
  for source in "$here"/../core/aes67_{text,stream}.cpp "$here/writer_test.cpp" "${statusbar[@]}"; do
    "$CXX" "${cxx[@]}" -c "$source" -o "$(basename "$source").o" &
  done
  wait
  "$CC" "${sanitize[@]}" -I"$lib/core" -c "$here/core_test.c" -o core_test.o
  "$CXX" -stdlib=libc++ "${sanitize[@]}" core_test.o $(ls ./*.cpp.o | grep -v writer_test) -o core_test
  "$CXX" -stdlib=libc++ "${sanitize[@]}" ./*.cpp.o -o writer_test
  ./writer_test
  ./core_test >out.txt
  diff -u "$here/core_test.expected" out.txt
  ./core_test 200000
}

# of the parts in C
c_test() {
  local name=$1
  shift
  echo "== $name, on the host"
  "$CC" -std=gnu11 -Wall -Wextra "${sanitize[@]}" -I"$lib/clock" -I"$lib/core" -I"$lib/ptp" -I"$lib/rtp" \
    "$here/$name.c" "$@" -lm -o "$tmp/$name"
  "$tmp/$name"
}

clock() { c_test clock_test "$lib/clock/media_clock.c" "$lib/rtp/audio_ring.c"; }
# Of those that use the library's API, with the C++ core. Its state is aligned as an XS2A needs, which is
# less than a host's.
core_user_test() {
  local name=$1
  shift
  echo "== $name, on the host"
  mkdir "$tmp/$name" && cd "$tmp/$name"
  "$CC" -std=gnu11 -Wall -Wextra "${sanitize[@]}" -I"$here/stubs" -I"$lib/../api" -I"$lib" -I"$lib"/{clock,core,manager,rtp} \
    -c "$here/$name.c" "$@"
  for source in "$here"/../core/aes67_{text,stream}.cpp "${statusbar[@]}"; do
    "$CXX" "${cxx[@]}" -fno-sanitize=alignment -c "$source" -o "$(basename "$source").o" &
  done
  wait
  "$CXX" -stdlib=libc++ "${sanitize[@]}" ./*.o -o "$name"
  "./$name"
}
session() { core_user_test session_test "$lib/manager/aes67_session.c"; }
receiver() { core_user_test receiver_test "$lib/rtp/rtp_receiver.c" "$lib/rtp/audio_ring.c" "$lib/clock/media_clock.c"; }
ptp() {
  echo "== ptp_test, on the host"
  mkdir "$tmp/ptp" && cd "$tmp/ptp"
  "$CC" -std=gnu11 -Wall -Wextra "${sanitize[@]}" -I"$lib"/{clock,ptp} -c "$here/ptp_test.c"
  for source in "$here/../core/aes67_ptp.cpp" "$aes67"/padl/ptp/ptp_{best_master,clock,estimator,message}.cpp \
    "$core"/statusbar/buffer/buffer_error.cpp; do
    "$CXX" "${cxx[@]}" -I"$lib"/{clock,ptp} -c "$source" -o "$(basename "$source").o" &
  done
  wait
  "$CXX" -stdlib=libc++ "${sanitize[@]}" ./*.o -lm -o ptp_test
  ./ptp_test
}

core_on_xs2a() {
  echo "== C++ core, on XS2A in xsim"
  mkdir "$tmp/xs2a" && cd "$tmp/xs2a"
  xcc -target=XCORE-200-EXPLORER -O2 -I"$lib/core" "$here/core_test.c" "$lib"/core/generated/*.S -lc++ -lc++abi -o core_test.xe
  xsim core_test.xe >out.txt
  diff -u "$here/core_test.expected" <(grep -v '^#' out.txt)
  grep '^#' out.txt | awk -F'[:, ]+' '
    { if ($3 > stack[$2]) stack[$2] = $3; if ($6 > ticks[$2]) ticks[$2] = $6 }
    END { for (n in stack) printf "%-14s at most %4d stack words, %6.1f us\n", n, stack[n], ticks[n] / 100 }' | sort
}

# the PLL reference, from one port to another
reference() {
  echo "== PLL reference at $1 Hz, on XS2A in xsim"
  mkdir "$tmp/reference$1" && cd "$tmp/reference$1"
  xcc -target=XCORE-200-EXPLORER -O2 -DRATE="$1" -I"$lib/clock" "$here/reference_test.xc" \
    "$lib/clock/pll_reference.xc" "$lib/clock/media_clock.c" -o reference_test.xe
  timeout 100 xsim reference_test.xe --plugin LoopbackPort.dll \
    '-port tile[0] XS1_PORT_1A 1 0 -port tile[0] XS1_PORT_1B 1 0'
}
reference_48000() { reference 48000; }
reference_88200() { reference 88200; }

tests=(core_on_host clock session receiver ptp)
if command -v xcc >/dev/null; then
  tests+=(core_on_xs2a reference_48000 reference_88200)
else
  echo "no XMOS tools: only running the tests on the host"
fi

# each in its own process, with its output kept together
status=0
jobs=()
for name in "${tests[@]}"; do
  (set -e; "$name") >"$tmp/$name.log" 2>&1 &
  jobs+=($!)
done
for i in "${!tests[@]}"; do
  wait "${jobs[$i]}" && result=passed || { result=FAILED; status=1; }
  cat "$tmp/${tests[$i]}.log"
  echo "${tests[$i]}: $result"
done
exit $status
