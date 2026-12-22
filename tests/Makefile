# SPDX-License-Identifier: MIT
# Copyright (c) 2026 PADL Software Pty Ltd
#
# Host-compiled tests of lib_aes67's portable code: `make -C tests`

LIB = ../lib_aes67
CFLAGS += -std=gnu11 -Wall -Wno-format -Istubs -I$(LIB)/api -I$(LIB)/src \
	-I$(LIB)/src/sap -I$(LIB)/src/rtp -I$(LIB)/src/util -I$(LIB)/src/ptp
SOURCES = sdp_test.c host_stubs.c $(LIB)/src/sap/sdp.c \
	$(LIB)/src/ptp/ptp_helpers.c $(LIB)/src/util/aes67_utils.c

all: check

sdp_test: $(SOURCES) $(wildcard stubs/*.h)
	$(CC) $(CFLAGS) -o $@ $(SOURCES)

check: sdp_test
	./sdp_test

clean:
	rm -f sdp_test

.PHONY: all check clean
