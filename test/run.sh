#!/bin/sh
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 - André M Maree / KSS Technologies (Pty) Ltd.
# Native tests of z-comp/scpi. Needs a host C compiler (cc). Run from the component folder: sh test/run.sh
# Win11 has no host compiler: copy the folder to the Pi (ssh rpi) and run it there (testbed practice).
set -e
OUT="${OUT:-${TMPDIR:-/tmp}/zcomp-scpi-test}"
mkdir -p "$OUT"
CC="${CC:-cc}"
FLAGS="-std=gnu17 -O1 -g -Wall -Wextra -Werror -Wshadow -Wformat=2 -Wno-format-nonliteral -fsanitize=address,undefined"
$CC $FLAGS -Iinclude scpi.c scpi_ieee.c scpi_line.c test/test_scpi.c -lm -o "$OUT/test_scpi"
"$OUT/test_scpi"
