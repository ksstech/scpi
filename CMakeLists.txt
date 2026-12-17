# SPDX-License-Identifier: MIT
# Copyright (c) 2026 - André M Maree / KSS Technologies (Pty) Ltd.
# scpi - table-driven SCPI host core (include/scpi.h): core, IEEE kernel, line assembler and lock, SCPI-RAW TCP server.
idf_component_register(
	SRCS "scpi.c" "scpi_ieee.c" "scpi_line.c" "scpi_tcp.c"
	INCLUDE_DIRS "include"
	PRIV_REQUIRES lwip
)
