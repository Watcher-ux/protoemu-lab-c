<!---
This file is used to generate your project datasheet.
-->

## How it works

protoemu runs protocol programs made of wide rows. Every lane action in a row
says which party drives it (A or B). Each engine has a role register: A, B or
MON. The owner of a lane drives it; everyone else checks it at a defined
instant, so one program is a talker, a listener or a passive checker without
changes.

This is lab-c, one of two variants. Rows are 48 bits: 6 lanes, and a readback
bit that makes the driver check its own lanes too. That one bit turns bus
fights, multi-controller arbitration and I2C clock stretching into ordinary
programs. Each engine has its own program memory (one 256-row IHP SRAM
macro per engine), and every lane goes through a pin map to any uio pad, input, output or
one of 8 internal nets (on-chip loopback).

Four engines. Ansh's three ideas are all in: programs that run both ways
(with drift tracking and NRZI lanes as well as readback), several listeners at
once with an edge probe that measures an unknown bit time, and an interposer
that edits bytes as they cross the engine-to-engine bridge.

## How to test

Talk to the chip over SPI mode 0 on `ui_in[0..2]` (SCK, CS_n, MOSI) and
`uo_out[0]` (MISO), SCK at most clk/8. Write program rows with command 0x01,
registers with 0x02, push data with 0x04, read data with 0x05, read status with
0x03. `test/test.py` runs a UART round trip on an internal net, arbitration
between two controllers on one pad, and SPI next to a clock-stretched clock.

## External hardware

Logic analyser on the uio pads. For I2C, pull-ups on the uio pins used.
