# DDR3

DDR3: 256MB = 2Gbit

Type: Micron 5XK77 D9PTK, MT41K128M16JT-125

Data width: 16 bit

Bank: 3 bit
Row: 14 bit
Col: 10 bit

## UART protocol

921600 baud, 8-N-1. Addresses are DDR **byte** addresses, sent big-endian
(MSB first); data bytes go in ascending address order.

Out of reset the FPGA sends the ASCII line `INIT R=rr L=ll` (16 bytes incl.
CR LF); after DDR3 calibration completes it sends `READY` (5 bytes, no newline).
`rr` / `ll` are hex counts since power-on of `rst_n` presses and PLL lock
losses. If `INIT` repeats while both stay unchanged, the DDR3 IP is resetting
itself (e.g. calibration failing and retrying).
Commands sent before `READY` wait in the rx FIFO and are handled after it.
`led_2` is lit while calibration is complete.

| Command | Request (rx) | Response (tx) |
|---|---|---|
| Read 64 B  | `01 A3 A2 A1 A0` (5 bytes) | `00` + 64 data bytes, or `01` on error |
| Write 64 B | `02 A3 A2 A1 A0` + 64 data bytes (69 bytes) | `00`, or `01` on error |

A command is answered with `01` when:

- the address is not 64-byte aligned, or is >= 256 MB (`0x1000_0000`);
- the DDR3 IP stalls for 10 ms;
- the host pauses for 10 ms in the middle of a command (partial command is dropped);
- the opcode is unknown: all following bytes are discarded until rx has been
  quiet for 10 ms, then a single `01` is sent.

## Simulation

`tb/top_tb.sv` replaces the Gowin PLL and DDR3 IP with behavioural models and
runs the protocol end to end:
