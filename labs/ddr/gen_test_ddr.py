#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# generate ddr test data
#
# Commands carry a CRC-32 (MPEG-2) trailer, big-endian, exactly the way
# the FPGA's rtl/crc.sv checks it (see ../gen_uart_seq_with_crc.py for the
# canonical generator):
#   read : 01 A3 A2 A1 A0 C3 C2 C1 C0          (CRC over the 5 bytes)
#   write: 02 A3 A2 A1 A0 D0 ... D63 C3..C0    (CRC over the 69 bytes)
# Replies stay raw (00 + 64 data bytes for a read) — no CRC on tx; the
# host can re-check a read with crc32_mpeg if it wants to.

import random

POLY = 0x04C11DB7
INIT = 0xFFFFFFFF

ADDR_LO = 0x0000_0000
ADDR_HI = 0x1000_0000


def crc32_mpeg(data: bytes) -> int:
    """CRC-32 (MPEG-2), the value rtl/crc.sv holds after the same bytes."""
    crc = INIT
    for b in data:
        crc ^= b << 24
        for _ in range(8):
            crc = ((crc << 1) ^ POLY) & 0xFFFFFFFF if crc & 0x80000000 \
                else (crc << 1) & 0xFFFFFFFF
    return crc


def with_crc(cmd: bytes) -> bytes:
    return cmd + crc32_mpeg(cmd).to_bytes(4, "big")


def gen_64_bytes():
    h = random.randint(0, 0xF) << 4
    bs = b''
    for i in range(64):
        bs += ((h + i) & 0xFF).to_bytes(1)
    return bs


def gen_cmd(addr, note=''):
    # Write 02 A3 A2 A1 A0 D1 ... D64 C3..C0, read 01 A3 A2 A1 A0 C3..C0.
    # Addresses go out MSB first.
    saddr = '0x' + addr.to_bytes(4, 'little')[::-1].hex().upper()
    w = with_crc(b'\x02' + addr.to_bytes(4, 'little')[::-1] + gen_64_bytes())
    r = with_crc(b'\x01' + addr.to_bytes(4, 'little')[::-1])
    s = '----------------------------------------'
    s += f'\n{note}\n' if note else '\n'
    s += f'Write (1 + 4 + 64 + 4 = 73 bytes) to: {saddr}\n\n'
    s += w.hex(' ').upper()
    s += f'\n\nRead (1 + 4 + 4 = 9 bytes) from: {saddr}\n\n'
    s += r.hex(' ').upper()
    s += '\n'
    return s


# 256 MB boundary cases: the last in-range block must work, everything
# past the edge (or misaligned) is rejected with 01 (RESP_ADDR) — the
# write still consumes its data + CRC bytes so the stream stays in sync.
# Expected replies noted per case.
BOUNDARY_CASES = [
    # (address, note, expected reply)
    (0x0FFF_FC00, 'last block in range (0x0FFF_FC00 .. +63): expect 00', '00'),
    (0x1000_0000, '1 byte past the 256 MB edge: expect 01',              '01'),
    (0x1000_0040, '1 block past the edge: expect 01',                    '01'),
    (0xFFFF_FFC0, 'top of the address space: expect 01',                 '01'),
    (0x0000_0020, 'misaligned (A0[5:0] != 0): expect 01',                '01'),
]


def gen_test():
    with open('test_ddr.txt', 'w') as f:
        addr = ADDR_LO
        for i in range(10):
            s = gen_cmd(addr)
            f.write(s)
            print(s)
            addr += random.randint(0x1000, ADDR_HI - ADDR_LO) & 0xFFFF_FFC0
        addr = ADDR_HI - 64
        s = gen_cmd(addr)
        f.write(s)
        print(s)

        s = '\n================ 256 MB boundary tests ================\n'
        f.write(s)
        print(s)
        for a, note, exp in BOUNDARY_CASES:
            s = gen_cmd(a, f'{note} (addr {a:#010x}, write reply {exp}, read reply {exp})')
            f.write(s)
            print(s)


if __name__ == '__main__':
    gen_test()
