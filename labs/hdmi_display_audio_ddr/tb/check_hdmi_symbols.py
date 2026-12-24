"""Check the HDMI framing and audio in hdmi_symbols.txt written by hdmi_ctrl_tb.

Usage: python check_hdmi_symbols.py [hdmi_symbols.txt]

Decodes the logged 10-bit TMDS symbols per lane (one frame, 640x480) and
checks:
  - every line: data island at h = 0 .. 75 (preamble, guard bands, two
    TERC4 packets, channel 0 bit 3 / hsync / vsync), BCH ECC of every
    header and subpacket;
  - line 34: control symbols only after the island;
  - line 35: video preamble and video guard band right before video;
  - slot 1: AVI InfoFrame on line 0, Audio InfoFrame on line 1 (contents
    and checksums), otherwise ACR (N, CTS; 16 or 17 per frame, about every
    31 lines) or a null packet;
  - slot 0: Audio Sample Packets: header fields, contiguous sample_present,
    16-bit samples left aligned, parity, B flag every 192 frames, channel
    status bits; 806 or 807 samples per frame (48 kHz at 25 MHz); the
    sample values follow the testbench FIFO (L = i, R = ~i, i consecutive)
    and turn to silence (0) once the FIFO is empty.
Exits with status 1 on the first failure.
"""

import sys

CTRL = {0b1101010100: 0, 0b0010101011: 1, 0b0101010100: 2, 0b1010101011: 3}
TERC4 = [0b1010011100, 0b1001100011, 0b1011100100, 0b1011100010,
         0b0101110001, 0b0100011110, 0b0110001110, 0b0100111100,
         0b1011001100, 0b0100111001, 0b0110011100, 0b1011000110,
         0b1010001110, 0b1001110001, 0b0101100011, 0b1011000011]
TERC4_DEC = {s: i for i, s in enumerate(TERC4)}
VIDEO_GUARD = (0b1011001100, 0b0100110011, 0b1011001100)  # ch0, ch1, ch2
DATA_GUARD_12 = 0b0100110011

H_SYNC, H_ACTIVE, H_SIZE = 96, 144, 640
H_TOTAL, V_TOTAL = 800, 525
F_PIX, FS, N, CTS = 25_000_000, 48_000, 6144, 25000

# IEC 60958 channel status: byte 0 = 0x04, byte 3 = 0x02, byte 4 = 0x02
CH_STATUS = [0x04, 0x00, 0x00, 0x02, 0x02] + [0] * 19


def fail(msg):
    print("FAIL:", msg)
    sys.exit(1)


def hsync(h):
    return 0 if h < H_SYNC else 1


def vsync(v):
    return 0 if v < 2 else 1


def ctrl(sym, where):
    if sym not in CTRL:
        fail(f"{where}: {sym:010b} is not a control symbol")
    return CTRL[sym]  # {c1, c0}


def terc4(sym, where):
    if sym not in TERC4_DEC:
        fail(f"{where}: {sym:010b} is not a TERC4 symbol")
    return TERC4_DEC[sym]


def bch_ecc(bits):
    """BCH ECC, G(x) = 1 + x^6 + x^7 + x^8, bits LSB first (reflected CRC-8)."""
    g = 0
    for e in (0, 6, 7):            # x^8 term is implicit
        g |= 1 << (7 - e)          # reflect: x^e -> bit (7 - e)
    reg = 0
    for b in bits:
        fb = (reg ^ b) & 1
        reg >>= 1
        if fb:
            reg ^= g
    return [(reg >> i) & 1 for i in range(8)]


def to_bytes(bits):
    return [sum(bits[8 * k + i] << i for i in range(8)) for k in range(len(bits) // 8)]


def parity(x):
    return bin(x).count("1") & 1


def check_island(rows, v):
    """Check the island framing of line v and return its 2 packets as
    (header bytes, [4 x subpacket bytes])."""
    for h in range(10):
        b, g, r = rows[(v, h)]
        where = f"v={v} h={h}"
        if h < 8:
            if ctrl(b, where) != (vsync(v) << 1 | hsync(h)):
                fail(f"{where}: ch0 sync wrong in preamble")
            if ctrl(g, where) != 0b01 or ctrl(r, where) != 0b01:
                fail(f"{where}: data island preamble CTL0..3 != 1,0,1,0")
    for h in (8, 9, 74, 75):
        b, g, r = rows[(v, h)]
        where = f"v={v} h={h}"
        if terc4(b, where) != (0b1100 | vsync(v) << 1 | hsync(h)):
            fail(f"{where}: ch0 data guard band wrong")
        if g != DATA_GUARD_12 or r != DATA_GUARD_12:
            fail(f"{where}: ch1/ch2 data guard band wrong")
    for h in (76, 77, 78, 79):
        b, g, r = rows[(v, h)]
        where = f"v={v} h={h}"
        if ctrl(b, where) != (vsync(v) << 1 | hsync(h)):
            fail(f"{where}: ch0 sync wrong after island")
        if ctrl(g, where) != 0 or ctrl(r, where) != 0:
            fail(f"{where}: CTL bits not 0 after island")

    packets = []
    for p in range(2):
        hdr_bits = []
        sub_bits = [[0] * 64 for _ in range(4)]
        for k in range(32):
            h = 10 + 32 * p + k
            b, g, r = rows[(v, h)]
            where = f"v={v} h={h}"
            d0, d1, d2 = terc4(b, where), terc4(g, where), terc4(r, where)
            if d0 & 3 != (vsync(v) << 1 | hsync(h)):
                fail(f"{where}: hsync/vsync wrong in packet")
            if (d0 >> 3) & 1 != (0 if h == 10 else 1):
                fail(f"{where}: ch0 bit 3 wrong")
            hdr_bits.append((d0 >> 2) & 1)
            for s in range(4):
                sub_bits[s][2 * k] = (d1 >> s) & 1
                sub_bits[s][2 * k + 1] = (d2 >> s) & 1
        if hdr_bits[24:] != bch_ecc(hdr_bits[:24]):
            fail(f"v={v} packet {p}: header ECC mismatch")
        for s in range(4):
            if sub_bits[s][56:] != bch_ecc(sub_bits[s][:56]):
                fail(f"v={v} packet {p}: subpacket {s} ECC mismatch")
        packets.append((to_bytes(hdr_bits[:24]),
                        [to_bytes(sub_bits[s][:56]) for s in range(4)]))
    return packets


def is_null(pkt):
    hb, sb = pkt
    return hb == [0, 0, 0] and not any(any(s) for s in sb)


def check_infoframe(pkt, hb_exp, pb_exp, name):
    hb, sb = pkt
    pb = sb[0] + sb[1] + sb[2] + sb[3]
    print(f"{name}: HB {' '.join(f'{x:02x}' for x in hb)}  "
          f"PB0.. {' '.join(f'{x:02x}' for x in pb[:hb[2] + 1])}")
    if hb != hb_exp:
        fail(f"{name}: header {hb} != {hb_exp}")
    if (sum(hb) + sum(pb[:hb[2] + 1])) & 0xFF != 0:
        fail(f"{name}: checksum wrong")
    for i, x in pb_exp.items():
        if pb[i] != x:
            fail(f"{name}: PB{i} = {pb[i]:02x}, expected {x:02x}")
    if any(pb[hb[2] + 1:]):
        fail(f"{name}: bytes after the payload are not zero")


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "hdmi_symbols.txt"
    rows = {}
    for line in open(path):
        v, h, b, g, r = line.split()
        rows[(int(v), int(h))] = (int(b, 16), int(g, 16), int(r, 16))

    for v in range(V_TOTAL):
        for h in range(H_TOTAL if v in (34, 35) else 80):
            if (v, h) not in rows:
                fail(f"missing symbol v={v} h={h}")

    # --- islands on every line ------------------------------------------
    slot0 = []
    slot1 = []
    for v in range(V_TOTAL):
        p0, p1 = check_island(rows, v)
        slot0.append(p0)
        slot1.append(p1)

    # --- line 34: control only after the island ---------------------------
    v = 34
    for h in range(80, H_TOTAL):
        b, g, r = rows[(v, h)]
        where = f"v={v} h={h}"
        if ctrl(b, where) != (vsync(v) << 1 | hsync(h)):
            fail(f"{where}: ch0 sync wrong")
        if ctrl(g, where) != 0 or ctrl(r, where) != 0:
            fail(f"{where}: CTL bits not 0 on a blanking line")

    # --- line 35: video preamble + guard band ---------------------------
    v = 35
    for h in range(80, H_TOTAL):
        b, g, r = rows[(v, h)]
        where = f"v={v} h={h}"
        if H_ACTIVE - 10 <= h < H_ACTIVE - 2:
            if ctrl(b, where) != (vsync(v) << 1 | hsync(h)):
                fail(f"{where}: ch0 sync wrong in video preamble")
            if ctrl(g, where) != 0b01 or ctrl(r, where) != 0b00:
                fail(f"{where}: video preamble CTL0..3 != 1,0,0,0")
        elif H_ACTIVE - 2 <= h < H_ACTIVE:
            if (b, g, r) != VIDEO_GUARD:
                fail(f"{where}: video guard band wrong")
        elif H_ACTIVE <= h < H_ACTIVE + H_SIZE:
            if b in CTRL or g in CTRL or r in CTRL:
                fail(f"{where}: control symbol inside active video")
        else:
            if ctrl(b, where) != (vsync(v) << 1 | hsync(h)):
                fail(f"{where}: ch0 sync wrong")
            if ctrl(g, where) != 0 or ctrl(r, where) != 0:
                fail(f"{where}: CTL bits not 0 outside preambles")

    # --- slot 1: InfoFrames, ACR, null ---------------------------------
    check_infoframe(slot1[0], [0x82, 0x02, 0x0D],
                    {1: 0x10, 2: 0x18, 3: 0x00, 4: 0x01, 5: 0x00}, "AVI InfoFrame")
    check_infoframe(slot1[1], [0x84, 0x01, 0x0A],
                    {1: 0x01, 2: 0x00, 3: 0x00, 4: 0x00, 5: 0x00}, "Audio InfoFrame")
    acr_sub = [0x00, (CTS >> 16) & 0xF, (CTS >> 8) & 0xFF, CTS & 0xFF,
               (N >> 16) & 0xF, (N >> 8) & 0xFF, N & 0xFF]
    acr_lines = []
    for v in range(2, V_TOTAL):
        hb, sb = slot1[v]
        if is_null(slot1[v]):
            continue
        if hb != [0x01, 0x00, 0x00] or any(s != acr_sub for s in sb):
            fail(f"v={v} slot 1: not ACR (N={N}, CTS={CTS}) or null: {hb} {sb}")
        acr_lines.append(v)
    gaps = [b - a for a, b in zip(acr_lines, acr_lines[1:])]
    print(f"ACR: {len(acr_lines)} packets, line gaps {min(gaps)} .. {max(gaps)}")
    acr_per_frame = H_TOTAL * V_TOTAL / CTS   # 16.8
    if not (int(acr_per_frame) <= len(acr_lines) <= int(acr_per_frame) + 1):
        fail(f"ACR count {len(acr_lines)} per frame, expected ~{acr_per_frame}")
    if min(gaps) < 29 or max(gaps) > 34:
        fail("ACR packets not spread about every 31 lines")

    # --- slot 0: audio samples ------------------------------------------
    samples = []    # (L16, R16, B, C)
    per_line = []
    for v in range(V_TOTAL):
        hb, sb = slot0[v]
        if is_null(slot0[v]):
            per_line.append(0)
            continue
        if hb[0] != 0x02:
            fail(f"v={v} slot 0: HB0 = {hb[0]:02x}, not an audio sample packet")
        present = hb[1] & 0x0F
        if hb[1] & 0xF0:
            fail(f"v={v}: ASP layout / reserved bits set in HB1 = {hb[1]:02x}")
        if hb[2] & 0x0F:
            fail(f"v={v}: sample_flat set in HB2 = {hb[2]:02x}")
        n = {0b0001: 1, 0b0011: 2, 0b0111: 3, 0b1111: 4}.get(present)
        if n is None:
            fail(f"v={v}: sample_present {present:04b} not contiguous from 0")
        per_line.append(n)
        for i in range(4):
            sub = sb[i]
            if i >= n:
                if any(sub) or (hb[2] >> (4 + i)) & 1:
                    fail(f"v={v}: unused subpacket {i} not empty")
                continue
            val = sum(x << (8 * k) for k, x in enumerate(sub))
            l24, r24, sb6 = val & 0xFFFFFF, (val >> 24) & 0xFFFFFF, sub[6]
            vl, ul, cl, pl = (sb6 >> 0) & 1, (sb6 >> 1) & 1, (sb6 >> 2) & 1, (sb6 >> 3) & 1
            vr, ur, cr, pr = (sb6 >> 4) & 1, (sb6 >> 5) & 1, (sb6 >> 6) & 1, (sb6 >> 7) & 1
            where = f"v={v} sample {i}"
            if (l24 & 0xFF) or (r24 & 0xFF):
                fail(f"{where}: 16-bit samples not left aligned")
            if vl or vr or ul or ur:
                fail(f"{where}: V/U bits set")
            if cl != cr:
                fail(f"{where}: channel status differs between L and R")
            if pl != parity(l24) ^ cl or pr != parity(r24) ^ cr:
                fail(f"{where}: parity wrong")
            samples.append((l24 >> 8, r24 >> 8, (hb[2] >> (4 + i)) & 1, cl))

    total = len(samples)
    exact = FS * H_TOTAL * V_TOTAL / F_PIX      # 806.4
    print(f"audio: {total} samples in the frame (exact rate {exact}), "
          f"per line {min(per_line)} .. {max(per_line)}")
    if not (int(exact) <= total <= int(exact) + 1):
        fail(f"{total} samples per frame, expected {int(exact)} or {int(exact) + 1}")

    # B flag every 192 samples; channel status bit per frame index
    b_pos = [k for k, s in enumerate(samples) if s[2]]
    if not b_pos:
        fail("no B flag in the frame")
    if any((k - b_pos[0]) % 192 for k in b_pos) or \
            len(b_pos) != len(range(b_pos[0], total, 192)):
        fail(f"B flags not every 192 samples: {b_pos}")
    for k, s in enumerate(samples):
        f = (k - b_pos[0]) % 192
        c = (CH_STATUS[f // 8] >> (f % 8)) & 1
        if s[3] != c:
            fail(f"sample {k} (frame {f}): channel status bit {s[3]}, expected {c}")
    print(f"IEC 60958: B flags at samples {b_pos}, channel status OK")

    # values: L = i, R = ~i, i consecutive, then silence
    data = [(l, r) for l, r, _, _ in samples]
    first_zero = next((k for k, d in enumerate(data) if d == (0, 0)), total)
    if first_zero == 0 or first_zero == total:
        fail("expected FIFO data followed by silence in this frame")
    for k in range(first_zero):
        l, r = data[k]
        if r != (~l & 0xFFFF):
            fail(f"sample {k}: R {r:04x} != ~L {l:04x}")
        if k and l != (data[k - 1][0] + 1) & 0xFFFF:
            fail(f"sample {k}: L {l:04x} does not follow {data[k - 1][0]:04x}")
    if any(d != (0, 0) for d in data[first_zero:]):
        fail("non-zero sample after the FIFO ran dry")
    print(f"samples: FIFO words {data[0][0]} .. {data[first_zero - 1][0]}, "
          f"then {total - first_zero} silent samples")

    print("PASS: HDMI framing, InfoFrames, ACR and audio samples")


if __name__ == "__main__":
    main()
