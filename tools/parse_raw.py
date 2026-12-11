#!/usr/bin/env python3
"""Analyse a capture from the S3 (/raw): outer 55 CC packets and the DUML frames inside.

    python3 tools/parse_raw.py captures/rx-20261210-raw.bin [-v]

Outer packet: 55 CC | channel (2 bytes) | length u32le | payload
  channel 49 57 = DUML control, 4A 57 = video and audio
"""
import bisect
import collections
import re
import struct
import sys

DUML, AV = b"\x49\x57", b"\x4a\x57"


def crc(data, c, poly):
    for x in data:
        c ^= x
        for _ in range(8):
            c = (c >> 1) ^ poly if c & 1 else c >> 1
    return c


def records(data):
    pos = 0
    while pos + 6 <= len(data):
        t, n = struct.unpack_from("<IH", data, pos)
        if pos + 6 + n > len(data):
            break
        yield t, data[pos + 6:pos + 6 + n]
        pos += 6 + n


def duml(buf):
    """Yield (crc_ok, frame) for each DUML frame in buf."""
    i = 0
    while i + 13 <= len(buf):
        n = buf[i + 1] | (buf[i + 2] & 3) << 8
        if buf[i] != 0x55 or n < 13 or i + n > len(buf) or crc(buf[i:i + 3], 0x77, 0x8C) != buf[i + 3]:
            i += 1
            continue
        f = buf[i:i + n]
        yield crc(f[:-2], 0x3692, 0x8408) == int.from_bytes(f[-2:], "little"), f
        i += n


def main():
    stream, starts, times = bytearray(), [], []
    for t, d in records(open(sys.argv[1], "rb").read()):
        starts.append(len(stream))
        times.append(t)
        stream += d
    print(f"{len(starts)} USB packets, {len(stream)} bytes, {times[0]}..{times[-1]} ms")
    off, chans, kinds, skipped = 0, collections.Counter(), collections.Counter(), 0
    while off + 8 <= len(stream):
        if stream[off:off + 2] != b"\x55\xcc":
            nxt = stream.find(b"\x55\xcc", off + 1)
            skipped += (nxt if nxt > 0 else len(stream)) - off
            if nxt < 0:
                break
            off = nxt
            continue
        ch, n = bytes(stream[off + 2:off + 4]), struct.unpack_from("<I", stream, off + 4)[0]
        body = bytes(stream[off + 8:off + 8 + n])
        chans[ch.hex(" "), "n"] += 1
        chans[ch.hex(" "), "bytes"] += n
        t = times[bisect.bisect_right(starts, off) - 1]
        if ch == DUML:
            for ok, f in duml(body):
                kinds[f[4], f[5], f[8], f[9], f[10], ok] += 1
                txt = " ".join(s.decode() for s in re.findall(rb"[ -~]{4,}", f[11:-2]))
                print(f"{t:7d} {f[4]:02x}->{f[5]:02x} seq={f[6] | f[7] << 8:5d} flags={f[8]:02x} "
                      f"{f[9]:02x}/{f[10]:02x} crc={'ok' if ok else 'BAD'} {f[11:-2].hex(' ')}  {txt}")
        elif "-v" in sys.argv:
            print(f"{t:7d} ch {ch.hex(' ')} len={n} {body[:48].hex(' ')}")
        off += 8 + n
    print("channels:", dict(chans), "skipped bytes:", skipped)
    for k, c in sorted(kinds.items()):
        print(f"  {k[0]:02x}->{k[1]:02x} flags={k[2]:02x} {k[3]:02x}/{k[4]:02x} crc={'ok' if k[5] else 'BAD'}: {c}")


main()
