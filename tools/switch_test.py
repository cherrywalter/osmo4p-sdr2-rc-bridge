#!/usr/bin/env python3
"""Play camera and RC transmitter: zoom 1x/3x, tracking and recording on switches.

Reads the settings stored on the S3 and changes nothing. S3 freshly started, directly on the Mac:
    .venv/bin/python tools/switch_test.py
"""
import json
import struct
import sys
import time

import libusb_package

ZOOM1, ZOOM3, TRACK_ON, TRACK_OFF, REC_START, REC_STOP = 10, 11, 12, 13, 14, 15
STOP = "00" * 21


def crc(data, c, poly):
    for x in data:
        c ^= x
        for _ in range(8):
            c = (c >> 1) ^ poly if c & 1 else c >> 1
    return c


def packet(sender, flags, cmd_set, cmd_id, payload, seq=1):
    head = bytes([0x55, 13 + len(payload), 4])
    f = head + bytes([crc(head, 0x77, 0x8C), sender, 0x02]) + struct.pack("<H", seq)
    f += bytes([flags, cmd_set, cmd_id]) + payload
    f += struct.pack("<H", crc(f, 0x3692, 0x8408))
    return b"\x55\xcc\x49\x57" + struct.pack("<I", len(f)) + f


def wait(pid):
    end = time.time() + 20
    while time.time() < end:
        dev = libusb_package.find(idVendor=0x18D1, idProduct=pid)
        if dev:
            return dev
        time.sleep(0.2)
    sys.exit(f"FAIL: {pid:04x} not found")


def sbus(ch):
    acc = 0
    for i, v in enumerate(ch):
        acc |= v << (11 * i)
    return b"\x0f" + acc.to_bytes(22, "little") + b"\x00\x00"


channels = [992] * 16
answer = False  # does the pretended camera answer the tracking query?
locked = False
recording = False
last_pose = 0


def run(seconds, inject=True):
    """Return the camera commands sent meanwhile as (time, command, payload); queries left out."""
    global locked, recording, last_pose
    out, t0 = [], time.time()
    while time.time() - t0 < seconds:
        if inject:
            dev.ctrl_transfer(0x40, 0xEB, 0, 0, sbus(channels))
        if time.time() - last_pose > 0.5:
            last_pose = time.time()
            dev.write(0x01, packet(0x04, 0x00, 0x04, 0x05, bytes(6) + b"\x86" + bytes(43)), timeout=1000)
            status = bytes([0x81 if recording else 0x01, 2, 0x80]) + bytes(57)
            dev.write(0x01, packet(0x01, 0x00, 0x02, 0x80, status), timeout=1000)
        try:
            p = bytes(dev.read(0x81, 64, timeout=10))
        except Exception:
            continue
        while len(p) >= 21 and p[:4] == b"\x55\xcc\x49\x57":
            f = p[8:8 + p[4]]
            assert crc(f[:-2], 0x3692, 0x8408) == int.from_bytes(f[-2:], "little"), "bad checksum"
            cmd, load, seq = f[9:11].hex(), f[11:-2], int.from_bytes(f[6:8], "little")
            if cmd == "02a5":
                if answer:
                    dev.write(0x01, packet(0x01, 0xC0, 0x02, 0xA5, bytes([0, locked, 0, 0]), seq), timeout=1000)
                queries.append(time.time())
            elif cmd != "0401":
                out.append((time.time() - t0, cmd, load.hex()))
                if cmd == "02a6":
                    locked = load[0] == 1
                if cmd == "0202":
                    recording = load[0] == 1
                    dev.write(0x01, packet(0x01, 0xC0, 0x02, 0x02, b"\0", seq), timeout=1000)
            p = p[8 + p[4]:]
    return out


def check(name, ok, got):
    print(f"{'ok  ' if ok else 'FAIL'} {name}: {got}")
    if not ok:
        sys.exit("FAIL")


pressing = False  # buttons only stay held down until the tracking test starts


def flip(w, action):
    pos = w["act"].index(action)
    if w["pos"] == 1:  # push button: a press starts at 172 and ends at 1811
        if pressing:
            channels[w["ch"] - 1] = 172
            run(0.3)
        channels[w["ch"] - 1] = 1811
        return
    channels[w["ch"] - 1] = {2: [172, 1811], 3: [172, 992, 1811]}[w["pos"]][pos]


dev = wait(0x4EE1)
time.sleep(4)  # macOS may ask for permission first
dev.ctrl_transfer(0x40, 53, 0, 0, None)
dev = wait(0x2D00)
time.sleep(4)
try:
    dev.set_configuration()
except Exception as e:
    print("set_configuration:", e)
text = b""
while chunk := bytes(dev.ctrl_transfer(0xC0, 0xEC, len(text), 0, 64)):
    text += chunk
cfg = json.loads(text)
switches = [w for w in cfg["switches"] if w["ch"]]
print("switches:", [(f"CH{w['ch']}", w["pos"], w["act"]) for w in switches], "zoom stick: CH", cfg["zoom"]["ch"])
zoom = next(w for w in switches if ZOOM3 in w["act"])
track = next(w for w in switches if TRACK_ON in w["act"])
rec = next(w for w in switches if REC_START in w["act"])
queries = []

flip(rec, REC_START)  # already on when the link comes up
flip(zoom, ZOOM1)
flip(track, TRACK_ON)  # already on when the link comes up
run(0.3)
dev.ctrl_transfer(0x40, 0xED, 0, 0, None)
shared = rec["ch"] == track["ch"]  # one channel may do both: look at one command at a time
if shared:
    print(f"note: CH{rec['ch']} switches tracking and recording together")
ignore = "0202" if shared else ""
cam = lambda got: [(c, v) for _, c, v in got if c.startswith("02") and c != ignore]
r = cam(run(3))
check("switches already on at start: no tracking, no recording", not [c for c, _ in r if c in ("02a6", "0202")], r)
check("camera is asked first", len(queries) >= 1, len(queries))
flip(track, TRACK_OFF)
run(0.5)
flip(track, TRACK_ON)
r = cam(run(1))
check("no answer from the camera: no tracking", r == [], r)
flip(track, TRACK_OFF)
answer = True
r = cam(run(5))
check("off without tracking: nothing sent", r == [], r)

flip(zoom, ZOOM3)
r = cam(run(1))
check("zoom 3x, once", r == [("02b8", "0a4e8b02")], r)
channels[zoom["ch"] - 1] = 992
r = cam(run(1))
check("middle: nothing", r == [], r)
flip(zoom, ZOOM1)
r = cam(run(1))
check("zoom 1x, once", r == [("02b8", "0a4ed900")], r)

start = lambda v: v[:6] == "010000" and struct.unpack("<4f", bytes.fromhex(v[10:])) == struct.unpack(
    "<4f", struct.pack("<4f", 0.5, 0.5, 0.14, 0.25))
if track["pos"] == 1:
    run(8)  # the S3 trusts the camera's own state after 8 s
pressing = True
flip(track, TRACK_ON)
r = cam(run(3))
check("tracking on", len(r) == 1 and r[0][0] == "02a6" and start(r[0][1]), r)
r = cam(run(0.4, inject=False)) + cam(run(1))
check("0.4 s without signal: tracking continues", r == [], r)
flip(track, TRACK_OFF)
r = cam(run(3))
check("tracking off", r == [("02a6", STOP)] * 2, r)
flip(track, TRACK_ON)
run(1)
got = run(2, inject=False)
r = cam(got)
check("signal lost: tracking ends", r == [("02a6", STOP)] * 2 and 0.8 < [g for g in got if g[1] == "02a6"][0][0] < 1.5, got)
r = cam(run(2))
check("signal back: does not start by itself", r == [], r)

if shared:
    ignore = "02a6"
    flip(rec, REC_STOP)
    run(2)
if rec["pos"] == 1:  # push button: every press alternates
    def press():
        channels[rec["ch"] - 1] = 1811
        got = run(0.5)
        channels[rec["ch"] - 1] = 172
        return cam(got + run(1.5))
    channels[rec["ch"] - 1] = 172
    r = cam(run(1))
    check("button released: nothing", r == [], r)
    r = press()
    check("1st press: record start, once", r == [("0202", "01")], r)
    r = cam(run(2, inject=False)) + cam(run(1))
    check("signal lost and back: recording goes on", r == [], r)
    r = press()
    check("2nd press: record stop, once", r == [("0202", "00")], r)
else:
    flip(rec, REC_STOP)
    run(1)
    if rec["pos"] == 3:
        channels[rec["ch"] - 1] = 992
        r = cam(run(1))
        check("record switch in the middle: nothing", r == [], r)
    flip(rec, REC_START)
    r = cam(run(2))
    check("record start, once", r == [("0202", "01")], r)
    r = cam(run(2, inject=False)) + cam(run(1))
    check("signal lost and back: recording goes on", r == [], r)
    if rec["pos"] == 3:
        channels[rec["ch"] - 1] = 992
        r = cam(run(1))
        check("middle: recording goes on", r == [], r)
    flip(rec, REC_STOP)
    r = cam(run(2))
    check("record stop, once", r == [("0202", "00")], r)
log = b""
while chunk := bytes(dev.ctrl_transfer(0xC0, 0xE6, len(log), 0, 64)):
    log += chunk
log = log.decode(errors="replace")
print(log[-900:])
check("S3 read the recording state", "recording: camera says on" in log and log.rstrip().rfind("recording: camera says off") >
      log.rfind("recording: camera says on"), "on, then off")
print("PASS")
