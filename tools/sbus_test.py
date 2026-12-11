#!/usr/bin/env python3
"""Play receiver and RC transmitter: inject SBUS frames, check the stick commands.

Reads the settings stored on the S3 and changes nothing. S3 directly on the Mac:
    .venv/bin/python tools/sbus_test.py
"""
import json
import struct
import sys
import time

import libusb_package

CENTRE = None  # channel values at rest, filled from the settings


def wait(pid):
    end = time.time() + 20
    while time.time() < end:
        dev = libusb_package.find(idVendor=0x18D1, idProduct=pid)
        if dev:
            return dev
        time.sleep(0.2)
    sys.exit(f"FAIL: {pid:04x} not found")


def sbus(ch, flags=0):
    acc = 0
    for i, v in enumerate(ch):
        acc |= v << (11 * i)
    return b"\x0f" + acc.to_bytes(22, "little") + bytes([flags, 0])


pos = None  # pretended gimbal [pan, tilt], follows the angle commands; None = no reports
last_report = 0
DELAY = 5.5  # the real camera reports this late, the S3 counts on it
mode = 2  # pretended gimbal mode as the camera reports it: 0 Lock, 1 FPV, 2 Follow
history = [(0, (0, 0, 2))]


def crc(data, c, poly):
    for x in data:
        c ^= x
        for _ in range(8):
            c = (c >> 1) ^ poly if c & 1 else c >> 1
    return c


def report():
    now = time.time()
    history.append((now, (*pos, mode)))
    while len(history) > 1 and history[1][0] <= now - DELAY:
        history.pop(0)
    pan, tilt, seen = history[0][1]
    load = bytearray(50)
    load[6] = seen << 6 | 6  # 0x86 in Follow, as captured
    struct.pack_into("<h", load, 4, round((pan - 360 if pan > 180 else pan) * 10))
    struct.pack_into("<h", load, 20, round(-tilt * 10))
    head = bytes([0x55, 63, 4])
    f = head + bytes([crc(head, 0x77, 0x8C), 4, 2, 1, 0, 0, 4, 5]) + load
    f += struct.pack("<H", crc(f, 0x3692, 0x8408))
    dev.write(0x01, b"\x55\xcc\x49\x57" + struct.pack("<I", len(f)) + f, timeout=1000)


def run(seconds, flags=0, inject=True, **axes):
    """Move axes ("max"/"min"), return all commands sent meanwhile as (time, kind, value)."""
    global last_report, mode
    ch = list(CENTRE)
    for key, end in axes.items():
        a = cfg[key]
        ch[a["ch"] - 1] = a[{"max": "min", "min": "max"}[end] if a["inv"] else end]
    out, t0 = [], time.time()
    while time.time() - t0 < seconds:
        if inject:
            dev.ctrl_transfer(0x40, 0xEB, 0, 0, sbus(ch, flags))
        if pos and time.time() - last_report > 0.15:
            last_report = time.time()
            report()
        try:
            p = bytes(dev.read(0x81, 64, timeout=10))
        except Exception:
            continue
        while len(p) >= 21 and p[:4] == b"\x55\xcc\x49\x57":
            n, cmd, t = p[4], p[17:19], time.time() - t0
            if cmd == b"\x04\x01":
                out.append((t, "stick", (struct.unpack_from("<H", p, 19)[0] - 1024,
                                         struct.unpack_from("<H", p, 23)[0] - 1024)))
            else:
                out.append((t, cmd.hex(), p[19:8 + n - 2].hex()))
                if cmd == b"\x04\x4c" and p[20] == 8 and p[19] < 3:
                    mode = p[19]
                if pos and cmd == b"\x04\x14":
                    yaw, _, pitch = struct.unpack_from("<hhh", p, 19)
                    pos[0] += yaw / 10
                    pos[1] -= pitch / 10
            p = p[8 + n:]
    return out


def check(name, ok, got):
    vals = [v for _, _, v in got]
    print(f"{'ok  ' if ok else 'FAIL'} {name}: {len(got)} frames, {vals[:1]} ... {vals[-1:]}")
    if not ok:
        sys.exit(f"FAIL\n{got}")


def only(got, kind):
    return [g for g in got if g[1] == kind]


if libusb_package.find(idVendor=0x18D1, idProduct=0x2D00) is None:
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
for k in ("pan", "tilt", "zoom"):
    if cfg[k]["ch"]:
        cfg[k].update(zip(("min", "mid", "max"), cfg["cal"][cfg[k]["ch"] - 1]))
print("settings:", {k: (f"CH{cfg[k]['ch']}", f"{cfg[k]['sens']:.0%}", "inverted" if cfg[k]["inv"] else "")
                    for k in ("pan", "tilt", "zoom")}, "ramp", cfg["ramp"], "rate", cfg["hz"])
print("switches:", [(f"CH{w['ch']}", w["pos"], w["act"]) for w in cfg["switches"] if w["ch"]])
CENTRE = [992] * 16
for k in ("pan", "tilt", "zoom"):
    if not cfg[k]["ch"]:
        continue
    CENTRE[cfg[k]["ch"] - 1] = cfg[k]["mid"]
pan, tilt = (round(550 * min(1, cfg[k]["sens"])) for k in ("pan", "tilt"))
# All switches rest in the middle here, so a speed switch may slow the sticks down.
speed = next((cfg["spd"][7 - w["act"][1]] for w in cfg["switches"] if w["ch"] and w["act"][1] in (5, 6, 7)), 100) / 100
pan, tilt = round(pan * speed), round(tilt * speed)
near = lambda got, want: all(abs(a - b) <= 2 for a, b in zip(got, want))
settle = 10 + int(cfg["ramp"] * 8 * cfg["hz"])  # frames until the ramp has settled

# Take over from a real receiver, then reconnect so the lock is active again.
run(0.3, pan="max")
dev.ctrl_transfer(0x40, 0xED, 0, 0, None)
run(0.3, pan="max")
r = run(1, pan="max")
check("deflected at start stays locked", r == [], r)
r = run(0.5)
check("centred: silent", r == [], r)
r = run(3, pan="max")
check("pan right", 2 * cfg["hz"] <= len(r) <= 3.2 * cfg["hz"] and all(near(v, (0, pan)) for _, _, v in r[settle:]), r)
r = run(1)
check("released: stop, then silent", 3 <= len(r) <= 7 and all(v == (0, 0) for _, _, v in r[1:]), r)
r = run(2, tilt="min")
check("tilt down", len(r) > 30 and near(r[-1][2], (-tilt, 0)), r)
r = run(1, tilt="min", flags=0x08)
check("failsafe flag: stop", r[-1][2] == (0, 0) and r[-1][0] < 0.5, r)
run(0.3)
if cfg["zoom"]["ch"]:  # zoom on a stick; on a switch see switch_test.py
    r = run(2, zoom="max")
    speed = 0x47 + max(1, min(7, -(-cfg["zoom"]["sens"] * 7 // 1).__int__()))
    z = only(r, "02b8")
    check("zoom in", 15 <= len(z) <= 25 and all(v == f"01{speed:02x}0100" for _, _, v in z), r)
    r = run(1)
    check("zoom released: stop", [v for _, _, v in r] [-3:] == ["ff000000"] * 3 and len(r) <= 4, r)
    r = run(1, zoom="min")
    check("zoom out", len(r) > 5 and r[-1][2] == f"01{speed:02x}0000", r)
    r = run(1, inject=False)
    check("SBUS lost: zoom stops", r[-1][2] == "ff000000" and r[-1][0] < 0.8, r)
    run(0.3)
    r = run(2, pan="max", zoom="max")
    s, z = only(r, "stick"), only(r, "02b8")
    check("pan and zoom together", len(s) > 1.5 * cfg["hz"] and 15 <= len(z) <= 25, r)
run(0.5)
r = run(1, pan="min")
check("pan left", len(r) > 15 and r[-1][2][1] < 0, r)
r = run(1, inject=False)
check("SBUS lost: stick stops", r[-1][2] == (0, 0) and r[-1][0] < 0.6, r)
sport = next((w for w in cfg["switches"] if w["ch"] and w["pos"] > 1 and 5 in w["act"][:w["pos"]]), None)
if sport and cfg.get("fast"):
    k = sport["act"].index(5)
    CENTRE[sport["ch"] - 1] = ([172, 1811] if sport["pos"] == 2 else [172, 992, 1811])[k]
    full = {a: round(cfg["fdps"] * min(1, cfg[a]["sens"])) for a in ("pan", "tilt")}
    move = lambda v: struct.unpack("<hhh", bytes.fromhex(v)[:6]) + tuple(bytes.fromhex(v)[6:])
    soft = cfg.get("soft", 0)  # seconds the gimbal takes to speed up and slow down
    r = run(1, pan="max")
    check("Sport, position unknown: normal stick command", only(r, "stick") and not only(r, "0414"), r)
    pos = [0, 0]
    # The S3 now also sends modes and camera queries: look at movements only.
    moves = lambda *a, **k: [g for g in run(*a, **k) if g[1] in ("0414", "stick")]
    r = moves(9)  # mode commands go out now that the gimbal reports
    ends = cfg.get("lim", [0] * 4)
    if ends[1] <= ends[0]:
        r = moves(1, pan="max")
        check("Sport without end points: normal stick command", only(r, "stick") and not only(r, "0414"), r)
        sys.exit("INCOMPLETE: no end points stored, Fast Sport not tested")
    for axis, end, want in (("pan", "max", (full["pan"], 0, 0, 4, 1)), ("pan", "min", (-full["pan"], 0, 0, 4, 1)),
                            ("tilt", "max", (0, 0, -full["tilt"], 4, 1)), ("tilt", "min", (0, 0, full["tilt"], 4, 1))):
        r = moves(0.6, **{axis: end})
        m = only(r, "0414")
        gaps = [b[0] - a[0] for a, b in zip(m, m[1:])]
        check(f"Sport {axis} {end}, gaps {min(gaps):.2f} to {max(gaps):.2f} s",
              not only(r, "stick") and 5 <= len(m) <= 7 and want in [move(g[2]) for g in m] and max(gaps) < 0.15, r)
        r = moves(1)
        check("released: slows down, zero move, then silent",
              len(only(r, "0414")) <= 3 + soft * 10 and move(r[-1][2]) == (0, 0, 0, 4, 1) and r[-1][0] < 0.4 + soft, r)
    for axis, end, i, stop in (("pan", "min", 0, ends[0]), ("pan", "max", 0, ends[1]), ("tilt", "max", 1, ends[3]),
                               ("tilt", "min", 1, ends[2])):
        run(6, **{axis: end})
        r = moves(1, **{axis: end})
        print(f"     held at {pos[i]:.1f}, end point {stop}")
        check(f"Sport {axis} {end}: rests before the end point", r == [] and 3 <= abs(pos[i] - stop) <= 5, r)
    run(9)
    run(0.5, pan="max")
    r = moves(1 + soft, pan="max", flags=0x08)
    check("Sport, failsafe: stop", move(r[-1][2]) == (0, 0, 0, 4, 1) and r[-1][0] < 0.5 + soft, r)
    run(0.5)
    run(0.5, pan="max")
    r = moves(1 + soft, inject=False)
    check("Sport, SBUS lost: stop", move(r[-1][2]) == (0, 0, 0, 4, 1) and r[-1][0] < 0.6 + soft, r)
    run(0.5)
    run(0.5, pan="max")
    CENTRE[sport["ch"] - 1] = cfg["cal"][sport["ch"] - 1][1]  # leave Sport with the stick held
    r = moves(1.5 + soft, pan="max")
    if cfg.get("ang"):  # option: Cine and Normal move by angles too
        share = cfg["spd"][7 - sport["act"][1]] / 100 if sport["pos"] == 3 and sport["act"][1] in (6, 7) else None
        want = round(67 * share * min(1, cfg["pan"]["sens"])) if share else None
        steps = [move(g[2])[0] for g in only(r, "0414")]
        check("Sport to the middle mode while moving: slower, still angles",
              not only(r, "stick") and want and all(abs(v - want) <= 1 for v in steps[-5:]), r)
        run(0.5)
        CENTRE[sport["ch"] - 1] = ([172, 1811] if sport["pos"] == 2 else [172, 992, 1811])[k]
        r = moves(0.6 + soft, pan="min")
        check("and back to Sport: full speed without a pause", not only(r, "stick") and
              min(move(g[2])[0] for g in r) == -full["pan"], r)
    else:
        kinds = [g[1] for g in r if g[1] in ("0414", "stick")]
        last = len(kinds) - 1 - kinds[::-1].index("0414")
        check("Sport to Normal while moving: zero move, then stick",
              move(only(r, "0414")[-1][2]) == (0, 0, 0, 4, 1) and "stick" not in kinds[:last] and r[-1][1] == "stick", r)
    run(0.5)
    fpv = next((w for w in cfg["switches"] if w["ch"] and w["pos"] > 1 and 3 in w["act"][:w["pos"]] and 1 in w["act"][:w["pos"]]), None)
    if fpv:
        level = [172, 1811] if fpv["pos"] == 2 else [172, 992, 1811]
        CENTRE[sport["ch"] - 1] = ([172, 1811] if sport["pos"] == 2 else [172, 992, 1811])[k]
        CENTRE[fpv["ch"] - 1] = level[fpv["act"].index(1)]
        run(9)
        CENTRE[fpv["ch"] - 1] = level[fpv["act"].index(3)]
        r = [g for g in run(1) if g[1] == "044c"]
        check("FPV switched on, once", [v for _, _, v in r] == ["0108"], r)
        run(2)
        CENTRE[fpv["ch"] - 1] = level[fpv["act"].index(1)]
        r = [g for g in run(1) if g[1] == "044c"]
        check("back to Follow, once", [v for _, _, v in r] == ["0208"], r)
        run(0.5)
    else:
        print("note: no switch with Follow and FPV, not tested")
log = b""
while chunk := bytes(dev.ctrl_transfer(0xC0, 0xE6, len(log), 0, 64)):
    log += chunk
print(log.decode(errors="replace")[-900:])
print("PASS")
