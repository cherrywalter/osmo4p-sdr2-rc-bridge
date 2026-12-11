#!/usr/bin/env python3
"""Load the USB link until it stalls or the time is up. S3 directly on the Mac:
    .venv/bin/python tools/usb_stress.py [seconds]
Injects stick movements as fast as possible and reads every command back.
After a stall it waits for the S3 to restart by itself and prints the log.
"""
import random
import sys
import time

import libusb_package

SECONDS = float(sys.argv[1]) if len(sys.argv) > 1 else 300


def wait(pid, seconds=25):
    end = time.time() + seconds
    while time.time() < end:
        dev = libusb_package.find(idVendor=0x18D1, idProduct=pid)
        if dev:
            return dev
        time.sleep(0.2)
    return None


def sbus(ch):
    acc = 0
    for i, v in enumerate(ch):
        acc |= v << (11 * i)
    return b"\x0f" + acc.to_bytes(22, "little") + b"\x00\x00"


def read_log(dev):
    log = b""
    while chunk := bytes(dev.ctrl_transfer(0xC0, 0xE6, len(log), 0, 64)):
        log += chunk
    return log.decode(errors="replace")


dev = libusb_package.find(idVendor=0x18D1, idProduct=0x2D00)
if dev is None:
    dev = wait(0x4EE1) or sys.exit("FAIL: S3 not found")
    time.sleep(4)
    dev.ctrl_transfer(0x40, 53, 0, 0, None)
    dev = wait(0x2D00) or sys.exit("FAIL: no accessory mode")
    time.sleep(3)
try:
    dev.set_configuration()
except Exception as e:
    print("set_configuration:", e)

t0 = time.time()
sent = got = 0
last = t0
error = None
while time.time() - t0 < SECONDS:
    ch = [992] * 16
    if time.time() - t0 > 1:  # centred first, to unlock the sticks
        ch[0], ch[1] = random.randint(172, 1811), random.randint(172, 1811)
    try:
        dev.ctrl_transfer(0x40, 0xEB, 0, 0, sbus(ch), timeout=500)
        sent += 1
    except Exception as e:
        error = e
        break
    try:
        if len(dev.read(0x81, 64, timeout=5)):
            got += 1
            last = time.time()
    except Exception as e:
        if "time" not in str(e).lower():
            error = e
            break
    if time.time() - last > 3:
        error = "no more commands from the S3"
        break
print(f"{time.time() - t0:.1f} s, {sent} SBUS frames in, {got} commands out, error: {error}")
if error is None:
    try:
        dev.ctrl_transfer(0x40, 0xE8, 0, 0, None)  # writes statistics to the log
        time.sleep(0.5)
        print(read_log(dev)[-700:])
    except Exception as e:
        sys.exit(f"FAIL: {e}")
    print("PASS")
    sys.exit()
dev = wait(0x4EE1)
if dev is None:
    sys.exit("FAIL: stalled, and no restart within 25 s")
time.sleep(4)
print(read_log(dev))
sys.exit("FAIL: stalled")
