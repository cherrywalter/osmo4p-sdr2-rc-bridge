#!/usr/bin/env python3
"""Play the receiver: run the AOA handshake against the PhoneEmulator from the Mac.

Plug the ESP32-S3's *native* USB port into the Mac, then:  python aoa_host_test.py
"""
import sys
import time

import libusb_package

PHONE, ACCESSORY = (0x18D1, 0x4EE1), (0x18D1, 0x2D00)
STRINGS = ["TestHost", "TestModel", "AOA self-test", "1.0", "https://example.invalid", "0001"]


def wait(ids, seconds):
    end = time.time() + seconds
    while time.time() < end:
        dev = libusb_package.find(idVendor=ids[0], idProduct=ids[1])
        if dev:
            return dev
        time.sleep(0.2)
    sys.exit(f"FAIL: {ids[0]:04x}:{ids[1]:04x} not found")


dev = wait(PHONE, 10)
version = int.from_bytes(dev.ctrl_transfer(0xC0, 51, 0, 0, 2), "little")
print("AOA protocol", version)
assert version == 2
for i, s in enumerate(STRINGS):
    data = s.encode() + b"\0"
    assert dev.ctrl_transfer(0x40, 52, 0, i, data) == len(data)
dev.ctrl_transfer(0x40, 53, 0, 0, None)
print("start sent, waiting for accessory mode")

dev = wait(ACCESSORY, 15)
try:
    dev.set_configuration()
except Exception as e:
    print("set_configuration:", e)
eps = [e for i in dev[0] for e in i]
out = next(e for e in eps if not e.bEndpointAddress & 0x80)
payload = bytes(range(256)) * 8
assert out.write(payload, timeout=3000) == len(payload)
print(f"PASS: {len(payload)} bytes written to ep {out.bEndpointAddress:02x}")
