#!/usr/bin/env python3
"""Print the S3's log over USB (works in both stages, log survives a software reset)."""
import sys

import libusb_package

dev = (libusb_package.find(idVendor=0x18D1, idProduct=0x4EE1)
       or libusb_package.find(idVendor=0x18D1, idProduct=0x2D00)
       or sys.exit("S3 nicht gefunden"))
print(f"-- {dev.idVendor:04x}:{dev.idProduct:04x}")
log = b""
while chunk := bytes(dev.ctrl_transfer(0xC0, 0xE6, len(log), 0, 64)):
    log += chunk
print(log.decode(errors="replace"))
