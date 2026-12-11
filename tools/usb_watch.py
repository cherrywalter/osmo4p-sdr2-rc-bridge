#!/usr/bin/env python3
"""Log the USB descriptors of every device that is plugged in while this runs.

    python usb_watch.py <label> [seconds]      label: rx | tx | pocket | ...

Read-only: only standard descriptor requests, no vendor commands.
Reports go to captures/<label>-<time>.txt.
"""
import glob
import os
import subprocess
import sys
import time

import libusb_package
import usb.core
import usb.util

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # project root
CLASSES = {
    0x00: "per interface", 0x01: "Audio", 0x02: "CDC control", 0x03: "HID", 0x06: "PTP/Image",
    0x08: "Mass storage", 0x09: "Hub", 0x0A: "CDC data", 0x0E: "Video (UVC)", 0x11: "Billboard (Alt Mode)",
    0xDC: "Diagnostic", 0xE0: "Wireless/RNDIS", 0xEF: "Misc (IAD)", 0xFE: "App specific", 0xFF: "Vendor specific",
}
SPEEDS = {1: "Low 1.5M", 2: "Full 12M", 3: "High 480M", 4: "Super 5G", 5: "Super+ 10G"}
TRANSFER = ["control", "iso", "bulk", "interrupt"]


def devices():
    found = {}
    for d in libusb_package.find(find_all=True):
        found[(d.bus, d.address, d.idVendor, d.idProduct)] = d
    return found


def string(dev, index):
    if not index:
        return "-"
    try:
        return usb.util.get_string(dev, index)
    except Exception as e:  # macOS may hold the device
        return f"<unreadable: {e}>"


def describe(dev):
    out = [
        f"ID {dev.idVendor:04x}:{dev.idProduct:04x}  bcdUSB={dev.bcdUSB:04x} bcdDevice={dev.bcdDevice:04x}  "
        f"speed={SPEEDS.get(dev.speed, dev.speed)}",
        f"class={dev.bDeviceClass:02x} ({CLASSES.get(dev.bDeviceClass, '?')})",
        f"manufacturer={string(dev, dev.iManufacturer)!r} product={string(dev, dev.iProduct)!r}",
    ]
    for cfg in dev:
        out.append(f"config {cfg.bConfigurationValue}: {cfg.bNumInterfaces} interfaces, {cfg.bMaxPower * 2} mA")
        for i in cfg:
            out.append(
                f"  interface {i.bInterfaceNumber} alt {i.bAlternateSetting}: "
                f"{i.bInterfaceClass:02x}/{i.bInterfaceSubClass:02x}/{i.bInterfaceProtocol:02x} "
                f"({CLASSES.get(i.bInterfaceClass, '?')}) name={string(dev, i.iInterface)!r}")
            if i.extra_descriptors:
                out.append("    extra " + bytes(i.extra_descriptors).hex(" "))
            for e in i:
                direction = "IN " if e.bEndpointAddress & 0x80 else "OUT"
                out.append(f"    ep {e.bEndpointAddress:02x} {direction} {TRANSFER[e.bmAttributes & 3]} max={e.wMaxPacketSize}")
    return out


def host_ports():
    ifs = set(subprocess.run(["ifconfig", "-l"], capture_output=True, text=True).stdout.split())
    return ifs, set(glob.glob("/dev/cu.*"))


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    label = sys.argv[1]
    seconds = int(sys.argv[2]) if len(sys.argv) > 2 else 120
    os.makedirs(os.path.join(HERE, "captures"), exist_ok=True)
    path = os.path.join(HERE, "captures", f"{label}-{time.strftime('%Y%m%d-%H%M%S')}.txt")
    known = devices()
    ifs, ports = host_ports()
    start = time.time()
    with open(path, "w") as f:
        def log(line):
            print(line, flush=True)
            f.write(line + "\n")
            f.flush()

        log(f"watching '{label}' for {seconds} s, {len(known)} devices already present")
        while time.time() - start < seconds:
            time.sleep(0.3)
            now = devices()
            stamp = f"[{time.time() - start:6.1f}s]"
            for key in known.keys() - now.keys():
                log(f"{stamp} REMOVED {key[2]:04x}:{key[3]:04x}")
            for key in now.keys() - known.keys():
                log(f"{stamp} NEW DEVICE")
                try:
                    for line in describe(now[key]):
                        log("  " + line)
                except Exception as e:
                    log(f"  describe failed: {e!r}")
            known = now
            ifs2, ports2 = host_ports()
            if ifs2 != ifs or ports2 != ports:
                log(f"{stamp} network +{sorted(ifs2 - ifs)} -{sorted(ifs - ifs2)}  serial +{sorted(ports2 - ports)} -{sorted(ports - ports2)}")
                ifs, ports = ifs2, ports2
        log("done")
    print("saved", path)


if __name__ == "__main__":
    main()
