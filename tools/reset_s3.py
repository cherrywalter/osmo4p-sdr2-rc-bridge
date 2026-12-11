"""Leave the S3 bootloader without touching RESET: full chip reset via the RTC watchdog.

Run with PlatformIO's Python:  ~/.platformio/penv/bin/python tools/reset_s3.py
"""
import glob
import os
import sys

sys.path.insert(0, os.path.expanduser("~/.platformio/packages/tool-esptoolpy"))
import esptool  # noqa: E402

port = (glob.glob("/dev/cu.usbmodem*") or sys.exit("kein S3 gefunden"))[0]
esp = esptool.detect_chip(port, connect_mode="no_reset")
esp.write_reg(0x6000812C, 0)           # OPTION1: no forced download boot
esp.write_reg(0x600080B0, 0x50D83AA1)  # unlock RTC watchdog
esp.write_reg(0x6000809C, 2000)        # stage 0 timeout
esp.write_reg(0x60008098, (1 << 31) | (5 << 28) | (1 << 8) | 2)  # enable, system reset
esp.write_reg(0x600080B0, 0)
print("Reset ausgelöst")
