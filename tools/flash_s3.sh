#!/bin/zsh
# Flash the S3 over its native USB, also while it is stuck in a reboot loop:
# waits for the port and retries until the bootloader answers.
# --no-stub: the RAM helper of esptool crashed on our S3 Mini, the ROM bootloader did not.
#   tools/flash_s3.sh [s3mini|n16r8]
cd "${0:A:h}/.." || exit 1
ENV=${1:-s3mini}
PIO=$HOME/.platformio
$PIO/penv/bin/pio run -e $ENV >/dev/null || { echo "Build fehlgeschlagen"; exit 1; }
B=.pio/build/$ENV
# Running PhoneEmulator: ask it to enter the bootloader (no buttons needed).
.venv/bin/python - <<'PY' 2>/dev/null
import libusb_package
from usb.util import get_string
for pid in (0x4EE1, 0x2D00):
    d = libusb_package.find(idVendor=0x18D1, idProduct=pid)
    if d and get_string(d, d.iSerialNumber, 0x0409) == "SDR2SNIFFER01":
        d.ctrl_transfer(0x40, 0xE5, 0xB007, 0, None)
PY
for i in {1..80}; do
  p=$(ls /dev/cu.* | grep usbmodem | head -1)
  if [[ -n $p ]]; then
    out=$($PIO/penv/bin/python $PIO/packages/tool-esptoolpy/esptool.py --chip esp32s3 --port $p \
      --before usb_reset --after hard_reset --connect-attempts 2 --no-stub write_flash -z \
      0x0 $B/bootloader.bin 0x8000 $B/partitions.bin \
      0xe000 $PIO/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin \
      0x10000 $B/firmware.bin 2>&1)
    if [[ $(grep -c "Hash of data verified" <<<$out) == 4 ]]; then
      echo "OK: geflasht und geprüft (Versuch $i)"
      sleep 1; $PIO/penv/bin/python tools/reset_s3.py | tail -1; exit 0
    fi
  fi
  sleep 0.2
done
echo "$out" | tail -8
echo "Kein Kontakt. BOOT halten, RESET kurz drücken, BOOT loslassen, erneut starten."
exit 1
