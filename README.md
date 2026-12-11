# Osmo4P-SDR2 RC Bridge

Control the gimbal of a **DJI Osmo Pocket 4 Pro** with an ordinary RC transmitter (SBUS),
over the video link of two **DJI SDR Transmission 2** units.

A small ESP32-S3 board plugs into the USB-C port of the SDR 2 **receiver**. It reads SBUS from your RC
receiver and presents itself to the SDR 2 as an Android phone. The commands travel to the camera over the
same DJI link as the picture. There is no Wi-Fi or Bluetooth connection to the camera.

```mermaid
flowchart TB
  subgraph camera["At the camera"]
    direction TB
    P["Osmo Pocket 4 Pro"] ---|USB-C| TX["SDR 2 transmitter (TX)"]
  end
  subgraph operator["At the operator"]
    direction TB
    RX["SDR 2 receiver (RX)"] -->|HDMI| M["Monitor"]
    RX ---|"USB-C, lower port"| B["RC Bridge (ESP32-S3)"]
    B ---|"SBUS, 5 V, GND"| R["RC receiver"]
    R -.-|RC link| T["RC transmitter"]
  end
  TX -.-|DJI link| RX
```

Not a DJI product. Use at your own risk.

## What works

Tested with a Pocket 4 Pro, two SDR Transmission 2 units and a TBS Crossfire Nano RX Pro (firmware 2.17.0):

- Pan and tilt on two sticks, with deadzone, expo and calibration per channel
- Speed modes Cine / Normal / Sport. "Fast Sport" pans at up to 360°/s and slows down before the gimbal's end stops
- Switches for zoom 1×/3×, ActiveTrack on/off, recording start/stop, recenter, flip 180°, gimbal mode Follow / Tilt-Lock / FPV
- Settings page over the bridge's own Wi-Fi, firmware update from the browser

Known limits:

- **No direction lock.** The Pocket disables "Lock Camera Direction" while the SDR 2 is connected,
  even without the bridge. Neither the camera's own joystick nor a remote command can enable it then.
- Angle, zoom and recording state arrive at the bridge about 5 seconds late. The controls themselves are not delayed.
- Only the Pocket 4 Pro has been tested.

## Parts

| Part | Notes |
| --- | --- |
| DJI Osmo Pocket 4 Pro | |
| DJI SDR Transmission 2, transmitter (TX) and receiver (RX) | paired as described by DJI |
| ESP32-S3 board | tested: diymore ESP32-S3 Mini (ESP32-S3FH4R2). Also builds for the ESP32-S3-DevKitC-1 N16R8 |
| RC receiver with SBUS output | tested: TBS Crossfire Nano RX Pro |
| RC transmitter | to match the receiver |
| 2 USB-C cables **with data lines** | camera to TX, bridge to RX. Charge-only cables do not work |
| Resistor 1 kΩ | in the SBUS line |
| HDMI cable and monitor | for the picture at the RX |

An optional 3D-printed case for the S3 Mini with the RC receiver is in [`gehaeuse/`](gehaeuse/)
(`Unterteil_V2.stl` = bottom, `Deckel_V2.stl` = lid, `Passprobe_Halterung.stl` = quick fit test).
The case is not printed and tested yet.

## 1. Wire the RC receiver to the bridge

Connect everything **without power**.

```
RC receiver                  ESP32-S3
SBUS  (signal) ──[1 kΩ]────▶ GPIO 13
+5V            ◀──────────── 5V
GND            ───────────── GND
```

- No inverter is needed. Set the RC receiver's output to **SBUS**.
- If your receiver outputs SBUS at 5 V instead of 3.3 V, use a divider instead of the resistor:
  `SBUS ─ 10 kΩ ─ GPIO 13 ─ 20 kΩ ─ GND`.
- Leave GPIO 21 and GPIO 48 free: they drive the LED on the S3 Mini.
- Optional Wi-Fi LED: `GPIO 12 ─ 330 Ω ─ LED ─ GND` (untested).

## 2. Flash the firmware

You need [PlatformIO](https://platformio.org/) (VS Code extension or command line) and, for the helper
scripts, Python 3. The commands below are for macOS or Linux.

```bash
git clone https://github.com/cherrywalter/osmo4p-sdr2-rc-bridge.git
cd osmo4p-sdr2-rc-bridge
python3 -m venv .venv && .venv/bin/pip install -r tools/requirements.txt
```

**First flash of a new board** (the S3 Mini only has the chip's own USB port):

1. Hold **BOOT**, plug the board into the computer, release BOOT.
2. Run `pio run -e s3mini -t upload` (for the DevKitC-1: `-e n16r8`).
3. Press **RESET** or unplug and replug the board.

**Later updates**, either:

- **Over USB:** `tools/flash_s3.sh` (macOS, zsh). When the bridge firmware is running, it switches the
  board to the bootloader itself, no buttons needed.
- **Over Wi-Fi:** build with `pio run -e s3mini`, then on the settings page under "Backup & system" →
  "Update firmware" choose `.pio/build/s3mini/firmware.bin`. Afterwards press BOOT once to turn the Wi-Fi on again.

The web page is packed into the firmware during the build (`tools/embed_web.py`), there is nothing else to upload.

## 3. Power-up sequence

1. Turn on the **RC transmitter**, sticks centered.
2. Turn on the **Pocket** and connect it to the **SDR 2 transmitter** by USB-C. The gimbal must be free to move.
3. Turn on **TX and RX** and wait until the picture shows on the monitor.
4. Plug the **bridge** into the **lower USB-C port of the RX**. It is powered from there.
   Do **not** press BOOT while plugging in, or the board starts in flash mode.
5. Watch the LED: red, then blinking green, then steady green.
6. Center both sticks once. After each connection the sticks stay locked until pan and tilt were centered together.
7. Trigger **Recenter** and wait 4 seconds. Fast Sport is then available at full speed.

Sometimes the camera takes up to about 3 minutes to report after plugging in. The reason is not known yet.

### LED

| LED | Meaning | What to do |
| --- | --- | --- |
| Off | no power, or the board is in flash mode | check cable and RX, replug without BOOT |
| Red, steady | no valid SBUS (also when the RC receiver reports failsafe) | check RC transmitter, receiver and wiring |
| Green, blinking | SBUS OK, camera not reporting yet | wait, check Pocket and SDR 2 |
| Green, steady | ready | go |
| Short blue flash every 2 s | settings Wi-Fi is on | not an error |

If red and green are swapped on your board, enable "Swap red and green" on the settings page.

## 4. Settings page

1. Press **BOOT** briefly while the bridge is running. Wi-Fi `Osmo-RC-Setup` turns on, password `osmo1234`.
2. Connect a phone or computer and open **http://192.168.4.1**. Stay connected even if the phone says "no internet".
3. Tap **Save** after each change. The controls keep working meanwhile.
4. When done, tap **Wi-Fi off** or press **BOOT** again. The button does not save anything.

Change the Wi-Fi name and password under "Setup Wi-Fi": the default password is public.

### First-time setup

Do this in order, with the LED steady green:

1. **Channels** → "Calibrate channels": move all sticks, switches and buttons to their ends and follow the prompts. Save.
2. **Sticks:** for "Pan" and "Tilt" tap "Auto" and move the stick you want. Enable "Reverse" if the gimbal moves the wrong way.
   Deadzone about 5 %. Save.
3. **Switches and buttons:** choose channel, type and actions. Use "Toggle" for push buttons. Save.
4. **Measure end points** (under "Speed modes"): Pocket upright, ideally on a tripod, gimbal free, sticks released.
   The gimbal visits all four ends, which takes about a minute. The result is saved automatically.
5. **Fast Sport:** switch it on, start with 90°/s and raise the speed in steps.
6. **Backup & system** → "Export" saves your settings to a file (without the end points).

### Default channel mapping

| Channel | Function |
| --- | --- |
| CH1 / CH2 | Pan / Tilt |
| CH3 | 3-pos: Zoom 1× / nothing / Zoom 3× |
| CH6 | 3-pos: Cine / Normal / Sport |
| CH7 | 3-pos: Follow / Tilt-Lock / FPV |
| CH8 | 2-pos: recording stop / start |
| CH9 | 2-pos: nothing / Recenter |
| CH10 | Toggle: ActiveTrack on / off |

### About Fast Sport

Fast Sport only runs when the bridge knows where the gimbal points. It then brakes about 4° before each end point.
The position is unknown after power-up, a gimbal mode change, tracking, or driving in Cine or Normal, and without measured end points.
Sport then runs at normal stick speed and the page shows "SPORT SLOW". Recenter and wait 4 seconds, or release the
sticks for 7 seconds, to get full speed back.

## Safety

- In Sport the gimbal moves very fast. Keep fingers, cables and lenses clear and mount the camera firmly.
- Raise speeds in small steps. Fast tilting has not been tested at high speed.
- At 360°/s the gimbal still travels noticeably after you let go.
- If something moves unexpectedly: release the sticks. If that does not help, unplug the bridge from the RX.
- When the RC signal is lost, the bridge stops the movement after about 0.2 s. This is tested on the bench,
  not yet with a full setup in the field.

## Troubleshooting

| Problem | Fix |
| --- | --- |
| LED off | cable without data lines, RX off, or BOOT was held while plugging in |
| LED red | RC transmitter off, receiver not bound, SBUS not on GPIO 13, missing GND, or receiver output not set to SBUS |
| LED keeps blinking green | Pocket or TX off, or TX and RX not linked. Is there a picture? If yes, unplug the bridge and plug it in again |
| Green, but nothing moves | open the settings page and read the display. "LOCKED: CENTER THE STICKS": release the sticks, raise the deadzone or recalibrate |
| Sport is slow, "SPORT SLOW" | Recenter and wait 4 s, or release the sticks for 7 s. With "MEASURE END POINTS" measure them first |
| Gimbal drifts with released sticks | calibrate the channels, deadzone 5 to 8 % |
| Tracking turns off at once | the button is set to "2-pos", use "Toggle" |
| Wi-Fi not visible | press BOOT once. Each press toggles, so if it was on, press again |
| Phone is on the Wi-Fi but the page does not load | wait 10 s, turn the phone's Wi-Fi off and on. Otherwise set a fixed IP 192.168.4.50, mask 255.255.255.0 |

**Asking for help:** open http://192.168.4.1/diag, tap "Copy all text" and include the text. Do this before restarting the bridge.

## Repository

| Path | Content |
| --- | --- |
| `src/` | firmware: Android accessory towards the RX, SBUS to gimbal commands, settings page |
| `web/` | settings page, packed into the firmware at build time |
| `lib/Duml`, `lib/Sbus` | DJI DUML protocol and SBUS decoder |
| `tools/` | test and capture tools for a computer with the board plugged in |
| `gehaeuse/` | case (STL) |
| `docs/` | development notes, in German: [development](docs/entwicklung.md) |

## License and credits

GPL-3.0, see [LICENSE](LICENSE).

- `lib/Duml` is ported from [OpenPocketCine](https://github.com/erik-sutton95/OpenPocketCine) / OpenCine,
  Apache License 2.0 ([copy](LICENSES/Apache-2.0.txt)). The protocol knowledge for the Pocket's gimbal comes from these projects.
- `src/dcd_esp32sx.c` is the USB driver from TinyUSB 0.16.0, MIT License (notice in the file).

DJI, Osmo and SDR Transmission are trademarks of SZ DJI Technology Co., Ltd. This project is not affiliated with DJI.
