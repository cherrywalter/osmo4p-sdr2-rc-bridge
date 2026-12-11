# Osmo4P-SDR2 RC Bridge: Notizen zur Entwicklung

Die englische Anleitung für Aufbau und Inbetriebnahme steht in der [README](../README.md). Diese Datei sammelt den Verlauf und die Werkzeuge.

Das Gimbal einer **DJI Osmo Pocket 4 Pro** per RC-Fernsteuerung (SBUS) steuern, über die
Funkstrecke zweier **DJI SDR Transmission 2**. Der ESP32-S3 steckt am Empfänger.

```
Fernsteuerung ))) RC-Empfänger ─SBUS─▶ ESP32-S3 ─USB-C─▶ SDR 2 RX ))) SDR 2 TX ─USB-C─▶ Osmo 4P
                                                          └─HDMI─▶ Monitor
```

**Stand:** Sticks und Schalter der Fernsteuerung laufen stabil über die SDR-2-Strecke (Firmware 2.2.1).
Firmware 2.3.0 bringt Zoom 1x/3x und Tracking auf Schaltern, an der SDR 2 geprüft.
Beim Wechsel fährt die Kamera sichtbar über die Zwischenwerte (z. B. 2x), ein Sprungbefehl ist nicht bekannt.
Firmware 2.4.0 startet und stoppt die Aufnahme über CH9, am Mac geprüft, an der Kamera noch nicht.
Firmware 2.6.0 bringt die englische Webseite im neuen Design, µs-Anzeige, Kalibrierung je Kanal, Toggle für Taster und Cine/Normal/Sport. Am Mac geprüft, an der Kamera noch nicht.
Firmware 2.9.0 gleicht das langsamere Schwenken bei 3x aus (einstellbar). Sticks laufen an der Kamera, der Ausgleich selbst ist dort noch nicht bestätigt.
Firmware 2.10.0 macht Sport schneller (Winkelbefehle, Höchsttempo einstellbar). An der Kamera folgt Schwenken bis 360°/s.
Firmware 2.11.0 bremst Sport vor den Endpunkten ab (einmal messen) und fährt sanft an. Am Mac geprüft, an der Kamera noch nicht.
Firmware 2.14.0 behebt die fehlende IP-Adresse im Einrichtungs-WLAN und zeigt Name und Logo. Am Mac geprüft, mit dem Handy noch nicht.
Firmware 2.15.1 zeigt den gemeldeten Gimbal-Modus an.
Firmware 2.17.0 nimmt Gimbal Lock heraus: Die Pocket sperrt ihn, solange die SDR 2 angesteckt ist. CH7 schaltet jetzt Follow / Tilt-Lock / FPV.

## Ordner

| Pfad | Inhalt |
| --- | --- |
| `src/` | Firmware: gibt sich am RX als Android-Handy aus, setzt SBUS in Gimbal-Befehle um |
| `web/` | Weboberfläche, wird beim Bauen in die Firmware gepackt |
| `lib/Duml`, `lib/Sbus` | DJI-Protokoll und SBUS-Empfang, aus dem WLAN-Projekt übernommen |
| `tools/` | Werkzeuge für den Mac: USB-Aufzeichnung, Selbsttests |
| `captures/` | Mitschnitte von `usb_watch.py` (werden nicht in Git aufgenommen) |

## In VS Code

- **Board wählen:** unten in der Statusleiste `env:s3mini` oder `env:n16r8`
- **Bauen / Flashen / Monitor:** ✓ / → / Stecker-Symbol in der Statusleiste
- **Werkzeuge:** Menü *Terminal → Aufgabe ausführen*

## Flashen des S3 Mini

Das Board hat nur das USB des Chips selbst, und das belegt die Firmware.
Den S3 **direkt an den Mac** stecken: Am CalDigit-Dock fiel das USB mehrfach aus.

- **Am einfachsten:** `tools/flash_s3.sh` (oder `tools/flash_s3.sh n16r8`). Läuft die Firmware
  schon, geht das ohne Tasten.
- **Direkt per USB:** BOOT halten, an den Mac stecken, BOOT loslassen, dann flashen.
  Danach RESET drücken.
- **Über das ELEGOO als USB-Seriell-Wandler:** BOOT halten, RESET kurz drücken, BOOT loslassen,
  dann flashen. Danach RESET drücken.

| ELEGOO | S3 Mini |
| --- | --- |
| TX0 | TX |
| RX0 | RX |
| GND | GND |

Am ELEGOO zusätzlich **EN mit GND** verbinden. **5 V und 3,3 V nicht verbinden.**

## Verdrahtung des RC-Empfängers

```
RC-Empfänger                 ESP32-S3
SBUS  (Signal) ──[1 kΩ]────▶ GPIO 13
+5V   (Plus)   ◀──────────── 5V
GND   (Minus)  ───────────── GND
```

Alles stromlos anschließen. Gibt der Empfänger SBUS mit 5 V statt 3,3 V aus, davor einen
Spannungsteiler setzen: SBUS ─ 10 kΩ ─ GPIO 13 ─ 20 kΩ ─ GND. Ein Inverter ist nicht nötig.

## Benutzen

1. Kette aufbauen: Pocket → TX, RX mit Bild. S3 an den unteren USB-C-Port des RX.
2. Einstellen: am S3 im Betrieb kurz BOOT drücken, ins WLAN `Osmo-RC-Setup` (Passwort `osmo1234`),
   <http://192.168.4.1/> öffnen. Nochmals BOOT drücken schaltet das WLAN wieder aus.
3. Nach dem Einschalten beide Sticks einmal in die Mitte, vorher bewegt sich nichts.
4. Protokoll (Knopf „Copy all text“), Rohdaten und kleine Testbewegungen: <http://192.168.4.1/diag>

## Tests am Mac (S3 direkt angesteckt)

| Befehl | Prüft |
| --- | --- |
| `.venv/bin/python tools/sbus_test.py` | Sticks, Sperre, Failsafe Zoom mit simuliertem SBUS (Fernsteuerung aus) |
| `.venv/bin/python tools/switch_test.py` | Zoom 1x/3x, Tracking und Aufnahme auf Schaltern |
| `.venv/bin/python tools/usb_stress.py 900` | 15 min Dauerlast auf dem USB, bei einem Hänger mit Protokoll |
| `.venv/bin/python tools/read_log.py` | zeigt das Protokoll |
| `python3 tools/parse_raw.py <Mitschnitt>` | zerlegt Rohdaten vom RX |

## Herkunft

`src/dcd_esp32sx.c` ist der USB-Treiber aus TinyUSB 0.16.0 (MIT-Lizenz), weil die Fassung im
Arduino-Paket hängen bleibt. `lib/Duml` ist eine Portierung aus OpenPocketCine / OpenCine (Apache License 2.0).
Kein Projekt von DJI, Nutzung auf eigenes Risiko.
