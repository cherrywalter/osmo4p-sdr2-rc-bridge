#pragma once
// Feste Hardware-Konstanten. Alles, was ein Nutzer einstellt (Kanaele,
// Schalter, Stick-Gefuehl), wird in der Weboberflaeche gemacht.

// ---------------------------------------------------------------- SBUS-Eingang
#ifndef SBUS_RX_PIN
#define SBUS_RX_PIN 13  // GPIO, an dem das SBUS-Signal des Empfaengers haengt
#endif
#define SBUS_UART_NUM 1      // Hardware-UART fuer SBUS (UART1)
#define SBUS_TIMEOUT_MS 200  // Kein gueltiger Frame so lange -> Gimbal stoppen

// Nominale SBUS-Werte (FrSky/Futaba/ELRS: 172 … 992 … 1811)
#define SBUS_MIN 172
#define SBUS_MID 992
#define SBUS_MAX 1811

// ---------------------------------------------------------------- Status-LED (WS2812)
// Nachbauten des S3 Mini haben sie an GPIO 21 oder 48, das DevKitC-1 an 48 oder 38.
// Es werden beide Pins bedient, dort darf also nichts anderes haengen.
#ifndef LED_PINS
#define LED_PINS 21, 48
#endif
// diymore S3 Mini des Users: die LED nimmt Rot vor Gruen an (angesehen mit 2.12.0).
#ifndef LED_RED_FIRST
#define LED_RED_FIRST 1
#endif

// Optionale eigene LED fuer das WLAN: GPIO -> 330 Ohm -> LED (langes Bein) -> GND.
#ifndef WIFI_LED_PIN
#define WIFI_LED_PIN 12
#endif

// ---------------------------------------------------------------- Weboberflaeche
// BOOT-Taste im Betrieb druecken -> WLAN an.
#define SETUP_BUTTON_PIN 0
#define SETUP_AP_IP 192, 168, 4, 1
