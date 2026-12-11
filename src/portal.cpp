#include "portal.h"

#include <DNSServer.h>
#include <Update.h>
#include <WebServer.h>
#include <WiFi.h>

#include "config.h"
#include "settings.h"
#include "usb_link.h"
#include "web_ui.h"

#ifndef FW_VERSION
#define FW_VERSION "dev"
#endif

namespace portal {
namespace {

WebServer server(80);
DNSServer dns;
SbusReceiver* gSbus = nullptr;
Controls* gControls = nullptr;
Gimbal* gGimbal = nullptr;
bool gRunning = false, gRoutes = false;
bool gRestart = false, gStop = false;
uint32_t gActAt = 0;
bool gUpdateOk = false;
String gUpdateError;

const IPAddress kIp(SETUP_AP_IP);

// What happens between the phone and us, for the log. Counted in the Wi-Fi task, logged in loop().
volatile uint32_t gJoined = 0, gLeft = 0, gGotIp = 0;
uint32_t gPages = 0, gLive = 0, gProbes = 0, gSlowestMs = 0;

void onWifiEvent(WiFiEvent_t event) {
  if (event == ARDUINO_EVENT_WIFI_AP_STACONNECTED) gJoined = gJoined + 1;
  if (event == ARDUINO_EVENT_WIFI_AP_STADISCONNECTED) gLeft = gLeft + 1;
  if (event == ARDUINO_EVENT_WIFI_AP_STAIPASSIGNED) gGotIp = gGotIp + 1;
}

void logVisitors() {
  static uint32_t last = 0, at = 0;
  // Pages keep polling, so only a change of these counts; gLive just tells that polling works.
  uint32_t now = gJoined + gLeft + gGotIp + gPages + gProbes + (gLive ? 1 : 0);
  if (now == last || millis() - at < 1000) return;
  last = now;
  at = millis();
  usblink::logf("wifi: joined %lu, got address %lu, left %lu | page %lu, live data %lu, other %lu | slowest %lu ms, free memory %lu",
                (unsigned long)gJoined, (unsigned long)gGotIp, (unsigned long)gLeft, (unsigned long)gPages,
                (unsigned long)gLive, (unsigned long)gProbes, (unsigned long)gSlowestMs, (unsigned long)ESP.getFreeHeap());
}

void sendJson(int code, const String& body) {
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", body);
}

void sendError(int code, const char* msg) {
  sendJson(code, String("{\"error\":\"") + msg + "\"}");
}

void scheduleRestart() {
  gRestart = true;
  gActAt = millis() + 800;  // let the HTTP response leave first
}

void handleIndex() {
  gPages++;
  server.sendHeader("Content-Encoding", "gzip");
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html; charset=utf-8", reinterpret_cast<const char*>(kWebUiGz),
                kWebUiGzLen);
}

// Captive-portal probes (iOS, Android, Windows) -> our page.
void redirectToIndex() {
  gProbes++;
  server.sendHeader("Location", String("http://") + kIp.toString() + "/", true);
  server.send(302, "text/plain", "");
}

void handleLive() {
  gLive++;
  String o = "{\"ch\":[";
  for (int i = 1; i <= 16; i++) {
    if (i > 1) o += ',';
    o += gSbus->channel(i);
  }
  bool fresh = gSbus->frameCount() > 0 && static_cast<int32_t>(millis() - gSbus->lastFrameMs()) < static_cast<int32_t>(SBUS_TIMEOUT_MS);
  o += "],\"ok\":";
  o += (fresh && !gSbus->failsafe()) ? "true" : "false";
  o += ",\"fs\":";
  o += gSbus->failsafe() && fresh ? "true" : "false";
  o += ",\"frames\":";
  o += gSbus->frameCount();
  o += ",\"armed\":";
  o += gControls->armed() ? "true" : "false";
  o += ",\"usb\":";
  o += usblink::connected() ? "true" : "false";
  o += ",\"gimbal\":";
  o += usblink::gimbalSeen() ? "true" : "false";
  o += ",\"yaw\":" + String(usblink::yaw(), 1) + ",\"pitch\":" + String(usblink::pitch(), 1);
  o += ",\"zoom\":" + String(usblink::zoom(), 1);
  o += ",\"track\":" + String(usblink::tracking());
  o += ",\"rec\":" + String(usblink::recording());
  o += ",\"spd\":" + String(gControls->speedMode());
  o += ",\"mode\":" + String(gControls->gimbalMode());
  o += ",\"fast\":" + String(gControls->fast() ? 1 : 0);
  o += ",\"boost\":" + String(gControls->boost(), 2);
  const EndPoints& e = gSettings.ends;
  o += ",\"ends\":" + String(gGimbal->measuringEnds() ? 1 : 0) + ",\"lim\":[" + e.panMin + "," + e.panMax + "," + e.tiltMin + "," + e.tiltMax + "]";
  o += ",\"tog\":[";
  for (int i = 0; i < kMaxSwitches; i++) o += String(i ? "," : "") + (gControls->toggled(i) ? "1" : "0");
  o += ']';
  o += '}';
  sendJson(200, o);
}

void handleInfo() { sendJson(200, "{\"fw\":\"" FW_VERSION "\"}"); }

void storeSettings(const Settings& next) {
  xSemaphoreTake(gSettingsMutex, portMAX_DELAY);
  gSettings = next;
  xSemaphoreGive(gSettingsMutex);
  settingsPublish();
}

void handleGetSettings() { sendJson(200, settingsToJson(gSettings)); }

void handlePostSettings() {
  if (!server.hasArg("plain")) return sendError(400, "empty request");
  Settings next = gSettings;
  if (!settingsFromJson(server.arg("plain"), next)) {
    return sendError(400, "invalid settings (Wi-Fi password at least 8 characters?)");
  }
  storeSettings(next);
  if (!settingsSave()) return sendError(500, "saving failed");
  usblink::logf("portal: settings saved");
  sendJson(200, "{\"ok\":true}");
}

void handleDefaults() {
  Settings next;
  settingsDefaults(next);
  next.apSsid = gSettings.apSsid;  // so the phone stays connected
  next.apPass = gSettings.apPass;
  next.ends = gSettings.ends;  // a property of the gimbal, not a preference
  storeSettings(next);
  if (!settingsSave()) return sendError(500, "saving failed");
  sendJson(200, "{\"ok\":true}");
}

// Diagnostics: log, frame counters, capture and small test movements.
void handleDiag() {
  server.send(200, "text/html; charset=utf-8",
              "<!doctype html><html lang=en><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'>"
              "<title>Osmo4P-SDR2 RC Bridge: Diagnostics</title><style>body{margin:0 auto;max-width:920px;padding:16px 14px;background:#fff;color:#111;"
              "font:15px/1.45 Verdana,Geneva,sans-serif}h1{font-size:20px;margin:0 0 12px}h2{font-size:16px;margin:0 0 4px}"
              "section{background:#f1f1f1;border-radius:8px;padding:16px;margin:0 0 14px}p{margin:0 0 12px;font-size:13px}"
              "nav{display:flex;flex-wrap:wrap;gap:11px 10px}a{display:block;padding:11px 16px;border-radius:6px;background:#fff;"
              "color:#111;text-decoration:none;font-size:14px;box-shadow:0 3px 0 #b5b5b5}a:active{transform:translateY(3px);box-shadow:none}"
              "a.r{background:#d4001a;color:#fff;box-shadow:0 3px 0 #8e0012}"
              "pre{font:12px/1.5 'Courier New',monospace;border:5px solid #111;border-radius:8px;padding:12px;overflow:auto;margin:0}"
              "</style><h1>Diagnostics</h1><section><nav><a href=/>Back to settings</a><a href=/diag>Reload</a>"
              "<a href=/raw>Save raw data</a><a href=/query>Query gimbal (read only)</a></nav></section>"
              "<section><h2>Small test movements</h2><p>Half a second at low speed.</p><nav>"
              "<a href='/move?d=1'>Nudge left</a><a href='/move?d=0'>Nudge right</a>"
              "<a href='/move?d=2'>Nudge up</a><a href='/move?d=3'>Nudge down</a></nav></section>"
              "<section><h2>Fast movement tests</h2><p>Center the gimbal first, keep it free and let go of the sticks. Tap one test, wait 10 seconds, "
              "then tap the next. Further taps are ignored while a test is being measured.</p><nav>"
              "<a href='/move?d=4'>1: Pan 5&deg; right</a><a href='/move?d=6'>2: Pan 30&deg; right</a>"
              "<a href='/move?d=7'>3: Pan 30&deg; left</a><a href='/move?d=8'>4: Tilt 5&deg; (A)</a>"
              "<a href='/move?d=9'>5: Tilt 5&deg; (B)</a><a class=r href='/move?d=10'>6: Fast pan right, 1 s</a>"
              "<a class=r href='/move?d=11'>7: Fast pan left, 1 s</a>"
              "</nav></section><section><h2>Max speed test</h2><p>Runs by itself for up to 90 seconds: centers the gimbal, then swings 45&deg; to each side, "
              "faster every time (60 to 360&deg;/s), until the camera no longer follows. Keep the gimbal free, the camera upright on a firm hold and the sticks "
              "released. Moving a stick stops the test. The result is in the text below.</p><nav>"
              "<a class=r href='/move?d=12' data-m='Max speed test is running. Wait for &quot;max speed test finished&quot; in the text.'>Start max speed test</a>"
              "</nav></section><section><h2>Diagnostic text</h2><p id=st role=status>Updates by itself every 3 seconds.</p>"
              "<nav><a class=r href=/api/diag id=cp role=button>Copy all text</a></nav></section><pre id=t>" +
                  usblink::diagText() +
                  // Plain http: navigator.clipboard is blocked there, so copy through a text field.
                  "</pre><script>const $=i=>document.getElementById(i),say=m=>$('st').textContent=m;"
                  "async function load(){try{const r=await fetch('/api/diag');if(r.ok&&!getSelection().toString())"
                  "$('t').textContent=await r.text()}catch(e){say('No connection to the controller.')}}"
                  "(async function f(){await new Promise(r=>setTimeout(r,3000));await load();f()})();"
                  "$('cp').onclick=e=>{e.preventDefault();const x=document.createElement('textarea');x.value=$('t').textContent;"
                  "x.readOnly=true;x.style.cssText='position:fixed;top:0;left:0;opacity:0;font-size:16px';document.body.append(x);"
                  "x.focus({preventScroll:true});x.select();x.setSelectionRange(0,x.value.length);let ok=false;"
                  "try{ok=document.execCommand('copy')}catch(e){}x.remove();"
                  "say(ok?'Copied. You can paste it now.':'Copying is blocked here. Open 192.168.4.1/diag in Safari or Chrome.')};"
                  "document.querySelectorAll('a[href^=\"/move\"]').forEach(a=>a.onclick=async e=>{e.preventDefault();"
                  "try{await fetch(a.getAttribute('href')+'&js=1');say(a.dataset.m||'Sent: '+a.textContent+'. Wait 10 seconds.');setTimeout(load,500)}"
                  "catch(e){say('No connection to the controller.')}})</script>");
}

void backToDiag() {
  server.sendHeader("Location", "/diag");
  server.send(303);
}

void handleRaw() {
  size_t len;
  const uint8_t* data = usblink::capture(&len);
  server.sendHeader("Content-Disposition", "attachment; filename=sdr2-raw.bin");
  server.send_P(200, "application/octet-stream", reinterpret_cast<const char*>(data), len);
}

void handleExit() {
  sendJson(200, "{\"ok\":true}");
  gStop = true;
  gActAt = millis() + 800;
}

void handleUpdateUpload() {
  HTTPUpload& up = server.upload();
  switch (up.status) {
    case UPLOAD_FILE_START:
      Serial.printf("[portal] firmware update: %s\n", up.filename.c_str());
      gUpdateOk = false;
      gUpdateError = "";
      if (!Update.begin(UPDATE_SIZE_UNKNOWN)) gUpdateError = Update.errorString();
      break;
    case UPLOAD_FILE_WRITE:
      if (gUpdateError.isEmpty() && Update.write(up.buf, up.currentSize) != up.currentSize) {
        gUpdateError = Update.errorString();
      }
      break;
    case UPLOAD_FILE_END:
      if (gUpdateError.isEmpty()) {
        gUpdateOk = Update.end(true);
        if (!gUpdateOk) gUpdateError = Update.errorString();
      }
      break;
    case UPLOAD_FILE_ABORTED:
      Update.abort();
      gUpdateError = "aborted";
      break;
  }
}

void handleUpdateDone() {
  if (gUpdateOk) {
    server.send(200, "text/plain", "ok");
    scheduleRestart();
  } else {
    server.send(500, "text/plain", gUpdateError.isEmpty() ? "unknown error" : gUpdateError);
  }
}

}  // namespace

void routes() {
  server.on("/", HTTP_GET, handleIndex);
  server.on("/api/live", HTTP_GET, handleLive);
  server.on("/api/info", HTTP_GET, handleInfo);
  server.on("/api/settings", HTTP_GET, handleGetSettings);
  server.on("/api/settings", HTTP_POST, handlePostSettings);
  server.on("/api/defaults", HTTP_POST, handleDefaults);
  server.on("/api/exit", HTTP_POST, handleExit);
  server.on("/api/update", HTTP_POST, handleUpdateDone, handleUpdateUpload);
  server.on("/diag", HTTP_GET, handleDiag);
  server.on("/api/diag", HTTP_GET, [] {
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "text/plain; charset=utf-8", usblink::diagText());
  });
  server.on("/raw", HTTP_GET, handleRaw);
  server.on("/query", HTTP_GET, [] {
    usblink::requestQuery();
    backToDiag();
  });
  server.on("/move", HTTP_GET, [] {
    String d = server.arg("d");
    int dir = d.toInt();
    if (String(dir) == d && dir >= 0 && dir <= 13) usblink::requestPulse(dir);
    if (server.hasArg("js")) server.send(204);
    else backToDiag();
  });
  server.onNotFound(redirectToIndex);  // also catches the captive-portal probes
}

static bool dhcpRunning() {
  esp_netif_t* ap = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
  esp_netif_dhcp_status_t st = ESP_NETIF_DHCP_INIT;
  return ap && esp_netif_dhcps_get_status(ap, &st) == ESP_OK && st == ESP_NETIF_DHCP_STARTED;
}

void begin(SbusReceiver& sbus, Controls& controls, Gimbal& gimbal) {
  if (gRunning) return;
  gSbus = &sbus;
  gGimbal = &gimbal;
  gControls = &controls;
  static bool events = false;
  if (!events) WiFi.onEvent(onWifiEvent);
  events = true;
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  const char* pass = gSettings.apPass.length() >= 8 ? gSettings.apPass.c_str() : nullptr;
  bool ok = WiFi.softAP(gSettings.apSsid.c_str(), pass);
  // Plenty for a phone next to the bridge. At full power joining failed now and then.
  WiFi.setTxPower(WIFI_POWER_11dBm);
  // Set the address only once the access point is up, and check that the DHCP
  // server really runs: without it phones join but never get an address.
  delay(100);
  WiFi.softAPConfig(kIp, kIp, IPAddress(255, 255, 255, 0));
  bool dhcp = dhcpRunning();
  for (int i = 0; i < 3 && !dhcp; i++) {
    esp_netif_t* ap = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
    if (ap) {
      esp_netif_dhcps_stop(ap);
      esp_netif_dhcps_start(ap);
    }
    delay(50);
    dhcp = dhcpRunning();
  }
  dns.setErrorReplyCode(DNSReplyCode::NoError);
  dns.start(53, "*", kIp);
  if (!gRoutes) routes();
  gRoutes = true;
  server.begin();
  gRunning = true;
  usblink::logf("wifi: \"%s\" %s, dhcp %s, address %s, free memory %lu", gSettings.apSsid.c_str(), ok ? "on" : "FAILED",
                dhcp ? "on" : "FAILED", WiFi.softAPIP().toString().c_str(), (unsigned long)ESP.getFreeHeap());
}

void stop() {
  if (!gRunning || gRestart) return;  // a restart is due anyway
  gStop = true;
  gActAt = millis();
}

void loop() {
  if (!gRunning) return;
  dns.processNextRequest();
  uint32_t start = millis();
  server.handleClient();
  gSlowestMs = max(gSlowestMs, (uint32_t)(millis() - start));
  logVisitors();
  if ((!gRestart && !gStop) || static_cast<int32_t>(millis() - gActAt) < 0) return;
  if (gRestart) ESP.restart();
  gStop = false;
  server.stop();
  dns.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  gRunning = false;
  usblink::logf("wifi: off");
}

bool running() { return gRunning; }

}  // namespace portal
