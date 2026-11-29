// =============================================================================
// ntp_server_esp32.ino
// ESP32 GPS+PPS Stratum-1 NTP Server (Ethernet W5500, u-blox M9N)
//
// Module layout (header-only, one translation unit, included in dependency order):
//   config.h       pins, network, tuning constants
//   types.h        shared structs and enums
//   globals.h      shared state, hardware objects, statistics counters
//   pps.h          PPS edge ring, edge qualification, oscillator rate learning
//   capture.h      MCPWM hardware capture for PPS and W5500 INTn (GPIO ISR fallback)
//   timebase.h     interpolation, GPS/PPS anchoring, holdover
//   ubx.h          UBX parser, decoders, receiver configuration (VALSET + ACK)
//   leap.h         leap indicator state (RFC 5905 §7.3)
//   gnss_guard.h   spoofing indication and position-jump alarms
//   status.h       one consistent server status (stratum, LI, dispersion, …)
//   gps_task.h     gpsTask        — Core 1, highest priority
//   ratelimit.h    per-client and global rate limit, KoD RATE (RFC 8633)
//   ntp_auth.h     AES-128-CMAC symmetric keys (RFC 8573), keys in secrets.h
//   net_time.h     non-blocking SNTP client: fallback + GPS plausibility check
//   http_status.h  /api/status JSON and /metrics Prometheus endpoint (allowlist)
//   ntp_server.h   ntpTask        — Core 0, NTP replies + W5500 INTn + network time + HTTP
//   display.h      displayTask    — Core 0, OLED
//
// UBX messages used (all @ 1 Hz on UART1):
//   NAV-TIMEGPS (0x01/0x20) — GPS-UTC leap seconds, leapSValid
//   NAV-CLOCK   (0x01/0x22) — clock bias, drift, tAcc → dynamic root dispersion
//   NAV-STATUS  (0x01/0x03) — fix type (noFix/2D/3D/timeOnly), gpsFixOk
//   NAV-TIMELS  (0x01/0x26) — leap second advance notice
//   MON-RF      (0x0A/0x38) — jamming state, antenna status
//
// Mutex ordering (never inverted):
//   syncWithGps:     timingMutex (held) → gpsMutex (inner, brief)
//   updateLeapState: gpsMutex (release) → timingMutex (sequential, not nested)
//
// W5500 ownership: after setup() only ntpTask touches the W5500 (SPI is not shared).
// =============================================================================

#include <Arduino.h>
#include <SPI.h>
#include <WiFi.h>
#include <esp_mac.h>
#include <esp_task_wdt.h>

#include "config.h"
#include "types.h"
#include "globals.h"
#include "pps.h"
#include "capture.h"
#include "timebase.h"
#include "ubx.h"
#include "leap.h"
#include "gnss_guard.h"
#include "status.h"
#include "gps_task.h"
#include "ratelimit.h"
#include "ntp_auth.h"
#include "net_time.h"
#include "http_status.h"
#include "ntp_server.h"
#include "display.h"

static void setupEthernet() {
  pinMode(PIN_ETH_CS, OUTPUT);
  digitalWrite(PIN_ETH_CS, HIGH);
  SPI.begin(PIN_ETH_SCK, PIN_ETH_MISO, PIN_ETH_MOSI, PIN_ETH_CS);
  SPI.setFrequency(ETH_SPI_FREQ);
  if (ETH_MAC_FROM_EFUSE) esp_read_mac(ETH_MAC, ESP_MAC_ETH);   // unique, Espressif OUI
  snprintf(ethMacStr, sizeof(ethMacStr), "%02X:%02X:%02X:%02X:%02X:%02X",
           ETH_MAC[0], ETH_MAC[1], ETH_MAC[2], ETH_MAC[3], ETH_MAC[4], ETH_MAC[5]);
  Ethernet.init(PIN_ETH_CS);
  Ethernet.begin(ETH_MAC, ETH_IP, ETH_DNS, ETH_GATEWAY, ETH_SUBNET);
  delay(1000);
  const IPAddress ip = Ethernet.localIP();
  snprintf(ethIpStr, sizeof(ethIpStr), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
  if (DEBUG_MODE) Serial.printf("[ETH] IP: %s  MAC: %s\n", ethIpStr, ethMacStr);
}

static void setupGps() {
  gpsSerial.setRxBufferSize(GPS_RX_BUFFER);   // must precede begin()
  gpsSerial.begin(GPS_BAUD, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
  delay(300);
  while (gpsSerial.available()) gpsSerial.read();  // flush startup noise

  if (!capPpsActive) {   // MCPWM capture already listens on the pin
    pinMode(PIN_PPS, INPUT);
    attachInterrupt(digitalPinToInterrupt(PIN_PPS), handlePpsInterrupt, RISING);
  }
  if (DEBUG_MODE) Serial.printf("[GPS] M9N @ %d baud, PPS GPIO %d (%s)\n", GPS_BAUD, PIN_PPS,
                                capPpsActive ? "MCPWM capture" : "GPIO ISR");
  // Receiver configuration runs in gpsTask() after the startup delay
}

void setup() {
  Serial.begin(115200);
  delay(300);
  if (DEBUG_MODE) Serial.println("[BOOT] ESP32 ETH GPS NTP Server (M9N), build " FW_BUILD);

  timingMutex = xSemaphoreCreateMutex();
  gpsMutex    = xSemaphoreCreateMutex();
  if (!timingMutex || !gpsMutex) {
    Serial.println("[BOOT] FATAL: mutex creation failed");
    while (true) {}
  }

  WiFi.mode(WIFI_OFF);
  btStop();

  setupOled();
  edgeCaptureBegin();
  setupGps();
  setupEthernet();

  // Task watchdog: each task subscribes itself once its startup is done
  const esp_task_wdt_config_t wdt = { TASK_WDT_TIMEOUT_MS, (1u << 0), true };   // CPU0 idle, as in sdkconfig
  esp_task_wdt_reconfigure(&wdt);

  xTaskCreatePinnedToCore(gpsTask,     "gpsTask",     6144, NULL, configMAX_PRIORITIES - 1, NULL, 1);
  xTaskCreatePinnedToCore(ntpTask,     "ntpTask",     8192, NULL, configMAX_PRIORITIES - 2, NULL, 0);
  xTaskCreatePinnedToCore(displayTask, "displayTask", 8192, NULL, 1,                        NULL, 0);

  if (DEBUG_MODE) Serial.println("[BOOT] Tasks started — waiting for M9N init");
}

void loop() {
  vTaskDelete(NULL);
}
