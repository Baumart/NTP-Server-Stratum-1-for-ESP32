// =============================================================================
// ntp_server_esp32.ino
// ESP32 GPS+PPS Stratum-1 NTP Server (Ethernet W5500, u-blox M9N)
//
// Module layout (header-only, one translation unit, included in dependency order):
//   config.h       pins, network, tuning constants
//   types.h        shared structs and enums
//   globals.h      shared state, hardware objects, statistics counters
//   pps.h          PPS ISR, edge qualification, oscillator rate learning
//   timebase.h     interpolation, GPS/PPS anchoring, holdover
//   ubx.h          UBX parser, decoders, receiver configuration (VALSET + ACK)
//   leap.h         leap indicator state (RFC 5905 §7.3)
//   status.h       one consistent server status (stratum, LI, dispersion, …)
//   gps_task.h     gpsTask        — Core 1, highest priority
//   http_status.h  /api/status JSON and /metrics Prometheus endpoint
//   ntp_server.h   ntpTask        — Core 0, NTP replies + W5500 INTn + fallback + HTTP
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

#include "config.h"
#include "types.h"
#include "globals.h"
#include "pps.h"
#include "timebase.h"
#include "ubx.h"
#include "leap.h"
#include "status.h"
#include "gps_task.h"
#include "http_status.h"
#include "ntp_server.h"
#include "display.h"

static void setupEthernet() {
  pinMode(PIN_ETH_CS, OUTPUT);
  digitalWrite(PIN_ETH_CS, HIGH);
  SPI.begin(PIN_ETH_SCK, PIN_ETH_MISO, PIN_ETH_MOSI, PIN_ETH_CS);
  SPI.setFrequency(ETH_SPI_FREQ);
  Ethernet.init(PIN_ETH_CS);
  Ethernet.begin(ETH_MAC, ETH_IP, ETH_DNS, ETH_GATEWAY, ETH_SUBNET);
  delay(1000);
  const IPAddress ip = Ethernet.localIP();
  snprintf(ethIpStr, sizeof(ethIpStr), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
  if (DEBUG_MODE) Serial.printf("[ETH] IP: %s\n", ethIpStr);
}

static void setupGps() {
  gpsSerial.begin(GPS_BAUD, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
  delay(300);
  while (gpsSerial.available()) gpsSerial.read();  // flush startup noise

  pinMode(PIN_PPS, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_PPS), handlePpsInterrupt, RISING);
  if (DEBUG_MODE) Serial.printf("[GPS] M9N @ %d baud, PPS GPIO %d\n", GPS_BAUD, PIN_PPS);
  // Receiver configuration runs in gpsTask() after the startup delay
}

void setup() {
  Serial.begin(115200);
  delay(300);
  if (DEBUG_MODE) Serial.println("[BOOT] ESP32 ETH GPS NTP Server (M9N)");

  timingMutex = xSemaphoreCreateMutex();
  gpsMutex    = xSemaphoreCreateMutex();
  if (!timingMutex || !gpsMutex) {
    Serial.println("[BOOT] FATAL: mutex creation failed");
    while (true) {}
  }

  WiFi.mode(WIFI_OFF);
  btStop();

  setupOled();
  setupGps();
  setupEthernet();

  xTaskCreatePinnedToCore(gpsTask,     "gpsTask",     6144, NULL, configMAX_PRIORITIES - 1, NULL, 1);
  xTaskCreatePinnedToCore(ntpTask,     "ntpTask",     8192, NULL, configMAX_PRIORITIES - 2, NULL, 0);
  xTaskCreatePinnedToCore(displayTask, "displayTask", 8192, NULL, 1,                        NULL, 0);

  if (DEBUG_MODE) Serial.println("[BOOT] Tasks started — waiting for M9N init");
}

void loop() {
  vTaskDelete(NULL);
}
