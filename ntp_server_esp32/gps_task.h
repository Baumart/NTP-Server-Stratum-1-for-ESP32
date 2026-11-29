// =============================================================================
// gps_task.h — Core 1, highest priority: UART parsing, PPS qualification, sync
// =============================================================================
#pragma once
#include "globals.h"
#include "pps.h"
#include "timebase.h"
#include "ubx.h"
#include "leap.h"

void gpsTask(void* param) {
  if (DEBUG_MODE) Serial.println("[gpsTask] Started");

  // M9N needs a few seconds after UART power-on before it accepts configuration
  vTaskDelay(pdMS_TO_TICKS(UBX_CFG_START_DELAY_MS));
  configureReceiver();

  const uint32_t taskStartMillis   = millis();
  bool           watchdogTriggered = false;

  for (;;) {
    // Dual-feed: every byte → TinyGPSPlus (NMEA) + UBX state machine
    while (gpsSerial.available()) {
      const uint8_t b = (uint8_t)gpsSerial.read();
      gps.encode((char)b);
      if (feedUbx(b)) handleUbxFrame();
    }

    const uint64_t drainedUs = esp_timer_get_time();   // before ppsProcess(): see nmeaEpochSeenUs

    // NMEA snapshot under gpsMutex
    if (xSemaphoreTake(gpsMutex, pdMS_TO_TICKS(1)) == pdTRUE) {
      if (isGpsTimeValid()) {
        const uint32_t epoch = gpsToEpoch();
        if (epoch != gpsSnap.unixSec) nmeaEpochSeenUs = drainedUs;
        gpsSnap.valid      = true;
        gpsSnap.unixSec    = epoch;
        gpsSnap.hour       = gps.time.hour();
        gpsSnap.minute     = gps.time.minute();
        gpsSnap.second     = gps.time.second();
        gpsSnap.satellites = gps.satellites.isValid() ? gps.satellites.value() : 0;
        gpsSnap.hdop       = gps.hdop.isValid()       ? gps.hdop.hdop()        : 0.0f;
        gpsSnap.updateCount++;
      } else {
        gpsSnap.valid = false;
      }
      xSemaphoreGive(gpsMutex);
    }

    updateLeapState();
    ppsProcess();

    if (xSemaphoreTake(timingMutex, pdMS_TO_TICKS(1)) == pdTRUE) {
      syncWithGps();
      accountSyncSeconds();
      xSemaphoreGive(timingMutex);
    }

    // UBX watchdog: no UBX frame within 30 s after configuration → restart to
    // re-initialize the M9N UART (kept as a last resort behind the ACK checks)
    if (!watchdogTriggered && millis() - taskStartMillis > 30000) {
      watchdogTriggered = true;
      if (!ubxMsgReceived) {
        Serial.println("[GPS] FATAL: No UBX messages in 30s — restarting ESP32...");
        Serial.flush();
        vTaskDelay(pdMS_TO_TICKS(500));
        esp_restart();
      } else if (DEBUG_MODE) {
        Serial.println("[GPS] Watchdog OK: UBX messages detected, monitoring disabled.");
      }
    }

    vTaskDelay(pdMS_TO_TICKS(100));
  }
}
