// =============================================================================
// gnss_guard.h — spoofing and position-jump detection (gpsTask)
//
// ALARM_SPOOF  NAV-STATUS flags2.spoofDetState ≥ 2 (u-blox spoofing indication).
//              Clears after SPOOF_CLEAR_S without an indication.
// ALARM_POS    The antenna is stationary. The first POS_LEARN_FIXES 3D fixes after
//              boot are averaged into a reference position (RAM only, never exposed).
//              POS_JUMP_COUNT consecutive fixes more than POS_JUMP_M away → alarm;
//              POS_CLEAR_COUNT consecutive fixes back inside → clear.
// ALARM_TIME   GPS vs. network time, see net_time.h (ntpTask).
//
// While serving GPS time, any alarm makes the server unsynchronized (status.h),
// unless GNSS_ALARM_UNSYNC is 0. A spoofer that is present from boot on is not
// caught by the position check; the network time check still applies.
// =============================================================================
#pragma once
#include <math.h>
#include "globals.h"

static uint32_t spoofLastSeenMs = 0;

static double   posSumLat = 0, posSumLon = 0;
static uint32_t posLearnN = 0;
static double   posRefLat = 0, posRefLon = 0, posRefCosLat = 1;
static bool     posRefReady = false;
static uint8_t  posJumpN = 0, posOkN = 0;
static volatile uint32_t posDeviationM = 0;   // last deviation from the reference (metres)

static void setGpsAlarm(uint8_t bit, bool on, const char* what) {
  const uint8_t prev = gnssAlarmGps;
  const uint8_t next = on ? (prev | bit) : (prev & ~bit);
  if (next == prev) return;
  gnssAlarmGps = next;
  if (DEBUG_MODE) Serial.printf("[GUARD] %s alarm %s\n", what, on ? "SET" : "cleared");
}

// gpsTask, after the NMEA snapshot. gpsSnap is written only by gpsTask, so reading it
// here without gpsMutex is safe.
static void gnssGuardUpdate() {
  const uint32_t now = millis();

  // Spoofing indication from the receiver
  if (SPOOF_DETECT && gpsSnap.spoofDetState >= 2) {
    spoofLastSeenMs = now;
    setGpsAlarm(ALARM_SPOOF, true, "Spoofing");
  } else if ((gnssAlarmGps & ALARM_SPOOF) && now - spoofLastSeenMs > SPOOF_CLEAR_S * 1000UL) {
    setGpsAlarm(ALARM_SPOOF, false, "Spoofing");
  }

  // Position jump at a stationary antenna (isUpdated() is reset by lat()/lng())
  if (!gps.location.isUpdated() || !gps.location.isValid()) return;
  const double lat = gps.location.lat();
  const double lon = gps.location.lng();
  if (!gpsSnap.gpsFixOk || gpsSnap.gpsFix != 3) return;

  if (!posRefReady) {
    posSumLat += lat;
    posSumLon += lon;
    if (++posLearnN >= POS_LEARN_FIXES) {
      posRefLat    = posSumLat / posLearnN;
      posRefLon    = posSumLon / posLearnN;
      posRefCosLat = cos(posRefLat * M_PI / 180.0);
      posRefReady  = true;
      if (DEBUG_MODE) Serial.printf("[GUARD] Reference position learned from %u fixes\n", (unsigned)posLearnN);
    }
    return;
  }

  const double dy = (lat - posRefLat) * 111320.0;
  const double dx = (lon - posRefLon) * 111320.0 * posRefCosLat;
  const double d  = sqrt(dx * dx + dy * dy);
  posDeviationM   = (uint32_t)(d > 4.0e9 ? 4.0e9 : d);

  if (d > POS_JUMP_M) {
    posOkN = 0;
    if (posJumpN < 255) posJumpN++;
    if (posJumpN >= POS_JUMP_COUNT) setGpsAlarm(ALARM_POS, true, "Position jump");
  } else {
    posJumpN = 0;
    if (posOkN < 255) posOkN++;
    if (posOkN >= POS_CLEAR_COUNT) setGpsAlarm(ALARM_POS, false, "Position jump");
  }
}
