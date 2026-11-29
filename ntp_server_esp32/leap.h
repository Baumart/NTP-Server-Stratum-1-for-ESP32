// =============================================================================
// leap.h — leap indicator state (RFC 5905 §7.3)
//
// LI=0 : synchronized, no leap event known
// LI=1 : +1 s leap second within the next 24 h (NAV-TIMELS lsChange=+1)
// LI=2 : −1 s leap second within the next 24 h (NAV-TIMELS lsChange=−1)
// LI=3 : unsynchronized (startup, no leapSValid, or critical jamming)
//
// Future-event data arrives gradually as satellite subframes are decoded
// (minutes after the first fix); until then lsChange=0.
// =============================================================================
#pragma once
#include "globals.h"

static void updateLeapState() {
  // Step 1: snapshot GPS fields under gpsMutex (release before taking timingMutex)
  int8_t  leapS         = 0;
  bool    leapSValid    = false;
  bool    gpsValid      = false;
  uint8_t jammingState  = 0;
  int8_t  lsChange      = 0;
  bool    lsChangeValid = false;
  int32_t timeToLsEvent = 0;

  if (xSemaphoreTake(gpsMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
    gpsValid      = gpsSnap.valid;
    leapS         = gpsSnap.leapS;
    leapSValid    = gpsSnap.leapSValid;
    jammingState  = gpsSnap.jammingState;
    lsChange      = gpsSnap.lsChange;
    lsChangeValid = gpsSnap.lsChangeValid;
    timeToLsEvent = gpsSnap.timeToLsEvent;
    xSemaphoreGive(gpsMutex);
  } else {
    return;
  }

  // Step 2: update leapState under timingMutex (sequential, never nested)
  if (xSemaphoreTake(timingMutex, pdMS_TO_TICKS(2)) != pdTRUE) return;

  if ((jammingState == 3 && timingState.quality >= 2) || timingState.quality == 0) {
    leapState.leapIndicator = 3;
    leapState.valid         = false;
  } else if (gpsValid && leapSValid) {
    if (lsChangeValid && lsChange != 0 && timeToLsEvent > 0 && timeToLsEvent <= 86400) {
      leapState.leapIndicator = (lsChange > 0) ? 1 : 2;
      leapState.valid         = true;
      leapState.leapSeconds   = leapS + lsChange;  // value after the event
    } else {
      leapState.leapIndicator = 0;
      leapState.valid         = true;
      leapState.leapSeconds   = leapS;
    }
  } else if (timingState.holdover && leapState.valid) {
    // Holdover without NMEA: keep the last known leap state
  } else if (timingState.quality == 1) {
    // Network fallback: pass the upstream server's leap indicator on
    leapState.leapIndicator = timingState.netLi;
    leapState.valid         = (timingState.netLi != 3);
  } else {
    // GPS fix present but subframe not yet decoded (no leapSValid)
    leapState.leapIndicator = 3;
    leapState.valid         = false;
  }

  xSemaphoreGive(timingMutex);
}
