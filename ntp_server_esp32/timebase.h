// =============================================================================
// timebase.h — time interpolation, GPS/PPS anchoring and holdover
//
// Time = anchor second + rate-corrected esp_timer time elapsed since the anchor.
//
// Anchor sources (syncWithGps, under timingMutex):
//   quality 3  PPS locked + valid NMEA: anchor = accepted PPS edge, once per NMEA epoch
//   holdover   PPS lost after quality 3: keep the last anchor, coast on the learned rate
//              for HOLDOVER_MAX_S; root dispersion grows by HOLDOVER_DISP_PPM
//   quality 2  NMEA only: anchor = decode time, once per NMEA epoch (≈100 ms+ late)
//   quality 1  network time fallback (ntpTask, net_time.h)
//   quality 0  nothing usable → stratum 16
// =============================================================================
#pragma once
#include "globals.h"
#include "pps.h"

// --- GPS helpers ---------------------------------------------------------------

static bool isGpsTimeValid() {
  return gps.date.isValid() && gps.time.isValid()
      && gps.date.year()   >= 2024
      && gps.date.month()  >= 1  && gps.date.month()  <= 12
      && gps.date.day()    >= 1  && gps.date.day()    <= 31
      && gps.time.hour()   <= 23
      && gps.time.minute() <= 59
      && gps.time.second() <= 60;
}

static uint32_t gpsToEpoch() {
  int Y = gps.date.year();
  int M = gps.date.month();
  int d = gps.date.day();
  if (M < 3) { Y--; M += 12; }
  uint32_t era  = (uint32_t)Y / 400;
  uint32_t yoe  = (uint32_t)Y - era * 400;
  uint32_t doy  = (153 * (M - 3) + 2) / 5 + d - 1;
  uint32_t doe  = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  uint32_t days = era * 146097 + doe - 719468;
  uint32_t epoch = days * 86400UL
                 + gps.time.hour()   * 3600UL
                 + gps.time.minute() * 60UL
                 + gps.time.second();
  return (epoch > GPS_MIN_VALID) ? epoch : 0;
}

// --- Interpolation -------------------------------------------------------------

// esp_timer µs → true µs: true = raw / (1 + err) ≈ raw − raw·err
static int64_t applyRate(int64_t elapsedUs, int32_t errPpb, bool valid) {
  if (!valid) return elapsedUs;
  return elapsedUs - (elapsedUs * (int64_t)errPpb) / 1000000000LL;
}

// Time at any esp_timer instant (also before the anchor, e.g. an INTn stamp)
static PreciseTime timeAt(const TimingState& s, uint64_t atUs) {
  const int64_t e = applyRate((int64_t)(atUs - s.microsAtPps), s.rateErrPpb, s.rateValid);
  int64_t sec = e / 1000000LL;
  int64_t us  = e % 1000000LL;
  if (us < 0) { us += 1000000LL; sec--; }
  PreciseTime pt;
  pt.seconds      = (uint64_t)((int64_t)s.unixSec + sec);
  pt.microseconds = (uint32_t)us;
  return pt;
}

static PreciseTime lastKnownGoodPt = { 0, 0 };
static uint64_t    lastKnownGoodUs = 0;      // esp_timer at lastKnownGoodPt
static portMUX_TYPE lkgMux = portMUX_INITIALIZER_UNLOCKED;

static PreciseTime getPreciseTimeSafe() {
  if (xSemaphoreTake(timingMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
    const uint64_t now = esp_timer_get_time();
    PreciseTime pt = timeAt(timingState, now);
    xSemaphoreGive(timingMutex);
    portENTER_CRITICAL(&lkgMux);
    lastKnownGoodPt = pt;
    lastKnownGoodUs = now;
    portEXIT_CRITICAL(&lkgMux);
    return pt;
  }
  // Mutex timeout: advance the last good value by the elapsed time instead of returning it stale
  ptFallbackCount++;
  portENTER_CRITICAL(&lkgMux);
  PreciseTime pt = lastKnownGoodPt;
  uint64_t    at = lastKnownGoodUs;
  portEXIT_CRITICAL(&lkgMux);
  if (at == 0) return pt;
  uint64_t add = esp_timer_get_time() - at;
  uint64_t us  = pt.microseconds + add % 1000000ULL;
  pt.seconds      += add / 1000000ULL + us / 1000000ULL;
  pt.microseconds  = (uint32_t)(us % 1000000ULL);
  return pt;
}

// Time at an earlier esp_timer instant (INTn arrival), same anchor as getPreciseTimeSafe()
static PreciseTime getPreciseTimeAtSafe(uint64_t atUs) {
  if (xSemaphoreTake(timingMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
    TimingState s = timingState;
    xSemaphoreGive(timingMutex);
    return timeAt(s, atUs);
  }
  return getPreciseTimeSafe();
}

// --- Synchronization -------------------------------------------------------------

// esp_timer when gpsTask first saw the current NMEA epoch (gpsTask only).
// Captured right after draining the UART, before ppsProcess() reads the PPS ring.
static uint64_t nmeaEpochSeenUs = 0;
// Consecutive NMEA epochs that advanced by exactly 1 s, about 1 s apart (gpsTask only).
// Stale UART data (an old sentence followed by fresh ones) breaks the run.
static uint8_t  nmeaContRun     = 0;
static uint8_t  epochMismatchRun = 0;

// All GNSS alarm bits; only relevant while GPS time is served (quality ≥ 2)
static uint8_t gnssAlarmBits(const TimingState& s) {
  return (s.jammingState == 3 ? ALARM_JAM : 0) | gnssAlarmGps | gnssAlarmNet;
}

static SyncState syncStateOf(const TimingState& s) {
  if (s.quality >= 2) {
    const uint8_t a = gnssAlarmBits(s);
    if (a & ALARM_JAM)                   return SYNC_JAMMED;
    if (a && GNSS_ALARM_UNSYNC)          return SYNC_SUSPECT;
  }
  switch (s.quality) {
    case 3:  return s.holdover ? SYNC_HOLDOVER : SYNC_PPS;
    case 2:  return SYNC_GPS;
    case 1:  return SYNC_NTP;
    default: return SYNC_NONE;
  }
}

static void syncWithGps() {
  // Must be called under timingMutex, after ppsProcess().
  // Takes gpsMutex briefly (inner lock — no inversion risk).
  uint32_t gpsEpoch     = 0;
  bool     gpsValid     = false;
  uint32_t tAccNs       = 0;
  uint8_t  jammingState = 0;

  if (xSemaphoreTake(gpsMutex, pdMS_TO_TICKS(1)) == pdTRUE) {
    gpsValid     = gpsSnap.valid;
    gpsEpoch     = gpsSnap.unixSec;
    tAccNs       = gpsSnap.tAcc;
    jammingState = gpsSnap.jammingState;
    xSemaphoreGive(gpsMutex);
  }

  // Telemetry and PPS tracker state — independent of the sync decision
  const bool rateOk        = ppsRateValid();
  timingState.tAccNs       = tAccNs;
  timingState.jammingState = jammingState;
  timingState.rateErrPpb   = pps.rateErrPpb;
  timingState.rateValid    = rateOk;
  timingState.ppsLocked    = pps.locked;
  timingState.ppsResidUs   = pps.lastResidUs;

  static uint32_t lastSyncGpsEpoch = 0;
  const uint64_t  now   = esp_timer_get_time();
  const uint64_t  ageUs = now - timingState.microsAtPps;

  // 1. PPS locked: anchor on the accepted edge once the NMEA epoch has advanced.
  //    The epoch gate keeps a new PPS from pairing with the previous NMEA second (±1 s spikes).
  //    The order check makes the pairing safe right after (re-)lock too: the NMEA epoch must
  //    have been seen after the edge, within one second. Otherwise the edge belongs to the
  //    next, not yet decoded second and this epoch is skipped.
  const bool nmeaAfterEdge = nmeaEpochSeenUs >= pps.lastAcceptedUs
                          && nmeaEpochSeenUs - pps.lastAcceptedUs < 1000000ULL;
  if (gpsValid && pps.locked) {
    if (gpsEpoch != lastSyncGpsEpoch && nmeaAfterEdge) {
      // Plausibility before anchoring:
      //  - first anchor (not yet quality 3): NMEA_CONT_REQUIRED continuous epochs
      //  - running on PPS: the epoch must match the second the current time base predicts
      //    for this edge; a step is accepted after EPOCH_MISMATCH_ACCEPT consistent epochs,
      //    immediately for ±1 s within 3 s of midnight UTC (leap second)
      bool use = true;
      if (timingState.quality != 3) {
        if (nmeaContRun < NMEA_CONT_REQUIRED) use = false;
      } else {
        const PreciseTime p    = timeAt(timingState, pps.lastAcceptedUs);
        const int64_t     pred = (int64_t)p.seconds + (p.microseconds >= 500000 ? 1 : 0);
        const int64_t     diff = (int64_t)gpsEpoch - pred;
        if (diff != 0) {
          const uint32_t tod      = (uint32_t)(pred % 86400);
          const bool     nearLeap = (diff == 1 || diff == -1) && (tod <= 3 || tod >= 86397);
          if (!nearLeap && (++epochMismatchRun < EPOCH_MISMATCH_ACCEPT || nmeaContRun < EPOCH_MISMATCH_ACCEPT)) {
            use = false;
            if (DEBUG_MODE) Serial.printf("[SYNC] NMEA epoch %+lld s off the PPS time — held (%u)\n",
                                          (long long)diff, epochMismatchRun);
          } else if (DEBUG_MODE) {
            Serial.printf("[SYNC] Time step %+lld s accepted\n", (long long)diff);
          }
        }
        if (use) epochMismatchRun = 0;
      }
      if (!use) {
        nmeaEpochRejectTotal++;
        lastSyncGpsEpoch = gpsEpoch;   // decide once per epoch
        if (timingState.holdover && DEBUG_MODE) Serial.println("[SYNC] Holdover continues (epoch held)");
        return;                        // keep the current anchor / state
      }
      lastSyncGpsEpoch        = gpsEpoch;
      timingState.unixSec     = gpsEpoch;
      timingState.microsAtPps = pps.lastAcceptedUs;
      if (timingState.quality != 3 && DEBUG_MODE) Serial.println("[SYNC] GPS+PPS");
      timingState.quality     = 3;
    }
    if (timingState.holdover && DEBUG_MODE)
      Serial.printf("[SYNC] Holdover ended after %llu s\n", (unsigned long long)(ageUs / 1000000ULL));
    timingState.holdover = false;
    return;
  }

  // 2. PPS (or NMEA) lost after a PPS anchor: coast on the learned rate
  if (timingState.quality == 3 && rateOk &&
      ageUs < (uint64_t)HOLDOVER_MAX_S * 1000000ULL + PPS_STALE_US) {
    if (!timingState.holdover) {
      holdoverEntriesTotal++;
      if (DEBUG_MODE) Serial.printf("[SYNC] Holdover (rate %+.3f ppm, max %d s)\n",
                                    timingState.rateErrPpb / 1000.0, HOLDOVER_MAX_S);
    }
    timingState.holdover = true;
    return;
  }

  // 3. Holdover expired or not possible (rate not learned yet): drop out of quality 3.
  //    The anchor stays in place until GPS or the NTP fallback re-anchors.
  if (timingState.quality == 3) {
    if (DEBUG_MODE) Serial.println(timingState.holdover ? "[SYNC] Holdover expired"
                                                        : "[SYNC] PPS lost, no holdover (rate not learned)");
    timingState.holdover = false;
    timingState.quality  = 0;
  }

  // 4. NMEA only: anchor once per epoch, not on every loop
  if (gpsValid) {
    if (gpsEpoch != lastSyncGpsEpoch) {
      lastSyncGpsEpoch        = gpsEpoch;
      timingState.unixSec     = gpsEpoch;
      timingState.microsAtPps = nmeaEpochSeenUs ? nmeaEpochSeenUs : now;
      timingState.quality     = 2;
    }
  } else if (timingState.quality == 2 && ageUs > 5000000ULL) {
    timingState.quality = 0;   // NMEA gone too → let the NTP fallback take over
  }
}

// gpsTask, under timingMutex: one count per second for the state the server is in
static void accountSyncSeconds() {
  static uint32_t lastSec = 0;
  const uint32_t sec = millis() / 1000;
  if (sec == lastSec) return;
  lastSec = sec;
  secondsInState[syncStateOf(timingState)]++;
}
