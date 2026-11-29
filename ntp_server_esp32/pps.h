// =============================================================================
// pps.h — PPS ISR, edge qualification and oscillator rate learning
//
// The ISR (or MCPWM capture callback) stores only the esp_timer stamp in a small ring. gpsTask consumes
// the ring every loop (≤100 ms) and qualifies each edge against the whole-second
// grid of the last accepted edge:
//   - on grid (|residual| ≤ PPS_TOLERANCE_US, 1–3 s gap) → accepted
//   - off grid → rejected as a spike; PPS_MAX_REJECTS in a row = phase jump → re-acquire
//   - gap > 3 s → re-acquire
// PPS counts as locked after PPS_LOCK_CONFIRM_COUNT consecutive accepted edges.
//
// Every accepted 1 s interval is a rate sample of the esp_timer crystal:
//   residual = interval − 1 000 000 µs  →  error = residual × 1000 ppb
// An EWMA (weight 1/32) smooths ISR jitter. Applied in timebase.h, this corrects the
// sub-second interpolation (ESP32 crystal 10–40 ppm ≈ up to 40 µs at the end of a
// second) and lets holdover coast on the learned rate.
// =============================================================================
#pragma once
#include "globals.h"

#define PPS_RING 4   // power of two: index = seq % PPS_RING stays consistent across wrap

static volatile uint64_t ppsRing[PPS_RING];
static volatile uint32_t ppsSeq = 0;
static portMUX_TYPE      ppsMux = portMUX_INITIALIZER_UNLOCKED;

// Stores one edge stamp; called from the GPIO ISR or the MCPWM capture callback (capture.h)
static inline void IRAM_ATTR ppsPushEdgeFromIsr(uint64_t t) {
  portENTER_CRITICAL_ISR(&ppsMux);
  ppsRing[ppsSeq % PPS_RING] = t;
  ppsSeq++;
  portEXIT_CRITICAL_ISR(&ppsMux);
}

// GPIO interrupt path (EDGE_CAPTURE_MCPWM 0, or MCPWM setup failed): stamp includes ISR latency
void IRAM_ATTR handlePpsInterrupt() {
  ppsPushEdgeFromIsr(esp_timer_get_time());
}

// Owned by gpsTask — never touched by other tasks (they read timingState copies)
struct PpsTracker {
  uint32_t seenSeq;
  uint64_t lastAcceptedUs;   // esp_timer stamp of the last accepted edge, 0 = none
  uint8_t  goodStreak;
  uint8_t  rejectStreak;
  bool     locked;
  int32_t  rateErrPpb;
  uint32_t rateSamples;
  int32_t  lastResidUs;
};
static PpsTracker pps = {};

static void ppsRestart(uint64_t t) {
  pps.lastAcceptedUs = t;
  pps.goodStreak     = 1;
  pps.rejectStreak   = 0;
}

static void ppsOnEdge(uint64_t t) {
  ppsEdgesTotal++;
  if (pps.lastAcceptedUs == 0) { ppsRestart(t); return; }

  const int64_t d     = (int64_t)(t - pps.lastAcceptedUs);
  const int64_t k     = (d + 500000) / 1000000;    // whole seconds since the last accepted edge
  const int64_t resid = d - k * 1000000;

  if (k > 3) {                                     // pulses missing: start over
    if (pps.locked && DEBUG_MODE) Serial.printf("[PPS] Gap %lld ms — re-acquiring\n", (long long)(d / 1000));
    pps.locked = false;
    ppsRestart(t);
    return;
  }
  if (k < 1 || resid > PPS_TOLERANCE_US || resid < -PPS_TOLERANCE_US) {
    ppsRejectedTotal++;
    if (DEBUG_MODE) Serial.printf("[PPS] Rejected edge: %lld us off grid\n", (long long)(k < 1 ? d : resid));
    if (++pps.rejectStreak >= PPS_MAX_REJECTS) {   // persistent offset = phase jump of the receiver
      if (DEBUG_MODE) Serial.println("[PPS] Phase jump — re-acquiring");
      pps.locked = false;
      ppsRestart(t);
    }
    return;
  }

  pps.rejectStreak   = 0;
  pps.lastAcceptedUs = t;
  if (k == 1) {                                    // only true 1 s intervals are rate samples
    pps.lastResidUs = (int32_t)resid;
    const int32_t sample = (int32_t)resid * 1000;  // µs per s → ppb
    if (pps.rateSamples == 0) pps.rateErrPpb = sample;
    else                      pps.rateErrPpb += (sample - pps.rateErrPpb) / (1 << RATE_FILTER_SHIFT);
    if (pps.rateSamples < UINT32_MAX) pps.rateSamples++;
  }
  if (pps.goodStreak < 255) pps.goodStreak++;
  if (!pps.locked && pps.goodStreak >= PPS_LOCK_CONFIRM_COUNT) {
    pps.locked = true;
    ppsLocksTotal++;
    if (DEBUG_MODE) Serial.printf("[PPS] Locked (rate %+.3f ppm, %u samples)\n",
                                  pps.rateErrPpb / 1000.0, (unsigned)pps.rateSamples);
  }
}

// Called by gpsTask every loop, before syncWithGps()
static void ppsProcess() {
  uint64_t ring[PPS_RING];
  uint32_t seq;
  portENTER_CRITICAL(&ppsMux);
  seq = ppsSeq;
  for (int i = 0; i < PPS_RING; i++) ring[i] = ppsRing[i];
  portEXIT_CRITICAL(&ppsMux);

  if (seq - pps.seenSeq > PPS_RING) pps.seenSeq = seq - PPS_RING;   // overrun: oldest edges lost
  for (uint32_t s = pps.seenSeq; s != seq; s++) ppsOnEdge(ring[s % PPS_RING]);
  pps.seenSeq = seq;

  if (pps.locked && esp_timer_get_time() - pps.lastAcceptedUs > PPS_STALE_US) {
    pps.locked     = false;
    pps.goodStreak = 0;
    if (DEBUG_MODE) Serial.println("[PPS] Lost (stale)");
  }
}

static bool ppsRateValid() {
  return pps.rateSamples >= RATE_MIN_SAMPLES
      && pps.rateErrPpb <= RATE_MAX_PPB && pps.rateErrPpb >= -RATE_MAX_PPB;
}
