// =============================================================================
// status.h — one consistent server status for NTP replies, display and HTTP
// =============================================================================
#pragma once
#include "globals.h"
#include "timebase.h"

static ServerStatus computeServerStatus() {
  TimingState s  = {};
  uint8_t     li = 3;
  if (xSemaphoreTake(timingMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
    s  = timingState;
    li = leapState.leapIndicator;
    xSemaphoreGive(timingMutex);
  }

  ServerStatus st = {};
  st.state       = syncStateOf(s);
  st.quality     = s.quality;
  st.holdover    = s.holdover;
  st.refSec      = s.unixSec;
  st.anchorAgeUs = s.microsAtPps ? esp_timer_get_time() - s.microsAtPps : 0;
  st.tAccNs      = s.tAccNs;
  st.jamming     = s.jammingState;
  st.rateErrPpb  = s.rateErrPpb;
  st.rateValid   = s.rateValid;
  st.ppsLocked   = s.ppsLocked;
  st.ppsResidUs  = s.ppsResidUs;

  const bool jamming  = (s.jammingState == 3);
  const bool usingGps = (s.quality >= 2) && !jamming;
  const bool usingPps = (s.quality == 3) && !jamming;   // locked or holdover
  if (jamming) li = 3;   // critical jamming overrides LI regardless of leapState
  st.li = li;

  // Root dispersion: tAcc [ns] → NTP short 16.16 [s], floor NTP_DISP_GPS;
  // in holdover + HOLDOVER_DISP_PPM × time since the last PPS anchor
  if (usingPps) {
    uint64_t d = s.tAccNs ? ((uint64_t)s.tAccNs * 65536ULL + 500000000ULL) / 1000000000ULL : NTP_DISP_GPS;
    if (d < NTP_DISP_GPS) d = NTP_DISP_GPS;
    if (s.holdover) d += (st.anchorAgeUs * (uint64_t)HOLDOVER_DISP_PPM * 65536ULL) / 1000000000000ULL;
    if (d > NTP_DISP_NMEA) d = NTP_DISP_NMEA;
    st.rootDisp = (uint32_t)d;
  } else {
    st.rootDisp = usingGps ? NTP_DISP_NMEA : NTP_DISP_NTP;
  }

  st.stratum   = jamming ? 16 : usingGps ? 1 : (s.quality == 1) ? 2 : 16;
  st.precision = usingPps ? NTP_PREC_GPS : usingGps ? NTP_PREC_NMEA : NTP_PREC_NTP;

  // Reference ID; stratum 16 leaves it 0x00000000 (RFC 5905 §7.3)
  if (st.stratum == 1)      memcpy(st.refid, "GPS", 4);
  else if (st.stratum == 2) memcpy(st.refid, "NTP", 4);
  return st;
}
