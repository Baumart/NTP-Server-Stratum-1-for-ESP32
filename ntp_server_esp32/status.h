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
  st.alarm       = gnssAlarmBits(s);

  // Unsynchronized while serving GPS time under a GNSS alarm (jamming always, others
  // unless GNSS_ALARM_UNSYNC is 0) — see syncStateOf()
  const bool gpsTime  = (s.quality >= 2);
  const bool unsync   = (st.state == SYNC_JAMMED || st.state == SYNC_SUSPECT || st.state == SYNC_NONE);
  const bool usingGps = gpsTime && !unsync;
  const bool usingPps = (s.quality == 3) && !unsync;   // locked or holdover
  const bool usingNet = (s.quality == 1);
  if (unsync) li = 3;
  else if (usingNet) li = s.netLi;   // not via leapState: gpsTask may still be configuring the receiver
  st.li = li;

  if (usingPps) {
    // tAcc [ns] → NTP short 16.16 [s], floor NTP_DISP_GPS;
    // in holdover + HOLDOVER_DISP_PPM × time since the last PPS anchor
    uint64_t d = s.tAccNs ? ((uint64_t)s.tAccNs * 65536ULL + 500000000ULL) / 1000000000ULL : NTP_DISP_GPS;
    if (d < NTP_DISP_GPS) d = NTP_DISP_GPS;
    if (s.holdover) d += (st.anchorAgeUs * (uint64_t)HOLDOVER_DISP_PPM * 65536ULL) / 1000000000000ULL;
    if (d > NTP_DISP_NMEA) d = NTP_DISP_NMEA;
    st.rootDisp = (uint32_t)d;
  } else if (usingGps) {
    st.rootDisp = NTP_DISP_NMEA;
  } else if (usingNet) {
    // RFC 5905: upstream root delay + round trip; upstream dispersion + ours + PHI × age
    st.rootDelay = s.netRootDelay;
    uint64_t d = (uint64_t)s.netRootDisp
               + (st.anchorAgeUs * (uint64_t)NTP_PHI_PPB * 65536ULL) / 1000000000000000ULL;
    st.rootDisp = (uint32_t)(d > 0xFFFFFFFFULL ? 0xFFFFFFFFULL : d);
  } else {
    st.rootDisp = NTP_DISP_NMEA;
  }

  if (usingGps)                                         st.stratum = 1;
  else if (usingNet && s.netStratum >= 1 && s.netStratum < 15) st.stratum = s.netStratum + 1;
  else                                                  st.stratum = 16;
  st.precision = usingPps ? NTP_PREC_GPS : usingGps ? NTP_PREC_NMEA : NTP_PREC_NTP;

  // Reference ID (RFC 5905 §7.3): "GPS" at stratum 1, upstream IPv4 at stratum ≥ 2,
  // 0x00000000 at stratum 16
  if (st.stratum == 1)       memcpy(st.refid, "GPS", 4);
  else if (st.stratum < 16)  memcpy(st.refid, s.netRefid, 4);
  return st;
}
