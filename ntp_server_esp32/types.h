// =============================================================================
// types.h — shared data structures
// =============================================================================
#pragma once
#include <Arduino.h>

struct PreciseTime {
  uint64_t seconds;       // Unix epoch
  uint32_t microseconds;  // Sub-second [0, 999999]
};

// Guarded by timingMutex. Written by gpsTask (and ntpTask for the NTP fallback).
struct TimingState {
  uint64_t unixSec;        // Sync anchor (full second at PPS edge)
  uint64_t microsAtPps;    // esp_timer_get_time() at the anchor
  uint8_t  quality;        // 0=none 1=NTP 2=GPS 3=GPS+PPS
  uint32_t tAccNs;         // Time accuracy from NAV-CLOCK [ns]; 0=unknown
  uint8_t  jammingState;   // From MON-RF: 0=unk 1=ok 2=warn 3=crit
  int32_t  rateErrPpb;     // esp_timer rate error vs. PPS [ppb], >0 = timer runs fast
  bool     rateValid;      // rateErrPpb is trusted and applied
  bool     holdover;       // quality 3 kept alive on the learned rate after PPS loss
  bool     ppsLocked;      // published copy of the PPS tracker state
  int32_t  ppsResidUs;     // last 1 s interval minus 1 000 000 [µs]
  // Network reference, valid while quality == 1 (written by ntpTask)
  uint8_t  netStratum;     // upstream server stratum
  uint8_t  netLi;          // upstream leap indicator
  uint32_t netRootDelay;   // upstream root delay + our round trip, NTP short 16.16
  uint32_t netRootDisp;    // upstream root dispersion + our measurement error, NTP short 16.16
  uint8_t  netRefid[4];    // upstream IPv4 address (RFC 5905 refid for stratum ≥ 2)
};

struct GpsSnapshot {
  // NMEA (TinyGPSPlus)
  bool     valid;
  uint32_t unixSec;
  uint8_t  hour, minute, second;
  uint8_t  satellites;
  float    hdop;
  uint32_t updateCount;
  // NAV-TIMEGPS (0x01/0x20)
  int8_t   leapS;          // GPS-UTC offset [s]
  bool     leapSValid;     // valid-field bit 2
  // NAV-CLOCK (0x01/0x22)
  int32_t  clkB;           // Clock bias  [ns]
  int32_t  clkD;           // Clock drift [ns/s]
  uint32_t tAcc;           // Time accuracy estimate [ns]
  uint32_t fAcc;           // Frequency accuracy [ps/s]
  bool     clkValid;
  // NAV-STATUS (0x01/0x03)
  uint8_t  gpsFix;         // 0=noFix 2=2D 3=3D 5=timeOnly
  bool     gpsFixOk;       // flags bit0: fix within DOP/ACC masks
  uint8_t  spoofDetState;  // flags2 bits 3-4: 0=unknown 1=none 2=indicated 3=multiple
  // MON-RF (0x0A/0x38) block 0
  uint8_t  jammingState;   // 0=unk 1=ok 2=warn 3=crit
  uint8_t  antStatus;      // 0=init 1=dontKnow 2=ok 3=short 4=open
  // NAV-TIMELS (0x01/0x26) — leap second advance notice
  int8_t   currLs;         // Current leap seconds (GPS-UTC) [s]
  bool     currLsValid;    // validCurrLs flag from valid byte
  int8_t   lsChange;       // Future leap second change: +1, -1, or 0 [s]
  bool     lsChangeValid;  // validTimeToLsEvent flag from valid byte
  int32_t  timeToLsEvent;  // Seconds until next LS event (can be negative) [s]
  uint16_t dateOfLsGpsWn;  // GPS week number of LS event
  uint16_t dateOfLsGpsDn;  // GPS day-of-week number of LS event
};

struct LeapState {
  uint8_t leapIndicator;   // NTP LI field: 0=ok 1=+1s 2=-1s 3=unsync
  bool    valid;
  int8_t  leapSeconds;     // GPS-UTC offset [s]
};

enum SyncState : uint8_t {
  SYNC_NONE = 0, SYNC_NTP, SYNC_GPS, SYNC_PPS, SYNC_HOLDOVER, SYNC_JAMMED, SYNC_SUSPECT, SYNC_STATE_COUNT
};
static const char* const SYNC_STATE_NAMES[SYNC_STATE_COUNT] = {
  "none", "ntp", "gps", "pps", "holdover", "jammed", "suspect"
};

// GNSS alarm bits (status.h combines them; any bit while serving GPS time → unsynchronized)
#define ALARM_JAM    0x01   // MON-RF jammingState critical
#define ALARM_SPOOF  0x02   // NAV-STATUS spoofing indicated
#define ALARM_POS    0x04   // position jumped away from the learned reference
#define ALARM_TIME   0x08   // GPS time disagrees with network time

// Everything an NTP reply, the display and the status endpoint need, from one snapshot
struct ServerStatus {
  SyncState state;
  uint8_t   quality;
  bool      holdover;
  uint8_t   stratum;
  uint8_t   li;
  uint8_t   precision;     // NTP precision byte (signed log2 seconds)
  uint32_t  rootDisp;      // NTP short format 16.16 [s]
  uint32_t  rootDelay;     // NTP short format 16.16 [s]
  uint8_t   alarm;         // ALARM_* bits
  char      refid[4];
  uint64_t  refSec;        // Unix seconds of the last anchor
  uint64_t  anchorAgeUs;   // time since the last anchor
  uint32_t  tAccNs;
  uint8_t   jamming;
  int32_t   rateErrPpb;
  bool      rateValid;
  bool      ppsLocked;
  int32_t   ppsResidUs;
};
