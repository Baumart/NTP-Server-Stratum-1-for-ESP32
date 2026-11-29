// =============================================================================
// net_time.h — non-blocking SNTP client (ntpTask): fallback time source and
// plausibility check of GPS time
//
// Replaces NTPClient, which blocked ntpTask for up to a second per query and only
// delivered whole seconds. One request is in flight at a time; ntpTask polls for
// the reply every loop, so NTP serving is never blocked.
//
//   quality < 2 (no GPS):  every NET_FALLBACK_INTERVAL_S → anchor the clock
//                          (quality 1, stratum = upstream + 1, ms accuracy)
//   quality ≥ 2 (GPS):     every NET_CHECK_INTERVAL_S → compare with GPS time;
//                          NET_CHECK_COUNT mismatches > NET_CHECK_MAX_MS → ALARM_TIME
//
// The server name is resolved once at task start (DNS blocks); it is re-resolved
// after 3 failed queries only while GPS time is not being served.
// The transmit timestamp of the request is random (RFC 9109 data minimisation)
// and only used to match the reply.
// =============================================================================
#pragma once
#include <Dns.h>
#include "globals.h"
#include "timebase.h"

static IPAddress netServerIp(0, 0, 0, 0);
static bool      netPending   = false;
static uint64_t  netT1Us      = 0;       // esp_timer at send
static uint32_t  netSentMs    = 0;
static uint8_t   netNonce[8]  = {};
static uint32_t  netNextMs    = 0;       // next query (millis)
static uint8_t   netFailN     = 0;
static uint8_t   netMismatchN = 0, netOkN = 0;

// Telemetry (ntpTask writes, others read)
static volatile int32_t  netOffsetUs     = 0;       // network − our clock, last check while on GPS
static volatile uint32_t netDelayUs      = 0;       // last round trip
static volatile uint32_t netLastOkMs     = 0;       // millis() of the last valid reply, 0 = never
static volatile uint32_t netQueriesTotal = 0;
static volatile uint32_t netFailTotal    = 0;
static volatile bool     netOffsetValid  = false;

static bool netResolve() {
  DNSClient dns;
  dns.begin(Ethernet.dnsServerIP());
  IPAddress ip;
  if (dns.getHostByName(NET_TIME_HOST, ip, NET_DNS_TIMEOUT_MS) == 1) {
    netServerIp = ip;
    if (DEBUG_MODE) Serial.printf("[NET] %s → %s\n", NET_TIME_HOST, ip.toString().c_str());
    return true;
  }
  if (DEBUG_MODE) Serial.printf("[NET] DNS lookup of %s failed\n", NET_TIME_HOST);
  return false;
}

static void netBegin() {
  netUDP.begin(NET_LOCAL_PORT);
  netResolve();
  netNextMs = millis();   // query right away
}

static int64_t ntp64ToUnixUs(const uint8_t* p) {
  const uint32_t sec  = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
  const uint32_t frac = ((uint32_t)p[4] << 24) | ((uint32_t)p[5] << 16) | ((uint32_t)p[6] << 8) | p[7];
  return ((int64_t)sec - (int64_t)NTP_EPOCH_1900) * 1000000LL + (int64_t)(((uint64_t)frac * 1000000ULL) >> 32);
}

static uint32_t usToShort(uint64_t us) {   // µs → NTP short 16.16
  const uint64_t v = (us << 16) / 1000000ULL;
  return (uint32_t)(v > 0xFFFFFFFFULL ? 0xFFFFFFFFULL : v);
}

static uint32_t be32(const uint8_t* p) {
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static void netSend() {
  uint8_t pkt[NTP_PACKET_SIZE] = {};
  pkt[0] = (0 << 6) | (4 << 3) | 3;   // LI 0, VN 4, mode 3 (client)
  for (int i = 0; i < 8; i += 4) {
    const uint32_t r = esp_random();
    memcpy(&netNonce[i], &r, 4);
  }
  memcpy(&pkt[40], netNonce, 8);
  netT1Us   = esp_timer_get_time();
  netSentMs = millis();
  netUDP.beginPacket(netServerIp, NTP_PORT);
  netUDP.write(pkt, sizeof(pkt));
  netUDP.endPacket();
  netPending = true;
  netQueriesTotal++;
}

static void setNetAlarm(bool on) {
  const uint8_t next = on ? ALARM_TIME : 0;
  if (next == gnssAlarmNet) return;
  gnssAlarmNet = next;
  if (DEBUG_MODE) Serial.printf("[GUARD] GPS/network time mismatch alarm %s\n", on ? "SET" : "cleared");
}

// One valid reply: S4 = server time at t4 (unix µs), delay = round trip
static void netOnReply(const uint8_t* r, uint64_t t4Us) {
  const int64_t T2 = ntp64ToUnixUs(&r[32]);
  const int64_t T3 = ntp64ToUnixUs(&r[40]);
  int64_t delay = (int64_t)(t4Us - netT1Us) - (T3 - T2);
  if (delay < 0) delay = 0;
  const int64_t S4 = T3 + delay / 2;
  netDelayUs  = (uint32_t)delay;
  netLastOkMs = millis();
  netFailN    = 0;

  if (xSemaphoreTake(timingMutex, pdMS_TO_TICKS(5)) != pdTRUE) return;
  if (timingState.quality < 2) {
    // Fallback: anchor the clock on the server time at t4
    int64_t sec = S4 / 1000000LL, us = S4 % 1000000LL;
    if (us < 0) { us += 1000000LL; sec--; }
    timingState.unixSec      = (uint64_t)sec;
    timingState.microsAtPps  = t4Us - (uint64_t)us;
    timingState.quality      = 1;
    timingState.holdover     = false;
    timingState.netStratum   = r[1];
    timingState.netLi        = r[0] >> 6;
    timingState.netRootDelay = be32(&r[4]) + usToShort((uint64_t)delay);
    // upstream dispersion + half the round trip (asymmetry bound) + 1 ms reply polling
    timingState.netRootDisp  = be32(&r[8]) + usToShort((uint64_t)delay / 2 + 1000);
    timingState.netRefid[0] = netServerIp[0]; timingState.netRefid[1] = netServerIp[1];
    timingState.netRefid[2] = netServerIp[2]; timingState.netRefid[3] = netServerIp[3];
    xSemaphoreGive(timingMutex);
    netOffsetValid = false;
    setNetAlarm(false);   // nothing to compare against
    if (DEBUG_MODE) Serial.printf("[NET] Fallback sync: stratum %u, delay %.2f ms\n", r[1], delay / 1000.0);
    return;
  }

  // Plausibility check of GPS time
  const PreciseTime ours = timeAt(timingState, t4Us);
  xSemaphoreGive(timingMutex);
  const int64_t oursUs = (int64_t)ours.seconds * 1000000LL + ours.microseconds;
  const int64_t diff   = S4 - oursUs;
  netOffsetUs    = (int32_t)(diff > INT32_MAX ? INT32_MAX : diff < INT32_MIN ? INT32_MIN : diff);
  netOffsetValid = true;

  const int64_t lim = (int64_t)NET_CHECK_MAX_MS * 1000LL + delay / 2;
  if (diff > lim || diff < -lim) {
    netOkN = 0;
    if (netMismatchN < 255) netMismatchN++;
    if (DEBUG_MODE) Serial.printf("[NET] GPS time differs from network by %.1f ms\n", diff / 1000.0);
    if (netMismatchN >= NET_CHECK_COUNT) setNetAlarm(true);
  } else {
    netMismatchN = 0;
    if (netOkN < 255) netOkN++;
    if (netOkN >= NET_CHECK_COUNT) setNetAlarm(false);
  }
}

// ntpTask, every loop. q = current timingState.quality.
static void netService(uint8_t q) {
  const uint32_t now = millis();

  // GPS time just went away: query now instead of waiting for the next plausibility check
  static uint8_t lastQ = 0;
  if (q < 2 && lastQ >= 2 && !netPending) netNextMs = now;
  lastQ = q;

  if (netPending) {
    const int n = netUDP.parsePacket();
    if (n > 0) {
      const uint64_t t4Us = esp_timer_get_time();
      uint8_t r[NTP_PACKET_SIZE];
      const bool full = (n >= NTP_PACKET_SIZE) && netUDP.read(r, NTP_PACKET_SIZE) == NTP_PACKET_SIZE;
      netUDP.flush();
      const uint8_t mode = full ? (r[0] & 0x07) : 0;
      // Valid: server mode, our nonce as origin, synchronized, stratum 1–15, non-zero T3
      if (full && mode == 4 && memcmp(&r[24], netNonce, 8) == 0 && (r[0] >> 6) != 3
          && r[1] >= 1 && r[1] <= 15 && be32(&r[40]) != 0 && netUDP.remoteIP() == netServerIp) {
        netPending = false;
        netOnReply(r, t4Us);
        const bool alarmPending = (netMismatchN > 0) || gnssAlarmNet;
        netNextMs = now + 1000UL * (q < 2 ? NET_FALLBACK_INTERVAL_S : alarmPending ? NET_FALLBACK_INTERVAL_S : NET_CHECK_INTERVAL_S);
      }
      return;   // anything else (stale reply, wrong nonce) is ignored; keep waiting
    }
    if (now - netSentMs < NET_QUERY_TIMEOUT_MS) return;
    netPending = false;
    netFailTotal++;
    if (netFailN < 255) netFailN++;
    netNextMs = now + (q < 2 ? 16000UL : 1000UL * NET_FALLBACK_INTERVAL_S);
    if (netFailN >= 3 && q < 2) { netResolve(); netFailN = 0; }   // DNS blocks: only without GPS time
    return;
  }

  if ((int32_t)(now - netNextMs) < 0) return;
  if (netServerIp == IPAddress(0, 0, 0, 0)) {
    if (q < 2) netResolve();
    netNextMs = now + 30000UL;
    return;
  }
  netSend();
}
