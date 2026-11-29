// =============================================================================
// ratelimit.h — NTP request rate limiting (RFC 8633 §3.5, RFC 5905 §7.4 KoD)
//
// Global token bucket (RL_GLOBAL_PPS, burst RL_GLOBAL_BURST): over the limit the
// request is dropped silently, which caps the work a flood can cause.
//
// Per client (RL_TABLE_SIZE entries, least recently seen is evicted): one token
// per RL_REFILL_MS, burst RL_BURST. Over the limit the client gets one KoD RATE
// per RL_KOD_INTERVAL_MS (a 48-byte reply, no amplification); requests in
// between are dropped. chrony and ntpd back off on RATE.
//
// ntpTask only.
// =============================================================================
#pragma once
#include "globals.h"

enum RlResult : uint8_t { RL_OK = 0, RL_KOD, RL_DROP };

struct RlEntry {
  uint32_t ip;        // 0 = free
  uint32_t lastMs;    // last request
  uint32_t milliTok;  // tokens × 1000
  uint32_t kodMs;     // last KoD sent
};
static RlEntry  rlTable[RL_TABLE_SIZE] = {};
static uint32_t rlGlobalMilliTok = RL_GLOBAL_BURST * 1000UL;
static uint32_t rlGlobalLastMs   = 0;

static void rlRefill(uint32_t& tok, uint32_t elapsedMs, uint32_t perSecX1000, uint32_t capX1000) {
  const uint64_t t = (uint64_t)tok + (uint64_t)elapsedMs * perSecX1000 / 1000ULL;
  tok = (uint32_t)(t > capX1000 ? capX1000 : t);
}

static RlResult rateLimitCheck(const IPAddress& addr, uint32_t nowMs) {
  // Global bucket: RL_GLOBAL_PPS tokens per second
  rlRefill(rlGlobalMilliTok, nowMs - rlGlobalLastMs, RL_GLOBAL_PPS * 1000UL, RL_GLOBAL_BURST * 1000UL);
  rlGlobalLastMs = nowMs;
  if (rlGlobalMilliTok < 1000) { ntpGlobalDropTotal++; return RL_DROP; }
  rlGlobalMilliTok -= 1000;

  const uint32_t ip = ((uint32_t)addr[0] << 24) | ((uint32_t)addr[1] << 16) | ((uint32_t)addr[2] << 8) | addr[3];
  RlEntry* e = nullptr;
  RlEntry* lru = &rlTable[0];
  for (auto& r : rlTable) {
    if (r.ip == ip) { e = &r; break; }
    if (r.ip == 0 || (lru->ip != 0 && (int32_t)(r.lastMs - lru->lastMs) < 0)) lru = &r;
  }
  if (!e) {                       // new client: full burst
    e = lru;
    e->ip       = ip;
    e->milliTok = RL_BURST * 1000UL;
    e->kodMs    = nowMs - RL_KOD_INTERVAL_MS;
    e->lastMs   = nowMs;
  }
  // Per-client bucket: 1000 / RL_REFILL_MS tokens per second
  rlRefill(e->milliTok, nowMs - e->lastMs, 1000000UL / RL_REFILL_MS, RL_BURST * 1000UL);
  e->lastMs = nowMs;
  if (e->milliTok >= 1000) { e->milliTok -= 1000; return RL_OK; }

  ntpRateLimitedTotal++;
  if (nowMs - e->kodMs >= RL_KOD_INTERVAL_MS) { e->kodMs = nowMs; return RL_KOD; }
  return RL_DROP;
}
