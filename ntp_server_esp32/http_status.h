// =============================================================================
// http_status.h — read-only status endpoint on TCP port 80
//
//   GET /api/status  → JSON (also GET /)
//   GET /metrics     → Prometheus text exposition, scrape directly from Prometheus
//
// Runs inside ntpTask: the Arduino Ethernet library is not thread-safe, and all
// W5500 SPI traffic must stay in one task. A request costs a few ms of SPI time
// plus up to HTTP_CLOSE_TIMEOUT_MS for the TCP close; an NTP request arriving
// meanwhile still gets its T2 from the INTn stamp if it is younger than
// ETH_INT_MAX_AGE_US, otherwise from polling. Scrape every 5–15 s, not faster.
//
// Access: only clients on HTTP_ALLOW (config.h), at most one request per
// HTTP_MIN_INTERVAL_MS; others are closed without a reply. No position data is
// exposed (only the deviation from the learned reference in metres). There is no
// authentication or TLS: restrict port 80 to the Prometheus host on the firewall too.
// =============================================================================
#pragma once
#include <stdarg.h>
#include "globals.h"
#include "status.h"
#include "capture.h"
#include "gnss_guard.h"
#include "net_time.h"
#include "ntp_auth.h"

static EthernetServer httpServer(HTTP_PORT);

static char   httpBody[12288];  // /metrics is ≈9.6 KB
static size_t httpLen = 0;

static void out(const char* fmt, ...) {
  if (httpLen >= sizeof(httpBody) - 1) return;
  va_list ap;
  va_start(ap, fmt);
  const int n = vsnprintf(httpBody + httpLen, sizeof(httpBody) - httpLen, fmt, ap);
  va_end(ap);
  if (n > 0) httpLen += (size_t)n;
  if (httpLen > sizeof(httpBody) - 1) httpLen = sizeof(httpBody) - 1;   // truncated
}

static const char* ubxCfgName(uint8_t m) {
  return m == UBX_CFG_VALSET ? "valset" : m == UBX_CFG_LEGACY ? "cfg-msg" : "failed";
}

static uint32_t rootDispUs(uint32_t d) { return (uint32_t)(((uint64_t)d * 1000000ULL) >> 16); }

// Reference ID as text: ASCII at stratum 1, dotted IPv4 above, empty at 16
static void refidText(const ServerStatus& st, char* out, size_t n) {
  const uint8_t* r = (const uint8_t*)st.refid;
  if (st.stratum == 1)      snprintf(out, n, "%.4s", st.refid);
  else if (st.stratum < 16) snprintf(out, n, "%u.%u.%u.%u", r[0], r[1], r[2], r[3]);
  else                      out[0] = '\0';
}

static void buildJson(const ServerStatus& st, const GpsSnapshot& g) {
  char refid[16];
  refidText(st, refid, sizeof(refid));
  httpLen = 0;
  out("{\"uptime_s\":%lu,\"state\":\"%s\",\"stratum\":%u,\"leap_indicator\":%u,"
      "\"root_dispersion_us\":%lu,\"root_delay_us\":%lu,\"precision_log2\":%d,\"refid\":\"%s\","
      "\"eth_mac\":\"%s\",\"build\":\"%s\",",
      (unsigned long)(millis() / 1000), SYNC_STATE_NAMES[st.state], st.stratum, st.li,
      (unsigned long)rootDispUs(st.rootDisp), (unsigned long)rootDispUs(st.rootDelay),
      (int)(int8_t)st.precision, refid, ethMacStr, FW_BUILD);
  out("\"holdover\":{\"active\":%s,\"anchor_age_ms\":%llu,\"max_s\":%d,\"entries_total\":%lu},",
      st.holdover ? "true" : "false", (unsigned long long)(st.anchorAgeUs / 1000ULL),
      HOLDOVER_MAX_S, (unsigned long)holdoverEntriesTotal);
  out("\"pps\":{\"locked\":%s,\"last_residual_us\":%ld,\"rate_ppb\":%ld,\"rate_valid\":%s,"
      "\"edges_total\":%lu,\"rejected_total\":%lu,\"locks_total\":%lu,\"epoch_reject_total\":%lu},",
      st.ppsLocked ? "true" : "false", (long)st.ppsResidUs, (long)st.rateErrPpb,
      st.rateValid ? "true" : "false", (unsigned long)ppsEdgesTotal,
      (unsigned long)ppsRejectedTotal, (unsigned long)ppsLocksTotal, (unsigned long)nmeaEpochRejectTotal);
  out("\"gnss\":{\"nmea_valid\":%s,\"fix\":%u,\"fix_ok\":%s,\"satellites\":%u,\"hdop\":%.2f,"
      "\"tacc_ns\":%lu,\"clk_bias_ns\":%ld,\"clk_drift_ns_per_s\":%ld,\"facc_ps_per_s\":%lu,"
      "\"leap_seconds\":%d,\"leap_valid\":%s,\"ls_change\":%d,\"time_to_ls_event_s\":%ld,"
      "\"jamming\":%u,\"antenna\":%u,\"stationary_model\":%s,\"ubx_config\":\"%s\"},",
      g.valid ? "true" : "false", g.gpsFix, g.gpsFixOk ? "true" : "false", g.satellites, g.hdop,
      (unsigned long)g.tAcc, (long)g.clkB, (long)g.clkD, (unsigned long)g.fAcc,
      g.leapS, g.leapSValid ? "true" : "false", g.lsChange, (long)g.timeToLsEvent,
      g.jammingState, g.antStatus, ubxStationaryOk ? "true" : "false", ubxCfgName(ubxCfgMethod));
  out("\"guard\":{\"alarm\":%u,\"jamming\":%s,\"spoofing\":%s,\"position_jump\":%s,\"time_mismatch\":%s,"
      "\"spoof_det_state\":%u,\"position_ref_learned\":%s,\"position_deviation_m\":%lu},",
      st.alarm, (st.alarm & ALARM_JAM) ? "true" : "false", (st.alarm & ALARM_SPOOF) ? "true" : "false",
      (st.alarm & ALARM_POS) ? "true" : "false", (st.alarm & ALARM_TIME) ? "true" : "false",
      g.spoofDetState, posRefReady ? "true" : "false", (unsigned long)posDeviationM);
  out("\"net\":{\"server\":\"%s\",\"last_ok_age_s\":%ld,\"offset_valid\":%s,\"offset_us\":%ld,"
      "\"delay_us\":%lu,\"queries_total\":%lu,\"fail_total\":%lu},",
      netServerIp.toString().c_str(), netLastOkMs ? (long)((millis() - netLastOkMs) / 1000) : -1L,
      netOffsetValid ? "true" : "false", (long)netOffsetUs, (unsigned long)netDelayUs,
      (unsigned long)netQueriesTotal, (unsigned long)netFailTotal);
  out("\"capture\":{\"pps\":\"%s\",\"intn\":\"%s\",\"pps_isr_latency_ns\":%lu,\"pps_isr_latency_max_ns\":%lu,"
      "\"intn_isr_latency_ns\":%lu,\"intn_isr_latency_max_ns\":%lu,\"soft_latch_fail_total\":%lu},",
      capPpsActive ? "mcpwm" : "gpio-isr", capIntActive ? "mcpwm" : "gpio-isr",
      (unsigned long)capLatencyNs(CAP_SIG_PPS, false), (unsigned long)capLatencyNs(CAP_SIG_PPS, true),
      (unsigned long)capLatencyNs(CAP_SIG_INT, false), (unsigned long)capLatencyNs(CAP_SIG_INT, true),
      (unsigned long)capSoftFailTotal);
  out("\"ntp\":{\"served_total\":%lu,\"dropped_total\":%lu,\"malformed_total\":%lu,"
      "\"t2_int_total\":%lu,\"t2_poll_total\":%lu,\"t2_late_last_us\":%lu,\"t2_late_sum_us\":%llu,"
      "\"mutex_fallback_total\":%lu,\"rate_limited_total\":%lu,\"global_drop_total\":%lu,"
      "\"kod_total\":%lu,\"auth_ok_total\":%lu,\"auth_fail_total\":%lu,\"auth_keys\":%d,"
      "\"tx_comp_us\":%ld,\"tx_last_us\":%ld,\"tx_slow_total\":%lu},",
      (unsigned long)ntpServedTotal, (unsigned long)ntpDroppedTotal, (unsigned long)ntpMalformedTotal,
      (unsigned long)ntpT2IntTotal, (unsigned long)ntpT2PollTotal, (unsigned long)ntpLateLastUs,
      (unsigned long long)ntpLateSumUs, (unsigned long)ptFallbackCount,
      (unsigned long)ntpRateLimitedTotal, (unsigned long)ntpGlobalDropTotal, (unsigned long)ntpKodTotal,
      (unsigned long)ntpAuthOkTotal, (unsigned long)ntpAuthFailTotal, (int)NTP_KEY_COUNT,
      (long)ntpTxCompUs, (long)ntpTxLastUs, (unsigned long)ntpTxSlowTotal);
  out("\"seconds_in_state\":{");
  for (int i = 0; i < SYNC_STATE_COUNT; i++)
    out("%s\"%s\":%lu", i ? "," : "", SYNC_STATE_NAMES[i], (unsigned long)secondsInState[i]);
  out("}}\n");
}

static void metric(const char* name, const char* type, const char* help, double v) {
  out("# HELP esp32ntp_%s %s\n# TYPE esp32ntp_%s %s\nesp32ntp_%s %.10g\n", name, help, name, type, name, v);
}

static void buildMetrics(const ServerStatus& st, const GpsSnapshot& g) {
  httpLen = 0;
  metric("uptime_seconds",          "gauge", "Seconds since boot", millis() / 1000.0);
  metric("stratum",                 "gauge", "NTP stratum served", st.stratum);
  metric("leap_indicator",          "gauge", "NTP leap indicator served", st.li);
  metric("root_dispersion_seconds", "gauge", "NTP root dispersion served", st.rootDisp / 65536.0);
  metric("root_delay_seconds",      "gauge", "NTP root delay served", st.rootDelay / 65536.0);
  metric("holdover",                "gauge", "1 while coasting on the learned rate after PPS loss", st.holdover);
  metric("anchor_age_seconds",      "gauge", "Time since the last time anchor", st.anchorAgeUs / 1e6);
  metric("pps_locked",              "gauge", "1 while PPS is qualified", st.ppsLocked);
  metric("pps_residual_seconds",    "gauge", "Last PPS interval minus 1 s, in esp_timer time", st.ppsResidUs / 1e6);
  metric("oscillator_rate_error_ppm", "gauge", "Learned esp_timer rate error vs PPS", st.rateErrPpb / 1000.0);
  metric("oscillator_rate_valid",   "gauge", "1 when the learned rate is applied", st.rateValid);
  metric("gnss_nmea_valid",         "gauge", "1 while NMEA date and time are valid", g.valid);
  metric("gnss_fix_type",           "gauge", "NAV-STATUS gpsFix (0 none, 2 2D, 3 3D, 5 time)", g.gpsFix);
  metric("gnss_fix_ok",             "gauge", "NAV-STATUS gpsFixOk", g.gpsFixOk);
  metric("gnss_satellites",         "gauge", "Satellites used (NMEA)", g.satellites);
  metric("gnss_hdop",               "gauge", "Horizontal dilution of precision", g.hdop);
  metric("gnss_time_accuracy_seconds", "gauge", "NAV-CLOCK tAcc", g.tAcc / 1e9);
  metric("gnss_clock_bias_seconds", "gauge", "NAV-CLOCK clkB", g.clkB / 1e9);
  metric("gnss_clock_drift",        "gauge", "NAV-CLOCK clkD in s/s", g.clkD / 1e9);
  metric("gnss_jamming_state",      "gauge", "MON-RF jamming (0 unknown, 1 ok, 2 warning, 3 critical)", g.jammingState);
  metric("gnss_antenna_status",     "gauge", "MON-RF antenna (2 ok, 3 short, 4 open)", g.antStatus);
  metric("gnss_stationary_model",   "gauge", "1 when the stationary dynamic model was acknowledged", ubxStationaryOk);
  metric("gnss_leap_seconds",       "gauge", "GPS-UTC leap seconds", g.leapS);
  metric("gnss_spoof_det_state",    "gauge", "NAV-STATUS spoofDetState (0 unknown, 1 none, 2 indicated, 3 multiple)", g.spoofDetState);
  metric("guard_alarm",             "gauge", "GNSS alarm bits (1 jam, 2 spoof, 4 position, 8 time)", st.alarm);
  metric("guard_position_deviation_meters", "gauge", "Distance from the learned reference position", posDeviationM);
  metric("guard_position_ref_learned", "gauge", "1 once the reference position is learned", posRefReady);
  metric("net_offset_seconds",      "gauge", "Network time minus served time at the last check (GPS mode)", netOffsetValid ? netOffsetUs / 1e6 : 0.0);
  metric("net_offset_valid",        "gauge", "1 when net_offset_seconds is from a check while on GPS", netOffsetValid);
  metric("net_delay_seconds",       "gauge", "Round trip of the last network time query", netDelayUs / 1e6);
  metric("net_queries_total",       "counter", "Network time queries sent", netQueriesTotal);
  metric("net_fail_total",          "counter", "Network time queries without a valid reply", netFailTotal);
  metric("capture_mcpwm",           "gauge", "1 when PPS is stamped by MCPWM hardware capture", capPpsActive);
  metric("pps_isr_latency_seconds", "gauge", "ISR latency of the last PPS edge (removed by capture)", capLatencyNs(CAP_SIG_PPS, false) / 1e9);
  metric("pps_isr_latency_max_seconds", "gauge", "Maximum PPS ISR latency since boot", capLatencyNs(CAP_SIG_PPS, true) / 1e9);
  metric("intn_isr_latency_seconds", "gauge", "ISR latency of the last W5500 INTn edge (removed by capture)", capLatencyNs(CAP_SIG_INT, false) / 1e9);
  metric("pps_edges_total",         "counter", "PPS edges seen", ppsEdgesTotal);
  metric("pps_rejected_total",      "counter", "PPS edges rejected as off-grid", ppsRejectedTotal);
  metric("pps_locks_total",         "counter", "PPS lock acquisitions", ppsLocksTotal);
  metric("holdover_entries_total",  "counter", "Holdover entries", holdoverEntriesTotal);
  metric("nmea_epoch_reject_total", "counter", "NMEA epochs not used as PPS anchor (stale or inconsistent)", nmeaEpochRejectTotal);
  metric("ntp_served_total",        "counter", "NTP replies sent", ntpServedTotal);
  metric("ntp_dropped_total",       "counter", "NTP requests dropped (mode or version)", ntpDroppedTotal);
  metric("ntp_malformed_total",     "counter", "UDP datagrams on port 123 with wrong size", ntpMalformedTotal);
  metric("ntp_t2_int_total",        "counter", "Replies with T2 from the W5500 INTn stamp", ntpT2IntTotal);
  metric("ntp_t2_poll_total",       "counter", "Replies with T2 from polling", ntpT2PollTotal);
  metric("ntp_t2_late_seconds_sum", "counter", "Sum of poll+SPI latency of INTn-stamped requests", ntpLateSumUs / 1e6);
  metric("time_mutex_fallback_total", "counter", "timingMutex timeouts while reading the time", ptFallbackCount);
  metric("ntp_rate_limited_total",  "counter", "Requests over the per-client rate limit", ntpRateLimitedTotal);
  metric("ntp_global_drop_total",   "counter", "Requests dropped by the global rate limit", ntpGlobalDropTotal);
  metric("ntp_kod_total",           "counter", "KoD RATE replies sent", ntpKodTotal);
  metric("ntp_auth_ok_total",       "counter", "Authenticated (AES-CMAC) replies", ntpAuthOkTotal);
  metric("ntp_auth_fail_total",     "counter", "Requests with unknown key, bad MAC, or missing auth", ntpAuthFailTotal);
  metric("ntp_tx_compensation_seconds", "gauge", "T3 compensation (stamp to SEND_OK)", ntpTxCompUs / 1e6);
  metric("ntp_tx_slow_total",       "counter", "Replies whose send took longer than TXCOMP_MAX_US (ARP)", ntpTxSlowTotal);
  metric("http_requests_total",     "counter", "HTTP requests handled", httpRequestsTotal);
  metric("http_denied_total",       "counter", "HTTP connections refused (allowlist or rate)", httpDeniedTotal);
  out("# HELP esp32ntp_state_seconds_total Seconds spent in each sync state\n"
      "# TYPE esp32ntp_state_seconds_total counter\n");
  for (int i = 0; i < SYNC_STATE_COUNT; i++)
    out("esp32ntp_state_seconds_total{state=\"%s\"} %lu\n", SYNC_STATE_NAMES[i], (unsigned long)secondsInState[i]);
  out("# HELP esp32ntp_state Current sync state (1 = active)\n# TYPE esp32ntp_state gauge\n");
  for (int i = 0; i < SYNC_STATE_COUNT; i++)
    out("esp32ntp_state{state=\"%s\"} %d\n", SYNC_STATE_NAMES[i], st.state == i ? 1 : 0);
}

static bool pathIs(const char* path, const char* want) {
  const size_t n = strlen(want);
  return strncmp(path, want, n) == 0 && (path[n] == ' ' || path[n] == '?' || path[n] == '\0');
}

static void httpReply(EthernetClient& c, const char* status, const char* type) {
  char hdr[160];
  const int n = snprintf(hdr, sizeof(hdr),
                         "HTTP/1.1 %s\r\nContent-Type: %s\r\nContent-Length: %u\r\n"
                         "Cache-Control: no-store\r\nConnection: close\r\n\r\n",
                         status, type, (unsigned)httpLen);
  c.write((const uint8_t*)hdr, (size_t)n);
  if (httpLen) c.write((const uint8_t*)httpBody, httpLen);
}

static bool httpAllowed(const IPAddress& ip) {
  const uint32_t a = ((uint32_t)ip[0] << 24) | ((uint32_t)ip[1] << 16) | ((uint32_t)ip[2] << 8) | ip[3];
  for (const auto& e : HTTP_ALLOW) {
    const uint32_t net  = ((uint32_t)e[0] << 24) | ((uint32_t)e[1] << 16) | ((uint32_t)e[2] << 8) | e[3];
    const uint32_t mask = e[4] == 0 ? 0 : 0xFFFFFFFFUL << (32 - e[4]);
    if ((a & mask) == (net & mask)) return true;
  }
  return false;
}

// Called from ntpTask every loop; returns immediately when no client is waiting
static void httpPoll() {
  if (!HTTP_ENABLED) return;
  static uint32_t lastMs = 0;
  if (millis() - lastMs < HTTP_MIN_INTERVAL_MS) return;   // waiting clients stay queued in the W5500
  EthernetClient c = httpServer.available();
  if (!c) return;
  lastMs = millis();
  c.setConnectionTimeout(HTTP_CLOSE_TIMEOUT_MS);
  if (!httpAllowed(c.remoteIP())) {
    httpDeniedTotal++;
    c.stop();
    return;
  }

  // Request line only ("GET /path HTTP/1.1"); the rest of the request is ignored
  char line[96];
  size_t n = 0;
  const uint32_t t0 = millis();
  while (n < sizeof(line) - 1 && millis() - t0 < HTTP_READ_TIMEOUT_MS) {
    const int ch = c.read();
    if (ch < 0) { vTaskDelay(1); continue; }
    if (ch == '\n') break;
    if (ch != '\r') line[n++] = (char)ch;
  }
  line[n] = '\0';
  httpRequestsTotal++;

  if (strncmp(line, "GET ", 4) != 0) {
    httpLen = 0;
    out("method not allowed\n");
    httpReply(c, "405 Method Not Allowed", "text/plain");
  } else {
    const char* path = line + 4;
    const bool wantJson    = pathIs(path, "/api/status") || pathIs(path, "/");
    const bool wantMetrics = pathIs(path, "/metrics");
    if (wantJson || wantMetrics) {
      const ServerStatus st = computeServerStatus();
      GpsSnapshot g = {};
      if (xSemaphoreTake(gpsMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
        g = gpsSnap;
        xSemaphoreGive(gpsMutex);
      }
      if (wantJson) { buildJson(st, g);    httpReply(c, "200 OK", "application/json"); }
      else          { buildMetrics(st, g); httpReply(c, "200 OK", "text/plain; version=0.0.4"); }
    } else {
      httpLen = 0;
      out("not found — try /api/status or /metrics\n");
      httpReply(c, "404 Not Found", "text/plain; charset=utf-8");
    }
  }
  c.stop();
}
