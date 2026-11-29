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
// No position data is exposed. There is no authentication: keep port 80 in the LAN.
// =============================================================================
#pragma once
#include <stdarg.h>
#include "globals.h"
#include "status.h"

static EthernetServer httpServer(HTTP_PORT);

static char   httpBody[6144];   // /metrics is ≈4.5 KB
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

static void buildJson(const ServerStatus& st, const GpsSnapshot& g) {
  httpLen = 0;
  out("{\"uptime_s\":%lu,\"state\":\"%s\",\"stratum\":%u,\"leap_indicator\":%u,"
      "\"root_dispersion_us\":%lu,\"precision_log2\":%d,\"refid\":\"%.4s\",",
      (unsigned long)(millis() / 1000), SYNC_STATE_NAMES[st.state], st.stratum, st.li,
      (unsigned long)rootDispUs(st.rootDisp), (int)(int8_t)st.precision, st.refid);
  out("\"holdover\":{\"active\":%s,\"anchor_age_ms\":%llu,\"max_s\":%d,\"entries_total\":%lu},",
      st.holdover ? "true" : "false", (unsigned long long)(st.anchorAgeUs / 1000ULL),
      HOLDOVER_MAX_S, (unsigned long)holdoverEntriesTotal);
  out("\"pps\":{\"locked\":%s,\"last_residual_us\":%ld,\"rate_ppb\":%ld,\"rate_valid\":%s,"
      "\"edges_total\":%lu,\"rejected_total\":%lu,\"locks_total\":%lu},",
      st.ppsLocked ? "true" : "false", (long)st.ppsResidUs, (long)st.rateErrPpb,
      st.rateValid ? "true" : "false", (unsigned long)ppsEdgesTotal,
      (unsigned long)ppsRejectedTotal, (unsigned long)ppsLocksTotal);
  out("\"gnss\":{\"nmea_valid\":%s,\"fix\":%u,\"fix_ok\":%s,\"satellites\":%u,\"hdop\":%.2f,"
      "\"tacc_ns\":%lu,\"clk_bias_ns\":%ld,\"clk_drift_ns_per_s\":%ld,\"facc_ps_per_s\":%lu,"
      "\"leap_seconds\":%d,\"leap_valid\":%s,\"ls_change\":%d,\"time_to_ls_event_s\":%ld,"
      "\"jamming\":%u,\"antenna\":%u,\"stationary_model\":%s,\"ubx_config\":\"%s\"},",
      g.valid ? "true" : "false", g.gpsFix, g.gpsFixOk ? "true" : "false", g.satellites, g.hdop,
      (unsigned long)g.tAcc, (long)g.clkB, (long)g.clkD, (unsigned long)g.fAcc,
      g.leapS, g.leapSValid ? "true" : "false", g.lsChange, (long)g.timeToLsEvent,
      g.jammingState, g.antStatus, ubxStationaryOk ? "true" : "false", ubxCfgName(ubxCfgMethod));
  out("\"ntp\":{\"served_total\":%lu,\"dropped_total\":%lu,\"malformed_total\":%lu,"
      "\"t2_int_total\":%lu,\"t2_poll_total\":%lu,\"t2_late_last_us\":%lu,\"t2_late_sum_us\":%llu,"
      "\"mutex_fallback_total\":%lu},",
      (unsigned long)ntpServedTotal, (unsigned long)ntpDroppedTotal, (unsigned long)ntpMalformedTotal,
      (unsigned long)ntpT2IntTotal, (unsigned long)ntpT2PollTotal, (unsigned long)ntpLateLastUs,
      (unsigned long long)ntpLateSumUs, (unsigned long)ptFallbackCount);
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
  metric("pps_edges_total",         "counter", "PPS edges seen", ppsEdgesTotal);
  metric("pps_rejected_total",      "counter", "PPS edges rejected as off-grid", ppsRejectedTotal);
  metric("pps_locks_total",         "counter", "PPS lock acquisitions", ppsLocksTotal);
  metric("holdover_entries_total",  "counter", "Holdover entries", holdoverEntriesTotal);
  metric("ntp_served_total",        "counter", "NTP replies sent", ntpServedTotal);
  metric("ntp_dropped_total",       "counter", "NTP requests dropped (mode or version)", ntpDroppedTotal);
  metric("ntp_malformed_total",     "counter", "UDP datagrams on port 123 with wrong size", ntpMalformedTotal);
  metric("ntp_t2_int_total",        "counter", "Replies with T2 from the W5500 INTn stamp", ntpT2IntTotal);
  metric("ntp_t2_poll_total",       "counter", "Replies with T2 from polling", ntpT2PollTotal);
  metric("ntp_t2_late_seconds_sum", "counter", "Sum of poll+SPI latency of INTn-stamped requests", ntpLateSumUs / 1e6);
  metric("time_mutex_fallback_total", "counter", "timingMutex timeouts while reading the time", ptFallbackCount);
  metric("http_requests_total",     "counter", "HTTP requests handled", httpRequestsTotal);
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

// Called from ntpTask every loop; returns immediately when no client is waiting
static void httpPoll() {
  EthernetClient c = httpServer.available();
  if (!c) return;
  c.setConnectionTimeout(HTTP_CLOSE_TIMEOUT_MS);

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
