// =============================================================================
// ntp_server.h — Core 0: NTP replies (RFC 5905), rate limiting + KoD (RFC 8633),
// AES-CMAC authentication (RFC 8573), W5500 INTn stamp, network time, HTTP
//
// Request path:
//   size 48 (plain) or 68 (key ID + AES-CMAC) → mode 3, VN 1-4 → rate limit →
//   MAC check → reply. Anything else is counted and dropped.
//
// Timestamps:
//   T2  W5500 INTn edge (MCPWM capture or GPIO ISR, see capture.h), else polling
//   T3  stamp + measured stamp→SEND_OK time of earlier replies (TX compensation)
// =============================================================================
#pragma once
#include <esp_task_wdt.h>
#include "globals.h"
#include "timebase.h"
#include "status.h"
#include "capture.h"
#include "ratelimit.h"
#include "ntp_auth.h"
#include "net_time.h"
#include "http_status.h"

static uint64_t t2IntUs  = 0;   // stamp consumed for the current request (ntpTask only)
static uint32_t t2LateUs = 0;   // poll+SPI latency of that request (diagnostics)

// --- Packet helpers --------------------------------------------------------------

static void writeU32BE(uint8_t* buf, int off, uint32_t v) {
  buf[off + 0] = (v >> 24) & 0xFF;
  buf[off + 1] = (v >> 16) & 0xFF;
  buf[off + 2] = (v >>  8) & 0xFF;
  buf[off + 3] =  v        & 0xFF;
}

static void writeU64BE(uint8_t* buf, int off, uint64_t v) {
  for (int i = 0; i < 8; i++)
    buf[off + i] = (v >> (56 - 8 * i)) & 0xFF;
}

static uint64_t preciseTimeToNtp64(const PreciseTime& pt) {
  const uint64_t sec1900 = pt.seconds + (uint64_t)NTP_EPOCH_1900;
  const uint32_t frac    = (uint32_t)(((uint64_t)pt.microseconds * 4294967296ULL) / 1000000ULL);
  return (sec1900 << 32) | frac;
}

// --- Transmit timestamp compensation ----------------------------------------------
// Tracks the fast path (no ARP) from T3 stamp to SEND_OK: falls quickly, rises slowly.
// Separate values for plain and authenticated replies (CMAC adds time).
static int32_t txComp[2]    = { 0, 0 };
static bool    txCompInit[2] = { false, false };

static void txCompUpdate(int which, int32_t sampleUs) {
  if (sampleUs < 0 || sampleUs > TXCOMP_MAX_US) return;   // ARP or preemption: ignore
  int32_t& c = txComp[which];
  if (!txCompInit[which])  { c = sampleUs; txCompInit[which] = true; }
  else if (sampleUs < c)   c += (sampleUs - c) / 4 - 1;   // -1: make sure it reaches the minimum
  else                     c += (sampleUs - c) / 32;
  if (c < 0) c = 0;
  if (which == 0) ntpTxCompUs = c;
}

// --- NTP response ---------------------------------------------------------------

static uint8_t ntpPacketBuffer[NTP_AUTH_PACKET_SIZE];

static void sendNtpResponse(IPAddress remoteIp, uint16_t remotePort, const uint8_t* request, const NtpKey* key) {
  // Receive timestamp first — INTn arrival stamp if available, otherwise now
  const PreciseTime recvTime = (t2IntUs != 0) ? getPreciseTimeAtSafe(t2IntUs) : getPreciseTimeSafe();
  const ServerStatus st = computeServerStatus();

  memset(ntpPacketBuffer, 0, sizeof(ntpPacketBuffer));
  ntpPacketBuffer[0] = (st.li << 6) | (((request[0] >> 3) & 0x07) << 3) | 4;  // LI | VN=echo | Mode=4 (server)
  ntpPacketBuffer[1] = st.stratum;
  ntpPacketBuffer[2] = request[2] ? request[2] : 4;   // poll: echo the client's (RFC 5905 §7.3)
  ntpPacketBuffer[3] = st.precision;
  writeU32BE(ntpPacketBuffer,  4, st.rootDelay);
  writeU32BE(ntpPacketBuffer,  8, st.rootDisp);
  memcpy(&ntpPacketBuffer[12], st.refid, 4);
  writeU64BE(ntpPacketBuffer, 16, (st.refSec + NTP_EPOCH_1900) << 32);   // Reference: last anchor second
  memcpy(&ntpPacketBuffer[24], &request[40], 8);                        // Origin = client transmit
  writeU64BE(ntpPacketBuffer, 32, preciseTimeToNtp64(recvTime));

  // Transmit: stamp now, dated forward by the measured time until the W5500 has sent it
  const int      which   = key ? 1 : 0;
  const uint64_t stampUs = esp_timer_get_time();
  const PreciseTime xmitTime = getPreciseTimeAtSafe(stampUs + (uint64_t)txComp[which]);
  writeU64BE(ntpPacketBuffer, 40, preciseTimeToNtp64(xmitTime));

  size_t len = NTP_PACKET_SIZE;
  if (key) {
    if (!ntpSignReply(*key, ntpPacketBuffer)) { ntpAuthFailTotal++; return; }
    len = NTP_AUTH_PACKET_SIZE;
  }

  ntpServerUDP.beginPacket(remoteIp, remotePort);
  ntpServerUDP.write(ntpPacketBuffer, len);
  const bool sent = ntpServerUDP.endPacket();             // returns after SEND_OK
  const int32_t txUs = (int32_t)(esp_timer_get_time() - stampUs);
  if (sent) {
    ntpTxLastUs = txUs;
    if (txUs > TXCOMP_MAX_US) ntpTxSlowTotal++;   // T3 of this reply is early by about txUs
    txCompUpdate(which, txUs);
  }

  ntpServedTotal++;
  if (key) ntpAuthOkTotal++;
  if (t2IntUs) { ntpT2IntTotal++; ntpLateLastUs = t2LateUs; ntpLateSumUs += t2LateUs; }
  else         { ntpT2PollTotal++; }

  if (DEBUG_MODE)
    Serial.printf("[NTP] → %s:%u  st=%u li=%u disp=0x%04X tAcc=%uns %s t2=%s late=%uus tx+%dus (took %dus)%s\n",
                  remoteIp.toString().c_str(), remotePort,
                  st.stratum, st.li, (unsigned)st.rootDisp, (unsigned)st.tAccNs,
                  SYNC_STATE_NAMES[st.state], t2IntUs ? "INT" : "poll", (unsigned)t2LateUs,
                  (int)txComp[which], (int)txUs, key ? " auth" : "");
}

// Kiss-o'-Death RATE (RFC 5905 §7.4): stratum 0, refid "RATE", same size as the request
static void sendKod(IPAddress remoteIp, uint16_t remotePort, const uint8_t* request) {
  uint8_t k[NTP_PACKET_SIZE] = {};
  k[0] = (3 << 6) | (((request[0] >> 3) & 0x07) << 3) | 4;   // LI 3, VN echo, mode 4
  k[1] = 0;                                                  // stratum 0 = kiss
  k[2] = request[2];
  k[3] = NTP_PREC_GPS;
  memcpy(&k[12], "RATE", 4);
  memcpy(&k[24], &request[40], 8);                           // origin = client transmit
  const uint64_t now = preciseTimeToNtp64(getPreciseTimeSafe());
  writeU64BE(k, 32, now);
  writeU64BE(k, 40, now);
  ntpServerUDP.beginPacket(remoteIp, remotePort);
  ntpServerUDP.write(k, sizeof(k));
  ntpServerUDP.endPacket();
  ntpKodTotal++;
}

static void handleNtpDatagram(int packetSize) {
  if (packetSize != NTP_PACKET_SIZE && packetSize != NTP_AUTH_PACKET_SIZE) {
    ntpServerUDP.flush();
    ntpMalformedTotal++;
    if (DEBUG_MODE) Serial.printf("[NTP] Discarded packet of %d B\n", packetSize);
    return;
  }
  const IPAddress remoteIp   = ntpServerUDP.remoteIP();
  const uint16_t  remotePort = ntpServerUDP.remotePort();
  uint8_t req[NTP_AUTH_PACKET_SIZE];
  if (ntpServerUDP.read(req, packetSize) != packetSize) { ntpMalformedTotal++; return; }

  const uint8_t reqVn   = (req[0] >> 3) & 0x07;
  const uint8_t reqMode =  req[0]       & 0x07;
  if (reqMode != 3 || reqVn < 1 || reqVn > 4) {   // RFC 5905 §9.2: only client requests, VN 1-4
    ntpDroppedTotal++;
    if (DEBUG_MODE) Serial.printf("[NTP] Dropped: mode=%u vn=%u\n", reqMode, reqVn);
    return;
  }
  if (remotePort == 0) { ntpDroppedTotal++; return; }

  // Rate limit before any crypto work
  const RlResult rl = rateLimitCheck(remoteIp, millis());
  if (rl == RL_DROP) return;
  if (rl == RL_KOD) {
    if (packetSize == NTP_PACKET_SIZE) sendKod(remoteIp, remotePort, req);   // no unauthenticated KoD for auth clients
    if (DEBUG_MODE) Serial.printf("[NTP] Rate limit: %s\n", remoteIp.toString().c_str());
    return;
  }

  const NtpKey* key = nullptr;
  if (packetSize == NTP_AUTH_PACKET_SIZE) {
    key = ntpVerifyRequest(req);
    if (!key) {
      ntpAuthFailTotal++;
      if (DEBUG_MODE) Serial.printf("[NTP] Auth failed: %s key %lu\n", remoteIp.toString().c_str(),
                                    (unsigned long)be32(&req[48]));
      return;
    }
  } else if (NTP_AUTH_REQUIRED) {
    ntpAuthFailTotal++;
    return;
  }
  sendNtpResponse(remoteIp, remotePort, req, key);
}

// =============================================================================
// W5500 INTn — raw SPI access (VDM frame: addr[16] | ctrl[BSB<<3, RWB<<2] | data)
// Common block BSB=0; socket n register block BSB=4n+1.
// =============================================================================

static int8_t ethIntSocket = -1;   // W5500 socket index of the NTP UDP socket, -1 = INT unused

static uint8_t w5500Read(uint16_t addr, uint8_t bsb) {
  SPI.beginTransaction(SPISettings(ETH_SPI_FREQ, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_ETH_CS, LOW);
  SPI.transfer(addr >> 8);
  SPI.transfer(addr & 0xFF);
  SPI.transfer((uint8_t)(bsb << 3));            // RWB=0 (read), OM=00 (VDM)
  const uint8_t v = SPI.transfer(0);
  digitalWrite(PIN_ETH_CS, HIGH);
  SPI.endTransaction();
  return v;
}

static void w5500Write(uint16_t addr, uint8_t bsb, uint8_t v) {
  SPI.beginTransaction(SPISettings(ETH_SPI_FREQ, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_ETH_CS, LOW);
  SPI.transfer(addr >> 8);
  SPI.transfer(addr & 0xFF);
  SPI.transfer((uint8_t)((bsb << 3) | 0x04));   // RWB=1 (write), OM=00 (VDM)
  SPI.transfer(v);
  digitalWrite(PIN_ETH_CS, HIGH);
  SPI.endTransaction();
}

static void setupEthInterrupt() {
  // Guard: VERSIONR (0x0039) of a W5500 reads 0x04 — otherwise raw framing is wrong, keep polled T2
  if (w5500Read(0x0039, 0) != 0x04) {
    if (DEBUG_MODE) Serial.println("[ETH] INT: VERSIONR != 0x04 — T2 stays polled");
    return;
  }
  // Find the socket the library opened for UDP port NTP_PORT (Sn_SR==0x22 SOCK_UDP, Sn_PORT)
  for (uint8_t n = 0; n < 8; n++) {
    const uint8_t  bsb  = 4 * n + 1;
    const uint16_t port = ((uint16_t)w5500Read(0x0004, bsb) << 8) | w5500Read(0x0005, bsb);
    if (w5500Read(0x0003, bsb) == 0x22 && port == NTP_PORT) { ethIntSocket = n; break; }
  }
  if (ethIntSocket < 0) {
    if (DEBUG_MODE) Serial.println("[ETH] INT: NTP socket not found — T2 stays polled");
    return;
  }
  const uint8_t bsb = 4 * ethIntSocket + 1;
  w5500Write(0x002C, bsb, 0x04);                          // Sn_IMR: RECV only
  w5500Write(0x0002, bsb, 0x04);                          // Sn_IR : clear pending RECV (write-1-to-clear)
  w5500Write(0x0018, 0, (uint8_t)(1 << ethIntSocket));    // SIMR  : only this socket may drive INTn
  if (!capIntActive) {                                    // MCPWM capture already listens on the pin
    pinMode(PIN_ETH_INT, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_ETH_INT), handleEthInterrupt, FALLING);
  }
  if (DEBUG_MODE) Serial.printf("[ETH] INT: socket %d, GPIO %d armed (%s)\n", ethIntSocket, PIN_ETH_INT,
                                capIntActive ? "MCPWM capture" : "GPIO ISR");
}

// =============================================================================
// NTP TASK — Core 0. Owns every W5500 access after setup (NTP, network time, HTTP).
// =============================================================================

void ntpTask(void* param) {
  if (DEBUG_MODE) Serial.println("[ntpTask] Started");

  ntpServerUDP.begin(NTP_PORT);
  setupEthInterrupt();
  if (HTTP_ENABLED) httpServer.begin();
  netBegin();   // DNS lookup (blocking, once) — before the watchdog is armed
  if (DEBUG_MODE) Serial.printf("[NTP] Listening on UDP %d, %d auth key(s)%s, status on http://%s:%d/api/status\n",
                                NTP_PORT, (int)NTP_KEY_COUNT, NTP_AUTH_REQUIRED ? " (required)" : "",
                                ethIpStr, HTTP_PORT);

  esp_task_wdt_add(NULL);

  for (;;) {
    esp_task_wdt_reset();

    const int packetSize = ntpServerUDP.parsePacket();
    t2IntUs = 0; t2LateUs = 0;
    if (packetSize > 0 && ethIntSocket >= 0) {
      // Consume-once: take the INTn arrival stamp, then re-arm INTn (clear RECV) for the next datagram
      const uint64_t nowUs = esp_timer_get_time();
      uint64_t s;
      portENTER_CRITICAL(&ethIntMux);
      s = lastEthIntMicros;
      lastEthIntMicros = 0;
      portEXIT_CRITICAL(&ethIntMux);
      if (s != 0 && (nowUs - s) < ETH_INT_MAX_AGE_US) { t2IntUs = s; t2LateUs = (uint32_t)(nowUs - s); }
      w5500Write(0x0002, (uint8_t)(4 * ethIntSocket + 1), 0x04);   // Sn_IR: clear RECV
    }

    if (packetSize > 0) {
      handleNtpDatagram(packetSize);
    } else {
      // Only when no NTP datagram was handled in this iteration
      httpPoll();

      static uint8_t q = 0;   // keeps the last value if the mutex is busy
      if (xSemaphoreTake(timingMutex, pdMS_TO_TICKS(1)) == pdTRUE) {
        q = timingState.quality;
        xSemaphoreGive(timingMutex);
      }
      netService(q);
    }

    vTaskDelay(pdMS_TO_TICKS(1));
  }
}
