// =============================================================================
// ntp_server.h — Core 0: NTP replies (RFC 5905), W5500 INTn stamp, NTP fallback
// =============================================================================
#pragma once
#include "globals.h"
#include "timebase.h"
#include "status.h"
#include "http_status.h"

// W5500 INTn ISR — arrival time of the last datagram (esp_timer µs), 0 = none
static volatile uint64_t lastEthIntMicros = 0;
static volatile uint32_t ethIntCount      = 0;
static portMUX_TYPE      ethIntMux        = portMUX_INITIALIZER_UNLOCKED;
static uint64_t          t2IntUs          = 0;   // stamp consumed for the current request (ntpTask only)
static uint32_t          t2LateUs         = 0;   // poll+SPI latency of that request (diagnostics)

void IRAM_ATTR handleEthInterrupt() {
  const uint64_t now = esp_timer_get_time();
  portENTER_CRITICAL_ISR(&ethIntMux);
  lastEthIntMicros = now;
  ethIntCount++;
  portEXIT_CRITICAL_ISR(&ethIntMux);
}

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

// --- NTP response ---------------------------------------------------------------

static uint8_t ntpPacketBuffer[NTP_PACKET_SIZE];

static void sendNtpResponse(IPAddress remoteIp, uint16_t remotePort, const uint8_t* request) {
  // Receive timestamp first — INTn arrival stamp if available, otherwise now
  const PreciseTime recvTime = (t2IntUs != 0) ? getPreciseTimeAtSafe(t2IntUs) : getPreciseTimeSafe();
  const ServerStatus st = computeServerStatus();

  memset(ntpPacketBuffer, 0, NTP_PACKET_SIZE);
  ntpPacketBuffer[0] = (st.li << 6) | (((request[0] >> 3) & 0x07) << 3) | 4;  // LI | VN=echo | Mode=4 (server)
  ntpPacketBuffer[1] = st.stratum;
  ntpPacketBuffer[2] = 4;                     // Poll exponent (informational)
  ntpPacketBuffer[3] = st.precision;
  writeU32BE(ntpPacketBuffer,  4, 0);         // Root delay (0: direct GPS)
  writeU32BE(ntpPacketBuffer,  8, st.rootDisp);
  memcpy(&ntpPacketBuffer[12], st.refid, 4);
  writeU64BE(ntpPacketBuffer, 16, (st.refSec + NTP_EPOCH_1900) << 32);   // Reference: last anchor second
  memcpy(&ntpPacketBuffer[24], &request[40], 8);                        // Origin = client transmit
  writeU64BE(ntpPacketBuffer, 32, preciseTimeToNtp64(recvTime));

  const PreciseTime xmitTime = getPreciseTimeSafe();                    // Transmit: as late as possible
  writeU64BE(ntpPacketBuffer, 40, preciseTimeToNtp64(xmitTime));

  ntpServerUDP.beginPacket(remoteIp, remotePort);
  ntpServerUDP.write(ntpPacketBuffer, NTP_PACKET_SIZE);
  ntpServerUDP.endPacket();

  ntpServedTotal++;
  if (t2IntUs) { ntpT2IntTotal++; ntpLateLastUs = t2LateUs; ntpLateSumUs += t2LateUs; }
  else         { ntpT2PollTotal++; }

  if (DEBUG_MODE)
    Serial.printf("[NTP] → %s:%u  st=%u li=%u disp=0x%04X tAcc=%uns %s t2=%s late=%uus\n",
                  remoteIp.toString().c_str(), remotePort,
                  st.stratum, st.li, (unsigned)st.rootDisp, (unsigned)st.tAccNs,
                  SYNC_STATE_NAMES[st.state], t2IntUs ? "INT" : "poll", (unsigned)t2LateUs);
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
  pinMode(PIN_ETH_INT, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ETH_INT), handleEthInterrupt, FALLING);
  if (DEBUG_MODE) Serial.printf("[ETH] INT: socket %d, GPIO %d armed\n", ethIntSocket, PIN_ETH_INT);
}

// =============================================================================
// NTP TASK — Core 0. Owns every W5500 access after setup (NTP, fallback, HTTP).
// =============================================================================

void ntpTask(void* param) {
  if (DEBUG_MODE) Serial.println("[ntpTask] Started");

  ntpClient.begin();
  ntpClient.setTimeOffset(0);
  ntpClient.forceUpdate();

  ntpServerUDP.begin(NTP_PORT);
  setupEthInterrupt();
  httpServer.begin();
  if (DEBUG_MODE) Serial.printf("[NTP] Listening on UDP %d, status on http://%s:%d/api/status\n",
                                NTP_PORT, ethIpStr, HTTP_PORT);

  // Seed from fallback NTP so the clock is usable before GPS fix
  if (ntpClient.isTimeSet()) {
    if (xSemaphoreTake(timingMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      if (timingState.quality < 2) {
        timingState.unixSec     = ntpClient.getEpochTime();
        timingState.microsAtPps = esp_timer_get_time();
        timingState.quality     = 1;
      }
      xSemaphoreGive(timingMutex);
      if (DEBUG_MODE) Serial.printf("[NTP] Seeded: %lu\n", (unsigned long)ntpClient.getEpochTime());
    }
  }

  unsigned long lastNtpSync = millis();

  for (;;) {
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
    if (packetSize == NTP_PACKET_SIZE) {
      const IPAddress remoteIp   = ntpServerUDP.remoteIP();
      const uint16_t  remotePort = ntpServerUDP.remotePort();
      uint8_t req[NTP_PACKET_SIZE];
      ntpServerUDP.read(req, NTP_PACKET_SIZE);
      const uint8_t reqVn   = (req[0] >> 3) & 0x07;
      const uint8_t reqMode =  req[0]       & 0x07;
      if (reqMode == 3 && reqVn >= 1 && reqVn <= 4) {   // RFC 5905 §9.2: only client requests (mode 3), VN 1-4
        sendNtpResponse(remoteIp, remotePort, req);
      } else {
        ntpDroppedTotal++;
        if (DEBUG_MODE) Serial.printf("[NTP] Dropped: mode=%u vn=%u\n", reqMode, reqVn);
      }
    } else if (packetSize > 0) {
      ntpServerUDP.flush();
      ntpMalformedTotal++;
      if (DEBUG_MODE) Serial.printf("[NTP] Discarded malformed packet (%d B)\n", packetSize);
    }

    // Status endpoint — only when no NTP datagram was handled in this iteration
    if (packetSize <= 0) httpPoll();

    // Fallback NTP sync — only when GPS unavailable, 60 s interval
    uint8_t q = 0;
    if (xSemaphoreTake(timingMutex, pdMS_TO_TICKS(1)) == pdTRUE) {
      q = timingState.quality;
      xSemaphoreGive(timingMutex);
    }
    if (q < 2 && millis() - lastNtpSync > 60000) {
      lastNtpSync = millis();
      ntpClient.update();
      if (xSemaphoreTake(timingMutex, pdMS_TO_TICKS(1)) == pdTRUE) {
        if (timingState.quality < 2 && ntpClient.isTimeSet()) {
          timingState.unixSec     = ntpClient.getEpochTime();
          timingState.microsAtPps = esp_timer_get_time();
          timingState.quality     = 1;
          timingState.holdover    = false;
          if (DEBUG_MODE) Serial.printf("[NTP] Fallback sync: %llu\n", (unsigned long long)timingState.unixSec);
        }
        xSemaphoreGive(timingMutex);
      }
    }

    vTaskDelay(pdMS_TO_TICKS(1));
  }
}
