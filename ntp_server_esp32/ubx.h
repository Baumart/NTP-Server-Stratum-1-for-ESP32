// =============================================================================
// ubx.h — UBX frame parser, message decoders and receiver configuration
//
// feedUbx() is a byte-level state machine; it returns true on ANY complete,
// checksum-valid frame. TinyGPSPlus ignores non-'$' bytes → dual-feeding is safe.
//
// Buffer: 64 B handles all enabled messages:
//   NAV-TIMEGPS 16 B | NAV-CLOCK 20 B | NAV-STATUS 16 B | NAV-TIMELS 24 B | MON-RF 28 B (1 block) | ACK 2 B
// Bytes beyond sizeof(ubxBuf) are discarded but still checksummed correctly.
//
// Configuration (configureReceiver, once at gpsTask start):
//   1. CFG-VALSET CFG-NAVSPG-DYNMODEL = 2 (stationary)  — RAM layer, ACK checked
//   2. CFG-VALSET CFG-MSGOUT-*_UART1 = 1 for all five messages — RAM layer, ACK checked
//   3. If 2. is NAKed or times out: legacy CFG-MSG per message, each ACK checked
// =============================================================================
#pragma once
#include "globals.h"

enum UbxState : uint8_t {
  UBX_IDLE, UBX_SYNC2, UBX_CLASS, UBX_ID,
  UBX_LEN1, UBX_LEN2, UBX_PAYLOAD, UBX_CKA, UBX_CKB
};
static UbxState ubxState = UBX_IDLE;
static uint8_t  ubxClass = 0, ubxId = 0;
static uint16_t ubxLen   = 0, ubxIdx = 0;
static uint8_t  ubxCalcA = 0, ubxCalcB = 0, ubxRxCkA = 0;
static uint8_t  ubxBuf[64];

static bool feedUbx(uint8_t b) {
  switch (ubxState) {
    case UBX_IDLE:
      if (b == 0xB5) ubxState = UBX_SYNC2;
      break;
    case UBX_SYNC2:
      ubxState = (b == 0x62) ? UBX_CLASS : UBX_IDLE;
      break;
    case UBX_CLASS:
      ubxClass = b; ubxCalcA = b; ubxCalcB = b;
      ubxState = UBX_ID;
      break;
    case UBX_ID:
      ubxId = b; ubxCalcA += b; ubxCalcB += ubxCalcA;
      ubxState = UBX_LEN1;
      break;
    case UBX_LEN1:
      ubxLen = b; ubxCalcA += b; ubxCalcB += ubxCalcA;
      ubxState = UBX_LEN2;
      break;
    case UBX_LEN2:
      ubxLen |= ((uint16_t)b << 8); ubxCalcA += b; ubxCalcB += ubxCalcA;
      ubxIdx  = 0;
      ubxState = (ubxLen > 0) ? UBX_PAYLOAD : UBX_CKA;
      break;
    case UBX_PAYLOAD:
      if (ubxIdx < sizeof(ubxBuf)) ubxBuf[ubxIdx] = b;
      ubxCalcA += b; ubxCalcB += ubxCalcA;
      if (++ubxIdx >= ubxLen) ubxState = UBX_CKA;
      break;
    case UBX_CKA:
      ubxRxCkA = b; ubxState = UBX_CKB;
      break;
    case UBX_CKB:
      ubxState = UBX_IDLE;
      return (ubxRxCkA == ubxCalcA && b == ubxCalcB);
  }
  return false;
}

static int32_t le32s(const uint8_t* p) {
  return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                   ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}
static uint32_t le32u(const uint8_t* p) { return (uint32_t)le32s(p); }
static uint16_t le16u(const uint8_t* p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }

// ---------------------------------------------------------------------------
// Decoders — called under gpsMutex, directly after feedUbx() == true
// ---------------------------------------------------------------------------

// NAV-TIMEGPS (0x01/0x20, 16 B): byte 10 leapS (I1), byte 11 valid (bit 2 = leapSValid)
static void parseUbxNavTimeGps(GpsSnapshot& s) {
  if (ubxLen < 12) return;
  s.leapS      = (int8_t)ubxBuf[10];
  s.leapSValid = (ubxBuf[11] & 0x04) != 0;
}

// NAV-CLOCK (0x01/0x22, 20 B): clkB [ns] @4, clkD [ns/s] @8, tAcc [ns] @12, fAcc [ps/s] @16
static void parseUbxNavClock(GpsSnapshot& s) {
  if (ubxLen < 20) return;
  s.clkB     = le32s(&ubxBuf[4]);
  s.clkD     = le32s(&ubxBuf[8]);
  s.tAcc     = le32u(&ubxBuf[12]);
  s.fAcc     = le32u(&ubxBuf[16]);
  s.clkValid = true;
}

// NAV-STATUS (0x01/0x03, 16 B): byte 4 gpsFix, byte 5 flags (bit 0 = gpsFixOk),
// byte 7 flags2 (bits 3-4 = spoofDetState)
static void parseUbxNavStatus(GpsSnapshot& s) {
  if (ubxLen < 8) return;
  s.gpsFix        = ubxBuf[4];
  s.gpsFixOk      = (ubxBuf[5] & 0x01) != 0;
  s.spoofDetState = (ubxBuf[7] >> 3) & 0x03;
}

// MON-RF (0x0A/0x38): header 4 B, block 0 at offset 4:
//   +1 flags (bits[1:0] jammingState 0=unk 1=ok 2=warn 3=crit), +2 antStatus
static void parseUbxMonRf(GpsSnapshot& s) {
  if (ubxLen < 8)    return;
  if (ubxBuf[1] < 1) return;
  s.jammingState = ubxBuf[5] & 0x03;
  s.antStatus    = ubxBuf[6];
}

// NAV-TIMELS (0x01/0x26, 24 B): currLs @9, lsChange @11, timeToLsEvent @12,
// dateOfLsGpsWn @16, dateOfLsGpsDn @18, valid @23 (bit0 currLs, bit1 timeToLsEvent)
static void parseUbxNavTimels(GpsSnapshot& s) {
  if (ubxLen < 24) return;
  const uint8_t validFlags = ubxBuf[23];
  s.currLsValid   = (validFlags & 0x01) != 0;
  s.lsChangeValid = (validFlags & 0x02) != 0;
  s.currLs        = (int8_t)ubxBuf[9];
  s.lsChange      = (int8_t)ubxBuf[11];
  s.timeToLsEvent = le32s(&ubxBuf[12]);
  s.dateOfLsGpsWn = le16u(&ubxBuf[16]);
  s.dateOfLsGpsDn = le16u(&ubxBuf[18]);
}

// Dispatch one complete frame (gpsTask only)
static void handleUbxFrame() {
  bool known = true;
  if (xSemaphoreTake(gpsMutex, pdMS_TO_TICKS(1)) == pdTRUE) {
    if      (ubxClass == 0x01 && ubxId == 0x20) parseUbxNavTimeGps(gpsSnap);
    else if (ubxClass == 0x01 && ubxId == 0x22) parseUbxNavClock(gpsSnap);
    else if (ubxClass == 0x01 && ubxId == 0x03) parseUbxNavStatus(gpsSnap);
    else if (ubxClass == 0x01 && ubxId == 0x26) parseUbxNavTimels(gpsSnap);
    else if (ubxClass == 0x0A && ubxId == 0x38) parseUbxMonRf(gpsSnap);
    else known = false;
    xSemaphoreGive(gpsMutex);
  }
  if (!known) return;
  ubxMsgReceived = true;

  // Debug prints outside the mutex — fields are ≤32-bit and written only by gpsTask
  if (!DEBUG_MODE) return;
  if      (ubxClass == 0x01 && ubxId == 0x20)
    Serial.printf("[GPS] TIMEGPS leapS=%d leapSValid=%d\n", gpsSnap.leapS, (int)gpsSnap.leapSValid);
  else if (ubxClass == 0x01 && ubxId == 0x22)
    Serial.printf("[GPS] CLOCK   tAcc=%uns clkB=%dns clkD=%dns/s\n",
                  (unsigned)gpsSnap.tAcc, (int)gpsSnap.clkB, (int)gpsSnap.clkD);
  else if (ubxClass == 0x01 && ubxId == 0x03)
    Serial.printf("[GPS] STATUS  gpsFix=%u gpsFixOk=%d spoofDet=%u\n",
                  gpsSnap.gpsFix, (int)gpsSnap.gpsFixOk, gpsSnap.spoofDetState);
  else if (ubxClass == 0x01 && ubxId == 0x26)
    Serial.printf("[GPS] TIMELS  currLs=%d lsChange=%d timeToLsEvent=%lds WN=%u DN=%u validFlags=0x%02x\n",
                  gpsSnap.currLs, gpsSnap.lsChange, (long)gpsSnap.timeToLsEvent,
                  gpsSnap.dateOfLsGpsWn, gpsSnap.dateOfLsGpsDn, ubxBuf[23]);
  else if (ubxClass == 0x0A && ubxId == 0x38)
    Serial.printf("[GPS] MON-RF  antStatus=%u jammingState=%u\n", gpsSnap.antStatus, gpsSnap.jammingState);
}

// ---------------------------------------------------------------------------
// Sending and ACK handling
// ---------------------------------------------------------------------------

static void ubxSend(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len) {
  uint8_t hdr[6] = { 0xB5, 0x62, cls, id, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8) };
  uint8_t a = 0, b = 0;
  for (int i = 2; i < 6; i++)      { a += hdr[i];     b += a; }
  for (uint16_t i = 0; i < len; i++) { a += payload[i]; b += a; }
  const uint8_t ck[2] = { a, b };
  gpsSerial.write(hdr, sizeof(hdr));
  if (len) gpsSerial.write(payload, len);
  gpsSerial.write(ck, sizeof(ck));
}

// 1 = ACK-ACK, 0 = ACK-NAK, -1 = timeout. Frames received meanwhile are processed normally.
static int ubxWaitAck(uint8_t cls, uint8_t id, uint32_t timeoutMs) {
  const uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    while (gpsSerial.available()) {
      const uint8_t b = (uint8_t)gpsSerial.read();
      gps.encode((char)b);
      if (!feedUbx(b)) continue;
      if (ubxClass == 0x05 && (ubxId == 0x00 || ubxId == 0x01) && ubxLen >= 2
          && ubxBuf[0] == cls && ubxBuf[1] == id)
        return ubxId == 0x01 ? 1 : 0;
      handleUbxFrame();
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
  return -1;
}

static int ubxSendAcked(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len) {
  for (int attempt = 0; attempt < UBX_CFG_RETRIES; attempt++) {
    ubxSend(cls, id, payload, len);
    const int r = ubxWaitAck(cls, id, UBX_ACK_TIMEOUT_MS);
    if (r >= 0) return r;   // a NAK is final — resending the same message will not help
  }
  return -1;
}

// CFG-VALSET (0x06/0x8A) with 1-byte values, RAM layer only (re-applied on every boot)
static int ubxValsetU1(const uint32_t* keys, const uint8_t* vals, uint8_t n) {
  uint8_t p[4 + 5 * 8];
  if (n > 8) return -1;
  p[0] = 0x00;   // version
  p[1] = 0x01;   // layers: RAM
  p[2] = 0x00; p[3] = 0x00;
  uint16_t o = 4;
  for (uint8_t i = 0; i < n; i++) {
    p[o++] = keys[i]       & 0xFF;
    p[o++] = keys[i] >>  8 & 0xFF;
    p[o++] = keys[i] >> 16 & 0xFF;
    p[o++] = keys[i] >> 24 & 0xFF;
    p[o++] = vals[i];
  }
  return ubxSendAcked(0x06, 0x8A, p, o);
}

static const char* ackText(int r) { return r == 1 ? "ACK" : r == 0 ? "NAK" : "timeout"; }

static void configureReceiver() {
  // 1. Stationary dynamic model: tighter position/time solution for a fixed antenna
  const uint32_t kDynModel = 0x20110021;   // CFG-NAVSPG-DYNMODEL
  const uint8_t  vStationary = 2;
  const int rDyn = ubxValsetU1(&kDynModel, &vStationary, 1);
  ubxStationaryOk = (rDyn == 1);
  if (DEBUG_MODE) Serial.printf("[GPS] DYNMODEL=stationary: %s\n", ackText(rDyn));

  // 2. Message output on UART1 at 1 per navigation epoch
  static const uint32_t kMsgOut[] = {
    0x20910048,   // CFG-MSGOUT-UBX_NAV_TIMEGPS_UART1
    0x20910066,   // CFG-MSGOUT-UBX_NAV_CLOCK_UART1
    0x2091001B,   // CFG-MSGOUT-UBX_NAV_STATUS_UART1
    0x20910061,   // CFG-MSGOUT-UBX_NAV_TIMELS_UART1
    0x2091035A,   // CFG-MSGOUT-UBX_MON_RF_UART1
  };
  static const uint8_t ones[] = { 1, 1, 1, 1, 1 };
  const int rMsg = ubxValsetU1(kMsgOut, ones, 5);
  if (DEBUG_MODE) Serial.printf("[GPS] VALSET MSGOUT x5: %s\n", ackText(rMsg));
  if (rMsg == 1) { ubxCfgMethod = UBX_CFG_VALSET; return; }

  // 3. Fallback: legacy CFG-MSG (0x06/0x01) — payload class, id, rate[I2C UART1 UART2 USB SPI rsv]
  static const uint8_t msgs[5][2] = { {0x01,0x20}, {0x01,0x22}, {0x01,0x03}, {0x01,0x26}, {0x0A,0x38} };
  uint8_t acked = 0;
  for (const auto& m : msgs) {
    const uint8_t p[8] = { m[0], m[1], 0x00, 0x01, 0x00, 0x00, 0x00, 0x00 };
    const int r = ubxSendAcked(0x06, 0x01, p, sizeof(p));
    if (r == 1) acked++;
    if (DEBUG_MODE) Serial.printf("[GPS] CFG-MSG %02X/%02X: %s\n", m[0], m[1], ackText(r));
  }
  ubxCfgMethod = (acked == 5) ? UBX_CFG_LEGACY : UBX_CFG_NONE;
}
