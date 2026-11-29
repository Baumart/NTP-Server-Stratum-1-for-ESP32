// =============================================================================
// globals.h — shared state, hardware objects and statistics counters
//
// Counters are 32-bit, and each is written by exactly one task (single writer).
// Aligned 32-bit reads are atomic on the Xtensa LX6, so other tasks may read them
// without a lock. The 64-bit ntpLateSumUs is written and read only by ntpTask.
// =============================================================================
#pragma once
#include <Arduino.h>
#include <Ethernet.h>
#include <EthernetUdp.h>
#include <Wire.h>
#include <TinyGPSPlus.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "config.h"
#include "types.h"

// --- Mutex-protected state ---------------------------------------------------
static SemaphoreHandle_t timingMutex;   // guards timingState, leapState
static SemaphoreHandle_t gpsMutex;      // guards gpsSnap

static TimingState timingState = {};
static GpsSnapshot gpsSnap     = {};
static LeapState   leapState   = { 3, false, 0 };

// --- Hardware objects ----------------------------------------------------------
HardwareSerial   gpsSerial(1);
TinyGPSPlus      gps;
EthernetUDP      ntpServerUDP;
EthernetUDP      netUDP;          // own SNTP client (fallback + plausibility), see net_time.h
Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, OLED_RESET);

// IP as text, cached at boot: Ethernet.localIP() is an SPI read and must not
// run in displayTask concurrently with ntpTask's W5500 access.
static char ethIpStr[16]  = "0.0.0.0";
static char ethMacStr[18] = "00:00:00:00:00:00";

// --- GNSS alarms -----------------------------------------------------------------
static volatile uint8_t gnssAlarmGps = 0;   // ALARM_SPOOF | ALARM_POS, written by gpsTask
static volatile uint8_t gnssAlarmNet = 0;   // ALARM_TIME, written by ntpTask

// --- UBX configuration result (written by gpsTask) -----------------------------
enum UbxCfgMethod : uint8_t { UBX_CFG_NONE = 0, UBX_CFG_VALSET, UBX_CFG_LEGACY };
static volatile uint8_t  ubxCfgMethod      = UBX_CFG_NONE;
static volatile bool     ubxStationaryOk   = false;  // CFG-NAVSPG-DYNMODEL=2 acknowledged
static volatile bool     ubxMsgReceived    = false;  // any UBX frame seen (watchdog)

// --- Statistics: gpsTask -------------------------------------------------------
static volatile uint32_t ppsEdgesTotal        = 0;
static volatile uint32_t ppsRejectedTotal     = 0;
static volatile uint32_t ppsLocksTotal        = 0;
static volatile uint32_t holdoverEntriesTotal = 0;
static volatile uint32_t nmeaEpochRejectTotal = 0;   // epochs not used as PPS anchor (stale / inconsistent)
static volatile uint32_t secondsInState[SYNC_STATE_COUNT] = {};

// --- Statistics: ntpTask -------------------------------------------------------
static volatile uint32_t ntpServedTotal    = 0;
static volatile uint32_t ntpDroppedTotal   = 0;   // wrong mode / version
static volatile uint32_t ntpMalformedTotal = 0;   // wrong size
static volatile uint32_t ntpT2IntTotal     = 0;   // T2 from W5500 INTn stamp
static volatile uint32_t ntpT2PollTotal    = 0;   // T2 from polling
static volatile uint32_t ntpLateLastUs     = 0;   // poll+SPI latency of the last INTn-stamped request
static uint64_t          ntpLateSumUs      = 0;   // sum over all INTn-stamped requests
static volatile uint32_t ntpRateLimitedTotal = 0;  // per-client limit hit (KoD or drop)
static volatile uint32_t ntpGlobalDropTotal  = 0;  // global limit hit
static volatile uint32_t ntpKodTotal       = 0;   // KoD RATE replies sent
static volatile uint32_t ntpAuthOkTotal    = 0;   // authenticated replies
static volatile uint32_t ntpAuthFailTotal  = 0;   // unknown key / bad MAC / auth required
static volatile int32_t  ntpTxCompUs       = 0;   // current T3 compensation (unauthenticated replies)
static volatile int32_t  ntpTxLastUs       = 0;   // last measured stamp→SEND_OK time, incl. ARP
static volatile uint32_t ntpTxSlowTotal    = 0;   // replies where that took > TXCOMP_MAX_US (likely ARP)
static volatile uint32_t httpRequestsTotal = 0;
static volatile uint32_t httpDeniedTotal   = 0;   // not on HTTP_ALLOW, or rate-limited
static volatile uint32_t ptFallbackCount   = 0;   // timingMutex timeouts in getPreciseTimeSafe()
