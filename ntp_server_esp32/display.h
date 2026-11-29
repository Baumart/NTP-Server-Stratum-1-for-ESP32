// =============================================================================
// display.h — Core 0, low priority: SSD1306 OLED (2 Hz) and serial status line
// =============================================================================
#pragma once
#include "globals.h"
#include "timebase.h"
#include "status.h"
#include <esp_task_wdt.h>

static void oledLine(int line, const char* text) {
  display.setCursor(0, line * OLED_LINE_H);
  display.println(text);
}

void displayTask(void* param) {
  if (DEBUG_MODE) Serial.println("[displayTask] Started");
  esp_task_wdt_add(NULL);

  for (;;) {
    esp_task_wdt_reset();
    const PreciseTime  pt = getPreciseTimeSafe();
    const ServerStatus st = computeServerStatus();

    GpsSnapshot snap = {};
    if (xSemaphoreTake(gpsMutex, pdMS_TO_TICKS(1)) == pdTRUE) {
      snap = gpsSnap;
      xSemaphoreGive(gpsMutex);
    }

    // Fix type string
    const char* fixStr = "noFix";
    if (snap.gpsFixOk) {
      switch (snap.gpsFix) {
        case 2:  fixStr = "2D";   break;
        case 3:  fixStr = "3D";   break;
        case 5:  fixStr = "Time"; break;
        default: fixStr = "DR";   break;
      }
    }

    // Source string
    char srcStr[16];
    switch (st.state) {
      case SYNC_PPS:      snprintf(srcStr, sizeof(srcStr), "GPS+PPS"); break;
      case SYNC_HOLDOVER: snprintf(srcStr, sizeof(srcStr), "HOLD %lus", (unsigned long)(st.anchorAgeUs / 1000000ULL)); break;
      case SYNC_GPS:      snprintf(srcStr, sizeof(srcStr), "GPS");     break;
      case SYNC_NTP:      snprintf(srcStr, sizeof(srcStr), "NTP");     break;
      case SYNC_JAMMED:   snprintf(srcStr, sizeof(srcStr), "JAMMED");  break;
      case SYNC_SUSPECT:  snprintf(srcStr, sizeof(srcStr), "SUSPECT %s%s%s",
                                   (st.alarm & ALARM_SPOOF) ? "S" : "", (st.alarm & ALARM_POS) ? "P" : "",
                                   (st.alarm & ALARM_TIME) ? "T" : ""); break;
      default:            snprintf(srcStr, sizeof(srcStr), "NONE");    break;
    }

    // tAcc — display in ns if < 10000, else µs
    char tAccBuf[14] = "tA:--";
    if (snap.clkValid && snap.tAcc > 0) {
      if (snap.tAcc < 10000) snprintf(tAccBuf, sizeof(tAccBuf), "tA:%uns", (unsigned)snap.tAcc);
      else                   snprintf(tAccBuf, sizeof(tAccBuf), "tA:%uus", (unsigned)(snap.tAcc / 1000));
    }

    // Alert string (jamming takes priority over antenna)
    const char* alert = "";
    if      (snap.jammingState == 3) alert = " JAM:CRIT";
    else if (snap.jammingState == 2) alert = " JAM:WARN";
    else if (snap.antStatus == 3)    alert = " ANT:SHORT";
    else if (snap.antStatus == 4)    alert = " ANT:OPEN";

    // Time string; '~' = not PPS-locked
    char timeBuf[24];
    const time_t t = (time_t)pt.seconds;
    struct tm tmInfo;
    gmtime_r(&t, &tmInfo);
    snprintf(timeBuf, sizeof(timeBuf), "%02d:%02d:%02d.%06u%s",
             tmInfo.tm_hour, tmInfo.tm_min, tmInfo.tm_sec,
             (unsigned)pt.microseconds, st.ppsLocked ? "" : "~");

    // OLED layout — 6 lines × 10 px = 60 px (fits in 64 px)
    char l0[22], l1[22], l2[22], l3[22], l4[22];
    snprintf(l0, sizeof(l0), "GPS NTP  LI:%u S:%u", st.li, st.stratum);
    snprintf(l1, sizeof(l1), "IP:%s", ethIpStr);
    snprintf(l2, sizeof(l2), "%s SAT:%d HDOP:%.1f", fixStr, snap.satellites, snap.hdop);
    if (snap.clkValid) snprintf(l3, sizeof(l3), "%s B:%dns", tAccBuf, (int)snap.clkB);
    else               snprintf(l3, sizeof(l3), "%s", tAccBuf);
    snprintf(l4, sizeof(l4), "%s%s", srcStr, alert);

    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    oledLine(0, l0);
    oledLine(1, l1);
    oledLine(2, l2);
    oledLine(3, l3);
    oledLine(4, l4);
    oledLine(5, timeBuf);
    display.display();

    if (DEBUG_MODE)
      Serial.printf("[DISP] %s SAT:%d | %s | tAcc:%uns clkB:%dns | jam:%u ant:%u | LI:%u S:%u | %s"
                    " | rate:%+.3fppm%s resid:%dus | fb:%u\n",
                    fixStr, snap.satellites, timeBuf, (unsigned)snap.tAcc, (int)snap.clkB,
                    snap.jammingState, snap.antStatus, st.li, st.stratum, srcStr,
                    st.rateErrPpb / 1000.0, st.rateValid ? "" : "(learning)", (int)st.ppsResidUs,
                    (unsigned)ptFallbackCount);

    vTaskDelay(pdMS_TO_TICKS(500));
  }
}

static void setupOled() {
  Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL);
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    if (DEBUG_MODE) Serial.println("[OLED] Init failed");
    return;
  }
  display.clearDisplay();
  display.setRotation(2);
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("ETH GPS NTP");
  display.println("Booting...");
  display.display();
  if (DEBUG_MODE) Serial.println("[OLED] Ready");
}
