// =============================================================================
// capture.h — edge timestamps for PPS (GPIO 32) and W5500 INTn (GPIO 33)
//
// With EDGE_CAPTURE_MCPWM the MCPWM capture unit latches its 80 MHz counter in
// hardware at the edge. The callback runs later (ISR latency, a few µs with
// jitter); it latches the same counter again by software on channel 2 and reads
// esp_timer right next to it:
//
//   edge_us = esp_timer_now − (soft_latch − edge_latch) / 80
//
// The ISR latency therefore drops out of the stamp; what remains is the µs
// resolution of esp_timer. Both counters run from the same crystal.
//
// If the MCPWM setup fails, each signal falls back to a GPIO interrupt
// (esp_timer read inside the ISR, i.e. the previous behaviour).
// =============================================================================
#pragma once
#include "globals.h"
#include "pps.h"
#include "driver/mcpwm_cap.h"
#include "hal/mcpwm_ll.h"
#include "soc/mcpwm_struct.h"

// --- W5500 INTn arrival stamp (consumed by ntpTask) -----------------------------
static volatile uint64_t lastEthIntMicros = 0;   // esp_timer µs of the last datagram, 0 = none
static volatile uint32_t ethIntCount      = 0;
static portMUX_TYPE      ethIntMux        = portMUX_INITIALIZER_UNLOCKED;

static inline void IRAM_ATTR ethIntPushFromIsr(uint64_t t) {
  portENTER_CRITICAL_ISR(&ethIntMux);
  lastEthIntMicros = t;
  ethIntCount++;
  portEXIT_CRITICAL_ISR(&ethIntMux);
}

void IRAM_ATTR handleEthInterrupt() {
  ethIntPushFromIsr(esp_timer_get_time());
}

// --- MCPWM capture ---------------------------------------------------------------
#define CAP_SIG_PPS  0
#define CAP_SIG_INT  1
#define CAP_SOFT_CH  2     // channel latched by software; channels 0/1 are taken by the driver first

static bool     capPpsActive  = false;
static bool     capIntActive  = false;
static uint32_t capTicksPerUs = 80;

// Diagnostics: ISR latency removed by the capture [timer ticks], per signal
static volatile uint32_t capLatLastTicks[2] = {};
static volatile uint32_t capLatMaxTicks[2]  = {};
static volatile uint32_t capSoftFailTotal   = 0;   // software latch did not update → stamp from esp_timer
static portMUX_TYPE      capMux = portMUX_INITIALIZER_UNLOCKED;

static bool IRAM_ATTR onEdgeCapture(mcpwm_cap_channel_handle_t, const mcpwm_capture_event_data_t* e, void* ctx) {
  const int sig = (int)(intptr_t)ctx;

  portENTER_CRITICAL_ISR(&capMux);
  const uint32_t before = mcpwm_ll_capture_get_value(&MCPWM0, CAP_SOFT_CH);
  const uint64_t nowUs  = esp_timer_get_time();
  MCPWM0.cap_chn_cfg[CAP_SOFT_CH].capn_sw = 1;             // = mcpwm_ll_trigger_soft_capture, kept in IRAM
  uint32_t nowTicks = mcpwm_ll_capture_get_value(&MCPWM0, CAP_SOFT_CH);
  for (int i = 0; i < 16 && nowTicks == before; i++)          // latch may need a few APB cycles
    nowTicks = mcpwm_ll_capture_get_value(&MCPWM0, CAP_SOFT_CH);
  portEXIT_CRITICAL_ISR(&capMux);

  uint64_t edgeUs = nowUs;
  const uint32_t lat = nowTicks - e->cap_value;                // modulo 2^32: valid for < 53 s
  if (nowTicks != before && lat < 1000U * capTicksPerUs) {     // plausible: < 1 ms ISR latency
    edgeUs = nowUs - (lat + capTicksPerUs / 2) / capTicksPerUs;
    capLatLastTicks[sig] = lat;
    if (lat > capLatMaxTicks[sig]) capLatMaxTicks[sig] = lat;
  } else {
    capSoftFailTotal++;
  }

  if (sig == CAP_SIG_PPS) ppsPushEdgeFromIsr(edgeUs);
  else                    ethIntPushFromIsr(edgeUs);
  return false;   // no task woken
}

static bool capNewChannel(mcpwm_cap_timer_handle_t timer, int gpio, bool rising, bool pullUp, int sig) {
  mcpwm_capture_channel_config_t cc = {};
  cc.gpio_num       = gpio;
  cc.prescale       = 1;
  cc.flags.pos_edge = rising;
  cc.flags.neg_edge = !rising;
  cc.flags.pull_up  = pullUp;
  mcpwm_cap_channel_handle_t ch = nullptr;
  if (mcpwm_new_capture_channel(timer, &cc, &ch) != ESP_OK) return false;
  mcpwm_capture_event_callbacks_t cbs = {};
  cbs.on_cap = onEdgeCapture;
  if (mcpwm_capture_channel_register_event_callbacks(ch, &cbs, (void*)(intptr_t)sig) != ESP_OK) return false;
  return mcpwm_capture_channel_enable(ch) == ESP_OK;
}

// Called once in setup() before the GPIO interrupts would be attached
static void edgeCaptureBegin() {
  if (!EDGE_CAPTURE_MCPWM) return;

  mcpwm_capture_timer_config_t tc = {};
  tc.group_id      = 0;
  tc.clk_src       = MCPWM_CAPTURE_CLK_SRC_DEFAULT;
  tc.resolution_hz = 80 * 1000 * 1000;
  mcpwm_cap_timer_handle_t timer = nullptr;
  if (mcpwm_new_capture_timer(&tc, &timer) != ESP_OK) {
    if (DEBUG_MODE) Serial.println("[CAP] MCPWM timer failed — GPIO interrupts");
    return;
  }
  uint32_t res = 0;
  mcpwm_capture_timer_get_resolution(timer, &res);
  if (res < 1000000) {
    if (DEBUG_MODE) Serial.printf("[CAP] Unexpected resolution %u Hz — GPIO interrupts\n", (unsigned)res);
    return;
  }
  capTicksPerUs = res / 1000000;

  // Channel order matters: the driver hands out channel 0, then 1; channel 2 is the software latch
  const bool okPps = capNewChannel(timer, PIN_PPS,     true,  false, CAP_SIG_PPS);
  const bool okInt = okPps && capNewChannel(timer, PIN_ETH_INT, false, true, CAP_SIG_INT);

  mcpwm_ll_capture_enable_posedge(&MCPWM0, CAP_SOFT_CH, false);
  mcpwm_ll_capture_enable_negedge(&MCPWM0, CAP_SOFT_CH, false);
  mcpwm_ll_capture_enable_channel(&MCPWM0, CAP_SOFT_CH, true);

  if (mcpwm_capture_timer_enable(timer) != ESP_OK || mcpwm_capture_timer_start(timer) != ESP_OK) {
    if (DEBUG_MODE) Serial.println("[CAP] MCPWM timer start failed — GPIO interrupts");
    return;
  }
  capPpsActive = okPps;
  capIntActive = okInt;
  if (DEBUG_MODE) Serial.printf("[CAP] MCPWM capture %u MHz: PPS %s, INTn %s\n", (unsigned)capTicksPerUs,
                                okPps ? "hw" : "isr", okInt ? "hw" : "isr");
}

static uint32_t capLatencyNs(int sig, bool max) {
  const uint32_t t = max ? capLatMaxTicks[sig] : capLatLastTicks[sig];
  return (uint32_t)((uint64_t)t * 1000ULL / capTicksPerUs);
}
