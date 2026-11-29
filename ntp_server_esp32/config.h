// =============================================================================
// config.h — pins, network and tuning constants
// =============================================================================
#pragma once
#include <Arduino.h>
#include <IPAddress.h>

#define DEBUG_MODE true

// Firmware identification: printed at boot and in /api/status ("build")
#define FW_VERSION "2026-11-29.3 epoch-gate"
#define FW_BUILD   FW_VERSION " (" __DATE__ " " __TIME__ ")"

// Ethernet W5500
#define PIN_ETH_CS    14
#define PIN_ETH_SCK   27
#define PIN_ETH_MISO  26
#define PIN_ETH_MOSI  25
#define ETH_SPI_FREQ  8000000
#define ETH_MAC_FROM_EFUSE 1   // 1 = unique Espressif MAC from the eFuse (ESP_MAC_ETH), 0 = ETH_MAC below
byte      ETH_MAC[]  = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED };
IPAddress ETH_IP     (172, 16, 3, 35);
IPAddress ETH_GATEWAY(172, 16, 3,  1);
IPAddress ETH_SUBNET (255, 255, 255, 0);
IPAddress ETH_DNS    (172, 16, 3,  1);

// W5500 INTn — RX arrival timestamp for NTP T2
#define PIN_ETH_INT          33
#define ETH_INT_MAX_AGE_US   20000ULL

// Edge capture: MCPWM hardware capture (12.5 ns) for PPS and W5500 INTn instead of
// GPIO interrupts. Removes ISR latency jitter. 0 = GPIO interrupts (previous behaviour).
// Uses MCPWM group 0, capture channels 0 (PPS), 1 (INTn) and 2 (software latch).
#define EDGE_CAPTURE_MCPWM  1

// GPS u-blox M9N
#define PIN_GPS_RX     16
#define PIN_GPS_TX     17
#define GPS_BAUD       38400
#define GPS_MIN_VALID  1700000000UL
#define GPS_RX_BUFFER  1024          // UART RX buffer (default 256 keeps only the oldest bytes when full)

// NMEA epoch plausibility before anchoring on PPS
#define NMEA_CONT_REQUIRED  2        // consecutive +1 s epochs needed before the first PPS anchor
#define EPOCH_MISMATCH_ACCEPT 3      // epochs that disagree with the running PPS time before accepting the step

// UBX configuration (CFG-VALSET with ACK check, legacy CFG-MSG as fallback)
#define UBX_CFG_START_DELAY_MS  5000   // M9N drops config sent before its UART is up
#define UBX_ACK_TIMEOUT_MS      1000
#define UBX_CFG_RETRIES         3

// PPS input and edge qualification
#define PIN_PPS                 32
#define PPS_STALE_US            2100000ULL  // no accepted edge for this long → PPS lost
#define PPS_LOCK_CONFIRM_COUNT  3           // consecutive on-grid edges before PPS counts as locked
#define PPS_TOLERANCE_US        300         // max distance of an edge from the whole-second grid
#define PPS_MAX_REJECTS         3           // consecutive off-grid edges → phase jump, re-acquire

// Oscillator rate learning (esp_timer vs. PPS)
#define RATE_FILTER_SHIFT       5           // EWMA weight 1/32
#define RATE_MIN_SAMPLES        32          // samples before the rate is trusted
#define RATE_MAX_PPB            200000      // ±200 ppm plausibility limit

// Holdover after PPS loss
#define HOLDOVER_MAX_S          180         // keep stratum 1 this long on the learned rate (0 = off)
#define HOLDOVER_DISP_PPM       50          // root dispersion growth while coasting

// OLED SSD1306
#define PIN_OLED_SDA  23
#define PIN_OLED_SCL  18
#define OLED_WIDTH    128
#define OLED_HEIGHT    64
#define OLED_RESET     -1
#define OLED_ADDR   0x3C
#define OLED_LINE_H    10

// NTP
#define NTP_PORT        123
#define NTP_PACKET_SIZE  48
#define NTP_EPOCH_1900  2208988800UL
#define NTP_PREC_GPS    0xEC   // 2^-20 ≈ 1 µs  (GPS+PPS)
#define NTP_PREC_NMEA   0xF0   // 2^-16 ≈ 15 µs (GPS only)
#define NTP_PREC_NTP    0xF6   // 2^-10 ≈ 1 ms  (NTP fallback)
// Static root dispersion values (NTP short 16.16 format):
#define NTP_DISP_GPS    0x0050      // ≈ 1.2 ms — floor: T2 uncertainty (1 ms polling + SPI); also used when tAcc=0
#define NTP_DISP_NMEA   0x00010000  // 1.0 s — NMEA-only anchor without PPS is off by 100 ms+
#define NTP_PHI_PPB     15000       // RFC 5905 frequency tolerance (15 ppm) for dispersion growth

// NTP rate limiting (RFC 8633): token bucket per client plus a global cap
#define RL_TABLE_SIZE       32     // clients tracked (least recently seen is evicted)
#define RL_REFILL_MS        1000   // sustained: one request per second per client
#define RL_BURST            16     // burst allowance per client (iburst sends 4–8)
#define RL_KOD_INTERVAL_MS  1000   // at most one KoD RATE per client per second, otherwise drop
#define RL_GLOBAL_PPS       400    // all clients together
#define RL_GLOBAL_BURST     800

// NTP symmetric key authentication (RFC 8573 AES-128-CMAC). Keys in secrets.h (gitignored),
// see secrets.example.h. Without secrets.h authentication is off.
#define NTP_AUTH_REQUIRED   0      // 1 = drop unauthenticated requests

// Transmit timestamp (T3) compensation: the time from stamping T3 until the W5500 reports
// SEND_OK is measured per reply and added to the next T3. Samples above this are ignored (ARP).
#define TXCOMP_MAX_US       500

// Network time: fallback when GPS is unavailable + plausibility check of GPS time
#define NET_TIME_HOST            "pool.ntp.org"
#define NET_LOCAL_PORT           41123
#define NET_QUERY_TIMEOUT_MS     1500
#define NET_FALLBACK_INTERVAL_S  64     // query interval while serving from the network
#define NET_CHECK_INTERVAL_S     300    // query interval while serving from GPS (plausibility)
#define NET_CHECK_MAX_MS         1000   // GPS vs. network difference that counts as a mismatch
#define NET_CHECK_COUNT          2      // consecutive mismatches → alarm (and oks → clear)
#define NET_DNS_TIMEOUT_MS       3000

// GNSS guard: alarms make the server unsynchronized (stratum 16, LI 3) while serving GPS time
#define GNSS_ALARM_UNSYNC   1      // 0 = report alarms only
#define SPOOF_DETECT        1      // NAV-STATUS spoofDetState ≥ 2 → alarm
#define SPOOF_CLEAR_S       60     // alarm clears after this long without a spoofing indication
#define POS_LEARN_FIXES     300    // 3D fixes averaged as the reference position (≈5 min)
#define POS_JUMP_M          100    // deviation from the reference that counts as a jump
#define POS_JUMP_COUNT      5      // consecutive jumped fixes → alarm
#define POS_CLEAR_COUNT     30     // consecutive good fixes → clear

// Task watchdog (gpsTask, ntpTask, displayTask): reboot if one stalls this long
#define TASK_WDT_TIMEOUT_MS 10000

// HTTP status endpoint (/api/status JSON, /metrics Prometheus)
#define HTTP_PORT              80
#define HTTP_READ_TIMEOUT_MS   20   // wait for the request line
#define HTTP_CLOSE_TIMEOUT_MS  30   // EthernetClient::stop() blocks up to this long
#define HTTP_ENABLED           1
#define HTTP_MIN_INTERVAL_MS   200  // at most 5 requests/s, keeps ntpTask responsive
// Clients allowed to use HTTP: { a, b, c, d, prefix length }. Default: private ranges only.
// Tighten to your Prometheus host, e.g. { 172, 16, 3, 20, 32 }.
static const uint8_t HTTP_ALLOW[][5] = {
  { 10,  0,  0, 0,  8 },
  { 172, 16, 0, 0, 12 },
  { 192, 168, 0, 0, 16 },
};
