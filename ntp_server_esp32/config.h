// =============================================================================
// config.h — pins, network and tuning constants
// =============================================================================
#pragma once
#include <Arduino.h>
#include <IPAddress.h>

#define DEBUG_MODE true

// Ethernet W5500
#define PIN_ETH_CS    14
#define PIN_ETH_SCK   27
#define PIN_ETH_MISO  26
#define PIN_ETH_MOSI  25
#define ETH_SPI_FREQ  8000000
byte      ETH_MAC[]  = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED };
IPAddress ETH_IP     (172, 16, 3, 35);
IPAddress ETH_GATEWAY(172, 16, 3,  1);
IPAddress ETH_SUBNET (255, 255, 255, 0);
IPAddress ETH_DNS    (172, 16, 3,  1);

// W5500 INTn — RX arrival timestamp for NTP T2
#define PIN_ETH_INT          33
#define ETH_INT_MAX_AGE_US   20000ULL

// GPS u-blox M9N
#define PIN_GPS_RX     16
#define PIN_GPS_TX     17
#define GPS_BAUD       38400
#define GPS_MIN_VALID  1700000000UL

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
#define NTP_DISP_NTP    0x00010000  // 1.0 s — NTPClient delivers whole seconds only

// HTTP status endpoint (/api/status JSON, /metrics Prometheus)
#define HTTP_PORT              80
#define HTTP_READ_TIMEOUT_MS   20   // wait for the request line
#define HTTP_CLOSE_TIMEOUT_MS  30   // EthernetClient::stop() blocks up to this long
