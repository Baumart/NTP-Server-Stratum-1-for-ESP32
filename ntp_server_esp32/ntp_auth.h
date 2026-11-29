// =============================================================================
// ntp_auth.h — NTP symmetric key authentication, AES-128-CMAC (RFC 8573)
//
// An authenticated request is the 48-byte header followed by a 4-byte key ID and a
// 16-byte MAC (68 bytes). MAC = AES-128-CMAC(key, header). The reply carries the
// same key ID and a MAC over its own header.
//
// Keys live in secrets.h (gitignored, copy secrets.example.h). Without it there are
// no keys: authenticated requests are dropped and plain requests are served
// (unless NTP_AUTH_REQUIRED).
//
// chrony client:  server 172.16.3.35 iburst key 1
//                 keyfile /etc/chrony/chrony.keys  →  1 AES128 HEX:<32 hex digits>
// =============================================================================
#pragma once
#include "globals.h"
#include "mbedtls/cipher.h"
#include "mbedtls/cmac.h"

#define NTP_KEYID_LEN 4
#define NTP_MAC_LEN   16
#define NTP_AUTH_PACKET_SIZE (NTP_PACKET_SIZE + NTP_KEYID_LEN + NTP_MAC_LEN)

struct NtpKey {
  uint32_t id;
  uint8_t  key[16];
};

#if __has_include("secrets.h")
#include "secrets.h"
#else
static const NtpKey NTP_KEYS[] = { { 0, { 0 } } };
#define NTP_KEY_COUNT 0
#endif

static const NtpKey* ntpFindKey(uint32_t id) {
  for (int i = 0; i < NTP_KEY_COUNT; i++)
    if (NTP_KEYS[i].id == id && id != 0) return &NTP_KEYS[i];
  return nullptr;
}

static bool ntpCmac(const NtpKey& k, const uint8_t* msg, size_t len, uint8_t out[NTP_MAC_LEN]) {
  const mbedtls_cipher_info_t* info = mbedtls_cipher_info_from_type(MBEDTLS_CIPHER_AES_128_ECB);
  return info && mbedtls_cipher_cmac(info, k.key, 128, msg, len, out) == 0;
}

static bool ctEqual(const uint8_t* a, const uint8_t* b, size_t n) {
  uint8_t d = 0;
  for (size_t i = 0; i < n; i++) d |= a[i] ^ b[i];
  return d == 0;
}

// Returns the key if the 68-byte request carries a valid MAC, otherwise nullptr
static const NtpKey* ntpVerifyRequest(const uint8_t* req) {
  const uint32_t id = ((uint32_t)req[48] << 24) | ((uint32_t)req[49] << 16) | ((uint32_t)req[50] << 8) | req[51];
  const NtpKey* k = ntpFindKey(id);
  if (!k) return nullptr;
  uint8_t mac[NTP_MAC_LEN];
  if (!ntpCmac(*k, req, NTP_PACKET_SIZE, mac)) return nullptr;
  return ctEqual(mac, &req[52], NTP_MAC_LEN) ? k : nullptr;
}

// Appends key ID + MAC to a 48-byte reply in buf (buf must hold NTP_AUTH_PACKET_SIZE)
static bool ntpSignReply(const NtpKey& k, uint8_t* buf) {
  buf[48] = k.id >> 24; buf[49] = k.id >> 16; buf[50] = k.id >> 8; buf[51] = k.id;
  return ntpCmac(k, buf, NTP_PACKET_SIZE, &buf[52]);
}
