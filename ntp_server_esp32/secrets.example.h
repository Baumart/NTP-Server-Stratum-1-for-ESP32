// =============================================================================
// secrets.example.h — copy to secrets.h (gitignored) and put your own keys in
//
// Generate a key on the chrony host:
//   chronyc keygen 1 AES128          →  1 AES128 HEX:0123456789ABCDEF0123456789ABCDEF
// Put that line into /etc/chrony/chrony.keys and the same 16 bytes below.
// =============================================================================
#pragma once

static const NtpKey NTP_KEYS[] = {
  // id   key (16 bytes, the HEX value split into byte pairs)
  { 1, { 0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF,
         0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF } },
};
#define NTP_KEY_COUNT (int)(sizeof(NTP_KEYS) / sizeof(NTP_KEYS[0]))
