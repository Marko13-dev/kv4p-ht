/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <string.h>

// Values for the AT1846S inside an SA818S running OpenRTX sa8x8-fw
// (https://github.com/OpenRTX/sa8x8-fw), which exposes it through AT+PEEK and
// AT+POKE. Taken from OpenRTX platform/drivers/baseband/AT1846S_SA8x8.cpp and
// from api/python/sa8x8.py of sa8x8-fw. No hardware access in this file.

struct Sa8x8Reg {
  uint8_t reg;
  uint16_t value;
};

static constexpr uint8_t SA8X8_REG_FUNC = 0x30;
static constexpr uint16_t SA8X8_FUNC_MASK = 0x0060;  // Bit 5 RX on, bit 6 TX on
static constexpr uint16_t SA8X8_FUNC_RX = 0x0020;
static constexpr uint16_t SA8X8_FUNC_TX = 0x0040;
static constexpr uint8_t SA8X8_REG_RSSI = 0x1B;
// Bits 13 and 12 of the function register, set for 25 kHz.
static constexpr uint16_t SA8X8_BANDWIDTH_FLAG_MASK = 0x3000;

// Soft reset is written first, followed by 50 ms.
static constexpr Sa8x8Reg SA8X8_INIT_A[] = {
  {0x30, 0x0004},  // Chip enable
  {0x04, 0x0FD0},  // 26 MHz crystal
  {0x1F, 0x1000},  // GPIO6 squelch output
  {0x09, 0x03AC},
  {0x24, 0x0001},
  {0x31, 0x0031},
  {0x33, 0x45F5},
  {0x34, 0x2B89},
  {0x3F, 0x3263},
  {0x41, 0x470F},
  {0x42, 0x1036},
  {0x43, 0x00BB},
  {0x44, 0x06FF},
  {0x47, 0x7F2F},
  {0x4E, 0x0082},
  {0x4F, 0x2C62},
  {0x53, 0x0094},
  {0x54, 0x2A3C},
  {0x55, 0x0081},
  {0x56, 0x0B02},
  {0x57, 0x1C00},
  {0x5A, 0x4935},
  {0x58, 0xBCCD},
  {0x62, 0x3263},
  {0x4E, 0x2082},
  {0x63, 0x16AD},
  {0x30, 0x40A4},
};

// Calibration follows: 0x30 = 0x40A6, 100 ms, 0x30 = 0x4006, 100 ms.
static constexpr uint16_t SA8X8_CALIBRATION_START = 0x40A6;
static constexpr uint16_t SA8X8_CALIBRATION_STOP = 0x4006;

static constexpr Sa8x8Reg SA8X8_INIT_B[] = {
  {0x58, 0xBCED},
  {0x0A, 0x7BA0},
  {0x41, 0x4731},
  {0x44, 0x05FF},
  {0x59, 0x09D2},
  {0x44, 0x05CF},
  {0x44, 0x05CC},
  {0x48, 0x1A32},
  {0x60, 0x1A32},
  {0x3F, 0x29D1},
  {0x0A, 0x7BA0},
  {0x49, 0x0C96},
  {0x33, 0x45F5},
  {0x41, 0x470F},
  {0x42, 0x1036},
  {0x43, 0x00BB},
};

// The kv4p firmware does pre-emphasis and the voice filters itself, so the
// module's are bypassed in both profiles. 0x58 bits: 3 CTCSS HPF, 4 CTCSS LPF,
// 5 voice LPF, 6 voice HPF, 7 pre/de-emphasis; 1 bypasses.
static constexpr Sa8x8Reg SA8X8_PROFILE_FM[] = {
  {0x33, 0x44A5},
  {0x41, 0x4431},
  {0x42, 0x10F0},
  {0x43, 0x00A9},
  {0x58, 0xBCED},
  {0x44, 0x06FF},
  {0x40, 0x0030},
};

// The 4FSK profile of OpenRTX, which also bypasses the CTCSS LPF. It stays
// set in TX, as on the T-TWR Plus. Unlike there, bit 14 of 0x3A (voice
// channel) is needed: without it the mic input does not modulate. Measured on
// air with 0x40 = 0x0031 the TX response is flat within 1.1 dB from 300 Hz to
// 3 kHz, with a high-pass below that radioModule.h compensates; 0x40 = 0x0030
// adds a steep high-pass at 300 Hz (-42 dB at 200 Hz) that M17 does not
// survive. Switching 0x3A or 0x40 at PTT steps the carrier by up to 3 kHz for
// about a second.
//
// Key-up: R3 (1.2k) on the kv4p pulls MIC_IN to ground, and the coupling
// capacitor C9 keeps the ESP32 from correcting it, so the TX path starts with
// a large offset. 0x40 = 0x0031 alone removes it with a time constant of
// 0.67 s, holding the carrier at the deviation limit for over a second. Bit 11
// of 0x58 (undocumented) removes it: a scan of every bit of the registers the
// profiles set found no other bit that did without losing the carrier or the
// tone, and with it the carrier is within 60 Hz of its final value 0.15 s
// after key-up. It adds a first order high-pass at 30.5 Hz (within 0.2 dB from
// 15 Hz to 1 kHz) that radioModule.h compensates, and on one unit moved the
// settled carrier 225 Hz lower, which the TX frequency trim absorbs. The mic
// gain, bits 6:0 of 0x41 (about 0.5 dB a step), is 0x20 to leave the ESP32
// the headroom the low frequency compensation needs.
static constexpr Sa8x8Reg SA8X8_PROFILE_BASEBAND[] = {
  {0x3A, 0x40C2},
  {0x33, 0x45F5},
  {0x41, 0x4720},
  {0x42, 0x1036},
  {0x43, 0x00BB},
  {0x58, 0xB4FD},
  {0x44, 0x06CC},
  {0x40, 0x0031},
};

static constexpr Sa8x8Reg SA8X8_BANDWIDTH_25K[] = {
  {0x15, 0x1F00},
  {0x32, 0x7564},
  {0x3A, 0x4003},
  {0x3F, 0x29D2},
  {0x3C, 0x0E1C},
  {0x48, 0x1E38},
  {0x62, 0x3767},
  {0x65, 0x248A},
  {0x66, 0xFF2E},
  {0x7F, 0x0001},  // Page 1
  {0x06, 0x0024},
  {0x07, 0x0214},
  {0x08, 0x0224},
  {0x09, 0x0314},
  {0x0A, 0x0324},
  {0x0B, 0x0344},
  // Missing in OpenRTX AT1846S_SA8x8.cpp; the SA818S factory firmware V1.2
  // and OpenRTX AT1846S_UV3x0.cpp both write it.
  {0x0C, 0x0384},
  {0x0D, 0x1384},
  {0x0E, 0x1B84},
  {0x0F, 0x3F84},
  {0x12, 0xE0EB},
  {0x7F, 0x0000},  // Page 0
};

static constexpr Sa8x8Reg SA8X8_BANDWIDTH_12K5[] = {
  {0x15, 0x1100},
  {0x32, 0x4495},
  {0x3A, 0x4003},
  {0x3F, 0x28D0},
  {0x3C, 0x0F1E},
  {0x48, 0x1DB6},
  {0x62, 0x1425},
  {0x65, 0x2494},
  {0x66, 0xEB2E},
  {0x7F, 0x0001},  // Page 1
  {0x06, 0x0014},
  {0x07, 0x020C},
  {0x08, 0x0214},
  {0x09, 0x030C},
  {0x0A, 0x0314},
  {0x0B, 0x0324},
  {0x0C, 0x0344},
  {0x0D, 0x1344},
  {0x0E, 0x1B44},
  {0x0F, 0x3F44},
  {0x12, 0xE0EB},
  {0x7F, 0x0000},  // Page 0
};

// SA818 CTCSS codes 1 to 38 in 0.1 Hz.
static constexpr uint16_t SA8X8_CTCSS_TENTHS_HZ[] = {
  670,  719,  744,  770,  797,  825,  854,  885,  915,  948,
  974,  1000, 1035, 1072, 1109, 1148, 1188, 1230, 1273, 1318,
  1365, 1413, 1462, 1514, 1567, 1622, 1679, 1738, 1799, 1862,
  1928, 2035, 2107, 2181, 2257, 2336, 2418, 2503,
};

static inline uint16_t sa8x8CtcssTenthsHz(uint8_t code) {
  if (code == 0 || code > sizeof(SA8X8_CTCSS_TENTHS_HZ) / sizeof(SA8X8_CTCSS_TENTHS_HZ[0])) {
    return 0;
  }
  return SA8X8_CTCSS_TENTHS_HZ[code - 1];
}

// The AT1846S counts 1/16 kHz per bit.
static inline void sa8x8FrequencyRegisters(double mhz, uint16_t &high, uint16_t &low) {
  uint32_t value = (uint32_t)(mhz * 16000.0 + 0.5);
  high = (uint16_t)(value >> 16);
  low = (uint16_t)(value & 0xFFFF);
}

// The upper byte of register 0x1B is the RSSI, 137 dB above dBm.
static inline int sa8x8RssiDbm(uint16_t reg) {
  return (int)(reg >> 8) - 137;
}

// The wire format of the stock module: dBm = value * 1.2 - 160.8.
static inline uint8_t sa8x8RssiToWire(int dbm) {
  int scaled = dbm * 10 + 1608;
  if (scaled < 0) {
    return 0;
  }
  int value = (scaled + 6) / 12;
  return (uint8_t)(value > 255 ? 255 : value);
}

static inline bool sa8x8IsOk(const char *reply) {
  return strcmp(reply, "OK") == 0;
}

static inline bool sa8x8IsVersion(const char *reply) {
  return strncmp(reply, "sa8x8-fw/", 9) == 0;
}

// Parses the decimal register value of an AT+PEEK reply.
static inline bool sa8x8ParseValue(const char *reply, uint16_t &value) {
  if (*reply == '\0') {
    return false;
  }
  uint32_t parsed = 0;
  for (const char *c = reply; *c != '\0'; c++) {
    if (*c < '0' || *c > '9') {
      return false;
    }
    parsed = parsed * 10 + (uint32_t)(*c - '0');
    if (parsed > 0xFFFF) {
      return false;
    }
  }
  value = (uint16_t)parsed;
  return true;
}
