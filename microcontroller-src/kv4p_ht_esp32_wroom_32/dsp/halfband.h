/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once

#include <stdint.h>
#include <stddef.h>

// 11-tap halfband lowpass, Q15. Taps 1, 3, 7 and 9 are zero; tap 5 is 0.5.
// The cutoff sits at a quarter of the input rate, so M17 4FSK (< 6 kHz)
// passes 48 kHz <-> 24 kHz unchanged.
namespace halfband {
static constexpr int32_t H0 = 200;
static constexpr int32_t H2 = -1625;
static constexpr int32_t H4 = 9617;
static constexpr int32_t H5 = 16384;

static inline int16_t saturate(int32_t v) {
  if (v > INT16_MAX) return INT16_MAX;
  if (v < INT16_MIN) return INT16_MIN;
  return (int16_t)v;
}
}

class HalfbandDecimator {
public:
  // Returns true when a new output sample is written to *out.
  bool process(int16_t in, int16_t *out) {
    for (size_t i = TAPS - 1; i > 0; i--) {
      hist[i] = hist[i - 1];
    }
    hist[0] = in;
    phase ^= 1;
    if (phase != 0) {
      return false;
    }
    int32_t acc = halfband::H0 * (hist[0] + hist[10])
                + halfband::H2 * (hist[2] + hist[8])
                + halfband::H4 * (hist[4] + hist[6])
                + halfband::H5 * hist[5];
    *out = halfband::saturate(acc >> 15);
    return true;
  }

  void reset() {
    for (size_t i = 0; i < TAPS; i++) hist[i] = 0;
    phase = 0;
  }

private:
  static constexpr size_t TAPS = 11;
  int32_t hist[TAPS] = {0};
  uint8_t phase = 0;
};

class HalfbandInterpolator {
public:
  // Writes two output samples for each input sample, with unity passband gain.
  void process(int16_t in, int16_t *out) {
    for (size_t i = HIST - 1; i > 0; i--) {
      hist[i] = hist[i - 1];
    }
    hist[0] = in;
    int32_t acc = halfband::H0 * (hist[0] + hist[5])
                + halfband::H2 * (hist[1] + hist[4])
                + halfband::H4 * (hist[2] + hist[3]);
    out[0] = halfband::saturate(acc >> 14);
    out[1] = (int16_t)hist[2];
  }

  void reset() {
    for (size_t i = 0; i < HIST; i++) hist[i] = 0;
  }

private:
  static constexpr size_t HIST = 6;
  int32_t hist[HIST] = {0};
};
