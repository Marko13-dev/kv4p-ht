/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

// Pre-compensates the low frequency cut of the kv4p HT TX audio path, so the
// M17 baseband reaches the modulator flat. Each stage is a first order shelf,
// H(s) = (s + wc) / (s + wl): it cancels a high-pass pole of the path at wc
// and leaves one at wl, which bounds the stage's gain at DC to wc / wl.
class TxLowFrequencyCompensation {
public:
  static constexpr size_t MAX_STAGES = 3;

  TxLowFrequencyCompensation(const float *cornersHz, size_t stages,
                             float shelfHz, float sampleRate)
      : stages(stages < MAX_STAGES ? stages : MAX_STAGES) {
    for (size_t i = 0; i < this->stages; i++) {
      stage[i].init(cornersHz[i], shelfHz, sampleRate);
    }
  }

  float process(float in) {
    float y = in;
    for (size_t i = 0; i < stages; i++) {
      y = stage[i].process(y);
    }
    return y;
  }

  void reset() {
    for (size_t i = 0; i < stages; i++) {
      stage[i].reset();
    }
  }

private:
  struct Shelf {
    float b0 = 1.0f, b1 = 0.0f, a1 = 0.0f;
    float x1 = 0.0f, y1 = 0.0f;

    // Bilinear transform of (s + wc) / (s + wl).
    void init(float fc, float fl, float fs) {
      const float k = 2.0f * fs;
      const float wc = 2.0f * 3.14159265f * fc;
      const float wl = 2.0f * 3.14159265f * fl;
      b0 = (k + wc) / (k + wl);
      b1 = (wc - k) / (k + wl);
      a1 = (wl - k) / (k + wl);
    }

    float process(float x) {
      float y = b0 * x + b1 * x1 - a1 * y1;
      x1 = x;
      y1 = y;
      return y;
    }

    void reset() {
      x1 = 0.0f;
      y1 = 0.0f;
    }
  };

  size_t stages;
  Shelf stage[MAX_STAGES];
};
