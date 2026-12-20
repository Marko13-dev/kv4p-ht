/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// Cancels the phase lead that high-pass poles in the TX audio path leave in
// the M17 band, without the low frequency boost a causal filter would need.
// A first order allpass, (w - s) / (w + s), run backwards in time lags the
// phase by 2 * atan(fc / f) at f, which matches the lead of a few high-pass
// poles above them in frequency (SA8X8_TX_PHASE_CORNER_HZ in radioModule.h).
//
// The input is cut into blocks. Once a block is complete, the one before it is
// filtered backwards, starting from rest at the end of the new block: one
// block is long enough for that start to decay (at 60.5 Hz and 24 kHz, 512
// samples are eight time constants, -70 dB). The output is therefore delayed
// by two blocks, 1024 samples.
//
// The ESP32 has little memory to spare, so the blocks are held as 16 bit
// samples at half the level, which leaves twice the range of a 16 bit output.
// begin() allocates them when a transmission starts and end() frees them.
// Each 1 kB block is allocated on its own: after the first transmission the
// heap is fragmented, and a single 6 kB buffer no longer fit from the second
// transmission on.
class TxPhaseCompensation {
public:
  static constexpr size_t BLOCK = 512;
  static constexpr size_t DELAY = 2 * BLOCK;

  TxPhaseCompensation(float cornerHz, float sampleRate) {
    // Bilinear transform of (w - s) / (w + s); its gain is -1 at high
    // frequencies, which process() undoes.
    const float k = 2.0f * sampleRate;
    const float w = 2.0f * 3.14159265f * cornerHz;
    c = (w - k) / (w + k);
  }

  ~TxPhaseCompensation() { end(); }
  TxPhaseCompensation(const TxPhaseCompensation &) = delete;
  TxPhaseCompensation &operator=(const TxPhaseCompensation &) = delete;

  // Allocates the blocks and clears them; false if there is no memory.
  bool begin() {
    for (size_t b = 0; b < BLOCKS; b++) {
      if (blocks[b] == nullptr) {
        blocks[b] = (int16_t *)calloc(BLOCK, sizeof(int16_t));
        if (blocks[b] == nullptr) {
          end();
          return false;
        }
      } else {
        memset(blocks[b], 0, BLOCK * sizeof(int16_t));
      }
    }
    current = 0;
    pos = 0;
    return true;
  }

  void end() {
    for (size_t b = 0; b < BLOCKS; b++) {
      free(blocks[b]);
      blocks[b] = nullptr;
    }
  }

  bool active() const { return blocks[OUT_BLOCK] != nullptr; }

  // Only while active().
  float process(float in) {
    float out = blocks[OUT_BLOCK][pos] * SCALE;
    blocks[current][pos] = store(in);
    pos++;
    if (pos == BLOCK) {
      filterPreviousBlock();
      current ^= 1;
      pos = 0;
    }
    return out;
  }

private:
  // y[n] = c * x[n] + x[n + 1] - c * y[n + 1], from the end of the block just
  // completed back to the start of the previous one.
  void filterPreviousBlock() {
    const int16_t *inputs[2] = {blocks[current ^ 1], blocks[current]};
    float x1 = 0.0f, y1 = 0.0f;
    for (size_t b = 2; b-- > 0;) {
      for (size_t i = BLOCK; i-- > 0;) {
        float x = inputs[b][i];
        float y = c * x + x1 - c * y1;
        x1 = x;
        y1 = y;
        if (b == 0) {
          blocks[OUT_BLOCK][i] = store(-y * SCALE);
        }
      }
    }
  }

  static int16_t store(float v) {
    float h = v / SCALE;
    if (h > 32767.0f) return 32767;
    if (h < -32768.0f) return -32768;
    return (int16_t)lroundf(h);
  }

  static constexpr float SCALE = 2.0f;
  // blocks[0] and blocks[1] take the input in turn; blocks[OUT_BLOCK] holds
  // the filtered block being played.
  static constexpr size_t OUT_BLOCK = 2;
  static constexpr size_t BLOCKS = 3;

  int16_t *blocks[BLOCKS] = {nullptr, nullptr, nullptr};
  float c;
  size_t current = 0;
  size_t pos = 0;
};
