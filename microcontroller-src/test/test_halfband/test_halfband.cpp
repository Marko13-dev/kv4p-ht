/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <unity.h>
#include <math.h>
#include "../../kv4p_ht_esp32_wroom_32/dsp/halfband.h"

static const float PI_F = 3.14159265358979323846f;

static float decimatorGainAt(int hz) {
  HalfbandDecimator dec;
  float inI = 0, inQ = 0, outI = 0, outQ = 0;
  int outIdx = 0;
  for (int i = 0; i < 48000; ++i) {
    const float phase = 2.0f * PI_F * hz * i / 48000.0f;
    const int16_t input = (int16_t)lroundf(8000.0f * sinf(phase));
    if (i >= 24000) {
      inI += input * cosf(phase);
      inQ += input * sinf(phase);
    }
    int16_t output;
    if (dec.process(input, &output)) {
      const float outPhase = 2.0f * PI_F * hz * outIdx / 24000.0f;
      if (i >= 24000) {
        outI += output * cosf(outPhase);
        outQ += output * sinf(outPhase);
      }
      outIdx++;
    }
  }
  // Half as many output samples contribute to the output sums.
  return 2.0f * hypotf(outI, outQ) / hypotf(inI, inQ);
}

static float interpolatorGainAt(int hz) {
  HalfbandInterpolator interp;
  float inI = 0, inQ = 0, outI = 0, outQ = 0;
  for (int i = 0; i < 24000; ++i) {
    const float phase = 2.0f * PI_F * hz * i / 24000.0f;
    const int16_t input = (int16_t)lroundf(8000.0f * sinf(phase));
    int16_t output[2];
    interp.process(input, output);
    if (i >= 12000) {
      inI += input * cosf(phase);
      inQ += input * sinf(phase);
      for (int k = 0; k < 2; ++k) {
        const float outPhase = 2.0f * PI_F * hz * (2 * i + k) / 48000.0f;
        outI += output[k] * cosf(outPhase);
        outQ += output[k] * sinf(outPhase);
      }
    }
  }
  return hypotf(outI, outQ) / (2.0f * hypotf(inI, inQ));
}

void test_decimator_passband_is_flat() {
  const int frequencies[] = {100, 1000, 2400, 4800};
  for (int hz : frequencies) {
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 1.0f, decimatorGainAt(hz));
  }
}

void test_interpolator_passband_is_flat() {
  const int frequencies[] = {100, 1000, 2400, 4800};
  for (int hz : frequencies) {
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 1.0f, interpolatorGainAt(hz));
  }
}

void test_decimator_emits_every_second_sample() {
  HalfbandDecimator dec;
  int16_t out;
  int count = 0;
  for (int i = 0; i < 480; ++i) {
    if (dec.process(1000, &out)) count++;
  }
  TEST_ASSERT_EQUAL_INT(240, count);
  TEST_ASSERT_INT_WITHIN(2, 1000, out);
}

int main(int, char **) {
  UNITY_BEGIN();
  RUN_TEST(test_decimator_passband_is_flat);
  RUN_TEST(test_interpolator_passband_is_flat);
  RUN_TEST(test_decimator_emits_every_second_sample);
  return UNITY_END();
}
