/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <unity.h>
#include <math.h>
#include "../../kv4p_ht_esp32_wroom_32/dsp/txLowFrequencyCompensation.h"
#include "../../kv4p_ht_esp32_wroom_32/dsp/txPhaseCompensation.h"

static const float PI_F = 3.14159265358979323846f;
static const float RATE = 24000.0f;
static const float CORNERS_HZ[] = {150.0f, 100.0f, 90.0f};
static const size_t STAGES = sizeof(CORNERS_HZ) / sizeof(CORNERS_HZ[0]);
static const float SHELF_HZ = 20.0f;
static const float PHASE_CORNER_HZ = 33.0f;

// Gain and phase of a filter at hz, from the second half of two seconds of
// a sine, against the input delayed by delay samples.
template <typename Filter>
static void response(Filter &filter, float hz, size_t delay, float &gain,
                     float &phase) {
  const int n = 48000;
  float inI = 0, inQ = 0, outI = 0, outQ = 0;
  for (int i = 0; i < n; ++i) {
    const float out = filter.process(500.0f * sinf(2.0f * PI_F * hz * i / RATE));
    if (i >= n / 2) {
      const float ref = 2.0f * PI_F * hz * (float)(i - (int)delay) / RATE;
      inI += 500.0f * sinf(ref) * cosf(ref);
      inQ += 500.0f * sinf(ref) * sinf(ref);
      outI += out * cosf(ref);
      outQ += out * sinf(ref);
    }
  }
  gain = hypotf(outI, outQ) / hypotf(inI, inQ);
  phase = atan2f(outI, outQ) - atan2f(inI, inQ);
}

static float shelfGain(float hz) {
  TxLowFrequencyCompensation comp(CORNERS_HZ, STAGES, SHELF_HZ, RATE);
  float gain, phase;
  response(comp, hz, 0, gain, phase);
  return gain;
}

static float analogGain(float hz) {
  float g = 1.0f;
  for (float fc : CORNERS_HZ) {
    g *= sqrtf((hz * hz + fc * fc) / (hz * hz + SHELF_HZ * SHELF_HZ));
  }
  return g;
}

void test_matches_analog_response() {
  const float frequencies[] = {50, 100, 200, 500, 1000, 2400};
  for (float hz : frequencies) {
    TEST_ASSERT_FLOAT_WITHIN(0.05f * analogGain(hz), analogGain(hz), shelfGain(hz));
  }
}

void test_passband_is_nearly_flat() {
  TEST_ASSERT_FLOAT_WITHIN(0.04f, 1.0f, shelfGain(1000));
  TEST_ASSERT_FLOAT_WITHIN(0.04f, 1.0f, shelfGain(2400));
}

void test_phase_compensation_is_a_delayed_allpass() {
  const float frequencies[] = {50, 100, 200, 500, 1000, 2400};
  for (float hz : frequencies) {
    TxPhaseCompensation comp(PHASE_CORNER_HZ, RATE);
    TEST_ASSERT_TRUE(comp.begin());
    float gain, phase;
    response(comp, hz, TxPhaseCompensation::DELAY, gain, phase);
    const float lag = 2.0f * atanf(PHASE_CORNER_HZ / hz);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.0f, gain);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, -lag, remainderf(phase, 2.0f * PI_F));
  }
}

// A second transmission must start from rest, with or without end() between.
void test_phase_compensation_restarts() {
  TxPhaseCompensation comp(PHASE_CORNER_HZ, RATE);
  float first, second, third, phase;
  TEST_ASSERT_TRUE(comp.begin());
  response(comp, 100, TxPhaseCompensation::DELAY, first, phase);
  TEST_ASSERT_TRUE(comp.begin());
  response(comp, 100, TxPhaseCompensation::DELAY, second, phase);
  comp.end();
  TEST_ASSERT_FALSE(comp.active());
  TEST_ASSERT_TRUE(comp.begin());
  response(comp, 100, TxPhaseCompensation::DELAY, third, phase);
  TEST_ASSERT_EQUAL_FLOAT(first, second);
  TEST_ASSERT_EQUAL_FLOAT(first, third);
}

int main(int, char **) {
  UNITY_BEGIN();
  RUN_TEST(test_matches_analog_response);
  RUN_TEST(test_passband_is_nearly_flat);
  RUN_TEST(test_phase_compensation_is_a_delayed_allpass);
  RUN_TEST(test_phase_compensation_restarts);
  return UNITY_END();
}
