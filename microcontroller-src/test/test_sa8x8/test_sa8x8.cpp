/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <unity.h>
#include "../../kv4p_ht_esp32_wroom_32/sa8x8.h"

void test_ctcss_codes_map_to_tones() {
  TEST_ASSERT_EQUAL_UINT16(0, sa8x8CtcssTenthsHz(0));
  TEST_ASSERT_EQUAL_UINT16(670, sa8x8CtcssTenthsHz(1));
  TEST_ASSERT_EQUAL_UINT16(1000, sa8x8CtcssTenthsHz(12));
  TEST_ASSERT_EQUAL_UINT16(2503, sa8x8CtcssTenthsHz(38));
  TEST_ASSERT_EQUAL_UINT16(0, sa8x8CtcssTenthsHz(39));
}

void test_frequency_registers_count_sixteenths_of_a_khz() {
  uint16_t high;
  uint16_t low;
  sa8x8FrequencyRegisters(145.5f, high, low);
  TEST_ASSERT_EQUAL_UINT32(145500000ULL * 16 / 1000, ((uint32_t)high << 16) | low);
  sa8x8FrequencyRegisters(435.0f, high, low);
  TEST_ASSERT_EQUAL_UINT32(435000000ULL * 16 / 1000, ((uint32_t)high << 16) | low);
}

void test_rssi_register_is_dbm_plus_137() {
  TEST_ASSERT_EQUAL_INT(-137, sa8x8RssiDbm(0x0000));
  TEST_ASSERT_EQUAL_INT(-100, sa8x8RssiDbm(37 << 8));
  TEST_ASSERT_EQUAL_INT(-100, sa8x8RssiDbm((37 << 8) | 0xFF));
}

void test_rssi_wire_format_matches_stock_scale() {
  // dBm = wire * 1.2 - 160.8
  TEST_ASSERT_EQUAL_UINT8(20, sa8x8RssiToWire(-137));
  TEST_ASSERT_EQUAL_UINT8(51, sa8x8RssiToWire(-100));
  TEST_ASSERT_EQUAL_UINT8(0, sa8x8RssiToWire(-200));
  TEST_ASSERT_EQUAL_UINT8(255, sa8x8RssiToWire(500));
}

void test_replies_are_recognised() {
  TEST_ASSERT_TRUE(sa8x8IsOk("OK"));
  TEST_ASSERT_FALSE(sa8x8IsOk("ERR"));
  TEST_ASSERT_TRUE(sa8x8IsVersion("sa8x8-fw/v1.4.1.r0"));
  TEST_ASSERT_FALSE(sa8x8IsVersion("+VERSION:V1.2"));
  TEST_ASSERT_TRUE(sa8x8IsVersion("sa8x8-fw/kv4p"));
}

void test_register_values_are_parsed() {
  uint16_t value = 0;
  TEST_ASSERT_TRUE(sa8x8ParseValue("0", value));
  TEST_ASSERT_EQUAL_UINT16(0, value);
  TEST_ASSERT_TRUE(sa8x8ParseValue("48365", value));
  TEST_ASSERT_EQUAL_UINT16(48365, value);
  TEST_ASSERT_TRUE(sa8x8ParseValue("65535", value));
  TEST_ASSERT_FALSE(sa8x8ParseValue("65536", value));
  TEST_ASSERT_FALSE(sa8x8ParseValue("ERR", value));
  TEST_ASSERT_FALSE(sa8x8ParseValue("", value));
}

void test_baseband_profile_bypasses_all_voice_filters() {
  for (const Sa8x8Reg &r : SA8X8_PROFILE_BASEBAND) {
    if (r.reg == 0x58) {
      // CTCSS HPF and LPF, voice LPF and HPF, pre/de-emphasis.
      TEST_ASSERT_EQUAL_HEX16(0x00F8, r.value & 0x00F8);
    }
  }
}

int main(int, char **) {
  UNITY_BEGIN();
  RUN_TEST(test_ctcss_codes_map_to_tones);
  RUN_TEST(test_frequency_registers_count_sixteenths_of_a_khz);
  RUN_TEST(test_rssi_register_is_dbm_plus_137);
  RUN_TEST(test_rssi_wire_format_matches_stock_scale);
  RUN_TEST(test_replies_are_recognised);
  RUN_TEST(test_register_values_are_parsed);
  RUN_TEST(test_baseband_profile_bypasses_all_voice_filters);
  return UNITY_END();
}
