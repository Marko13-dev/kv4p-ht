/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once

#include <Arduino.h>
#include <DRA818.h>
#include <esp_task_wdt.h>
#include "globals.h"
#include "debug.h"
#include "sa8x8.h"

// Firmware of the SA818S module: the factory one, driven with the DRA818
// commands, or OpenRTX sa8x8-fw, driven through the AT1846S registers.
// Auto detects by default; build with -DRF_MODULE_FW=RF_MODULE_FW_STOCK or
// RF_MODULE_FW_SA8X8 to skip the other.
#define RF_MODULE_FW_AUTO 0
#define RF_MODULE_FW_STOCK 1
#define RF_MODULE_FW_SA8X8 2
#ifndef RF_MODULE_FW
#define RF_MODULE_FW RF_MODULE_FW_AUTO
#endif

// TX baseband path with sa8x8-fw, measured on air with an RTL-SDR (M17
// baseband sent, FM demodulated capture compared with it). Below 1 kHz it is
// a high-pass with poles at 22.4, 95.8 and 136.1 Hz, within 0.5 dB and 4
// degrees from 20 to 300 Hz: -7.7 dB and +93 degrees at 100 Hz. M17 does not
// decode through it. Bit 11 of 0x58, set in SA8X8_PROFILE_BASEBAND against
// the key-up offset, adds a pole at 30.5 Hz. The shelves cancel all but the
// lowest pole down to 30 Hz; the poles left there would still lead the phase
// by 60 degrees at 100 Hz, which is enough to lose most frames, so an allpass
// run backwards in time cancels that lead (corner fitted within 1.4 degrees
// from 50 Hz to 2.4 kHz). Shelving lower boosts the low frequencies of real
// M17 traffic, whose symbols are random, into clipping: down to 22 Hz, 13 of
// 246 frames of random payload failed on air, none at 30 Hz.
static constexpr float SA8X8_TX_POLES_HZ[] = {136.1f, 95.8f, 30.5f};
static constexpr float SA8X8_TX_SHELF_HZ = 30.0f;
static constexpr float SA8X8_TX_PHASE_CORNER_HZ = 60.5f;

// The kv4p HT's SA818 receives on the programmed frequency but may transmit
// off it, which the factory firmware probably trimmed per unit and sa8x8-fw
// does not: one unit transmitted 5.8 kHz (-12.96 ppm) low at 446 MHz,
// measured against another radio, and a receiver with a 12.5 kHz filter
// could not decode its M17; its receiver decoded M17 on the channel. Build
// with the unit's TX error, in parts per billion (negative: the transmitter
// is low), to program the TX frequency that much higher; 0 turns it off. The
// default is that unit's, measured on air with an RTL-SDR: -12960 ppb, plus
// -796 ppb for the 355 Hz the carrier settled lower with bit 11 of 0x58 set
// (SA8X8_PROFILE_BASEBAND), which leaves it within about 30 Hz.
#ifndef KV4P_SA8X8_TX_FREQ_ERROR_PPB
#define KV4P_SA8X8_TX_FREQ_ERROR_PPB -13756
#endif

// With the mic gain of SA8X8_PROFILE_BASEBAND the modulator deviates 0.37 Hz
// per LSB at 1 kHz and limits at about +-3.1 kHz. The app sends the M17
// baseband at 4 % of full scale, outer symbols at 904 LSB; this gain puts
// them at 2.4 kHz. The shelves raise the peaks about four times, which just
// fits 16 bits.
#ifndef KV4P_SA8X8_TX_BASEBAND_GAIN_PERMILLE
#define KV4P_SA8X8_TX_BASEBAND_GAIN_PERMILLE 7175
#endif

enum RadioModuleFw : uint8_t {
  RADIO_FW_STOCK = 0,
  RADIO_FW_SA8X8 = 1,
};
RadioModuleFw radioModuleFw = RADIO_FW_STOCK;

DRA818 sa818_vhf(&Serial2, SA818_VHF);
DRA818 sa818_uhf(&Serial2, SA818_UHF);
DRA818 &sa818 = sa818_vhf;

static constexpr uint32_t SA8X8_REPLY_TIMEOUT_MS = 100;
static constexpr uint32_t SA8X8_RAW_TIMEOUT_MS = 500;
static constexpr uint32_t SA8X8_FLUSH_MS = 20;
static constexpr uint32_t SA8X8_BOOT_WAIT_MS = 2000;
static constexpr uint32_t SA8X8_PROBE_PERIOD_MS = 100;
static constexpr int SA8X8_DETECT_ATTEMPTS = 4;
static constexpr uint8_t SA8X8_RSSI_FAILURES_BEFORE_RECOVERY = 5;
static constexpr uint32_t SA8X8_SLOW_BAUD = 9600;
static constexpr uint32_t SA8X8_FAST_BAUD = 115200;
// The module switches speed shortly after it answers AT+TURBO.
static constexpr uint32_t SA8X8_TURBO_SETTLE_MS = 10;
// The module polls the PTT line in its main loop.
static constexpr uint32_t SA8X8_PTT_SETTLE_MS = 5;
static constexpr uint32_t SA8X8_INIT_RESET_MS = 50;
static constexpr uint32_t SA8X8_INIT_CALIBRATION_MS = 100;

struct Sa8x8State {
  bool profileValid;
  bool profileBaseband;
  uint8_t profileBandwidth;
  uint8_t bandwidth;
  float freqTx;
  float freqRx;
  uint8_t ctcssTx;
  bool txPrepared;
  int8_t amplifier;  // -1 until set
};
Sa8x8State sa8x8State = {false, false, 0, DRA818_25K, 0.0f, 0.0f, 0, false, -1};

void drainRadioSerial() {
  while (Serial2.available()) {
    Serial2.read();
  }
}

// ---------------------------------------------------------------------------
// sa8x8-fw
// ---------------------------------------------------------------------------

// Reads one reply line without its line ending.
static bool sa8x8ReadLine(char *line, size_t size, uint32_t timeoutMs) {
  size_t length = 0;
  uint32_t deadline = millis() + timeoutMs;
  while ((int32_t)(deadline - millis()) > 0) {
    while (Serial2.available()) {
      char c = (char)Serial2.read();
      if (c == '\n') {
        if (length > 0) {
          line[length] = '\0';
          return true;
        }
      } else if (c != '\r' && length + 1 < size) {
        line[length++] = c;
      }
    }
    delay(1);
  }
  line[length] = '\0';
  return false;
}

// Text sent at the wrong speed arrives as zero bytes without a line end, and
// the module drops the next command along with them. A line end finishes them.
static void sa8x8Flush() {
  Serial2.print("\r\n");
  Serial2.flush();
  delay(SA8X8_FLUSH_MS);
  drainRadioSerial();
}

static bool sa8x8Command(const char *command, char *reply, size_t size) {
  esp_task_wdt_reset();
  drainRadioSerial();
  Serial2.print(command);
  Serial2.print("\r\n");
  return sa8x8ReadLine(reply, size, SA8X8_REPLY_TIMEOUT_MS);
}

static bool sa8x8CommandOk(const char *command) {
  char reply[16];
  return sa8x8Command(command, reply, sizeof(reply)) && sa8x8IsOk(reply);
}

static bool sa8x8Poke(uint8_t reg, uint16_t value) {
  char command[24];
  snprintf(command, sizeof(command), "AT+POKE=%u,%u", (unsigned)reg, (unsigned)value);
  return sa8x8CommandOk(command);
}

static bool sa8x8Peek(uint8_t reg, uint16_t &value) {
  char command[16];
  char reply[16];
  snprintf(command, sizeof(command), "AT+PEEK=%u", (unsigned)reg);
  return sa8x8Command(command, reply, sizeof(reply)) && sa8x8ParseValue(reply, value);
}

static bool sa8x8MaskSet(uint8_t reg, uint16_t mask, uint16_t value) {
  uint16_t current;
  return sa8x8Peek(reg, current) && sa8x8Poke(reg, (current & ~mask) | (value & mask));
}

static bool sa8x8WriteTable(const Sa8x8Reg *table, size_t count) {
  bool ok = true;
  for (size_t i = 0; i < count; i++) {
    ok &= sa8x8Poke(table[i].reg, table[i].value);
  }
  return ok;
}

#define SA8X8_WRITE_TABLE(table) sa8x8WriteTable(table, sizeof(table) / sizeof(table[0]))

// A change of the main parameters only takes effect after power cycling the
// transceiver, so RX and TX are switched off and restored.
static bool sa8x8Reload() {
  uint16_t function;
  return sa8x8Peek(SA8X8_REG_FUNC, function)
    && sa8x8Poke(SA8X8_REG_FUNC, function & ~SA8X8_FUNC_MASK)
    && sa8x8Poke(SA8X8_REG_FUNC, function);
}

// errorPpb is how far the module is off on this frequency, in parts per
// billion; the register gets the frequency that lands on mhz.
static bool sa8x8SetFrequency(float mhz, int32_t errorPpb = 0) {
  uint16_t high;
  uint16_t low;
  sa8x8FrequencyRegisters(mhz / (1.0 + errorPpb * 1e-9), high, low);
  return sa8x8Poke(0x29, high) && sa8x8Poke(0x2A, low) && sa8x8Reload();
}

static bool sa8x8SetBandwidth(uint8_t bandwidth) {
  bool wide = bandwidth == DRA818_25K;
  bool ok = wide ? SA8X8_WRITE_TABLE(SA8X8_BANDWIDTH_25K) : SA8X8_WRITE_TABLE(SA8X8_BANDWIDTH_12K5);
  ok &= sa8x8MaskSet(SA8X8_REG_FUNC, SA8X8_BANDWIDTH_FLAG_MASK, wide ? SA8X8_BANDWIDTH_FLAG_MASK : 0);
  ok &= sa8x8Reload();
  return ok;
}

static bool sa8x8EnableTxCtcss(uint16_t tenthsHz) {
  return sa8x8Poke(0x4A, tenthsHz * 10) && sa8x8Poke(0x4B, 0) && sa8x8Poke(0x4C, 0)
    && sa8x8MaskSet(0x4E, 0x0600, 0x0600);
}

static bool sa8x8DisableCtcss() {
  bool ok = sa8x8MaskSet(0x4E, 0x0600, 0);
  ok &= sa8x8MaskSet(0x3A, 0x001F, 0);
  ok &= sa8x8Poke(0x4A, 0);
  ok &= sa8x8Poke(0x4D, 0);
  return ok;
}

static bool sa8x8InitTransceiver() {
  bool ok = sa8x8Poke(SA8X8_REG_FUNC, 0x0001);  // Soft reset
  delay(SA8X8_INIT_RESET_MS);
  ok &= SA8X8_WRITE_TABLE(SA8X8_INIT_A);
  delay(SA8X8_INIT_RESET_MS);
  ok &= sa8x8Poke(SA8X8_REG_FUNC, SA8X8_CALIBRATION_START);
  delay(SA8X8_INIT_CALIBRATION_MS);
  ok &= sa8x8Poke(SA8X8_REG_FUNC, SA8X8_CALIBRATION_STOP);
  delay(SA8X8_INIT_CALIBRATION_MS);
  ok &= SA8X8_WRITE_TABLE(SA8X8_INIT_B);
  ok &= sa8x8DisableCtcss();
  return ok;
}

// Profile, bandwidth and receive frequency of the stored channel. The profile
// and bandwidth are only rewritten when they changed.
static bool sa8x8Apply() {
  bool baseband = basebandEnabled();
  uint8_t bandwidth = baseband ? DRA818_25K : sa8x8State.bandwidth;
  bool ok = true;
  if (!sa8x8State.profileValid || baseband != sa8x8State.profileBaseband
      || bandwidth != sa8x8State.profileBandwidth) {
    sa8x8State.profileValid = false;
    // The bandwidth tables write register 0x3A, which the baseband profile sets after them.
    ok &= sa8x8SetBandwidth(bandwidth);
    if (baseband) {
      ok &= SA8X8_WRITE_TABLE(SA8X8_PROFILE_BASEBAND);
    } else {
      ok &= SA8X8_WRITE_TABLE(SA8X8_PROFILE_FM);
      ok &= sa8x8MaskSet(0x57, 0x0001, 0);  // Audio feedback off
    }
    if (ok) {
      sa8x8State.profileValid = true;
      sa8x8State.profileBaseband = baseband;
      sa8x8State.profileBandwidth = bandwidth;
    }
  }
  ok &= sa8x8SetFrequency(sa8x8State.freqRx);
  ok &= sa8x8MaskSet(SA8X8_REG_FUNC, SA8X8_FUNC_MASK, SA8X8_FUNC_RX);
  return ok;
}

// The module restarts with the ESP32 and then listens at the slow speed, so
// that is asked until it answers, which takes about 0.7 s. Text at the wrong
// speed is avoided, as it can leave the module deaf. The fast speed is only
// tried at the end, for a module that did not restart.
static bool sa8x8Probe() {
  char reply[40];
  bool version = false;
  bool fast = false;
  Serial2.updateBaudRate(SA8X8_SLOW_BAUD);
  uint32_t deadline = millis() + SA8X8_BOOT_WAIT_MS;
  do {
    delay(SA8X8_PROBE_PERIOD_MS);
    version = sa8x8Command("AT+VERSION", reply, sizeof(reply)) && sa8x8IsVersion(reply);
  } while (!version && (int32_t)(deadline - millis()) > 0);
  if (!version) {
    fast = true;
    Serial2.updateBaudRate(SA8X8_FAST_BAUD);
    sa8x8Flush();
    version = sa8x8Command("AT+VERSION", reply, sizeof(reply)) && sa8x8IsVersion(reply);
  }
  debug_log_printf(COMMAND_DEBUG_INFO, "sa8x8 probe at %s speed: '%s'", fast ? "fast" : "slow", reply);
  if (!version) {
    return false;
  }

  // The reset cause tells why a module restarted; older images answer ERR.
  char flags[16];
  sa8x8Command("AT+RESF", flags, sizeof(flags));
  debug_log_printf(COMMAND_DEBUG_INFO, "sa8x8 reset flags: '%s'", flags);
  if (fast) {
    return true;
  }
  // The end of the reply can be garbled by the speed change; the start tells enough.
  sa8x8Command("AT+TURBO", reply, sizeof(reply));
  if (strncmp(reply, "OK", 2) != 0) {
    return false;
  }
  Serial2.flush();
  delay(SA8X8_TURBO_SETTLE_MS);
  Serial2.updateBaudRate(SA8X8_FAST_BAUD);
  // The module is busy switching speed, the first command may be lost.
  for (int attempt = 0; attempt < 3; attempt++) {
    sa8x8Flush();
    if (sa8x8CommandOk("AT")) {
      return true;
    }
  }
  debug_log_printf(COMMAND_DEBUG_INFO, "sa8x8 probe: no answer after AT+TURBO");
  return false;
}

static bool sa8x8Alive() {
  sa8x8Flush();
  return sa8x8CommandOk("AT");
}

// A module that restarted is at the slow speed again with its default settings.
static bool sa8x8Recover() {
  sa8x8State.profileValid = false;
  sa8x8State.txPrepared = false;
  sa8x8State.amplifier = -1;
  debug_log_printf(COMMAND_DEBUG_INFO, "sa8x8 module restarted");
  return sa8x8Probe() && sa8x8Apply();
}

// ---------------------------------------------------------------------------
// Factory firmware
// ---------------------------------------------------------------------------

static bool stockDetect(bool isHigh) {
  Serial2.updateBaudRate(SA8X8_SLOW_BAUD);
  sa8x8Flush();
  sa818 = (hw.rfModuleType == RF_SA818_UHF) ? sa818_uhf : sa818_vhf;
  if (hw.features.hasHL) {
    pinMode(hw.pins.pinHl, OUTPUT);
    digitalWrite(hw.pins.pinHl, isHigh ? LOW : HIGH);
  }
  // The handshake has 3 retries internally with 2 seconds between each
  // attempt, and there are 3 more on top, which gives the module up to 20
  // seconds to power up.
  for (int i = 0; i < 3; i++) {
    esp_task_wdt_reset();
    if (sa818.handshake()) {
      sa818.volume(hw.volume);
      sa818.filters(false, false, false);
      return true;
    }
  }
  return false;
}

// ---------------------------------------------------------------------------
// Interface used by the firmware
// ---------------------------------------------------------------------------

// High power is the H/L pin low. The factory firmware leaves that pin to the
// ESP32; sa8x8-fw drives it itself, so the ESP32 must not and sets the power
// with AT+AMP.
void radioModuleSetHighPower(bool high) {
  if (radioModuleFw == RADIO_FW_STOCK) {
    if (hw.features.hasHL) {
      digitalWrite(hw.pins.pinHl, high ? LOW : HIGH);
    }
  } else if (sa8x8State.amplifier != (int8_t)high) {
    if (sa8x8CommandOk(high ? "AT+AMP=1" : "AT+AMP=0")) {
      sa8x8State.amplifier = high;
    }
  }
}

// Returns true when a module answered.
bool radioModuleDetect(bool isHigh) {
  radioModuleFw = RADIO_FW_STOCK;
#if RF_MODULE_FW != RF_MODULE_FW_STOCK
  // The module restarts now and then while the transceiver chip is reset, and
  // is at the slow speed again afterwards, so a failed init is simply retried.
  for (int attempt = 0; attempt < SA8X8_DETECT_ATTEMPTS; attempt++) {
    if (!sa8x8Probe()) {
      continue;
    }
    radioModuleFw = RADIO_FW_SA8X8;
    if (hw.features.hasHL) {
      // The module drives H/L itself and sets the power with AT+AMP.
      pinMode(hw.pins.pinHl, INPUT);
    }
    // The module leaves the transceiver alone until a host initialises it; the
    // kv4p build does so itself only for hosts that speak the factory protocol.
    if (sa8x8InitTransceiver()) {
      radioModuleSetHighPower(isHigh);
      return true;
    }
    debug_log_printf(COMMAND_DEBUG_INFO, "sa8x8 init attempt %d failed", attempt + 1);
  }
  radioModuleFw = RADIO_FW_STOCK;
#endif
#if RF_MODULE_FW != RF_MODULE_FW_SA8X8
  return stockDetect(isHigh);
#else
  return false;
#endif
}

bool radioModuleSetChannel(uint8_t bandwidth, float freqTx, float freqRx, uint8_t ctcssTx) {
  if (radioModuleFw == RADIO_FW_STOCK) {
    drainRadioSerial();
    return sa818.group(bandwidth, freqTx, freqRx, ctcssTx, 0, 0);
  }
  sa8x8State.bandwidth = bandwidth;
  sa8x8State.freqTx = freqTx;
  sa8x8State.freqRx = freqRx;
  sa8x8State.ctcssTx = ctcssTx;
  if (sa8x8Apply()) {
    return true;
  }
  return !sa8x8Alive() && sa8x8Recover();
}

// Flat audio for M17; reapplied after each channel change in case the module
// resets its filters then. The module answers later than the library waits.
void radioModuleApplyFilters() {
  if (radioModuleFw != RADIO_FW_STOCK) {
    return;
  }
  drainRadioSerial();
  sa818.filters(false, false, false);
  delay(RADIO_FILTER_SETTLE_MS);
  drainRadioSerial();
}

void radioModuleBasebandChanged() {
  if (radioModuleFw == RADIO_FW_SA8X8 && !sa8x8Apply() && !sa8x8Alive()) {
    sa8x8Recover();
  }
}

// The module has one frequency register and switches between RX and TX on the
// PTT line, so the TX frequency and tone are set before PTT goes active.
// The module has one frequency register, so PTT retunes it for a split
// channel or a TX frequency correction.
static bool sa8x8TxRetunes() {
  return (sa8x8State.freqTx != sa8x8State.freqRx)
    || (KV4P_SA8X8_TX_FREQ_ERROR_PPB != 0);
}

void radioModulePrepareTx() {
  if (radioModuleFw != RADIO_FW_SA8X8) {
    return;
  }
  if (sa8x8TxRetunes()) {
    sa8x8SetFrequency(sa8x8State.freqTx, KV4P_SA8X8_TX_FREQ_ERROR_PPB);
  }
  uint16_t tone = sa8x8CtcssTenthsHz(sa8x8State.ctcssTx);
  if (tone != 0) {
    sa8x8EnableTxCtcss(tone);
  }
  sa8x8State.txPrepared = true;
}

// Called after PTT went inactive.
void radioModuleFinishTx() {
  if (!sa8x8State.txPrepared) {
    return;
  }
  sa8x8State.txPrepared = false;
  delay(SA8X8_PTT_SETTLE_MS);
  if (sa8x8TxRetunes()) {
    sa8x8SetFrequency(sa8x8State.freqRx);
  }
  if (sa8x8CtcssTenthsHz(sa8x8State.ctcssTx) != 0) {
    sa8x8DisableCtcss();
  }
  if (!sa8x8Alive()) {
    sa8x8Recover();
  }
}

// Reads the RSSI in the wire format of the stock module.
bool radioModuleReadRssi(uint8_t &rssi) {
  if (radioModuleFw == RADIO_FW_SA8X8) {
    static uint8_t failures = 0;
    uint16_t reg;
    if (!sa8x8Peek(SA8X8_REG_RSSI, reg)) {
      if (++failures >= SA8X8_RSSI_FAILURES_BEFORE_RECOVERY) {
        failures = 0;
        if (!sa8x8Alive()) {
          sa8x8Recover();
        }
      }
      return false;
    }
    failures = 0;
    rssi = sa8x8RssiToWire(sa8x8RssiDbm(reg));
    return true;
  }
  // TODO fix the dra818 library's implementation of rssi(). Right now it just drops the
  // return value from the module, and just tells us success/fail.
  // int rssi = dra->rssi();
  Serial2.println("RSSI?");
  String rssiResponse = Serial2.readString();
  if (rssiResponse.length() > 7) {
    int rssiInt = rssiResponse.substring(5).toInt();
    if (rssiInt >= 0 && rssiInt <= 255) {
      rssi = (uint8_t)rssiInt;
      return true;
    }
  }
  return false;
}

// The squelch pin of sa8x8-fw is an output of the module with another meaning.
bool radioModuleHasHardwareSquelch() {
  return radioModuleFw == RADIO_FW_STOCK;
}

// Bring-up access to the AT1846S registers of an sa8x8-fw module. The TX bit
// of the function register is refused, only the PTT line may key the radio.
bool radioModuleRegister(bool write, uint8_t reg, uint16_t &value) {
  if (radioModuleFw != RADIO_FW_SA8X8) {
    return false;
  }
  if (!write) {
    return sa8x8Peek(reg, value);
  }
  if ((reg == SA8X8_REG_FUNC) && ((value & SA8X8_FUNC_TX) != 0)) {
    return false;
  }
  return sa8x8Poke(reg, value);
}

// Sends a command to the module at the given speed and collects what it
// answers. The speed stays as set, reset the radio afterwards.
size_t radioModuleRaw(uint32_t baud, const uint8_t *command, size_t length, uint8_t *reply, size_t size) {
  static const char POKE[] = "POKE";
  for (size_t i = 0; i + sizeof(POKE) - 1 <= length; i++) {
    if (strncasecmp((const char *)&command[i], POKE, sizeof(POKE) - 1) == 0) {
      return 0;
    }
  }
  esp_task_wdt_reset();
  Serial2.updateBaudRate(baud);
  sa8x8Flush();
  Serial2.write(command, length);
  Serial2.write('\r');
  Serial2.write('\n');
  Serial2.flush();
  size_t count = 0;
  uint32_t deadline = millis() + SA8X8_RAW_TIMEOUT_MS;
  while ((int32_t)(deadline - millis()) > 0 && count < size) {
    if (Serial2.available()) {
      reply[count++] = (uint8_t)Serial2.read();
    } else {
      delay(1);
    }
  }
  return count;
}
