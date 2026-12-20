/*
KV4P-HT (see http://kv4p.com)
Copyright (C) 2026 Vance Vagell

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, either version 3 of the License, or
(at your option) any later version.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with this program.  If not, see <http://www.gnu.org/licenses/>.
*/
#pragma once

#include <Arduino.h>
#include <AudioTools.h>
#include <AudioTools/AudioCodecs/CodecADPCM.h>
#include <esp_task_wdt.h>
#include <AfskModulator.h>
#include <FreeDv2400b.h>
#include "globals.h"
#include "protocol.h"
#include "state.h"
#include "utils.h"
#include "dsp/audioResampler.h"
#include "dsp/halfband.h"
#include "dsp/txLowFrequencyCompensation.h"
#include "dsp/txPhaseCompensation.h"
#include "dsp/voiceEmphasis.h"

bool txStreamConfigured = false;
bool txDecodeStreamStarted = false;
I2SStream out;
AudioInfo txInfo(AUDIO_SAMPLE_RATE, 1, 16);
AudioInfo txAudioInfo(AUDIO_WIRE_SAMPLE_RATE, 1, 16);
AudioUpsampleOutput txUpsample(out);
TxVoicePreEmphasisEffect txVoicePreEmphasisEffect;
AudioEffectStream txVoiceEffects(txUpsample);
VolumeMeter txVolumeMeter(txVoiceEffects);
ADPCMDecoder txAdpcmDecoder(AV_CODEC_ID_ADPCM_IMA_WAV, AUDIO_FRAME_BYTES);
EncodedAudioStream txDecodeStream(&txVolumeMeter, &txAdpcmDecoder);

// Tx runaway detection stuff
uint32_t txStartTime = -1;
const uint16_t RUNAWAY_TX_SEC = 200;

// A host holding PTT must continuously provide voice frames. This releases PTT
// quickly if USB, Bluetooth, or BLE disappears without sending PTT-up.
TxWatchDog txWatchDog;

float txAfskBlock[TX_AFSK_BLOCK_SAMPLES];
int16_t txAfskPcm[TX_AFSK_BLOCK_SAMPLES];

const float TX_AUDIO_LEVEL_FULL_SCALE_RSSI = 90.0f;
const float TX_AUDIO_DB_PER_RSSI = 1.2f;
const float TX_AUDIO_LEVEL_RELEASE = 0.65f;

static float peakHoldTxAudioVolumeRatio(float measuredRatio) {
  static float heldRatio = 0.0f;
  if (measuredRatio > heldRatio) {
    heldRatio = measuredRatio;
    return measuredRatio;
  }
  heldRatio = heldRatio * TX_AUDIO_LEVEL_RELEASE + measuredRatio * (1.0f - TX_AUDIO_LEVEL_RELEASE);
  return heldRatio;
}

static void updateTxAudioLevel(float measuredRatio) {
  float heldRatio = peakHoldTxAudioVolumeRatio(measuredRatio);
  if (heldRatio <= 0.0f) {
    txAudioLevel = 0.0f;
    return;
  }
  txAudioLevel = constrain(TX_AUDIO_LEVEL_FULL_SCALE_RSSI + (20.0f * log10f(heldRatio) / TX_AUDIO_DB_PER_RSSI), 0.0f, 255.0f);
}

static void onAfskTxSamples(const float *samples, size_t count) {
  if (!samples || count == 0 || !txStreamConfigured) {
    return;
  }
  if (count > TX_AFSK_BLOCK_SAMPLES) {
    count = TX_AFSK_BLOCK_SAMPLES;
  }
  for (size_t i = 0; i < count; i++) {
    float s = samples[i] * TX_AFSK_GAIN;
    if (s > 1.0f) s = 1.0f;
    if (s < -1.0f) s = -1.0f;
    txAfskPcm[i] = (int16_t)lroundf(s * 32767.0f);
  }
  out.write((uint8_t *)txAfskPcm, count * sizeof(int16_t));
  esp_task_wdt_reset();
}

AfskModulator afskMod(AUDIO_SAMPLE_RATE, onAfskTxSamples);

static void onFreeDvTxSamples(const int16_t *samples, size_t count) {
  if (samples && count && txStreamConfigured) {
    out.write((const uint8_t *)samples, count * sizeof(int16_t));
    esp_task_wdt_reset();
  }
}

FreeDv2400bModulator freeDvTx(onFreeDvTxSamples);
int16_t freeDvTxScratch[256];

HalfbandInterpolator txBasebandInterpolator;
// Stock firmware: corners at 150 Hz and 100 Hz decoded best, and a third at
// 90 Hz on top of those, each with a 20 Hz shelf.
static constexpr float STOCK_TX_POLES_HZ[] = {150.0f, 100.0f, 90.0f};
static constexpr float STOCK_TX_SHELF_HZ = 20.0f;
#define TX_STAGES(poles) (sizeof(poles) / sizeof((poles)[0]))
TxLowFrequencyCompensation txStockCompensation(
  STOCK_TX_POLES_HZ, TX_STAGES(STOCK_TX_POLES_HZ), STOCK_TX_SHELF_HZ,
  BASEBAND_SAMPLE_RATE);
TxLowFrequencyCompensation txSa8x8Compensation(
  SA8X8_TX_POLES_HZ, TX_STAGES(SA8X8_TX_POLES_HZ), SA8X8_TX_SHELF_HZ,
  BASEBAND_SAMPLE_RATE);
TxPhaseCompensation txSa8x8PhaseCompensation(SA8X8_TX_PHASE_CORNER_HZ,
                                             BASEBAND_SAMPLE_RATE);
int16_t txBasebandScratch[2 * BASEBAND_FRAME_SAMPLES];

void initI2STx() {  
  freeDvTx.setMagnitude(16383);
  auto config = out.defaultConfig(TX_MODE);
  config.copyFrom(txInfo);
  config.pin_data = hw.pins.pinAudioOut;
  config.pin_ws = 27;
  config.use_apll = true;
  // On underrun the DMA otherwise replays stale buffers, which corrupts M17.
  config.auto_clear = basebandEnabled();
  config.signal_type = PDM;
  out.begin(config);
  txBasebandInterpolator.reset();
  txStockCompensation.reset();
  txSa8x8Compensation.reset();
  if ((radioModuleFw == RADIO_FW_SA8X8) && basebandEnabled()
      && !txSa8x8PhaseCompensation.begin()) {
    _LOGE("No memory for the TX phase compensation");
  }
  txUpsample.begin();
  txVoicePreEmphasisEffect.configure();
  txVoiceEffects.clear();
  txVoiceEffects.addEffect(txVoicePreEmphasisEffect);
  txVoiceEffects.begin(txAudioInfo);
  txVolumeMeter.begin(txAudioInfo);
  if (!txDecodeStreamStarted) {
    txDecodeStream.begin(txAudioInfo);
    txDecodeStreamStarted = true;
  }
  i2s_zero_dma_buffer(I2S_NUM_0);
  // Start TX meter at full scale to match radio-style TX indication.
  // Subsequent audio frames update this to the measured TX audio level.
  updateTxAudioLevel(1.0f);
  txStreamConfigured = true;
}

void endI2STx() {
  if (txStreamConfigured) {
    // Set pin to INPUT before stopping I2S to avoid end-of-TX click.
    // If left as output, the last PDM bit may hold the line high or low,
    // causing a DC step across the AC-coupling cap and producing a pop.
    // Forcing the pin to high-Z prevents this.
    pinMode(hw.pins.pinAudioOut, INPUT);
    // ADPCMDecoder::end() is not safe to re-begin on the pinned adpcm library.
    // Keep the decoder alive across PTT transitions and only stop the hardware output path.
    txVoiceEffects.end();
    txUpsample.end();
    out.end();
    txSa8x8PhaseCompensation.end();
  }
  txStreamConfigured = false;
}

void processTxAudio(uint8_t *src, size_t len) {
  if (!src || len == 0 || !txStreamConfigured) {
    return;
  }
  txWatchDog.onFrame(millis());
  txDecodeStream.write(src, len);
  updateTxAudioLevel(txVolumeMeter.volumeRatio());
  esp_task_wdt_reset();
}

void processTxAx25(const uint8_t *src, size_t len, float txDelayMs, float txTailMs) {
  if (!src || len == 0) {
    return;
  }
  // esp32-afsk's public API supplies a fixed flag preamble; its runtime lead
  // parameter is silence, so TXDELAY is currently carrier lead time, not an
  // exactly sized flag train.
  afskMod.modulate(src, len, txAfskBlock, TX_AFSK_BLOCK_SAMPLES, txDelayMs,
    txTailMs);
}

void processTxDigital(uint8_t *src, size_t len) {
  if (!src || len != freedv2400b::PAYLOAD_BYTES || !txStreamConfigured) return;
  txWatchDog.onFrame(millis());
  if (!freeDvTx.modulate(src, len, freeDvTxScratch,
                         sizeof(freeDvTxScratch) / sizeof(freeDvTxScratch[0]))) {
    _LOGE("Unable to modulate FreeDV 2400B TX frame");
    return;
  }
  updateTxAudioLevel(1.0f);
}

void processTxBaseband(const uint8_t *src, size_t len) {
  if (!src || !txStreamConfigured) return;
  size_t count = len / sizeof(int16_t);
  if (count > BASEBAND_FRAME_SAMPLES) count = BASEBAND_FRAME_SAMPLES;
  txWatchDog.onFrame(millis());
  for (size_t i = 0; i < count; i++) {
    float y = (float)(int16_t)(src[2 * i] | (src[2 * i + 1] << 8));
    if (radioModuleFw == RADIO_FW_SA8X8) {
      y = txSa8x8Compensation.process(y);
      y *= KV4P_SA8X8_TX_BASEBAND_GAIN_PERMILLE / 1000.0f;
      if (txSa8x8PhaseCompensation.active()) {
        y = txSa8x8PhaseCompensation.process(y);
      }
    } else {
      y = txStockCompensation.process(y);
    }
    int16_t s = (int16_t)constrain(lroundf(y), -32768L, 32767L);
    txBasebandInterpolator.process(s, &txBasebandScratch[2 * i]);
  }
  out.write((const uint8_t *)txBasebandScratch, 2 * count * sizeof(int16_t));
  updateTxAudioLevel(1.0f);
  esp_task_wdt_reset();
}

void releaseHostPtt() {
  if (desiredState.flags & HOST_STATE_PTT_REQUESTED) {
    desiredState.flags &= ~HOST_STATE_PTT_REQUESTED;
    desiredState.sequence++;
  }
  setMode(rxIdleMode());
  markDeviceStateDirty();
}

void inline txAudioLoop() {
  if (mode == MODE_TX) {
    txVoicePreEmphasisEffect.setActive((desiredState.flags & HOST_STATE_FILTER_PRE) != 0);
    if ((desiredState.flags & HOST_STATE_PTT_REQUESTED) && txWatchDog.expired(millis())) {
      _LOGW("TX audio timeout; releasing host PTT");
      releaseHostPtt();
      esp_task_wdt_reset();
      return;
    }
    // Check for runaway tx
    if ((millis() - txStartTime) > RUNAWAY_TX_SEC * 1000) {
      releaseHostPtt();
      esp_task_wdt_reset();
    }
  }
}
