#pragma once
#include <Arduino.h>
#include "AudioStream.h"

/* ============================================================================
 *  AudioFilterDiodeLadderLinear
 *  -----------------------------
 *  Linear diode ladder (Zavalishin) in ZDF/TPT form for Teensy Audio.
 *  Inputs:
 *    In0 = audio signal
 *    In1 = cutoff mod  (−1..+1), mapped in octaves via setCutoffModOctaves()
 *    In2 = resonance mod (−1..+1), added to k via setResonanceModDepth()
 *  Stage 1 uses 2*g, stages 2..4 use g.
 *  Feedback: x_fb = x - k*y4  (k ~ 0..17 hits linear self-osc without clamp)
 *  Cutoff glide via simple 1-pole smoothing (portamento on cutoff).
 * ========================================================================== */
class AudioFilterDiodeLadderLinear : public AudioStream {
public:
  // NOTE: now 3 inputs to support mod buses
  AudioFilterDiodeLadderLinear() : AudioStream(3, _inQueue) {}

  // Set cutoff target (Hz). Smoothed per-sample by portamento().
  void frequency(float hz) { _fcTarget = constrain(hz, 5.0f, AUDIO_SAMPLE_RATE_EXACT * 0.45f); }

  // Set resonance gain (k). Your kMax is preserved; no changes.
  void resonance(float k)  { _k = constrain(k, 0.0f, _kMax); }

  // Parity with other filters (ignored in linear model).
  void inputDrive(float) {}

  // Cutoff glide in milliseconds (0 = off).
  void portamento(float ms) { _portaMs = max(0.0f, ms); }

  // Optional: adjust safe cap for UI
  void setResonanceMax(float kmax) { _kMax = max(0.0f, kmax); }

  // NEW: modulation scaling
  // Full-scale +1.0 on cutoff-mod input swings cutoff by _modOct octaves.
  void setCutoffModOctaves(float oct) { _modOct = max(0.0f, oct); }     // e.g., 0..6
  // Full-scale +1.0 on res-mod input adds this many k-units.
  void setResonanceModDepth(float d)  { _resModDepth = max(0.0f, d); }  // e.g., 0..8

  virtual void update(void) override;

private:
  audio_block_t* _inQueue[3];   // was [1]; In0=audio, In1=cutoff mod, In2=res mod

  // TPT states for 4 stages
  float _s1 = 0, _s2 = 0, _s3 = 0, _s4 = 0;

  // Keep last outputs as GS initial guess
  float _y1 = 0, _y2 = 0, _y3 = 0, _y4 = 0;

  // Control
  float _fs       = AUDIO_SAMPLE_RATE_EXACT;
  float _fc       = 1000.0f;
  float _fcTarget = 1000.0f;
  float _k        = 0.0f;
  float _kMax     = 20.0f;     // kept as-is
  float _portaMs  = 0.0f;

  // Feedback helpers (kept from your code)
  float _dc = 0.0f;      // DC tracker for feedback HPF
  float _env = 0.0f;     // envelope follower for safe-k
  float _y4_last = 0.0f; // last output sample (if needed elsewhere)
  float _clampState = 0.0f; // 0=off, 1=on-ish (smoothed)

  // Mod scaling
  float _modOct      = 0.0f;  // octaves per +1 on In1
  float _resModDepth = 0.0f;  // k units per +1 on In2

  inline float cutoffAlpha() const {
    if (_portaMs <= 0.0f) return 1.0f;
    const float tau = _portaMs * 0.001f;
    return 1.0f - expf(-1.0f / (tau * _fs));
  }
};
