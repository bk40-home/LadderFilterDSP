#pragma once
#include <Arduino.h>
#include "AudioStream.h"

/*
  AudioFilterSVF_ZDF
  ------------------
  Zero-Delay-Feedback State-Variable Filter (Chamberlin TPT).
  Modes: LP, BP, HP, Notch (selectable).
  Extremely light CPU; great complement to ladders.

  Inputs:
    In0 = audio
    In1 = cutoff mod (−1..+1) in octaves
    In2 = resonance mod (−1..+1) added to Q/k mapping

  Resonance control:
    We use k = 2 * R where R ≈ damping; practical k ≈ 0..2.0 covers musical range.
*/

class AudioFilterSVF_ZDF : public AudioStream {
public:
  enum Mode : uint8_t { LP=0, BP, HP, NOTCH };

  AudioFilterSVF_ZDF() : AudioStream(3, _inQ) {}

  void frequency(float hz) { _fcTarget = constrain(hz, 5.0f, AUDIO_SAMPLE_RATE_EXACT*0.45f); }
  // Resonance k: 0 = flat, ~1 = noticeable, ~2 = near oscillation
  void resonance(float k)  { _k = max(0.0f, k); }
  void portamento(float ms){ _portaMs = max(0.0f, ms); }

  void setMode(Mode m)                { _mode = m; }
  void setCutoffModOctaves(float oct) { _modOct = max(0.0f, oct); }
  void setResonanceModDepth(float d)  { _resModDepth = max(0.0f, d); }

  virtual void update(void) override;

private:
  audio_block_t* _inQ[3];

  // TPT SVF states (integrators)
  float _ic1eq = 0.0f;   // equals band state
  float _ic2eq = 0.0f;   // equals low  state

  // control
  float _fs       = AUDIO_SAMPLE_RATE_EXACT;
  float _fc       = 1000.0f;
  float _fcTarget = 1000.0f;
  float _k        = 0.5f;      // damping (0..2)
  float _portaMs  = 0.0f;
  Mode  _mode     = LP;

  float _modOct=0.0f, _resModDepth=0.0f;

  inline float cutoffAlpha() const {
    if (_portaMs <= 0.0f) return 1.0f;
    const float tau = _portaMs * 0.001f;
    return 1.0f - expf(-1.0f / (tau * _fs));
  }
};
