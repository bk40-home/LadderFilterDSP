#pragma once
#include <Arduino.h>
#include "AudioStream.h"

/*
  AudioFilterLadderPoleMix
  ------------------------
  Linear diode-style ladder (ZDF/TPT) with selectable pole-mix output:
    - LP12  (y2)
    - LP18  (y3)
    - LP24  (y4)
    - HP24  (x - 4*y1 + 6*y2 - 4*y3 + y4)
    - Notch (LP24 + HP24)
    - BP    (y2 - y3)  // simple musical band-pass

  Inputs (Audio.h style):
    In0 = audio signal
    In1 = cutoff mod  (−1..+1), mapped in octaves via setCutoffModOctaves()
    In2 = resonance mod (−1..+1), added to k via setResonanceModDepth()

  Notes:
    - Stage 1 uses 2*g, stages 2..4 use g (diode ladder linear core).
    - Feedback guards (DC-block + thresholded clamp) included, mild & musical.
    - No changes to your other classes; this is a standalone module.
*/

class AudioFilterLadderPoleMix : public AudioStream {
public:
  enum Mode : uint8_t { LP12=0, LP18, LP24, HP24, NOTCH, BP };

  AudioFilterLadderPoleMix() : AudioStream(3, _inQ) {}

  void frequency(float hz) { _fcTarget = constrain(hz, 5.0f, AUDIO_SAMPLE_RATE_EXACT*0.45f); }
  void resonance(float k)  { _k = max(0.0f, k); }
  void portamento(float ms){ _portaMs = max(0.0f, ms); }

  void setMode(Mode m)                { _mode = m; }
  void setCutoffModOctaves(float oct) { _modOct = max(0.0f, oct); }
  void setResonanceModDepth(float d)  { _resModDepth = max(0.0f, d); }

  virtual void update(void) override;

private:
  audio_block_t* _inQ[3];

  // TPT states
  float _s1=0,_s2=0,_s3=0,_s4=0;
  // last outputs for GS seed
  float _y1=0,_y2=0,_y3=0,_y4=0;

  // control
  float   _fs       = AUDIO_SAMPLE_RATE_EXACT;
  float   _fc       = 1000.0f;
  float   _fcTarget = 1000.0f;
  float   _k        = 0.0f;
  float   _portaMs  = 0.0f;
  Mode    _mode     = LP24;

  // feedback helpers
  float _dc=0.0f, _env=0.0f, _clampState=0.0f;

  // mod scaling
  float _modOct=0.0f, _resModDepth=0.0f;

  inline float cutoffAlpha() const {
    if (_portaMs <= 0.0f) return 1.0f;
    const float tau = _portaMs * 0.001f;
    return 1.0f - expf(-1.0f / (tau * _fs));
  }
};
