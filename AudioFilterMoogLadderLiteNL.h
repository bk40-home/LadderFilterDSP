#pragma once
#include <Arduino.h>
#include "AudioStream.h"

/*
  AudioFilterMoogLadderLiteNL
  ---------------------------
  Linear Moog ladder core (pure cascade) + gentle nonlinearity:
    - Saturate feedback
    - Mild tanh at last stage input
  Same mod inputs as other filters.
*/

class AudioFilterMoogLadderLiteNL : public AudioStream {
public:
  AudioFilterMoogLadderLiteNL() : AudioStream(3, _inQ) {}

  void frequency(float hz) { _fcTarget = constrain(hz, 5.0f, AUDIO_SAMPLE_RATE_EXACT*0.45f); }
  void resonance(float k)  { _k = max(0.0f, k); }   // self-osc around k~4 in linear; here softened by sat
  void portamento(float ms){ _portaMs = max(0.0f, ms); }

  void setCutoffModOctaves(float oct) { _modOct = max(0.0f, oct); }
  void setResonanceModDepth(float d)  { _resModDepth = max(0.0f, d); }

  virtual void update(void) override;

private:
  audio_block_t* _inQ[3];
  float _s1=0,_s2=0,_s3=0,_s4=0;
  float _y1=0,_y2=0,_y3=0,_y4=0;

  float _fs=AUDIO_SAMPLE_RATE_EXACT, _fc=1000.0f, _fcTarget=1000.0f;
  float _k=0.0f, _portaMs=0.0f;

  float _dc=0.0f;
  float _modOct=0.0f, _resModDepth=0.0f;

  inline float cutoffAlpha() const {
    if (_portaMs<=0.0f) return 1.0f;
    const float tau=_portaMs*0.001f;
    return 1.0f - expf(-1.0f/(tau*_fs));
  }
  static inline float sat_tanh(float u, float drive){
    return (drive<=0.0f) ? u : tanhf(u*drive)/drive;
  }
};
