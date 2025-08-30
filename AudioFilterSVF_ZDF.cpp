#include <Arduino.h>
#include "Audio.h"
#include "AudioFilterSVF_ZDF.h"

/*
  TPT/ZDF SVF equations (Vadim Zavalishin):
    g = tan(pi*fc/fs)
    R = k/2 (damping)
    hp = (x - R*ic1eq - ic2eq) / (1 + R*g + g*g)
    bp = g*hp + ic1eq
    lp = g*bp + ic2eq
  with state updates:
    ic1eq = bp + g*hp
    ic2eq = lp + g*bp
*/

void AudioFilterSVF_ZDF::update(void)
{
  audio_block_t *in  = receiveReadOnly(0);
  audio_block_t *mcf = receiveReadOnly(1);
  audio_block_t *mrs = receiveReadOnly(2);
  if (!in) { if(mcf)release(mcf); if(mrs)release(mrs); return; }
  audio_block_t *out = allocate();
  if (!out){ release(in); if(mcf)release(mcf); if(mrs)release(mrs); return; }

  const float fs=_fs, aCut = cutoffAlpha();
  float ic1=_ic1eq, ic2=_ic2eq;

  for (int i=0;i<AUDIO_BLOCK_SAMPLES;++i){
    float x = in->data[i]*(1.0f/32768.0f);

    // mods
    float m_cut=0.0f, m_res=0.0f;
    if (mcf) m_cut = mcf->data[i]*(1.0f/32768.0f);
    if (mrs) m_res = mrs->data[i]*(1.0f/32768.0f);

    // cutoff smoothing + octave mod
    _fc += aCut * (_fcTarget - _fc);
    float fc = _fc * powf(2.0f, m_cut * _modOct);
    if (fc < 5.0f) fc = 5.0f;
    if (fc > 0.45f*fs) fc = 0.45f*fs;   // SVF tolerates a bit closer to Nyquist

    const float g = tanf(PI*fc/fs);

    // resonance/damping
    float kInst = _k + (m_res * _resModDepth);
    if (kInst < 0.0f) kInst = 0.0f;
    const float R = 0.5f * kInst;

    // one-sample SVF
    const float denom = 1.0f + R*g + g*g;
    const float hp = (x - R*ic1 - ic2) / denom;
    const float bp = g*hp + ic1;
    const float lp = g*bp + ic2;

    // commit states
    ic1 = bp + g*hp;
    ic2 = lp + g*bp;

    // mode out
    float y = 0.0f;
    switch (_mode){
      case LP:    y = lp; break;
      case BP:    y = bp; break;
      case HP:    y = hp; break;
      case NOTCH: y = hp + lp; break;
    }

    if (y>1.0f) y=1.0f; if (y<-1.0f) y=-1.0f;
    out->data[i] = (int16_t)(y*32767.0f);
  }

  _ic1eq = ic1; _ic2eq = ic2;

  transmit(out);
  release(out);
  release(in);
  if(mcf)release(mcf);
  if(mrs)release(mrs);
}
