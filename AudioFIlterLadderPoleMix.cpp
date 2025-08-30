#include <Arduino.h>
#include "Audio.h"
#include "AudioFilterLadderPoleMix.h"

void AudioFilterLadderPoleMix::update(void)
{
  audio_block_t *in  = receiveReadOnly(0);
  audio_block_t *mcf = receiveReadOnly(1);
  audio_block_t *mrs = receiveReadOnly(2);
  if (!in) { if(mcf)release(mcf); if(mrs)release(mrs); return; }
  audio_block_t *out = allocate();
  if (!out){ release(in); if(mcf)release(mcf); if(mrs)release(mrs); return; }

  const float fs=_fs, aCut=cutoffAlpha();
  float s1=_s1,s2=_s2,s3=_s3,s4=_s4;
  float y1=_y1,y2=_y2,y3=_y3,y4=_y4;

  for (int i=0;i<AUDIO_BLOCK_SAMPLES;++i){
    // input [-1,1]
    const float x = in->data[i]*(1.0f/32768.0f);

    // mods
    float m_cut=0.0f, m_res=0.0f;
    if (mcf) m_cut = mcf->data[i]*(1.0f/32768.0f);
    if (mrs) m_res = mrs->data[i]*(1.0f/32768.0f);

    // cutoff smoothing + octave mod
    _fc += aCut * (_fcTarget - _fc);
    float fc = _fc * powf(2.0f, m_cut * _modOct);
    if (fc < 5.0f) fc = 5.0f;
    if (fc > 0.33f*fs) fc = 0.33f*fs;

    // per-stage g (diode linear: stage1=2g, others=g)
    const float g  = tanf(PI*fc/fs);
    const float g1 = 2.0f*g;
    const float gg1= g1/(1.0f+g1);
    const float gg = g /(1.0f+g );

    // resonance base + mod
    float kBase = _k + (m_res * _resModDepth);
    if (kBase < 0.0f) kBase = 0.0f;

    // DC-block the loop
    const float dcAlpha = 1.0f - expf(-2.0f * PI * 5.0f / fs);
    _dc += dcAlpha * (y4 - _dc);
    const float y4_ac = y4 - _dc;

    // envelope (for mild clamp only when screaming)
    const float envA = 1.0f - expf(-2.0f * PI * 300.0f / fs);
    const float envR = 1.0f - expf(-2.0f * PI * 10.0f  / fs);
    float targetEnv = fabsf(y4_ac);
    _env += (targetEnv>_env ? envA : envR) * (targetEnv - _env);

    const float E_on=0.34f, E_off=0.28f;
    float gateTarget = (_env>E_on) ? 1.0f : (_env<E_off ? 0.0f : _clampState);
    const float gAlpha = 0.2f;
    _clampState += gAlpha*(gateTarget - _clampState);

    float over = _env - E_on; if (over<0) over=0; over *= _clampState;
    const float beta=4.0f;
    const float kEff = kBase / (1.0f + beta*over*over);

    const float x_fb = x - kEff * y4_ac;

    // GS relax
    const float omega = 0.63f;
    for (int it=0; it<2; ++it){
      float u1 = x_fb + y2;
      float v1 = (u1 - s1) * gg1; float y1n = v1 + s1; y1 = (1-omega)*y1 + omega*y1n;

      float u2 = 0.5f*(y1 + y3);
      float v2 = (u2 - s2) * gg;  float y2n = v2 + s2; y2 = (1-omega)*y2 + omega*y2n;

      float u3 = 0.5f*(y2 + y4);
      float v3 = (u3 - s3) * gg;  float y3n = v3 + s3; y3 = (1-omega)*y3 + omega*y3n;

      float u4 = 0.5f*y3;
      float v4 = (u4 - s4) * gg;  float y4n = v4 + s4; y4 = (1-omega)*y4 + omega*y4n;
    }

    // Commit ZDF states
    {
      float u1 = x_fb + y2;          float v1 = (u1 - s1)*gg1; float y1f = v1 + s1; s1 = y1f + v1; y1 = y1f;
      float u2 = 0.5f*(y1 + y3);     float v2 = (u2 - s2)*gg;  float y2f = v2 + s2; s2 = y2f + v2; y2 = y2f;
      float u3 = 0.5f*(y2 + y4);     float v3 = (u3 - s3)*gg;  float y3f = v3 + s3; s3 = y3f + v3; y3 = y3f;
      float u4 = 0.5f*y3;            float v4 = (u4 - s4)*gg;  float y4f = v4 + s4; s4 = y4f + v4; y4 = y4f;
    }

    // Mode mix (uses x and y1..y4)
    float outSample = 0.0f;
    switch (_mode) {
      case LP12:  outSample = y2; break;
      case LP18:  outSample = y3; break;
      case LP24:  outSample = y4; break;
      case HP24:  outSample = x - 4.0f*y1 + 6.0f*y2 - 4.0f*y3 + y4; break;
      case NOTCH: {
        float hp = x - 4.0f*y1 + 6.0f*y2 - 4.0f*y3 + y4;
        outSample = y4 + hp;   // simple notch; normalize if desired externally
      } break;
      case BP:    outSample = y2 - y3; break;
    }

    if (outSample >  1.0f) outSample =  1.0f;
    if (outSample < -1.0f) outSample = -1.0f;
    out->data[i] = (int16_t)(outSample*32767.0f);
  }

  _s1=s1; _s2=s2; _s3=s3; _s4=s4;
  _y1=y1; _y2=y2; _y3=y3; _y4=y4;

  transmit(out);
  release(out);
  release(in);
  if(mcf)release(mcf);
  if(mrs)release(mrs);
}
