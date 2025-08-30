#include <Arduino.h>
#include "Audio.h"
#include "AudioFilterMoogLadderLiteNL.h"

void AudioFilterMoogLadderLiteNL::update(void)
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
    const float x = in->data[i]*(1.0f/32768.0f);
    float m_cut=0.0f, m_res=0.0f;
    if (mcf) m_cut = mcf->data[i]*(1.0f/32768.0f);
    if (mrs) m_res = mrs->data[i]*(1.0f/32768.0f);

    _fc += aCut * (_fcTarget - _fc);
    float fc = _fc * powf(2.0f, m_cut * _modOct);
    if (fc<5.0f) fc=5.0f; if (fc>0.33f*fs) fc=0.33f*fs;

    const float g  = tanf(PI*fc/fs);
    const float gg = g/(1.0f+g);

    // k base + mod
    float kBase = _k + (m_res * _resModDepth);
    if (kBase<0.0f) kBase=0.0f;

    // DC-block + saturate feedback
    const float dcA = 1.0f - expf(-2.0f * PI * 5.0f / fs);
    _dc += dcA * (y4 - _dc);
    const float y4_ac = y4 - _dc;

    const float fb = sat_tanh(x - kBase * y4_ac, 2.2f);

    // GS; pure cascade
    const float omega=0.63f;
    for (int it=0; it<3; ++it){
      float u1=fb;             float v1=(u1 - s1)*gg; float y1n=v1+s1; y1=(1-omega)*y1+omega*y1n;
      float u2=y1;             float v2=(u2 - s2)*gg; float y2n=v2+s2; y2=(1-omega)*y2+omega*y2n;
      float u3=y2;             float v3=(u3 - s3)*gg; float y3n=v3+s3; y3=(1-omega)*y3+omega*y3n;
      float u4=sat_tanh(y3,2); float v4=(u4 - s4)*gg; float y4n=v4+s4; y4=(1-omega)*y4+omega*y4n;
    }

    // commit
    { float u1=fb; float v1=(u1 - s1)*gg; float y1f=v1+s1; s1=y1f+v1; y1=y1f; }
    { float u2=y1; float v2=(u2 - s2)*gg; float y2f=v2+s2; s2=y2f+v2; y2=y2f; }
    { float u3=y2; float v3=(u3 - s3)*gg; float y3f=v3+s3; s3=y3f+v3; y3=y3f; }
    { float u4=sat_tanh(y3,2); float v4=(u4 - s4)*gg; float y4f=v4+s4; s4=y4f+v4; y4=y4f; }

    float o=y4; if (o>1.0f) o=1.0f; if (o<-1.0f) o=-1.0f;
    out->data[i]=(int16_t)(o*32767.0f);
  }

  _s1=s1; _s2=s2; _s3=s3; _s4=s4;
  _y1=y1; _y2=y2; _y3=y3; _y4=y4;

  transmit(out);
  release(out);
  release(in);
  if(mcf)release(mcf);
  if(mrs)release(mrs);
}
