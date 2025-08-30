#include <Arduino.h>
#include "Audio.h"
#include "AudioFilterDiodeLadderLinear.h"

/* --------------------------------------------------------------------------
 * Linear diode ladder, ZDF/TPT, with correct per-stage gains:
 *  - Stage 1 uses 2*g
 *  - Stages 2..4 use g
 *  Gauss–Seidel per-sample, then commit TPT states.
 *  Now with Audio.h-style mod inputs:
 *    In1: cutoff mod in octaves (−1..+1 → ±_modOct octaves)
 *    In2: resonance mod in k-units (−1..+1 → ±_resModDepth)
 * -------------------------------------------------------------------------- */

void AudioFilterDiodeLadderLinear::update(void)
{
  audio_block_t *in  = receiveReadOnly(0);
  audio_block_t *mcf = receiveReadOnly(1);  // cutoff mod (may be null)
  audio_block_t *mrs = receiveReadOnly(2);  // resonance mod (may be null)
  if (!in) { if (mcf) release(mcf); if (mrs) release(mrs); return; }
  audio_block_t *out = allocate();
  if (!out) { release(in); if (mcf) release(mcf); if (mrs) release(mrs); return; }

  const float fs   = _fs;
  const float aCut = cutoffAlpha();

  // local copies for speed
  float s1=_s1, s2=_s2, s3=_s3, s4=_s4;
  float y1=_y1, y2=_y2, y3=_y3, y4=_y4;

  // Per-block precomputes (avoid redoing exp() each sample)
const float dcAlpha     = 1.0f - expf(-2.0f * PI * 5.0f   / fs);
const float envAttack   = 1.0f - expf(-2.0f * PI * 300.0f / fs); // ~1 ms
const float envRelease  = 1.0f - expf(-2.0f * PI * 10.0f  / fs); // ~16 ms

// Fast-path flags: if no block is connected or depth=0, skip per-sample math
const bool hasCutMod = (mcf != nullptr) && (_modOct != 0.0f);
const bool hasResMod = (mrs != nullptr) && (_resModDepth != 0.0f);


  for (int i=0; i<AUDIO_BLOCK_SAMPLES; ++i) {
    // input to float [-1,1]
    const float x = in->data[i] * (1.0f/32768.0f);

    // smooth cutoff base
    _fc += aCut * (_fcTarget - _fc);
    float fcBase = _fc;

    // Apply octave modulation only if present
    float fcInst;
    if (hasCutMod) {
      float m_cut = mcf->data[i] * (1.0f / 32768.0f);   // [-1..+1]
      // Use exp2f for 2^x (faster than powf). If your toolchain lacks exp2f, it will link from mathlib.
      fcInst = fcBase * exp2f(m_cut * _modOct);
    } else {
      fcInst = fcBase;  // fast path
    }

    // safety caps
    if (fcInst < 5.0f)       fcInst = 5.0f;
    if (fcInst > 0.33f*fs)   fcInst = 0.33f*fs;

    // g from modulated cutoff
    const float g  = tanf(PI * fcInst / fs);
    const float g1 = 2.0f * g;
    const float gg1 = g1 / (1.0f + g1);
    const float gg  =  g / (1.0f + g);


    // Build k: base + (optional) audio-rate res mod
    float kBase = _k;
    if (hasResMod) {
      float m_res = mrs->data[i] * (1.0f / 32768.0f);   // [-1..+1]
      kBase += m_res * _resModDepth;
    }
    if (kBase < 0.0f) kBase = 0.0f;

    // Your mild normalization (depends on current g)
    const float knorm  = 1.0f / (1.0f + 0.25f*g + 0.04f*g*g);
    float kNormed = kBase * knorm;

    // DC tracker on y4 (per-block dcAlpha)
    _dc += dcAlpha * (y4 - _dc);
    const float y4_ac = y4 - _dc;

    // Envelope (per-block attack/release)
    float targetEnv = fabsf(y4_ac);
    _env += (targetEnv > _env ? envAttack : envRelease) * (targetEnv - _env);

    // Hysteretic clamp gate (unchanged)
    const float E_on  = 0.34f;
    const float E_off = 0.28f;
    float gateTarget  = (_env > E_on) ? 1.0f : (_env < E_off ? 0.0f : _clampState);
    const float gAlpha = 0.2f;
    _clampState += gAlpha * (gateTarget - _clampState);

    // Over only when gate is open
    float over = _env - E_on; if (over < 0.0f) over = 0.0f;
    over *= _clampState;

    // Final k & feedback
    const float beta  = 4.0f;
    const float kEff  = kNormed / (1.0f + beta * over * over);
    const float x_fb  = x - kEff * y4_ac;


    // -------- Gauss–Seidel across coupled stages (linear diode ladder) -------
    const float omega = 0.63f;

    for (int it=0; it<2; ++it) {
      float u1 = x_fb + y2;
      float v1 = (u1 - s1) * gg1;  float y1n = v1 + s1;
      y1 = (1.0f - omega)*y1 + omega*y1n;

      float u2 = 0.5f*(y1 + y3);
      float v2 = (u2 - s2) * gg;   float y2n = v2 + s2;
      y2 = (1.0f - omega)*y2 + omega*y2n;

      float u3 = 0.5f*(y2 + y4);
      float v3 = (u3 - s3) * gg;   float y3n = v3 + s3;
      y3 = (1.0f - omega)*y3 + omega*y3n;

      float u4 = 0.5f*y3;
      float v4 = (u4 - s4) * gg;   float y4n = v4 + s4;
      y4 = (1.0f - omega)*y4 + omega*y4n;
    }

    // Commit ZDF states once with final u,y
    {
      float u1 = x_fb + y2;            float v1 = (u1 - s1) * gg1; float y1f = v1 + s1; s1 = y1f + v1; y1 = y1f;
      float u2 = 0.5f*(y1 + y3);       float v2 = (u2 - s2) * gg;  float y2f = v2 + s2; s2 = y2f + v2; y2 = y2f;
      float u3 = 0.5f*(y2 + y4);       float v3 = (u3 - s3) * gg;  float y3f = v3 + s3; s3 = y3f + v3; y3 = y3f;
      float u4 = 0.5f*y3;              float v4 = (u4 - s4) * gg;  float y4f = v4 + s4; s4 = y4f + v4; y4 = y4f;
    }

    // Output LP = y4 (unity DC when k=0)
    float o = y4;
    if (o >  1.0f) o =  1.0f;
    if (o < -1.0f) o = -1.0f;
    out->data[i] = (int16_t)(o * 32767.0f);
  }

  // write back states
  _s1=s1; _s2=s2; _s3=s3; _s4=s4;
  _y1=y1; _y2=y2; _y3=y3; _y4=y4;

  transmit(out);
  release(out);
  release(in);
  if (mcf) release(mcf);
  if (mrs) release(mrs);
}
