/*
  JT-4000 Filter Lab — USB MIDI Test (Mixer + Dual Output Paths)
  --------------------------------------------------------------
  - Osc → (all filters in parallel) → Mixer select by gain → split to:
      * ampI2S → I2S L/R
      * ampUSB → USB Audio L/R
  - Each filter still exposes the same mod inputs:
      In0 = audio
      In1 = cutoff-mod  (−1..+1), scaled in octaves by setCutoffModOctaves()
      In2 = resonance-mod (−1..+1), added to k by setResonanceModDepth()
  - Select active filter by setting its mixer input gain = 1.0 (others 0.0)

  USB Type: "Serial + MIDI + Audio" (or "Serial + MIDI" + I2S shield)

  CC map (channel OMNI):
    CC74  : Cutoff base (20..20k, log mapped)
    CC71  : Resonance base k (range appropriate per filter)
    CC73  : Portamento (0..1000 ms)
    CC7   : Osc amplitude (0..1)

    CC1   : LFO→Cutoff depth (0..1 amplitude; waveform is bipolar)
    CC3   : LFO rate 0.05..20 Hz (log)
    CC25  : LFO waveform 0=sine 1=triangle 2=saw 3=square

    CC21  : Cutoff-mod OCTAVES (0..8)  (setCutoffModOctaves)
    CC22  : Resonance-mod depth in k units (0..10) (setResonanceModDepth)

    CC23  : Filter select
            0=DiodeLinear, 1=MoogLinear, 2=LadderPoleMix, 3=SVF_ZDF,
            4=DiodeLiteNL, 5=MoogLiteNL

    CC24  : Mode select (when filter supports it)
            LadderPoleMix: 0=LP12 1=LP18 2=LP24 3=HP24 4=Notch 5=BP
            SVF_ZDF     : 0=LP   1=BP   2=HP   3=Notch

    CC26  : I2S path gain (0..1)   [ampI2S]
    CC27  : USB path gain (0..1)   [ampUSB]
*/

#include <Arduino.h>
#include <Audio.h>
#include <usb_midi.h>
#include <USBHost_t36.h>

#define USE_SGTL5000 false
#if USE_SGTL5000
#include <Wire.h>
AudioControlSGTL5000 audioShield;
#endif

// --- USB Host MIDI ---
USBHost myusb;
USBHub hub1(myusb);       // If you ever use a USB hub
MIDIDevice midiHost(myusb);

// ===== include your filters =====
#include "AudioFilterDiodeLadderLinear.h"
#include "AudioFilterMoogLadderLinear.h"
#include "AudioFilterLadderPoleMix.h"
#include "AudioFilterSVF_ZDF.h"
#include "AudioFilterDiodeLadderLiteNL.h"
#include "AudioFilterMoogLadderLiteNL.h"

// ===== synth source =====
AudioSynthWaveform       osc;       // test oscillator (saw)

// ===== modulators =====
AudioSynthWaveform       lfo1;      // cutoff-mod LFO → In1 (−1..+1 waveform)
AudioSynthWaveformDc     resDc;     // resonance DC mod → In2 (kept for completeness)

// ===== all filters (wired in parallel) =====
AudioFilterDiodeLadderLinear    f_diode;
AudioFilterMoogLadderLinear     f_moog;
AudioFilterLadderPoleMix        f_pole;
AudioFilterSVF_ZDF              f_svf;
AudioFilterDiodeLadderLiteNL    f_diodeNL;
AudioFilterMoogLadderLiteNL     f_moogNL;

// ===== mixers: 6 inputs via two 4-ch mixers, then summed =====
AudioMixer4  mxA;   // inputs: diode, moog, polemix, svf
AudioMixer4  mxB;   // inputs: diodeNL, moogNL, (unused), (unused)
AudioMixer4  mxSum; // sums mxA + mxB (only one will be non-zero)

// ===== split to two independent paths with their own amps =====
AudioAmplifier  ampI2S;
AudioAmplifier  ampUSB;

AudioOutputI2S  i2s;
AudioOutputUSB  usb1;   // stereo USB audio

// ===== patching =====
// Source & modulators to ALL filters (identical mod interface)
AudioConnection p_d_in   (osc,   0, f_diode,   0);
AudioConnection p_d_cut  (lfo1,  0, f_diode,   1);
AudioConnection p_d_res  (resDc, 0, f_diode,   2);

AudioConnection p_m_in   (osc,   0, f_moog,    0);
AudioConnection p_m_cut  (lfo1,  0, f_moog,    1);
AudioConnection p_m_res  (resDc, 0, f_moog,    2);

AudioConnection p_p_in   (osc,   0, f_pole,    0);
AudioConnection p_p_cut  (lfo1,  0, f_pole,    1);
AudioConnection p_p_res  (resDc, 0, f_pole,    2);

AudioConnection p_s_in   (osc,   0, f_svf,     0);
AudioConnection p_s_cut  (lfo1,  0, f_svf,     1);
AudioConnection p_s_res  (resDc, 0, f_svf,     2);

AudioConnection p_dn_in  (osc,   0, f_diodeNL, 0);
AudioConnection p_dn_cut (lfo1,  0, f_diodeNL, 1);
AudioConnection p_dn_res (resDc, 0, f_diodeNL, 2);

AudioConnection p_mn_in  (osc,   0, f_moogNL,  0);
AudioConnection p_mn_cut (lfo1,  0, f_moogNL,  1);
AudioConnection p_mn_res (resDc, 0, f_moogNL,  2);

// Filters into mixers
AudioConnection p_mxA0 (f_diode,   0, mxA, 0);
AudioConnection p_mxA1 (f_moog,    0, mxA, 1);
AudioConnection p_mxA2 (f_pole,    0, mxA, 2);
AudioConnection p_mxA3 (f_svf,     0, mxA, 3);

AudioConnection p_mxB0 (f_diodeNL, 0, mxB, 0);
AudioConnection p_mxB1 (f_moogNL,  0, mxB, 1);
// mxB inputs 2,3 unused

// Mixers to sum mixer
AudioConnection p_mxS0 (mxA, 0, mxSum, 0);
AudioConnection p_mxS1 (mxB, 0, mxSum, 1);
// mxSum inputs 2,3 unused

// Sum → amps → outputs
AudioConnection p_toI2S (mxSum, 0, ampI2S, 0);
AudioConnection p_toUSB (mxSum, 0, ampUSB, 0);

AudioConnection p_i2sL (ampI2S, 0, i2s, 0);
AudioConnection p_i2sR (ampI2S, 0, i2s, 1);

AudioConnection p_usbL (ampUSB, 0, usb1, 0);
AudioConnection p_usbR (ampUSB, 0, usb1, 1);

// ===== runtime selection =====
enum FilterSel : uint8_t { F_DIODE=0, F_MOOG=1, F_POLEMIX=2, F_SVF=3, F_DIODE_NL=4, F_MOOG_NL=5 };
static FilterSel current = F_DIODE;

// Mixer helper: zero all filter gains
static void zeroMixerGains() {
  for (int i=0;i<4;++i) mxA.gain(i, 0.0f);
  for (int i=0;i<4;++i) mxB.gain(i, 0.0f);
}

// Select active filter by mixer gains (only one at a time)
static void selectFilter(FilterSel s)
{
  zeroMixerGains();
  switch (s) {
    case F_DIODE:    mxA.gain(0, 1.0f); break;
    case F_MOOG:     mxA.gain(1, 1.0f); break;
    case F_POLEMIX:  mxA.gain(2, 1.0f); break;
    case F_SVF:      mxA.gain(3, 1.0f); break;
    case F_DIODE_NL: mxB.gain(0, 1.0f); break;
    case F_MOOG_NL:  mxB.gain(1, 1.0f); break;
  }
  current = s;
  Serial.printf("[Filter] Selected = %u\n", (unsigned)s);
}

// ===== CC assignments =====
static const uint8_t CC_CUTOFF   = 21;
static const uint8_t CC_RESO     = 22;
static const uint8_t CC_PORTA    = 23;
static const uint8_t CC_VOLUME   = 24;

static const uint8_t CC_LFO_DEPTH= 25;     // to cutoff mod input (amplitude)
static const uint8_t CC_LFO_RATE = 1;     // Hz (log)
static const uint8_t CC_LFO_WAVE = 26;    // 0..3 (sine/tri/saw/square)

static const uint8_t CC_MOD_OCT  = 127;    // setCutoffModOctaves
static const uint8_t CC_MOD_K    = 128;    // setResonanceModDepth

static const uint8_t CC_FILT_SEL = 28;    // 0..5 -> filter select
static const uint8_t CC_MODE_SEL = 27;    // mode for PoleMix / SVF

static const uint8_t CC_GAIN_I2S = 35;    // ampI2S gain (0..1)
static const uint8_t CC_GAIN_USB = 36;    // ampUSB gain (0..1)

// ===== helpers =====
static inline float cc01(uint8_t v) { return v * (1.0f / 127.0f); }
static inline float logMap(float n, float a, float b) {
  n = constrain(n, 0.0f, 1.0f); return a * powf(b / a, n);
}
static inline float mtof(uint8_t note) { return 440.0f * powf(2.0f, (int(note)-69)/12.0f); }

// Apply a setting to *all* filters so switching is seamless
static void set_all_cutoff(float hz) {
  f_diode.frequency(hz); f_moog.frequency(hz);
  f_pole.frequency(hz);  f_svf.frequency(hz);
  f_diodeNL.frequency(hz); f_moogNL.frequency(hz);
}
static void set_all_reso(float k) {
  f_diode.resonance(k); f_moog.resonance(k);
  f_pole.resonance(k);  f_svf.resonance(k);
  f_diodeNL.resonance(k); f_moogNL.resonance(k);
}
static void set_all_porta(float ms) {
  f_diode.portamento(ms); f_moog.portamento(ms);
  f_pole.portamento(ms);  f_svf.portamento(ms);
  f_diodeNL.portamento(ms); f_moogNL.portamento(ms);
}
static void set_all_mod_oct(float oct) {
  f_diode.setCutoffModOctaves(oct); f_moog.setCutoffModOctaves(oct);
  f_pole.setCutoffModOctaves(oct);  f_svf.setCutoffModOctaves(oct);
  f_diodeNL.setCutoffModOctaves(oct); f_moogNL.setCutoffModOctaves(oct);
}
static void set_all_res_depth(float d) {
  f_diode.setResonanceModDepth(d); f_moog.setResonanceModDepth(d);
  f_pole.setResonanceModDepth(d);  f_svf.setResonanceModDepth(d);
  f_diodeNL.setResonanceModDepth(d); f_moogNL.setResonanceModDepth(d);
}

// ===== MIDI handlers =====
void onNoteOn(byte ch, byte note, byte vel){
  float hz = mtof(note);
  osc.frequency(hz);
  osc.amplitude(cc01(vel));
  Serial.printf("NoteOn n=%u -> %.2f Hz\n", note, hz);
}
void onNoteOff(byte ch, byte note, byte vel){
  //osc.amplitude(0.8f);
  Serial.printf("NoteOff n=%u\n", note);
}
void onCC(byte ch, byte cc, byte val){
  switch (cc) {
    case CC_CUTOFF: {
      float hz = logMap(cc01(val), 20.0f, 20000.0f);
      set_all_cutoff(hz);
      Serial.printf("CC74 cutoff -> %.1f Hz\n", hz);
    } break;
    case CC_RESO: {
      float k = cc01(val) * 20.0f;  // keep broad; your filters clamp appropriately
      set_all_reso(k);
      Serial.printf("CC71 k -> %.2f\n", k);
    } break;
    case CC_PORTA: {
      float ms = cc01(val) * 1000.0f;
      set_all_porta(ms);
      Serial.printf("CC73 porta -> %.0f ms\n", ms);
    } break;
    case CC_VOLUME: {
      float a = cc01(val);
      osc.amplitude(a);
      Serial.printf("CC7 amp -> %.2f\n", a);
    } break;

    case CC_LFO_DEPTH: {
      float depth = cc01(val);      // 0..1 amplitude; bipolar by waveform
      lfo1.amplitude(depth);
      Serial.printf("CC1 LFO depth -> %.2f\n", depth);
    } break;
    case CC_LFO_RATE: {
      float hz = logMap(cc01(val), 0.05f, 20.0f);
      lfo1.frequency(hz);
      Serial.printf("CC3 LFO rate -> %.3f Hz\n", hz);
    } break;
    case CC_LFO_WAVE: {
      uint8_t w = val % 4;
      int shape = WAVEFORM_SINE;
      if (w==1) shape = WAVEFORM_TRIANGLE;
      else if (w==2) shape = WAVEFORM_SAWTOOTH;
      else if (w==3) shape = WAVEFORM_SQUARE;
      lfo1.begin(shape);
      Serial.printf("CC25 LFO wave -> %u\n", w);
    } break;

    case CC_MOD_OCT: {
      float oct = cc01(val) * 8.0f;   // 0..8 octaves
      set_all_mod_oct(oct);
      Serial.printf("CC21 cutoff-mod octaves -> %.2f\n", oct);
    } break;
    case CC_MOD_K: {
      float d = cc01(val) * 10.0f;    // 0..10 k-units per +1.0
      set_all_res_depth(d);
      Serial.printf("CC22 res-mod depth -> %.2f k/FS\n", d);
    } break;

    case CC_FILT_SEL: {
      uint8_t s = val % 6;
      selectFilter((FilterSel)s);
    } break;

    case CC_MODE_SEL: {
      uint8_t m = val;
      if (current == F_POLEMIX) {
        using M = AudioFilterLadderPoleMix::Mode;
        M mode = M::LP24;
        switch (m % 6) {
          case 0: mode = M::LP12; break;
          case 1: mode = M::LP18; break;
          case 2: mode = M::LP24; break;
          case 3: mode = M::HP24; break;
          case 4: mode = M::NOTCH; break;
          case 5: mode = M::BP; break;
        }
        f_pole.setMode(mode);
        Serial.printf("PoleMix mode -> %u\n", (unsigned)(m%6));
      } else if (current == F_SVF) {
        using M = AudioFilterSVF_ZDF::Mode;
        M mode = M::LP;
        switch (m % 4) {
          case 0: mode = M::LP; break;
          case 1: mode = M::BP; break;
          case 2: mode = M::HP; break;
          case 3: mode = M::NOTCH; break;
        }
        f_svf.setMode(mode);
        Serial.printf("SVF mode -> %u\n", (unsigned)(m%4));
      }
    } break;

    case CC_GAIN_I2S: {
      float g = cc01(val);
      ampI2S.gain(g);
      Serial.printf("CC26 I2S gain -> %.2f\n", g);
    } break;
    case CC_GAIN_USB: {
      float g = cc01(val);
      ampUSB.gain(g);
      Serial.printf("CC27 USB gain -> %.2f\n", g);
    } break;

    default: break;
  }
}

// ===== setup/loop =====
void setup() {
  Serial.begin(115200);
  myusb.begin();
  delay(150);
  AudioMemory(60);

#if USE_SGTL5000
  audioShield.enable();
  audioShield.volume(0.35f);
#endif

  // Mixers default: all gains 0, then select one filter
  zeroMixerGains();
  // keep mxSum linear; we only ever enable one upstream source
  mxSum.gain(0, 1.0f);
  mxSum.gain(1, 1.0f);

  // Output amps (start at sensible levels)
  ampI2S.gain(0.7f);
  ampUSB.gain(0.7f);

  // Source osc
  osc.begin(WAVEFORM_SAWTOOTH);
  osc.frequency(220.0f);
  osc.amplitude(0.0f);

  // LFO defaults
  lfo1.begin(WAVEFORM_BANDLIMIT_SQUARE);
  lfo1.frequency(2.0f);
  lfo1.amplitude(0.0f);         // raise via CC1

  // Resonance DC mod off
  resDc.amplitude(0.0f);

  // Sensible initial filter settings shared across all
  set_all_cutoff(1200.0f);
  set_all_reso(0.0f);
  set_all_porta(1.0f);
  set_all_mod_oct(4.0f);
  set_all_res_depth(0.0f);

  // Attach MIDI host handlers
  midiHost.setHandleNoteOn(onNoteOn);
  midiHost.setHandleNoteOff(onNoteOff);
  midiHost.setHandleControlChange(onCC);
  // Start with Diode Linear
  selectFilter(F_DIODE);

  // MIDI hooks
  usbMIDI.setHandleNoteOn(onNoteOn);
  usbMIDI.setHandleNoteOff(onNoteOff);
  usbMIDI.setHandleControlChange(onCC);

  Serial.println("Filter Lab (Mixer + Dual Out) ready.");
  Serial.println("CC23 selects filter, CC24 sets mode (PoleMix/SVF).");
  Serial.println("CC26 I2S gain, CC27 USB gain.");
}

void loop() {
  // Service the USB host stack first
  myusb.Task();

  // Drain ALL pending host MIDI messages (this triggers your callbacks)
  while (midiHost.read()) { /* callbacks fire */ }

  // Also drain device-side USB MIDI (from the micro-USB port)
  while (usbMIDI.read()) { /* callbacks fire */ }

  // (rest unchanged)
  static uint32_t t0=0; 
  if (millis()-t0>1000) {
    t0 = millis();
    Serial.printf("CPU now=%0.2f%% max=%0.2f%%  Mem now=%u max=%u  (filter=%u)\n",
      AudioProcessorUsage(), AudioProcessorUsageMax(),
      AudioMemoryUsage(), AudioMemoryUsageMax(),
      (unsigned)current);
    AudioProcessorUsageMaxReset();
    AudioMemoryUsageMaxReset();
  }
  delay(1);
}

