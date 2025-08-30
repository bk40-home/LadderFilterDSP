/*
  JT-4000 Diode Ladder Test (OMNI)
  - Saw -> AudioFilterDiodeLadderLinear -> I2S
  - USB Type: Serial + MIDI
  - CC74 cutoff (20..20k), CC71 resonance (k 0..16), CC73 cutoff portamento (0..1000ms), CC7 volume
*/

#include <Arduino.h>
#include <Audio.h>
#include <usb_midi.h>
#include <USBHost_t36.h>
//#include "AudioFilterDiodeLadderNL.h"   // swap to NL.h to test nonlinear
// #include "AudioFilterDiodeLadderNL_Book.h"   // swap to NL.h to test nonlinear
 #include "AudioFilterDiodeLadderLinear.h"   // swap to NL.h to test nonlinear
 #include "AudioFilterMoogLadderLinear.h"

#define USE_SGTL5000 false
#if USE_SGTL5000
#include <Wire.h>
AudioControlSGTL5000 audioShield;
#endif

// --- USB Host MIDI ---
USBHost myusb;
USBHub hub1(myusb);       // If you ever use a USB hub
MIDIDevice midiHost(myusb);

AudioSynthWaveform           osc;
 //AudioFilterMoogLadderLinear dlad;   // <- swap type to AudioFilterDiodeLadderNL to A/B
AudioFilterDiodeLadderLinear dlad;
AudioOutputI2S               i2s;
AudioOutputUSB                usbOut;
AudioMixer4                   outmixer;
AudioConnection              p1(osc,0,dlad,0);
AudioConnection               p11(dlad,0,outmixer,0);
AudioConnection               p12(dlad,0,outmixer,1);
AudioConnection              p2(outmixer,0,i2s,0);
AudioConnection              p3(outmixer,0,i2s,1);
AudioMixer4                   usbmixer;
AudioConnection               p4(dlad,0,usbmixer,0);
AudioConnection               p5(usbmixer,0,usbOut,0);
AudioConnection               p6(usbmixer,0,usbOut,1);

static const uint8_t CC_CUTOFF   = 21;
static const uint8_t CC_RESO     = 22;
static const uint8_t CC_PORTA    = 23;
static const uint8_t CC_VOLUME   = 24;
static const uint8_t MIDI_CH     = 0; // 0 = OMNI

static inline float cc01(uint8_t v){ return v*(1.0f/127.0f); }
static inline float logHz(float n,float a,float b){ n = constrain(n,0.0f,1.0f); return a*powf(b/a,n); }
static inline float mtof(uint8_t n){ return 440.0f*powf(2.0f,(int(n)-69)/12.0f); }

void onNoteOn(byte ch, byte note, byte vel){
  if (MIDI_CH && ch!=MIDI_CH) return;
  float hz = mtof(note);
  osc.frequency(hz);
  osc.amplitude(cc01(vel)*0.8f);
  Serial.printf("NoteOn n=%u -> %.2f Hz\n", note, hz);
}
void onNoteOff(byte ch, byte note, byte vel){
  if (MIDI_CH && ch!=MIDI_CH) return;
  osc.amplitude(0.5f);
  Serial.printf("NoteOff n=%u\n", note);
}
void onCC(byte ch, byte cc, byte val){
  if (MIDI_CH && ch!=MIDI_CH) return;
  switch(cc){
    case CC_CUTOFF: {
      float hz = logHz(cc01(val), 20.0f, 20000.0f);
      dlad.frequency(hz);
      Serial.printf("CC74 cutoff -> %.1f Hz\n", hz);
    } break;
    case CC_RESO: {
      float k = cc01(val) * 20.0f; // for NL try 0..12
      dlad.resonance(k);
      Serial.printf("CC71 k -> %.2f\n", k);
    } break;
    case CC_PORTA: {
      float ms = cc01(val) * 1000.0f;
      dlad.portamento(ms);
      Serial.printf("CC73 porta -> %.0f ms\n", ms);
    } break;
    case CC_VOLUME: {
      float a = cc01(val);
      osc.amplitude(a);
      Serial.printf("CC7 amp -> %.2f\n", a);
    } break;
  }
}

void setup(){
  Serial.begin(115200);
  AudioMemory(20);

  // Start USB host
  myusb.begin();


#if USE_SGTL5000
  audioShield.enable();
  audioShield.volume(0.35f);
#endif
usbmixer.gain(0, 0.8f);
usbmixer.gain(1, 0.8f);
outmixer.gain(0, 0.2f);
outmixer.gain(1, 0.2f);
  osc.begin(WAVEFORM_BANDLIMIT_SAWTOOTH_REVERSE);
  osc.amplitude(0.0f);
  osc.frequency(220.0f);

  dlad.frequency(1200.0f);
  dlad.resonance(0.0f);
  dlad.portamento(0.0f);



  //dlad.setNewtonIterations(2);  // try 2 first
  // Attach MIDI host handlers
  midiHost.setHandleNoteOn(onNoteOn);
  midiHost.setHandleNoteOff(onNoteOff);
  midiHost.setHandleControlChange(onCC);

  usbMIDI.setHandleNoteOn(onNoteOn);
  usbMIDI.setHandleNoteOff(onNoteOff);
  usbMIDI.setHandleControlChange(onCC);

  Serial.println("JT-4000 Diode Ladder test ready (OMNI). CC21 cutoff, CC22 reso, CC23 porta, CC24 vol.");
}

void loop(){
  
  
  
  myusb.Task();
  midiHost.read();
  
  while(usbMIDI.read()){}
  
  delay(1);

    static unsigned long lastPerfPrint = 0;
  if (millis() - lastPerfPrint > 1000) {
    lastPerfPrint = millis();
        Serial.printf("Audio CPU: now=%0.3f%%  max=%0.3f%%  Mem: now=%u  max=%u\n", AudioProcessorUsage(), AudioProcessorUsageMax(), AudioMemoryUsage(), AudioMemoryUsageMax());
    AudioProcessorUsageMaxReset();
    AudioMemoryUsageMaxReset();
  }


}
