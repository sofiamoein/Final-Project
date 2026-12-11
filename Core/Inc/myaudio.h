#ifndef MYAUDIO_H
#define MYAUDIO_H

#include <stdint.h>

/*
 * DDS or something. Basically steps through large wavetable at different speed to generate diff
 * freq waves
 */


typedef enum {
    KEY_C = 0, KEY_G, KEY_D, KEY_A, KEY_E, KEY_B,
    KEY_FS,    KEY_Db,  KEY_Ab, KEY_Eb, KEY_Bb, KEY_F,
    NUM_KEYS
} MusicalKey_t;



void audioInit(void);                      // build wavetable, start DAC + timer
void setAudioChordMode(uint8_t mode);		// set to play notes or chords
void setMajorScale(MusicalKey_t key);		// set the key you are in
void setWaveMode(uint8_t mode);				// Set ehich waveform we are using, sin, square, saw

void playNote(float freq);               	// idx 0..7 in the scale, -1 = silence
void playMajorTriad(float freq);
void playMinorTriad(float freq);
void playDiminishedTriad(float freq);
void audio_playScaleIndex(int8_t idx);
void setVolume(uint16_t potentiometer_Vol); // this is setting the potentiometer volume.potentiometer_Vol
void setPitchMultiplier(float m);
void setVibrationMode(uint8_t mode);
//these are for visualizing
uint16_t getVolume(void);
uint8_t  getWaveMode(void);
uint8_t  getChordMode(void);
uint8_t  getKey(void);
void triggerDrum(void);
#endif
