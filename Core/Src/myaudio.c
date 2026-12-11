#include "myaudio.h"
#include "main.h"
#include <math.h>

extern DAC_HandleTypeDef hdac1;
extern TIM_HandleTypeDef htim6;

#define DACFS 32000	// DAC Update frequency, i.e. 32Mhz clock / ARR (1000) = 32000.
#define BUFLEN 256	// Length of DMA Buffer
#define TABLELEN 4096	// Size of Big Boy Sin Table for values
#define NVOICES 3	// How many voices (i.e. notes) we want to play at once
#define SQ_AMP 600 //We need 600 so that when we add the 3 chord together, the amplitude doesnt exceed 1800 (close to 2047 which is our upper limit)
#define SAW_AMP 600

//drum function
#define DRUM_LEN 12000          // 250 ms at 32 kHz
#define KICK_AMP 1100


//found online
// reordered in circle of 5ths
static const float rootNotes[NUM_KEYS] = {
    261.63f, // C4
	392.00f, // G4
	293.66f, // D4
	440.00f, // A4
	329.63f, // E4
	493.88f,  // B4
	369.99f, // F#4 / Gb4
	277.18f, // C#4 / Db4
	415.30f, // G#4 / Ab4
	311.13f, // D#4 / Eb4
	466.16f, // A#4 / Bb4
	349.23f, // F4
};

// semitone calcs
static const float semitoneMul[13] = {
    1.000000f, // 0: Unison
    1.059463f, // 1: Minor 2nd
    1.122462f, // 2: Major 2nd
    1.189207f, // 3: Minor 3rd
    1.259921f, // 4: Major 3rd
    1.334840f, // 5: Perfect 4th
    1.414214f, // 6: Tritone
    1.498307f, // 7: Perfect 5th
    1.587401f, // 8: Minor 6th
    1.681793f, // 9: Major 6th
    1.781797f, // 10: Minor 7th
    1.887749f, // 11: Major 7th
    2.000000f  // 12: Octave
};

typedef enum {
	MAJ = 0,
	MIN,
	DIM,
} ChordQuality_t;

// How Major Scales Work
static const ChordQuality_t majorScaleChords[8] = {
    MAJ, // 0: I
    MIN, // 1: ii
    MIN, // 2: iii
    MAJ, // 3: IV
    MAJ, // 4: V
    MIN, // 5: vi
    DIM, // 6: vii (dim)
    MAJ  // 7: I
};

static uint8_t chordMode = 0; // 0 play notes, 1 play chords

static volatile uint8_t waveMode = 0; // 0 sin, 1 square, 2 saw


static const uint8_t majorIntervals[8] = {0, 2, 4, 5, 7, 9, 11, 12};

static float currentScale[8];			// frequencies of current scale
static uint32_t outBuffer[BUFLEN];		// WHat DMA will give Big Bad DAC
static int32_t waveTable[TABLELEN];		// Our Giant single Sin Table
static int32_t squareTable[TABLELEN];	// Our Giant single Square Table
static int32_t sawTable[TABLELEN];		// Our Giant single Sawtooth Table
static uint32_t phase[NVOICES]; 		// Where each voice is in the table
volatile static uint32_t step[NVOICES];	// What each voices pitch is, 0 is off
static volatile uint16_t volume = 4095;
static uint8_t currentKey = 0;
static volatile float pitchMul = 1.0f;   // 1.0 = normal pitch (won't change phase)
static volatile uint8_t vibrationMode = 0;
//drum functionality
static int16_t drumTable[DRUM_LEN];
static volatile uint32_t drumPos = DRUM_LEN;   // DRUM_LEN means "not playing"

// Yeah yeah I wanted some timbre. I doubt its even noticeable tbh

// _____________________________________
// Build the tables
// _____________________________________
void buildSinTable(void) {
	for(int i = 0; i < TABLELEN; i++) {
		float x = 2.0f * M_PI * (float)i / TABLELEN;
		waveTable[i] = (int32_t)(420.0f * sinf(x) + 120.0f * sinf(2.0f * x) + 60.0f * sinf(3.0f * x));
	}
}

void buildSquareTable(void) {
	for (int i = 0; i<TABLELEN; i++){
			squareTable[i] = (i < TABLELEN/2) ? SQ_AMP : -SQ_AMP;
		}
	return;
}

void buildSawtoothTable(void) {
	for (int i = 0; i<TABLELEN; i++){
			sawTable[i] = (int32_t)(SAW_AMP * (2.0f * i / TABLELEN - 1.0f));
		}
	return;
}


// drum
void buildDrumTable(void) {
	float ph = 0.0f;
	for (int n = 0; n < DRUM_LEN; n++) {
		float t = (float)n / DACFS;                       // time in seconds
		float f = 45.0f + 120.0f * expf(-t * 35.0f);      // pitch falls from 165 Hz to 45 Hz
		ph += 2.0f * (float)M_PI * f / DACFS;
		float env = expf(-t * 12.0f);                     // loudness fades away
		drumTable[n] = (int16_t)(KICK_AMP * env * sinf(ph));
	}
}

void triggerDrum(void) {
	drumPos = 0;                                          // restart from the first sample
}


void buildTables(void) {
	buildSinTable();
	buildSquareTable();
	buildSawtoothTable();
	buildDrumTable();
}


// _____________________________________
// Fill buffer

// MODIFY THIS FUNCTION TO INCORPORATE WHICH WAVE YOU ARE USING
void fillBuffer(uint32_t *dst, int n){
	//IDK IF THIS WORKS, NEED TO CHECK WITH SETUP
	// BUT I JUST ADDED THE TABLE VARIABLE AND REPLACE waveTable default with table
	//added the sum line for adjusting the volume with the potentiometer
	const int32_t *table = waveTable;
	if (waveMode == 1)
		table = squareTable;
	else if (waveMode == 2)
		table = sawTable;

	//drum
	uint32_t dp = drumPos;
	//drum end

	for (int i = 0; i < n; i++) {
		int32_t sum = 0;
		for (int v = 0; v < NVOICES; v++){
			if (step[v] != 0) { // i.e. there is a voice there
				phase[v] += (uint32_t)(step[v] * pitchMul); //sofia pitch mul
				sum += table[phase[v] >> 20]; // 4096 entries, so can only use 12 bits
				// i.e. phase is 32 bits, table has 12 bits worth of entries. take top 12 bits but dont
				// lose phase positioning and accuracy.
			}
		}
		// drum
		if (dp < DRUM_LEN) sum += drumTable[dp++];        //add drum on top of the notes
		//drum - end
		sum = (sum * volume)>>12; //scaling the sum by volume/4096.
		int32_t out = 2048 + sum; // center of DAC is 2048
		if (out < 0) out = 0;
		if (out > 4095) out = 4095;
		dst[i] = out;
	}
	//drum
	drumPos = dp;
	//drum - end

}

void setVolume(uint16_t potentiometer_Vol) {
    volume = potentiometer_Vol;
}

void setPitchMultiplier(float m) {
	if (m < 0.5f) m = 0.5f;
	if (m > 2.0f) m = 2.0f;

    pitchMul = m;

}

// fill other half of buffer once DMA runs through it
void HAL_DAC_ConvHalfCpltCallbackCh1(DAC_HandleTypeDef *hdac) {
	fillBuffer(&outBuffer[0], BUFLEN / 2);
}
void HAL_DAC_ConvCpltCallbackCh1(DAC_HandleTypeDef *hdac) {
	fillBuffer(&outBuffer[BUFLEN / 2], BUFLEN / 2);
}


//____________________
// Interactable Functions

void audioInit(void) {
	buildTables();

	fillBuffer(outBuffer, BUFLEN);
	__HAL_TIM_SET_AUTORELOAD(&htim6, (32000000 / DACFS) - 1); // force set ARR to 999
	setMajorScale(KEY_C);
	HAL_DAC_Start_DMA(&hdac1, DAC_CHANNEL_1, outBuffer, BUFLEN, DAC_ALIGN_12B_R);
	HAL_TIM_Base_Start(&htim6);

}

void setAudioChordMode(uint8_t mode) {
	// mode is 1 for chords, 0 for notes
	chordMode = mode;
}

void setMajorScale(MusicalKey_t key) {
    if (key >= NUM_KEYS) key = KEY_C;
    float root = rootNotes[key];
    for (int i = 0; i < 8; i++) {
        currentScale[i] = root * semitoneMul[majorIntervals[i]];
    }
    currentKey = key;
}

void setWaveMode(uint8_t mode) {
	// mode = 0 is default --> sin
	// mode 1 is square
	// mode 2 is saw
	waveMode = mode;
}

void setVibrationMode(uint8_t vMode) {
	vibrationMode = vMode;
}


void setNote(int v, float freq) {
	step[v] = (uint32_t)(freq * 4294967296.0f / DACFS);
}

void playNote(float freq) {
	setNote(0, freq);
	step[1] = 0;
	step[2] = 0;
}

void playMajorTriad(float freq) {
	setNote(0, freq);
	setNote(1, freq * semitoneMul[4]);
	setNote(2, freq * semitoneMul[7]);
}

void playMinorTriad(float freq) {
	setNote(0, freq);
	setNote(1, freq * semitoneMul[3]);
	setNote(2, freq * semitoneMul[7]);
}

void playDiminishedTriad(float freq) {
	setNote(0, freq);
	setNote(1, freq * semitoneMul[3]);
	setNote(2, freq * semitoneMul[6]);
}

void audio_playScaleIndex(int8_t idx) {
	if (idx < 0 || idx >= 8) {
		playNote(0.0f);
		return;
	}

	float root = currentScale[idx];

	if (chordMode == 0) {
		playNote(root);
		return;
	}

	switch (majorScaleChords[idx]) {
		case MAJ:
			playMajorTriad(root);
			break;
		case MIN:
			playMinorTriad(root);
			break;
		case DIM:
			playDiminishedTriad(root);
			break;
	}
}
//these are for visualizing
uint16_t getVolume(void)    { return volume; }
uint8_t  getWaveMode(void)  { return waveMode; }
uint8_t  getChordMode(void) { return chordMode; }
uint8_t  getKey(void)       { return currentKey; }





