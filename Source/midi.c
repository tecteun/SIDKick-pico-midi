/*
  midi.c

  USB-MIDI front-end (SKPICO_MIDI): translates incoming MIDI messages to SID register writes.
  It replaces the bus handling of the standard firmware, the writes are fed into the same
  command ring buffer (see midiSIDWrite in SKpico.c) which is consumed by the SID emulation.

  MIDI implementation
  -------------------
  Channel 1-3  : monophonic, one SID voice each (last-note priority)
  Channel 4    : the "instrument": polyphonic over the SID voices, depending on the sound mode (see below)
  Channel 5-7  : like channel 1-3 (same voices), but the held notes are played as a C64-style arpeggio
  Note on/off  : note number -> frequency, gate (velocity is ignored, SID voices have no level)
  Pitch bend   : +/- 2 semitones
  Program change: loads a preset (channel 4: complete instrument, other channels: the voice), see "Presets"
  Control change (voice CCs apply to the voice of the channel, on channel 4 to all voices):
    70  waveform (0-31 triangle, 32-63 sawtooth, 64-95 pulse, 96-127 noise)
    85/86/87/88 triangle/sawtooth/pulse/noise on (>= 64) or off, allows combined waveforms
    76  pulse width            77  ring modulation (>= 64)     78  hard sync (>= 64)
    73  attack  75 decay  79 sustain  72 release
    80  route voice through filter (>= 64)
    89  arpeggio on (>= 64) / off: the held notes of the voice are cycled through, one step per video frame
        (like the famous C64 chord arpeggios: gate stays open, the envelope is not retriggered)
  Control change (global):
    74  filter cutoff          71  filter resonance
    81  filter mode (value >> 4: bit0 low-pass, bit1 band-pass, bit2 high-pass)
    7   master volume
    90  arpeggio speed: 1 + value / 16 video frames per step (50/60 steps per second down to 1/8 of that)
    91  arpeggio pattern (value >> 5): up, down, up-down, as played
    92  arpeggio range (value >> 5): 0-3 additional octaves
    93  vibrato depth (value >> 5, 0 = off)      94  vibrato rate (value >> 5)
    95  portamento (value >> 5: 0 = off, 1 slow ... 3 fast)
    96  filter/pulse width modulation FX (value >> 4: 0 none, 1-5 filter, 6-7 pulse width, see fxFrame)
    97  sound mode of channel 4 (value >> 4, see below)
    120 all sound off          123 all notes off
  SysEx (raw register access): F0 7D { reg, value >> 4, value & 15 }... F7
    each group of three bytes writes one SID register (reg 0..31: SID 1, 32..63: SID 2, value as two nibbles)
  ASID (SysEx F0 2D cmd ... F7, as sent by SID players, e.g. SIDPlay/ASID, SID Factory II, DeepSID):
    4C start, 4D stop, 4E register update SID 1, 50 register update SID 2 (other commands are ignored)
    update: 4 mask bytes, 4 MSB bytes, then one 7-bit data byte for each bit set in the mask
    While ASID data is received (until stop, or 1 second without data) the MIDI notes/CCs are ignored.

  Sound modes (channel 4)
  -----------------------
  0 POLY    three voices, the same notes are played on both SIDs (stereo)
  1 MONO    the last note is played by all three voices (a "stack": optionally +1 and -1 octave)
  2 FIFTHS  like POLY, but a fifth is added above the lowest notes if there are free voices
  3 ARP     the held notes are cycled through, the current note is played as a stack
  4 6CHAN   six voices polyphonic, three on each SID
  Portamento (glide) can be combined with POLY, MONO and FIFTHS.

  Presets
  -------
  The firmware contains no presets itself. A preset table can be compiled in by passing a C header via cmake
  (-DSKPICO_MIDI_PRESET_FILE=/path/to/presets.h) which defines MidiPreset midiPresets[], see struct MidiPreset
  below (Source/cynth2presets.py generates such a header).
*/
#include <stdint.h>
#include <string.h>
#include "tusb.h"

extern uint32_t C64_CLOCK;
extern void midiSIDWrite( uint8_t reg, uint8_t value );	// reg bit 5: SID 2

#define NUM_VOICES		6
#define SID_VOICES		3		// voices per SID, and voices which have a channel of their own
#define POLY_CHANNEL	3
#define NOTE_STACK		8
#define NO_NOTE			0xff

#define MODE_POLY		0
#define MODE_MONO		1
#define MODE_FIFTHS		2
#define MODE_ARP		3
#define MODE_6CHAN		4

#define STACK_UP		1		// stack: additional voice one octave higher
#define STACK_DOWN		2		// stack: additional voice one octave lower

#define R_FREQ_L	0
#define R_FREQ_H	1
#define R_PW_L		2
#define R_PW_H		3
#define R_CTRL		4
#define R_AD		5
#define R_SR		6
#define R_FC_L		0x15
#define R_FC_H		0x16
#define R_RES_FILT	0x17
#define R_MODE_VOL	0x18

#define CTRL_GATE	0x01
#define CTRL_SYNC	0x02
#define CTRL_RING	0x04
#define CTRL_WAVES	0xf0

typedef struct
{
	uint8_t  wave[ 3 ];		// SID control register of each voice (waveform, ring, sync) without gate
	uint16_t pw;			// pulse width 0-4095
	uint8_t  ad;
	uint8_t  sr[ 3 ];
	uint8_t  filterRoute;	// bit 0-2: voice 1-3 goes through the filter
	uint8_t  cutoff;		// 0-255
	uint8_t  resonance;		// 0-15
	uint8_t  filterMode;	// 1 low-pass, 2 band-pass, 4 high-pass
	uint8_t  volume;		// 0-15
	uint8_t  mode;			// MODE_*
	uint8_t  portSpeed;		// 0: off, 1-3
	uint8_t  stack;			// STACK_* (MONO and ARP)
	uint8_t  arpFrames;		// video frames per step (ARP)
	uint8_t  arpDown;		// ARP: down instead of up
	uint8_t  fx;			// 0-7, see fxFrame
	uint8_t  lfoRate;		// 0-3
	uint8_t  lfoDepth;		// 0-3 (vibrato)
	int8_t   transpose;		// semitones
} MidiPreset;

#ifdef SKPICO_MIDI_PRESET_FILE
#include SKPICO_MIDI_PRESET_FILE
#define NUM_PRESETS	( sizeof( midiPresets ) / sizeof( midiPresets[ 0 ] ) )
#else
static const MidiPreset *const midiPresets = 0;
#define NUM_PRESETS	0
#endif

typedef struct
{
	uint8_t  channel;	// channel the voice currently plays for
	uint8_t  note;		// NO_NOTE: none
	uint8_t  gate;
	uint8_t  ctrl;		// waveform, sync, ring
	uint8_t  ad, sr;
	uint16_t pw;
	uint32_t age;
	uint16_t pitch;		// current frequency register value without modulation (differs from the note while gliding)
	int32_t  lastFreq;	// last value written, -1: none
} Voice;

static Voice    voices[ NUM_VOICES ];
static uint8_t  noteStack[ SID_VOICES ][ NOTE_STACK ];
static uint8_t  noteStackSize[ SID_VOICES ];
static int16_t  pitchBend[ 7 ];			// per MIDI channel
static uint8_t  filterRoute, filterRes, filterMode, volume, cutoffBase;
static uint32_t ageCounter;
static uint32_t frame;
static uint32_t nowUs;
static uint8_t  asidActive = 0;		// a SID player streams register updates (ASID), MIDI notes are ignored meanwhile

// instrument (channel 4)
static uint8_t  mode, sixChan, portSpeed, stack, instArpFrames, instArpDown;
static int8_t   transpose;
static uint8_t  held[ NOTE_STACK ], heldCount;	// held notes in the order they were pressed
static uint8_t  polySlot[ NUM_VOICES ];			// note of each voice (POLY, 6CHAN)
static uint8_t  restart[ NUM_VOICES ];
static uint32_t instArpPos;

// vibrato, filter/pulse width modulation
static uint8_t  lfoRate, lfoDepth;
static int32_t  lfoSemis;						// Q8 semitones
static uint8_t  fxType, fxValue, fxDir, fxRetrigger;
static int16_t  pwOverride = -1;				// -1: none, else 8 bit value
static int16_t  cutoffOffset, cutoffWritten = -1;

static uint16_t noteFreq[ 128 ];
static uint32_t noteFreqClock;
static uint32_t frameUs;

// frequencies of C0..B0 in mHz
static const uint16_t baseFreq_mHz[ 12 ] = { 16352, 17324, 18354, 19445, 20602, 21827, 23125, 24500, 25957, 27500, 29135, 30868 };

#define VOICE_ALL_MASK	( ( 1 << NUM_VOICES ) - 1 )
static int activeVoices( void ) { return sixChan ? NUM_VOICES : SID_VOICES; }

static uint16_t targetFreq( uint8_t note )
{
	int n = note + transpose;
	return noteFreq[ n < 0 ? 0 : ( n > 127 ? 127 : n ) ];
}

static void buildNoteTable( void )
{
	uint32_t clk = noteFreqClock = C64_CLOCK;

	for ( int n = 0; n < 128; n++ )
	{
		// Fn = f * 2^24 / clock, MIDI note 12 is C0
		uint64_t f = ( ( (uint64_t)baseFreq_mHz[ n % 12 ] << ( n / 12 ) ) * 16777216ULL ) / ( 2ULL * 1000ULL * clk );
		noteFreq[ n ] = f > 0xffff ? 0xffff : (uint16_t)f;
	}

	// duration of a video frame: PAL 63 cycles * 312 lines, NTSC 65 * 263
	frameUs = (uint32_t)( ( clk < 1000000 ? 19656ULL : 17095ULL ) * 1000000ULL / clk );

	for ( int v = 0; v < NUM_VOICES; v++ )
	{
		voices[ v ].lastFreq = -1;
		if ( voices[ v ].note != NO_NOTE )
			voices[ v ].pitch = targetFreq( voices[ v ].note );
	}
}

// ---- register access: SID 2 mirrors SID 1 (stereo) unless the six voice mode is active

static void writeSID( int sid, uint8_t reg, uint8_t value )
{
	midiSIDWrite( reg | ( sid ? 0x20 : 0 ), value );
}

static void writeVoiceReg( int v, int r, uint8_t value )
{
	int reg = ( v % SID_VOICES ) * 7 + r;

	writeSID( v / SID_VOICES, reg, value );
	if ( !sixChan && v < SID_VOICES )
		writeSID( 1, reg, value );
}

static void writeGlobalReg( uint8_t reg, uint8_t value )
{
	writeSID( 0, reg, value );
	writeSID( 1, reg, value );
}

static void writeCtrl( int v )
{
	writeVoiceReg( v, R_CTRL, voices[ v ].ctrl | ( voices[ v ].gate ? CTRL_GATE : 0 ) );
}

static void writePW( int v, uint16_t pw )
{
	writeVoiceReg( v, R_PW_L, pw & 255 );
	writeVoiceReg( v, R_PW_H, pw >> 8 );
}

static void writeFilterRoute( void )
{
	uint8_t r1 = filterRoute & 7;
	uint8_t r2 = sixChan ? ( filterRoute >> 3 ) & 7 : r1;

	writeSID( 0, R_RES_FILT, ( filterRes << 4 ) | r1 );
	writeSID( 1, R_RES_FILT, ( filterRes << 4 ) | r2 );
}

static void writeModeVolume( void )
{
	writeGlobalReg( R_MODE_VOL, ( filterMode << 4 ) | volume );
}

static void writeCutoff( void )
{
	int c = cutoffBase + cutoffOffset;
	if ( c < 0 ) c = 0;
	if ( c > 255 ) c = 255;

	if ( c == cutoffWritten )
		return;

	cutoffWritten = c;
	writeGlobalReg( R_FC_L, 0 );
	writeGlobalReg( R_FC_H, c );
}

static uint16_t voicePW( int v )
{
	return pwOverride >= 0 ? ( ( pwOverride << 4 ) | 0xf ) : voices[ v ].pw;
}

static void writeVoicePatch( int v )
{
	writePW( v, voicePW( v ) );
	writeVoiceReg( v, R_AD, voices[ v ].ad );
	writeVoiceReg( v, R_SR, voices[ v ].sr );
	writeCtrl( v );
}

// frequency including pitch bend and vibrato: 2^(s/12) with a second order approximation (accurate to < 1 cent for 2 semitones)
static void writeFreq( int v )
{
	Voice *p = &voices[ v ];

	if ( p->note == NO_NOTE )
		return;

	int32_t semis = lfoSemis + pitchBend[ p->channel ] / 16;	// full bend (8192) = 2 semitones = 512
	int64_t f = p->pitch;

	if ( semis )
	{
		int64_t x = ( (int64_t)semis * 3785 ) >> 8;		// semis * ln( 2 ) / 12 in Q16
		f = ( f * ( 65536 + x + ( ( x * x ) >> 17 ) ) ) >> 16;
	}
	if ( f < 1 ) f = 1;
	if ( f > 0xffff ) f = 0xffff;

	if ( f == p->lastFreq )
		return;

	p->lastFreq = (int32_t)f;
	writeVoiceReg( v, R_FREQ_L, f & 255 );
	writeVoiceReg( v, R_FREQ_H, ( f >> 8 ) & 255 );
}

static void midiResetSID( void )
{
	sixChan = 0;
	mode = MODE_POLY;
	portSpeed = 0;
	stack = STACK_UP | STACK_DOWN;
	instArpFrames = 4;
	instArpDown = 0;
	transpose = 0;
	heldCount = 0;
	lfoRate = lfoDepth = 0;
	lfoSemis = 0;
	fxType = fxValue = fxDir = fxRetrigger = 0;
	pwOverride = -1;
	cutoffOffset = 0;
	cutoffWritten = -1;
	memset( polySlot, NO_NOTE, sizeof( polySlot ) );
	memset( restart, 0, sizeof( restart ) );
	memset( pitchBend, 0, sizeof( pitchBend ) );
	memset( noteStackSize, 0, sizeof( noteStackSize ) );

	for ( int v = 0; v < NUM_VOICES; v++ )
	{
		voices[ v ].channel = v % SID_VOICES;
		voices[ v ].note = NO_NOTE;
		voices[ v ].gate = 0;
		voices[ v ].ctrl = 0x40;	// pulse
		voices[ v ].ad = 0x09;
		voices[ v ].sr = 0xf4;
		voices[ v ].pw = 0x800;
		voices[ v ].age = 0;
		voices[ v ].pitch = 0;
		voices[ v ].lastFreq = -1;
		if ( v < SID_VOICES )
			writeVoicePatch( v );
	}
	filterRoute = filterMode = 0;
	filterRes = 0;
	volume = 15;
	cutoffBase = 0x80;
	writeFilterRoute();
	writeCutoff();
	writeModeVolume();
}

// ---- voices

static void voiceNoteOn( int v, uint8_t channel, uint8_t note )
{
	Voice *p = &voices[ v ];

	if ( p->gate )
	{
		// make sure the envelope restarts
		p->gate = 0;
		writeCtrl( v );
	}
	p->channel = channel;
	p->note = note;
	p->gate = 1;
	p->age = ++ageCounter;
	if ( !( portSpeed && p->pitch ) )
		p->pitch = targetFreq( note );
	fxRetrigger = 1;
	p->lastFreq = -1;
	writeFreq( v );
	writeCtrl( v );
}

// legato: new note without retriggering the envelope
static void voiceChangeNote( int v, uint8_t note )
{
	voices[ v ].note = note;
	if ( !portSpeed )
		voices[ v ].pitch = targetFreq( note );
	writeFreq( v );
}

static void voiceGateOff( int v )
{
	voices[ v ].gate = 0;
	writeCtrl( v );
}

// ---- monophonic channels 1-3 and arpeggio channels 5-7

static int arpCC[ SID_VOICES ];			// switched on by CC
static int arpChannel[ SID_VOICES ];	// last note came in on an arpeggio channel (5-7)
static int arpActive[ SID_VOICES ];		// arpeggio state which has been applied to the voice
static uint8_t  arpFrames, arpPattern, arpOctaves;
static uint32_t arpPos[ SID_VOICES ];
static uint32_t arpNextUs[ SID_VOICES ];

#define ARP_UP			0
#define ARP_DOWN		1
#define ARP_UPDOWN		2
#define ARP_AS_PLAYED	3
#define ARP_MAX_NOTES	( NOTE_STACK * 4 )

// voice of a monophonic (channel 1-3) or arpeggio (channel 5-7) channel, -1 for other channels
static int channelVoice( uint8_t ch )
{
	if ( ch < SID_VOICES ) return ch;
	if ( ch > POLY_CHANNEL && ch <= POLY_CHANNEL + SID_VOICES ) return ch - POLY_CHANNEL - 1;
	return -1;
}

static uint8_t channelMask( uint8_t ch )
{
	if ( ch == POLY_CHANNEL )
		return sixChan ? VOICE_ALL_MASK : ( 1 << SID_VOICES ) - 1;

	int cv = channelVoice( ch );
	return cv >= 0 ? 1 << cv : 0;
}

static int arpEnabled( int v )
{
	return arpCC[ v ] || arpChannel[ v ];
}

static void removeFromStack( int v, uint8_t note )
{
	for ( int i = 0; i < noteStackSize[ v ]; i++ )
		if ( noteStack[ v ][ i ] == note )
		{
			memmove( &noteStack[ v ][ i ], &noteStack[ v ][ i + 1 ], noteStackSize[ v ] - i - 1 );
			noteStackSize[ v ] --;
			break;
		}
}

static void monoNoteOn( int v, uint8_t channel, uint8_t note )
{
	// move the note to the top of the stack
	removeFromStack( v, note );
	if ( noteStackSize[ v ] == NOTE_STACK )
	{
		memmove( &noteStack[ v ][ 0 ], &noteStack[ v ][ 1 ], NOTE_STACK - 1 );
		noteStackSize[ v ] --;
	}
	noteStack[ v ][ noteStackSize[ v ] ++ ] = note;

	int wasPlaying = voices[ v ].gate && voices[ v ].channel == channel && noteStackSize[ v ] > 1;
	arpChannel[ v ] = channel > POLY_CHANNEL;

	// an arpeggio which is already running picks up the new note with its next step
	if ( !( arpEnabled( v ) && wasPlaying ) )
		voiceNoteOn( v, channel, note );
}

static void monoNoteOff( int v, uint8_t note )
{
	removeFromStack( v, note );

	if ( !voices[ v ].gate )
		return;

	if ( noteStackSize[ v ] == 0 )
		voiceGateOff( v );
	else
	if ( !arpEnabled( v ) && voices[ v ].note == note )
		voiceChangeNote( v, noteStack[ v ][ noteStackSize[ v ] - 1 ] );	// legato fallback to the previously held note
}

// one arpeggio step: the held notes (sorted unless played as entered) over the selected range of octaves
static void arpStep( int v )
{
	uint8_t list[ ARP_MAX_NOTES ];
	uint32_t count = 0;
	uint8_t sorted[ NOTE_STACK ];

	memcpy( sorted, noteStack[ v ], noteStackSize[ v ] );
	if ( arpPattern != ARP_AS_PLAYED )
		for ( int i = 1; i < noteStackSize[ v ]; i++ )
			for ( int j = i; j > 0 && sorted[ j - 1 ] > sorted[ j ]; j-- )
			{
				uint8_t t = sorted[ j ]; sorted[ j ] = sorted[ j - 1 ]; sorted[ j - 1 ] = t;
			}

	for ( int o = 0; o <= arpOctaves; o++ )
		for ( int i = 0; i < noteStackSize[ v ]; i++ )
			if ( sorted[ i ] + 12 * o <= 127 )
				list[ count ++ ] = sorted[ i ] + 12 * o;

	uint32_t idx;
	switch ( arpPattern )
	{
	case ARP_DOWN:
		idx = count - 1 - arpPos[ v ] % count;
		break;
	case ARP_UPDOWN:
		{
			uint32_t period = count > 1 ? 2 * count - 2 : 1;
			uint32_t p = arpPos[ v ] % period;
			idx = p < count ? p : period - p;
		}
		break;
	default:
		idx = arpPos[ v ] % count;
	}
	arpPos[ v ] ++;

	voiceChangeNote( v, list[ idx ] );
}

static void arpTask( void )
{
	for ( int v = 0; v < SID_VOICES; v++ )
	{
		int enabled = arpEnabled( v );

		if ( enabled != arpActive[ v ] )
		{
			arpActive[ v ] = enabled;
			if ( enabled )
			{
				arpPos[ v ] = 0;
				arpNextUs[ v ] = nowUs;
			} else
			if ( voices[ v ].gate && noteStackSize[ v ] )
				voiceChangeNote( v, noteStack[ v ][ noteStackSize[ v ] - 1 ] );
		}

		if ( !enabled || !voices[ v ].gate || voices[ v ].channel == POLY_CHANNEL || !noteStackSize[ v ] )
			continue;

		if ( (int32_t)( nowUs - arpNextUs[ v ] ) >= 0 )
		{
			arpNextUs[ v ] = nowUs + arpFrames * frameUs;
			arpStep( v );
		}
	}
}

// ---- instrument (channel 4)

static void sortedHeld( uint8_t *out )
{
	memcpy( out, held, heldCount );
	for ( int i = 1; i < heldCount; i++ )
		for ( int j = i; j > 0 && out[ j - 1 ] > out[ j ]; j-- )
		{
			uint8_t t = out[ j ]; out[ j ] = out[ j - 1 ]; out[ j - 1 ] = t;
		}
}

// all voices play the same note, optionally also one octave above/below
static void stackNotes( uint8_t *t, uint8_t n )
{
	if ( n == NO_NOTE )
		return;

	t[ 0 ] = n;
	t[ 1 ] = ( ( stack & STACK_UP ) && n + 12 <= 127 ) ? n + 12 : n;
	t[ 2 ] = ( ( stack & STACK_DOWN ) && n >= 12 ) ? n - 12 : n;
}

// note of every voice for the current sound mode
static void instTargets( uint8_t *t )
{
	uint8_t sorted[ NOTE_STACK ];

	memset( t, NO_NOTE, NUM_VOICES );

	switch ( mode )
	{
	case MODE_POLY:
		memcpy( t, polySlot, SID_VOICES );
		break;
	case MODE_6CHAN:
		memcpy( t, polySlot, NUM_VOICES );
		break;
	case MODE_MONO:
		stackNotes( t, heldCount ? held[ heldCount - 1 ] : NO_NOTE );
		break;
	case MODE_ARP:
		if ( heldCount )
		{
			sortedHeld( sorted );
			uint32_t i = instArpPos % heldCount;
			stackNotes( t, sorted[ instArpDown ? heldCount - 1 - i : i ] );
		}
		break;
	case MODE_FIFTHS:
		sortedHeld( sorted );
		for ( int i = 0; i < SID_VOICES && i < heldCount; i++ )
			t[ i ] = sorted[ i ];
		if ( t[ 0 ] != NO_NOTE )
		{
			if ( t[ 1 ] == NO_NOTE )
				t[ 1 ] = t[ 0 ] + 7;
			else
			if ( t[ 2 ] == NO_NOTE )
				t[ 2 ] = t[ 1 ] + 7;
		}
		break;
	}
}

static void instApply( void )
{
	uint8_t t[ NUM_VOICES ];

	instTargets( t );

	for ( int v = 0; v < activeVoices(); v++ )
	{
		Voice *p = &voices[ v ];

		if ( p->channel != POLY_CHANNEL && ( t[ v ] == NO_NOTE || p->gate ) )
			continue;	// the voice is used by a channel of its own

		if ( t[ v ] == NO_NOTE )
		{
			if ( p->gate )
				voiceGateOff( v );
		} else
		if ( !p->gate || restart[ v ] || p->channel != POLY_CHANNEL )
			voiceNoteOn( v, POLY_CHANNEL, t[ v ] );
		else
		if ( p->note != t[ v ] )
			voiceChangeNote( v, t[ v ] );

		restart[ v ] = 0;
	}
}

static void heldRemove( uint8_t note )
{
	for ( int i = 0; i < heldCount; i++ )
		if ( held[ i ] == note )
		{
			memmove( &held[ i ], &held[ i + 1 ], heldCount - i - 1 );
			heldCount --;
			break;
		}
}

static void instNoteOn( uint8_t note )
{
	heldRemove( note );
	if ( heldCount == NOTE_STACK )
	{
		memmove( &held[ 0 ], &held[ 1 ], NOTE_STACK - 1 );
		heldCount --;
	}
	held[ heldCount ++ ] = note;

	if ( mode == MODE_POLY || mode == MODE_6CHAN )
	{
		int pick = -1, n = activeVoices();

		for ( int v = 0; v < n && pick < 0; v++ )
			if ( polySlot[ v ] == note )
				pick = v;
		// prefer a free voice, otherwise steal the oldest one
		for ( int v = 0; v < n && pick < 0; v++ )
			if ( polySlot[ v ] == NO_NOTE && !voices[ v ].gate )
				pick = v;
		for ( int v = 0; v < n && pick < 0; v++ )
			if ( polySlot[ v ] == NO_NOTE )
				pick = v;
		if ( pick < 0 )
		{
			pick = 0;
			for ( int v = 1; v < n; v++ )
				if ( voices[ v ].age < voices[ pick ].age )
					pick = v;
		}
		polySlot[ pick ] = note;
		restart[ pick ] = 1;
	}
	instApply();
}

static void instNoteOff( uint8_t note )
{
	heldRemove( note );
	for ( int v = 0; v < NUM_VOICES; v++ )
		if ( polySlot[ v ] == note )
			polySlot[ v ] = NO_NOTE;
	if ( !heldCount )
		instArpPos = 0;
	instApply();
}

static void allNotesOff( void )
{
	heldCount = 0;
	instArpPos = 0;
	memset( polySlot, NO_NOTE, sizeof( polySlot ) );
	memset( restart, 0, sizeof( restart ) );
	memset( noteStackSize, 0, sizeof( noteStackSize ) );

	for ( int v = 0; v < NUM_VOICES; v++ )
		if ( voices[ v ].gate )
			voiceGateOff( v );
}

static void setMode( uint8_t m )
{
	if ( m > MODE_6CHAN )
		m = MODE_POLY;
	if ( m == mode )
		return;

	allNotesOff();

	uint8_t wasSix = sixChan;
	mode = m;
	sixChan = m == MODE_6CHAN;

	if ( sixChan == wasSix )
		return;

	// SID 2 either gets its own voices or becomes the mirror of SID 1 again
	for ( int v = 0; v < ( sixChan ? NUM_VOICES : SID_VOICES ); v++ )
	{
		voices[ v ].note = NO_NOTE;
		voices[ v ].lastFreq = -1;
		if ( sixChan && v >= SID_VOICES )
		{
			voices[ v ].ctrl = voices[ v - SID_VOICES ].ctrl;
			voices[ v ].ad = voices[ v - SID_VOICES ].ad;
			voices[ v ].sr = voices[ v - SID_VOICES ].sr;
			voices[ v ].pw = voices[ v - SID_VOICES ].pw;
			voices[ v ].channel = POLY_CHANNEL;
			voices[ v ].pitch = 0;
			filterRoute = ( filterRoute & 7 ) | ( ( filterRoute & 7 ) << 3 );
		}
		writeVoicePatch( v );
	}
	writeFilterRoute();
}

// ---- vibrato, glide, filter/pulse width modulation: once per video frame

static void setFx( uint8_t type )
{
	fxType = type > 7 ? 0 : type;
	fxValue = ( fxType == 1 || fxType == 6 ) ? 150 : 0;
	fxDir = 0;
}

// triangle between 150 and 245, one step per 8 video frames
static void fxTriangle( void )
{
	if ( frame & 7 )
		return;

	if ( fxDir ) fxValue --; else fxValue ++;
	if ( fxValue >= 245 ) fxDir = 1;
	if ( fxValue <= 150 ) fxDir = 0;
}

static int anyGate( void )
{
	for ( int v = 0; v < NUM_VOICES; v++ )
		if ( voices[ v ].gate )
			return 1;
	return 0;
}

/*
	FX types (modulation of the filter cutoff, or of the pulse width of all voices):
	1 filter triangle sweep   2 filter opens slowly after a note      3 fast filter sweep from high to low after a note
	4 fast filter chopper     5 medium filter chopper                 6 pulse width triangle sweep
	7 pulse width decays after a note
*/
static void fxFrame( void )
{
	uint8_t trigger = fxRetrigger;
	int16_t pw = -1;

	fxRetrigger = 0;
	cutoffOffset = 0;

	switch ( fxType )
	{
	case 1:
		fxTriangle();
		cutoffOffset = fxValue - 127;
		break;
	case 2:
		if ( !anyGate() )
			fxValue = 0;
		else
		if ( !( frame & 1 ) && fxValue < 255 )
			fxValue ++;
		cutoffOffset = fxValue - 127;
		break;
	case 3:
		if ( trigger ) fxValue = 180; else
		if ( fxValue >= 8 ) fxValue -= 5;
		cutoffOffset = fxValue - 127;
		break;
	case 4:
		cutoffOffset = ( frame & 8 ) ? 230 - 127 : -127;
		break;
	case 5:
		cutoffOffset = ( frame & 2 ) ? 150 - 127 : 50 - 127;
		break;
	case 6:
		fxTriangle();
		pw = fxValue;
		break;
	case 7:
		if ( trigger ) fxValue = 180; else
		if ( fxValue >= 32 ) fxValue -= 5;
		pw = fxValue;
		break;
	}

	writeCutoff();

	if ( pw != pwOverride )
	{
		pwOverride = pw;
		for ( int v = 0; v < activeVoices(); v++ )
			writePW( v, voicePW( v ) );
	}
}

static const int8_t  lfoTri[ 16 ] = { 0, 1, 2, 3, 4, 3, 2, 1, 0, -1, -2, -3, -4, -3, -2, -1 };
static const uint8_t lfoPeriod[ 4 ] = { 64, 16, 4, 2 };			// video frames per step
static const uint8_t lfoPeakQ8[ 4 ] = { 0, 20, 51, 128 };		// peak deviation in semitones * 256
static const uint8_t portRate[ 4 ] = { 0, 8, 16, 32 };			// glide: 1/1024 of the frequency per video frame

static void frameTask( void )
{
	frame ++;

	lfoSemis = lfoDepth ? lfoTri[ ( frame / lfoPeriod[ lfoRate ] ) & 15 ] * lfoPeakQ8[ lfoDepth ] / 4 : 0;

	fxFrame();

	if ( mode == MODE_ARP && heldCount && instArpFrames && !( frame % instArpFrames ) )
	{
		instArpPos ++;
		instApply();
	}

	for ( int v = 0; v < activeVoices(); v++ )
	{
		Voice *p = &voices[ v ];

		if ( portSpeed && p->gate && p->note != NO_NOTE )
		{
			int32_t target = targetFreq( p->note ), pitch = p->pitch;
			int32_t step = ( pitch * portRate[ portSpeed ] ) >> 10;

			if ( step < 1 ) step = 1;
			if ( pitch < target ) pitch = pitch + step > target ? target : pitch + step; else
			if ( pitch > target ) pitch = pitch - step < target ? target : pitch - step;
			p->pitch = pitch;
		}
		writeFreq( v );
	}
}

// ---- control change, program change

static void setWaveBit( Voice *p, uint8_t bit, uint8_t on )
{
	if ( on ) p->ctrl |= bit; else p->ctrl &= ~bit;
}

static void controlChange( uint8_t ch, uint8_t cc, uint8_t val )
{
	int cv = channelVoice( ch );
	uint8_t mask = channelMask( ch );
	uint8_t on = val >= 64;

	switch ( cc )
	{
	case 7:
		volume = val >> 3;
		writeModeVolume();
		return;
	case 71:
		filterRes = val >> 3;
		writeFilterRoute();
		return;
	case 74:
		cutoffBase = val << 1;	// the 7-bit value becomes the upper bits of the cutoff
		writeCutoff();
		return;
	case 81:
		filterMode = ( val >> 4 ) & 7;
		writeModeVolume();
		return;
	case 89:
		// the instrument has no per-voice list of held notes to arpeggiate (see sound mode ARP)
		if ( cv >= 0 )
			arpCC[ cv ] = on;
		return;
	case 90:
		arpFrames = instArpFrames = 1 + ( val >> 4 );
		return;
	case 91:
		arpPattern = val >> 5;
		instArpDown = arpPattern == ARP_DOWN;
		return;
	case 92:
		arpOctaves = val >> 5;
		return;
	case 93:
		lfoDepth = val >> 5;
		return;
	case 94:
		lfoRate = val >> 5;
		return;
	case 95:
		portSpeed = val >> 5;
		return;
	case 96:
		setFx( val >> 4 );
		return;
	case 97:
		setMode( val >> 4 );
		return;
	case 120:
	case 123:
		allNotesOff();
		return;
	}

	for ( int v = 0; v < NUM_VOICES; v++ )
	{
		if ( !( mask & ( 1 << v ) ) )
			continue;

		Voice *p = &voices[ v ];

		switch ( cc )
		{
		case 70:
			p->ctrl = ( p->ctrl & ~CTRL_WAVES ) | ( 0x10 << ( val >> 5 ) );
			writeCtrl( v );
			break;
		case 85: case 86: case 87: case 88:
			setWaveBit( p, 0x10 << ( cc - 85 ), on );
			writeCtrl( v );
			break;
		case 77:
			setWaveBit( p, CTRL_RING, on );
			writeCtrl( v );
			break;
		case 78:
			setWaveBit( p, CTRL_SYNC, on );
			writeCtrl( v );
			break;
		case 76:
			p->pw = (uint16_t)val << 5;
			writePW( v, voicePW( v ) );
			break;
		case 73:
			p->ad = ( p->ad & 0x0f ) | ( ( val >> 3 ) << 4 );
			writeVoiceReg( v, R_AD, p->ad );
			break;
		case 75:
			p->ad = ( p->ad & 0xf0 ) | ( val >> 3 );
			writeVoiceReg( v, R_AD, p->ad );
			break;
		case 79:
			p->sr = ( p->sr & 0x0f ) | ( ( val >> 3 ) << 4 );
			writeVoiceReg( v, R_SR, p->sr );
			break;
		case 72:
			p->sr = ( p->sr & 0xf0 ) | ( val >> 3 );
			writeVoiceReg( v, R_SR, p->sr );
			break;
		case 80:
			if ( on ) filterRoute |= 1 << v; else filterRoute &= ~( 1 << v );
			if ( !sixChan )
				filterRoute = ( filterRoute & 7 ) | ( ( filterRoute & 7 ) << 3 );
			writeFilterRoute();
			break;
		}
	}
}

static void programChange( uint8_t ch, uint8_t program )
{
	if ( !channelMask( ch ) || program >= NUM_PRESETS )
		return;

	const MidiPreset *pr = &midiPresets[ program ];

	if ( ch == POLY_CHANNEL )
	{
		// instrument-wide settings
		setMode( pr->mode );
		portSpeed = pr->portSpeed > 3 ? 3 : pr->portSpeed;
		stack = pr->stack;
		instArpFrames = pr->arpFrames ? pr->arpFrames : 4;
		instArpDown = pr->arpDown;
		transpose = pr->transpose;
		lfoRate = pr->lfoRate & 3;
		lfoDepth = pr->lfoDepth & 3;
		setFx( pr->fx );
		filterRes = pr->resonance & 15;
		filterMode = pr->filterMode & 7;
		cutoffBase = pr->cutoff;
		volume = pr->volume & 15;
	}

	uint8_t mask = channelMask( ch );

	for ( int v = 0; v < NUM_VOICES; v++ )
	{
		if ( !( mask & ( 1 << v ) ) )
			continue;

		voices[ v ].ctrl = pr->wave[ v % SID_VOICES ] & ~CTRL_GATE;
		voices[ v ].pw = pr->pw & 0xfff;
		voices[ v ].ad = pr->ad;
		voices[ v ].sr = pr->sr[ v % SID_VOICES ];
		if ( ( pr->filterRoute >> ( v % SID_VOICES ) ) & 1 ) filterRoute |= 1 << v; else filterRoute &= ~( 1 << v );
		writeVoicePatch( v );
	}
	if ( !sixChan )
		filterRoute = ( filterRoute & 7 ) | ( ( filterRoute & 7 ) << 3 );

	writeFilterRoute();
	if ( ch == POLY_CHANNEL )
	{
		writeCutoff();
		writeModeVolume();
	}
}

static void handleMessage( uint8_t status, uint8_t d1, uint8_t d2 )
{
	uint8_t ch = status & 15;

	if ( asidActive )	// a SID player owns the registers
		return;

	switch ( status & 0xf0 )
	{
	case 0x90:
		if ( d2 == 0 )
			goto noteOff;
		if ( ch == POLY_CHANNEL ) instNoteOn( d1 ); else
		if ( channelVoice( ch ) >= 0 ) monoNoteOn( channelVoice( ch ), ch, d1 );
		break;
	case 0x80:
	noteOff:
		if ( ch == POLY_CHANNEL ) instNoteOff( d1 ); else
		if ( channelVoice( ch ) >= 0 ) monoNoteOff( channelVoice( ch ), d1 );
		break;
	case 0xb0:
		controlChange( ch, d1, d2 );
		break;
	case 0xc0:
		programChange( ch, d1 );
		break;
	case 0xe0:
		if ( ch == POLY_CHANNEL || channelVoice( ch ) >= 0 )
		{
			pitchBend[ ch ] = ( ( (int16_t)d2 << 7 ) | d1 ) - 8192;
			for ( int v = 0; v < NUM_VOICES; v++ )
				if ( voices[ v ].channel == ch )
					writeFreq( v );
		}
		break;
	}
}

#define SYSEX_MAX	96
#define SYSEX_ID	0x7d	// non-commercial / educational use

// ---- ASID (SysEx F0 2D ... F7), the register streaming protocol used by SID players (SIDPlay/ASID, SID Factory II, DeepSID...)

#define ASID_ID			0x2d
#define ASID_START		0x4c
#define ASID_STOP		0x4d
#define ASID_SID1		0x4e
#define ASID_SID2		0x50
#define ASID_NUM_REGS	28
#define ASID_TIMEOUT_US	1000000

// ASID register number (bit position in the mask bytes) -> SID register, the last three are secondary writes of the control registers
static const uint8_t asidRegs[ ASID_NUM_REGS ] =
{
	0x00, 0x01, 0x02, 0x03, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0c, 0x0d, 0x0e, 0x0f,
	0x10, 0x11, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x04, 0x0b, 0x12, 0x04, 0x0b, 0x12
};

static uint32_t asidLastUs;

static void asidEnter( void )
{
	if ( asidActive )
		return;

	// silence the MIDI voices, the player takes over the SID registers
	midiResetSID();
	asidActive = 1;
}

static void asidLeave( void )
{
	if ( !asidActive )
		return;

	asidActive = 0;
	midiResetSID();
}

// d: payload after F0, d[0] = 0x2d, d[1] = command
// register update: 4 mask bytes, 4 MSB bytes (bit n belongs to ASID register n), then one data byte per set mask bit
static void handleASID( const uint8_t *d, uint32_t len )
{
	if ( len < 2 )
		return;

	uint8_t sid = 0;

	switch ( d[ 1 ] )
	{
	case ASID_START:
		asidEnter();
		asidLastUs = nowUs;
		return;
	case ASID_STOP:
		asidLeave();
		return;
	case ASID_SID1:
		break;
	case ASID_SID2:
		sid = 0x20;
		break;
	default:	// display text, environment, SID type, write order, SID 3/4, FM: not supported
		return;
	}

	if ( len < 10 )
		return;

	const uint8_t *mask = &d[ 2 ], *msb = &d[ 6 ], *data = &d[ 10 ];
	uint32_t       count = 0;

	for ( int i = 0; i < 4; i++ )
		for ( int b = 0; b < 7; b++ )
			count += ( mask[ i ] >> b ) & 1;

	if ( len < 10 + count )
		return;

	asidEnter();
	asidLastUs = nowUs;

	for ( int i = 0; i < ASID_NUM_REGS; i++ )
	{
		int m = i / 7, b = i % 7;
		if ( !( mask[ m ] & ( 1 << b ) ) )
			continue;

		uint8_t value = ( *data++ & 0x7f ) | ( ( msb[ m ] >> b ) & 1 ? 0x80 : 0 );
		midiSIDWrite( asidRegs[ i ] | sid, value );
	}
}

static void handleSysEx( const uint8_t *d, uint32_t len )
{
	if ( len >= 1 && d[ 0 ] == ASID_ID )
	{
		handleASID( d, len );
		return;
	}

	if ( len < 1 || d[ 0 ] != SYSEX_ID )
		return;

	for ( uint32_t i = 1; i + 3 <= len; i += 3 )
		if ( d[ i ] < 64 )
			midiSIDWrite( d[ i ], ( ( d[ i + 1 ] & 15 ) << 4 ) | ( d[ i + 2 ] & 15 ) );
}

static void parseByte( uint8_t b )
{
	static uint8_t  status = 0, data[ 2 ], dataCnt = 0, need = 0;
	static uint8_t  sysex[ SYSEX_MAX ];
	static uint32_t sysexLen = 0;
	static uint8_t  inSysEx = 0, sysexOverflow = 0;

	if ( b >= 0xf8 )	// real-time messages can occur anywhere and are ignored
		return;

	if ( b & 0x80 )
	{
		if ( inSysEx && b == 0xf7 && !sysexOverflow )
			handleSysEx( sysex, sysexLen );

		inSysEx = 0;
		dataCnt = 0;

		if ( b == 0xf0 )
		{
			inSysEx = 1;
			sysexLen = 0;
			sysexOverflow = 0;
			status = 0;
		} else
		if ( b >= 0xf1 )
			status = 0;
		else
		{
			status = b;
			need = ( ( b & 0xf0 ) == 0xc0 || ( b & 0xf0 ) == 0xd0 ) ? 1 : 2;
		}
		return;
	}

	if ( inSysEx )
	{
		if ( sysexLen < SYSEX_MAX )
			sysex[ sysexLen ++ ] = b; else
			sysexOverflow = 1;
		return;
	}

	if ( !status )
		return;

	data[ dataCnt ++ ] = b;
	if ( dataCnt == need )
	{
		handleMessage( status, data[ 0 ], need == 2 ? data[ 1 ] : 0 );
		dataCnt = 0;
	}
}

static uint8_t  midiReady = 0;
static uint32_t nextFrameUs;

void midiInit( void )
{
	tusb_init();
	buildNoteTable();
}

// To be called once the SID emulation is running: it discards everything queued before (resetEverything()
// in initReSID()), so the initial register writes would get lost, and MIDI input is ignored until then.
void midiStart( void )
{
	arpFrames = 1;
	arpPattern = ARP_UP;
	arpOctaves = 0;
	memset( arpCC, 0, sizeof( arpCC ) );
	memset( arpChannel, 0, sizeof( arpChannel ) );
	memset( arpActive, 0, sizeof( arpActive ) );
	midiResetSID();
	nextFrameUs = nowUs + frameUs;
	midiReady = 1;
}

void midiTask( uint32_t timeUs )
{
	nowUs = timeUs;
	tud_task();

	// the SID emulation core may have updated the clock (PAL/NTSC) after start-up
	if ( noteFreqClock != C64_CLOCK )
		buildNoteTable();

	while ( tud_midi_available() )
	{
		uint8_t buf[ 32 ];
		uint32_t n = tud_midi_stream_read( buf, sizeof( buf ) );
		for ( uint32_t i = 0; midiReady && i < n; i++ )
			parseByte( buf[ i ] );
	}

	if ( !midiReady )
		return;

	if ( asidActive )
	{
		// player gone without a stop message
		if ( (int32_t)( nowUs - asidLastUs ) > ASID_TIMEOUT_US )
		{
			asidLeave();
			nextFrameUs = nowUs + frameUs;
		}
		return;
	}

	arpTask();

	if ( (int32_t)( nowUs - nextFrameUs ) > (int32_t)( 4 * frameUs ) )
		nextFrameUs = nowUs;	// fell behind (e.g. USB handling): do not replay the missed frames

	while ( (int32_t)( nowUs - nextFrameUs ) >= 0 )
	{
		nextFrameUs += frameUs;
		frameTask();
	}
}
