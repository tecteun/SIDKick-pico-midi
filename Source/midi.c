/*
  midi.c

  USB-MIDI front-end (SKPICO_MIDI): translates incoming MIDI messages to SID register writes.
  It replaces the bus handling of the standard firmware, the writes are fed into the same
  command ring buffer (see midiSIDWrite in SKpico.c) which is consumed by the SID emulation.

  MIDI implementation
  -------------------
  Channel 1-3  : monophonic, one SID voice each (last-note priority)
  Channel 4    : polyphonic over all three SID voices (oldest voice is stolen)
  Channel 5-7  : like channel 1-3 (same voices), but the held notes are played as a C64-style arpeggio
  Note on/off  : note number -> frequency, gate (velocity is ignored, SID voices have no level)
  Pitch bend   : +/- 2 semitones
  Control change (voice CCs apply to the voice of the channel, on channel 4 to all voices):
    89  arpeggio on (>= 64) / off: the held notes of the voice are cycled through, one step per video frame
        (like the famous C64 chord arpeggios: gate stays open, the envelope is not retriggered)
    70  waveform (0-31 triangle, 32-63 sawtooth, 64-95 pulse, 96-127 noise)
    85/86/87/88 triangle/sawtooth/pulse/noise on (>= 64) or off, allows combined waveforms
    76  pulse width            77  ring modulation (>= 64)     78  hard sync (>= 64)
    73  attack  75 decay  79 sustain  72 release
    80  route voice through filter (>= 64)
  Control change (global):
    74  filter cutoff          71  filter resonance
    81  filter mode (value >> 4: bit0 low-pass, bit1 band-pass, bit2 high-pass)
    90  arpeggio speed: 1 + value / 16 video frames per step (50/60 steps per second down to 1/8 of that)
    91  arpeggio pattern (value >> 5): up, down, up-down, as played
    92  arpeggio range (value >> 5): 0-3 additional octaves
    7   master volume
    120 all sound off          123 all notes off
  SysEx (raw register access): F0 7D { reg, value >> 4, value & 15 }... F7
    each group of three bytes writes one SID register (reg 0..31, value as two nibbles)
*/
#include <stdint.h>
#include <string.h>
#include "tusb.h"

extern uint32_t C64_CLOCK;
extern void midiSIDWrite( uint8_t reg, uint8_t value );

#define NUM_VOICES		3
#define POLY_CHANNEL	3
#define NOTE_STACK		8

#define REG_VOICE( v, r )	( (v) * 7 + (r) )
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
	uint8_t  channel;	// channel the voice currently plays for
	uint8_t  note;		// 0xff: none
	uint8_t  gate;
	uint8_t  ctrl;		// waveform, sync, ring
	uint8_t  ad, sr;
	uint16_t pw;
	uint32_t age;
} Voice;

static Voice    voices[ NUM_VOICES ];
static uint8_t  noteStack[ NUM_VOICES ][ NOTE_STACK ];
static uint8_t  noteStackSize[ NUM_VOICES ];
static int16_t  pitchBend[ 7 ];		// per MIDI channel
static uint8_t  filterRoute, filterRes, filterMode, volume;
static uint32_t ageCounter;

static uint16_t noteFreq[ 128 ];
static uint32_t noteFreqClock;

// arpeggio
#define ARP_UP			0
#define ARP_DOWN		1
#define ARP_UPDOWN		2
#define ARP_AS_PLAYED	3
#define ARP_MAX_NOTES	( NOTE_STACK * 4 )

static uint8_t  arpCC[ NUM_VOICES ];		// switched on by CC
static uint8_t  arpChannel[ NUM_VOICES ];	// last note came in on an arpeggio channel (5-7)
static uint8_t  arpActive[ NUM_VOICES ];	// arpeggio state which has been applied to the voice
static uint8_t  arpFrames, arpPattern, arpOctaves;
static uint32_t arpPos[ NUM_VOICES ];
static uint32_t arpNextUs[ NUM_VOICES ];
static uint32_t arpFrameUs;
static uint32_t nowUs;

// frequencies of C0..B0 in mHz
static const uint16_t baseFreq_mHz[ 12 ] = { 16352, 17324, 18354, 19445, 20602, 21827, 23125, 24500, 25957, 27500, 29135, 30868 };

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
	arpFrameUs = (uint32_t)( ( clk < 1000000 ? 19656ULL : 17095ULL ) * 1000000ULL / clk );
}

static void writeFreq( int v )
{
	Voice *p = &voices[ v ];
	if ( p->note == 0xff )
		return;

	int32_t f0 = noteFreq[ p->note ];
	int32_t bend = pitchBend[ p->channel ];

	if ( bend )
	{
		int n1 = p->note + ( bend > 0 ? 2 : -2 );
		if ( n1 < 0 ) n1 = 0;
		if ( n1 > 127 ) n1 = 127;
		int32_t f1 = noteFreq[ n1 ];
		f0 += ( ( f1 - f0 ) * ( bend > 0 ? bend : -bend ) ) / 8192;
	}

	midiSIDWrite( REG_VOICE( v, R_FREQ_L ), f0 & 255 );
	midiSIDWrite( REG_VOICE( v, R_FREQ_H ), ( f0 >> 8 ) & 255 );
}

static void writeCtrl( int v )
{
	midiSIDWrite( REG_VOICE( v, R_CTRL ), voices[ v ].ctrl | ( voices[ v ].gate ? CTRL_GATE : 0 ) );
}

static void writeFilterRoute( void )
{
	midiSIDWrite( R_RES_FILT, ( filterRes << 4 ) | filterRoute );
}

static void writeVoicePatch( int v )
{
	midiSIDWrite( REG_VOICE( v, R_PW_L ), voices[ v ].pw & 255 );
	midiSIDWrite( REG_VOICE( v, R_PW_H ), voices[ v ].pw >> 8 );
	midiSIDWrite( REG_VOICE( v, R_AD ), voices[ v ].ad );
	midiSIDWrite( REG_VOICE( v, R_SR ), voices[ v ].sr );
	writeCtrl( v );
}

static void writeModeVolume( void )
{
	midiSIDWrite( R_MODE_VOL, ( filterMode << 4 ) | volume );
}

static void midiResetSID( void )
{
	for ( int v = 0; v < NUM_VOICES; v++ )
	{
		voices[ v ].channel = v;
		voices[ v ].note = 0xff;
		voices[ v ].gate = 0;
		voices[ v ].ctrl = 0x40;	// pulse
		voices[ v ].ad = 0x09;
		voices[ v ].sr = 0xf4;
		voices[ v ].pw = 0x800;
		voices[ v ].age = 0;
		noteStackSize[ v ] = 0;
		writeVoicePatch( v );
	}
	memset( pitchBend, 0, sizeof( pitchBend ) );
	memset( arpCC, 0, sizeof( arpCC ) );
	memset( arpChannel, 0, sizeof( arpChannel ) );
	memset( arpActive, 0, sizeof( arpActive ) );
	arpFrames = 1;
	arpPattern = ARP_UP;
	arpOctaves = 0;
	filterRoute = filterMode = 0;
	filterRes = 0;
	volume = 15;
	writeFilterRoute();
	midiSIDWrite( R_FC_L, 0 );
	midiSIDWrite( R_FC_H, 0x80 );
	writeModeVolume();
}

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
	writeFreq( v );
	writeCtrl( v );
}

static void voiceGateOff( int v )
{
	voices[ v ].gate = 0;
	writeCtrl( v );
}

// voice of a monophonic (channel 1-3) or arpeggio (channel 5-7) channel, -1 for other channels
static int channelVoice( uint8_t ch )
{
	if ( ch < NUM_VOICES ) return ch;
	if ( ch > POLY_CHANNEL && ch <= POLY_CHANNEL + NUM_VOICES ) return ch - POLY_CHANNEL - 1;
	return -1;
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
	{
		// fall back to the previously held note (legato, no retrigger)
		voices[ v ].note = noteStack[ v ][ noteStackSize[ v ] - 1 ];
		writeFreq( v );
	}
}

// one arpeggio step: the held notes (sorted unless played as entered) over the selected range of octaves
static void arpStep( int v )
{
	uint8_t list[ ARP_MAX_NOTES ];
	uint32_t count = 0;
	uint8_t held[ NOTE_STACK ];

	memcpy( held, noteStack[ v ], noteStackSize[ v ] );
	if ( arpPattern != ARP_AS_PLAYED )
		for ( int i = 1; i < noteStackSize[ v ]; i++ )
			for ( int j = i; j > 0 && held[ j - 1 ] > held[ j ]; j-- )
			{
				uint8_t t = held[ j ]; held[ j ] = held[ j - 1 ]; held[ j - 1 ] = t;
			}

	for ( int o = 0; o <= arpOctaves; o++ )
		for ( int i = 0; i < noteStackSize[ v ]; i++ )
			if ( held[ i ] + 12 * o <= 127 )
				list[ count ++ ] = held[ i ] + 12 * o;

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

	voices[ v ].note = list[ idx ];
	writeFreq( v );
}

static void arpTask( void )
{
	for ( int v = 0; v < NUM_VOICES; v++ )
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
			{
				voices[ v ].note = noteStack[ v ][ noteStackSize[ v ] - 1 ];
				writeFreq( v );
			}
		}

		if ( !enabled || !voices[ v ].gate || voices[ v ].channel == POLY_CHANNEL || !noteStackSize[ v ] )
			continue;

		if ( (int32_t)( nowUs - arpNextUs[ v ] ) >= 0 )
		{
			arpNextUs[ v ] = nowUs + arpFrames * arpFrameUs;
			arpStep( v );
		}
	}
}

static void polyNoteOn( uint8_t note )
{
	int pick = -1;

	// prefer a free voice, otherwise steal the oldest one
	for ( int v = 0; v < NUM_VOICES; v++ )
		if ( !voices[ v ].gate && ( pick < 0 || voices[ v ].age < voices[ pick ].age ) )
			pick = v;
	if ( pick < 0 )
	{
		pick = 0;
		for ( int v = 1; v < NUM_VOICES; v++ )
			if ( voices[ v ].age < voices[ pick ].age )
				pick = v;
	}
	voiceNoteOn( pick, POLY_CHANNEL, note );
}

static void polyNoteOff( uint8_t note )
{
	for ( int v = 0; v < NUM_VOICES; v++ )
		if ( voices[ v ].channel == POLY_CHANNEL && voices[ v ].note == note && voices[ v ].gate )
			voiceGateOff( v );
}

static void allNotesOff( void )
{
	for ( int v = 0; v < NUM_VOICES; v++ )
	{
		noteStackSize[ v ] = 0;
		if ( voices[ v ].gate )
			voiceGateOff( v );
	}
}

static void setWaveBit( Voice *p, uint8_t bit, uint8_t on )
{
	if ( on ) p->ctrl |= bit; else p->ctrl &= ~bit;
}

static void controlChange( uint8_t ch, uint8_t cc, uint8_t val )
{
	int cv = channelVoice( ch );
	uint8_t mask = ( ch == POLY_CHANNEL ) ? 7 : ( cv >= 0 ? ( 1 << cv ) : 0 );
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
		// the 7-bit value becomes the upper bits of the 11-bit cutoff
		midiSIDWrite( R_FC_L, 0 );
		midiSIDWrite( R_FC_H, val << 1 );
		return;
	case 81:
		filterMode = ( val >> 4 ) & 7;
		writeModeVolume();
		return;
	case 89:
		// the polyphonic channel has no held-note list to arpeggiate
		if ( cv >= 0 )
			arpCC[ cv ] = on;
		return;
	case 90:
		arpFrames = 1 + ( val >> 4 );
		return;
	case 91:
		arpPattern = val >> 5;
		return;
	case 92:
		arpOctaves = val >> 5;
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
			midiSIDWrite( REG_VOICE( v, R_PW_L ), p->pw & 255 );
			midiSIDWrite( REG_VOICE( v, R_PW_H ), p->pw >> 8 );
			break;
		case 73:
			p->ad = ( p->ad & 0x0f ) | ( ( val >> 3 ) << 4 );
			midiSIDWrite( REG_VOICE( v, R_AD ), p->ad );
			break;
		case 75:
			p->ad = ( p->ad & 0xf0 ) | ( val >> 3 );
			midiSIDWrite( REG_VOICE( v, R_AD ), p->ad );
			break;
		case 79:
			p->sr = ( p->sr & 0x0f ) | ( ( val >> 3 ) << 4 );
			midiSIDWrite( REG_VOICE( v, R_SR ), p->sr );
			break;
		case 72:
			p->sr = ( p->sr & 0xf0 ) | ( val >> 3 );
			midiSIDWrite( REG_VOICE( v, R_SR ), p->sr );
			break;
		case 80:
			if ( on ) filterRoute |= 1 << v; else filterRoute &= ~( 1 << v );
			writeFilterRoute();
			break;
		}
	}
}

static void handleMessage( uint8_t status, uint8_t d1, uint8_t d2 )
{
	uint8_t ch = status & 15;

	switch ( status & 0xf0 )
	{
	case 0x90:
		if ( d2 == 0 )
			goto noteOff;
		if ( ch == POLY_CHANNEL ) polyNoteOn( d1 ); else
		if ( channelVoice( ch ) >= 0 ) monoNoteOn( channelVoice( ch ), ch, d1 );
		break;
	case 0x80:
	noteOff:
		if ( ch == POLY_CHANNEL ) polyNoteOff( d1 ); else
		if ( channelVoice( ch ) >= 0 ) monoNoteOff( channelVoice( ch ), d1 );
		break;
	case 0xb0:
		controlChange( ch, d1, d2 );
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

static void handleSysEx( const uint8_t *d, uint32_t len )
{
	if ( len < 1 || d[ 0 ] != SYSEX_ID )
		return;

	for ( uint32_t i = 1; i + 3 <= len; i += 3 )
		if ( d[ i ] < 32 )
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

static uint8_t midiReady = 0;

void midiInit( void )
{
	tusb_init();
	buildNoteTable();
}

// To be called once the SID emulation is running: it discards everything queued before (resetEverything()
// in initReSID()), so the initial register writes would get lost, and MIDI input is ignored until then.
void midiStart( void )
{
	midiResetSID();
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

	if ( midiReady )
		arpTask();
}
