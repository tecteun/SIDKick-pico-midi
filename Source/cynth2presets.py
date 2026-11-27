#!/usr/bin/env python3
"""
cynth2presets.py - convert the patch tables of Cynthcart's cynthdata.asm into a preset header for the
USB-MIDI firmware (see "Presets" in midi.c, use with cmake -DSKPICO_MIDI_PRESET_FILE=<header>).

Cynthcart is (c) Paul Slocum, all rights reserved, provided for personal use only
(https://github.com/PaulSlocum/cynthcart). This script contains none of its data: it converts your own copy
of the file. Do not commit or redistribute the generated header.

Usage: cynth2presets.py path/to/cynthdata.asm output_header.h [--count N] [--octaves]

  --octaves  also apply the octave of each patch as transposition (Cynthcart shifts its keyboard by it, the
             default is to leave the octave to the MIDI player)
"""
import argparse
import re
import sys

TABLES = [
    'patchWave1', 'patchWave2', 'patchWave3', 'patchAD', 'patchSR1', 'patchSR2', 'patchSR3',
    'patchPWL', 'patchPWH', 'newPatchFiltCut', 'patchFilt', 'patchVolMode', 'patchVol',
    'patchSoundMode', 'patchFX', 'patchLFO', 'patchOctave',
]
DEFAULT_COUNT = 30   # MAX_PATCH_NUMBER + 1 in cynthdata.asm

# firmware sound modes (see midi.c)
POLY, MONO, FIFTHS, ARP, SIX = 0, 1, 2, 3, 4
STACK_UP, STACK_DOWN = 1, 2

# Cynthcart sound mode -> (mode, portamento speed, stack, arpeggio frames per step, arpeggio down)
# - the stack of MONO2 is plain unison, MONOPORT2 only has the lower octave voice (as in Cynthcart)
# - arpeggio speeds and directions: ARP1/2/3 up every 4/8/16 frames, ARP4/5 down every 8/4 frames
SOUND_MODES = {
    'MODE_NORMAL':    (POLY,   0, 0, 0, 0),
    'MODE_6CHAN':     (SIX,    0, 0, 0, 0),
    'MODE_PORT1':     (POLY,   1, 0, 0, 0),
    'MODE_PORT2':     (POLY,   2, 0, 0, 0),
    'MODE_PORT3':     (POLY,   3, 0, 0, 0),
    'MODE_MONO1':     (MONO,   0, STACK_UP | STACK_DOWN, 0, 0),
    'MODE_MONO2':     (MONO,   0, 0, 0, 0),
    'MODE_MONOPORT1': (MONO,   2, STACK_UP | STACK_DOWN, 0, 0),
    'MODE_MONOPORT2': (MONO,   2, STACK_DOWN, 0, 0),
    'MODE_ARP1':      (ARP,    0, STACK_UP | STACK_DOWN, 4, 0),
    'MODE_ARP2':      (ARP,    0, STACK_UP | STACK_DOWN, 8, 0),
    'MODE_ARP3':      (ARP,    0, STACK_UP | STACK_DOWN, 16, 0),
    'MODE_ARP4':      (ARP,    0, STACK_UP | STACK_DOWN, 8, 1),
    'MODE_ARP5':      (ARP,    0, STACK_UP | STACK_DOWN, 4, 1),
    'MODE_5THS':      (FIFTHS, 0, 0, 0, 0),
    'MODE_5PORT':     (FIFTHS, 2, 0, 0, 0),
}


def parse_value(tok):
    tok = tok.strip()
    if tok.startswith('$'):
        return int(tok[1:], 16)
    if tok.startswith('%'):
        return int(tok[1:], 2)
    if re.fullmatch(r'-?\d+', tok):
        return int(tok)
    return tok      # symbol, e.g. MODE_ARP1


def split_bytes(rest):
    """values of a 'byte ...' line (strings are skipped, comments removed)"""
    rest = re.sub(r'"[^"]*"', '', rest)
    rest = rest.split(';')[0]
    return [parse_value(t) for t in rest.split(',') if t.strip()]


def read_tables(path):
    tables, names, current = {}, [], None
    with open(path, encoding='latin-1') as f:
        for line in f:
            m = re.match(r'^([A-Za-z_]\w*):?\s*(;.*)?$', line)
            if m:
                current = m.group(1)
                tables[current] = []
                continue
            m = re.match(r'^\s*byte\s+(.*)$', line, re.IGNORECASE)
            if not m or current is None:
                continue
            if current in ('patchName', 'patchName2'):
                s = re.search(r'"([^"]*)"', m.group(1))
                if s:
                    names.append(s.group(1).strip())
            else:
                tables[current].extend(split_bytes(m.group(1)))
    return tables, names


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('asm', help='cynthdata.asm')
    ap.add_argument('header', help='output header')
    ap.add_argument('--count', type=int, default=DEFAULT_COUNT, help='number of presets to convert (default %(default)s)')
    ap.add_argument('--octaves', action='store_true', help='apply the octave of each patch as transposition')
    args = ap.parse_args()

    tables, names = read_tables(args.asm)
    n = args.count

    cols = {}
    for label in TABLES:
        if label not in tables or len(tables[label]) < n:
            sys.exit('%s: table %s not found or has less than %d entries' % (args.asm, label, n))
        cols[label] = tables[label][:n]

    out = []
    for i in range(n):
        g = {label: cols[label][i] for label in TABLES}
        sound_mode = g.pop('patchSoundMode')
        if sound_mode not in SOUND_MODES:
            sys.exit('preset %d: unknown sound mode %r' % (i, sound_mode))
        for label, v in g.items():
            if not isinstance(v, int):
                sys.exit('preset %d: unexpected symbol %r in %s' % (i, v, label))

        mode, port, stack, arp_frames, arp_down = SOUND_MODES[sound_mode]
        pw = ((g['patchPWH'] << 8) | g['patchPWL']) & 0xfff
        resfilt = g['patchFilt']
        lfo = g['patchLFO']
        transpose = g['patchOctave'] * 12 if args.octaves else 0
        name = names[i] if i < len(names) else ''

        fields = [
            '{ 0x%02x, 0x%02x, 0x%02x }' % (g['patchWave1'], g['patchWave2'], g['patchWave3']),
            '0x%03x' % pw,
            '0x%02x' % g['patchAD'],
            '{ 0x%02x, 0x%02x, 0x%02x }' % (g['patchSR1'], g['patchSR2'], g['patchSR3']),
            '%d' % (resfilt & 7),                      # $17: filter routing of the voices
            '0x%02x' % g['newPatchFiltCut'],
            '%d' % (resfilt >> 4),                     # $17: resonance
            '%d' % ((g['patchVolMode'] >> 4) & 7),     # $18: LP/BP/HP
            '%d' % (g['patchVol'] & 15),
            '%d' % mode, '%d' % port, '%d' % stack, '%d' % arp_frames, '%d' % arp_down,
            '%d' % g['patchFX'],
            '%d' % (lfo & 15),                         # LFO rate
            '%d' % ((lfo >> 4) & 15),                  # LFO depth
            '%d' % transpose,
        ]
        out.append('\t{ %s },\t// %d %s' % (', '.join(fields), i, name))

    with open(args.header, 'w') as f:
        f.write('// Generated by cynth2presets.py from Cynthcart (c) Paul Slocum, personal use only: do not commit or redistribute.\n')
        f.write('// struct MidiPreset, see midi.c\n')
        f.write('static const MidiPreset midiPresets[] = {\n')
        f.write('\n'.join(out) + '\n};\n')
    print('wrote %d presets to %s' % (n, args.header))


if __name__ == '__main__':
    main()
