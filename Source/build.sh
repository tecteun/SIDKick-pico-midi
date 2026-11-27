#rm -R ./build/
rm build/CMakeCache.txt
cmake -S . -DSKPICO_MIDI_PRESET_FILE=presets.h -DPICO_EXTRAS_FETCH_FROM_GIT=1 -DSKPICO_MIDI=ON -DSKPICO_OUTPUT=DAC -DSKPICO_PRG_SLOTS=0 -B build
cmake --build build -j
