cmake_minimum_required(VERSION 3.13)

set(PICO_SDK_FETCH_FROM_GIT on)

include(pico_sdk_import.cmake)
include(pico_extras_import.cmake)

project(SKpico C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

project(SKpico)

set(PICO_COPY_TO_RAM 1)

pico_sdk_init()

# USB-MIDI variant: SID registers are controlled via USB-MIDI instead of the C64 bus (needs TinyUSB, i.e. the pico-sdk submodules)
option(SKPICO_MIDI "Build the USB-MIDI variant" OFF)
if(SKPICO_MIDI AND NOT TARGET tinyusb_device)
    message(FATAL_ERROR "SKPICO_MIDI requires TinyUSB: run 'git submodule update --init' in the pico-sdk (lib/tinyusb)")
endif()

# number of 64k flash slots for PRGs which can be stored/launched via the config tool (0-16); each takes flash space
if(SKPICO_MIDI)
    # the C64-side PRG launcher cannot be used in the MIDI variant
    set(SKPICO_PRG_SLOTS 0)
else()
    set(SKPICO_PRG_SLOTS 4 CACHE STRING "Number of 64k PRG slots in flash (0-16)")
endif()
add_compile_definitions(SKPICO_PRG_SLOTS=${SKPICO_PRG_SLOTS})

add_compile_definitions(PICO_NO_FPGA_CHECK=1)
add_compile_definitions(PICO_BARE_METAL=1)
add_compile_definitions(PICO_CXX_ENABLE_EXCEPTIONS=0)
add_compile_definitions(PICO_STDIO_UART=0)

# audio output of the build: DAC (I2S), PWM or both; board variants (SKPICO_2350, SKPICO_2350CR, U64BOARD) can be passed with -D
set(SKPICO_OUTPUT "DAC" CACHE STRING "Audio output: DAC, PWM or DAC_PWM")
if(SKPICO_OUTPUT MATCHES "DAC")
    add_compile_definitions(USE_DAC)
    # I2S DAC pins: BCK, LRCK (= BCK + 1) and DIN; the standard board uses GP26/27/28, the MIDI variant defaults to GP16/17/18
    if(SKPICO_MIDI)
        set(SKPICO_I2S_BCK_PIN_DEFAULT 16)
        set(SKPICO_I2S_DIN_PIN_DEFAULT 18)
    else()
        set(SKPICO_I2S_BCK_PIN_DEFAULT 26)
        set(SKPICO_I2S_DIN_PIN_DEFAULT 28)
    endif()
    set(SKPICO_I2S_BCK_PIN ${SKPICO_I2S_BCK_PIN_DEFAULT} CACHE STRING "GPIO of the DAC's BCK (LRCK is the next GPIO)")
    set(SKPICO_I2S_DIN_PIN ${SKPICO_I2S_DIN_PIN_DEFAULT} CACHE STRING "GPIO of the DAC's DIN")
    add_compile_definitions(AUDIO_I2S_CLOCK_PIN_BASE=${SKPICO_I2S_BCK_PIN} AUDIO_I2S_DATA_PIN=${SKPICO_I2S_DIN_PIN})
    if(SKPICO_MIDI)
        # PCM5102 control pins which are driven by the MIDI variant (-1: not connected, do not drive)
        set(SKPICO_DAC_FMT_PIN  10 CACHE STRING "GPIO of the DAC's FMT (low: I2S)")
        set(SKPICO_DAC_XSMT_PIN 11 CACHE STRING "GPIO of the DAC's XSMT (high: unmuted)")
        set(SKPICO_DAC_DEMP_PIN 12 CACHE STRING "GPIO of the DAC's DEMP (low: de-emphasis off)")
        set(SKPICO_DAC_FLT_PIN  13 CACHE STRING "GPIO of the DAC's FLT (low: normal latency filter)")
        add_compile_definitions(SKPICO_DAC_FMT_PIN=${SKPICO_DAC_FMT_PIN} SKPICO_DAC_XSMT_PIN=${SKPICO_DAC_XSMT_PIN}
                                SKPICO_DAC_DEMP_PIN=${SKPICO_DAC_DEMP_PIN} SKPICO_DAC_FLT_PIN=${SKPICO_DAC_FLT_PIN})
    endif()
endif()
if(SKPICO_OUTPUT MATCHES "PWM")
    if(SKPICO_MIDI AND SKPICO_DAC_FLT_PIN EQUAL 13)
        message(WARNING "PWM output uses GP13, which is also the default DAC FLT pin: set -DSKPICO_DAC_FLT_PIN=-1 or change the pins")
    endif()
    add_compile_definitions(OUTPUT_VIA_PWM)
endif()

add_executable(SKpico
    SKpico.c
    exodecr.c
    fmopl.c
    prgslots.cc
    reSID16/envelope.cc
    reSID16/extfilt.cc
    reSID16/pot.cc
    reSID16/filter.cc
    reSID16/sid.cc
    reSID16/voice.cc
    reSID16/wave.cc
    reSIDWrapper.cc
)

if(SKPICO_MIDI)
    # TinyUSB and its interrupt handler need more stack than the bus handler
    target_compile_definitions(SKpico PUBLIC  PICO PICO_STACK_SIZE=0x800)
    target_compile_definitions(SKpico PRIVATE SKPICO_MIDI=1)
    target_sources(SKpico PRIVATE midi.c usb_descriptors.c)
    # optional preset table (C header, see midi.c); it is not part of this repository
    set(SKPICO_MIDI_PRESET_FILE "" CACHE FILEPATH "Header defining the MIDI preset table (Program Change)")
    if(SKPICO_MIDI_PRESET_FILE)
        get_filename_component(SKPICO_MIDI_PRESET_FILE "${SKPICO_MIDI_PRESET_FILE}" ABSOLUTE)
        target_compile_definitions(SKpico PRIVATE SKPICO_MIDI_PRESET_FILE=\"${SKPICO_MIDI_PRESET_FILE}\")
        set_property(SOURCE midi.c APPEND PROPERTY OBJECT_DEPENDS ${SKPICO_MIDI_PRESET_FILE})
    endif()
    target_include_directories(SKpico PRIVATE ${CMAKE_CURRENT_LIST_DIR})
    target_link_libraries(SKpico tinyusb_device)
else()
    target_compile_definitions(SKpico PUBLIC  PICO PICO_STACK_SIZE=0x100)
endif()
target_compile_definitions(SKpico PRIVATE PICO_MALLOC_PANIC=0)
target_compile_definitions(SKpico PRIVATE PICO_USE_MALLOC_MUTEX=0)
target_compile_definitions(SKpico PRIVATE PICO_DEBUG_MALLOC=0)
target_compile_options(SKpico PRIVATE -save-temps -fverbose-asm)

set_target_properties(SKpico PROPERTIES PICO_TARGET_LINKER_SCRIPT ${CMAKE_CURRENT_LIST_DIR}/memmap_copy_to_ram_skpico.ld)

target_link_libraries(SKpico pico_stdlib pico_multicore hardware_dma hardware_interp hardware_pwm pico_audio_i2s hardware_flash
    hardware_adc hardware_clocks hardware_pio hardware_resets hardware_vreg hardware_watchdog)

pico_set_program_name(SKpico "SKpico")
pico_set_program_version(SKpico "0.1")

# create map/bin/hex/uf2 file in addition to ELF.
pico_add_extra_outputs(SKpico)

