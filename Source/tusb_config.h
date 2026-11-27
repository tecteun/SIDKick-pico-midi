/*
  tusb_config.h

  TinyUSB configuration for the USB-MIDI variant (SKPICO_MIDI): a single USB-MIDI device interface.
*/
#ifndef _TUSB_CONFIG_H_
#define _TUSB_CONFIG_H_

#ifdef __cplusplus
extern "C" {
#endif

#ifndef CFG_TUSB_MCU
#error CFG_TUSB_MCU must be defined
#endif

#define CFG_TUSB_OS                 OPT_OS_NONE
#define CFG_TUSB_DEBUG              0
#define CFG_TUSB_RHPORT0_MODE       ( OPT_MODE_DEVICE | OPT_MODE_FULL_SPEED )

#define CFG_TUD_ENDPOINT0_SIZE      64

#define CFG_TUD_CDC                 0
#define CFG_TUD_MSC                 0
#define CFG_TUD_HID                 0
#define CFG_TUD_MIDI                1
#define CFG_TUD_VENDOR              0

#define CFG_TUD_MIDI_RX_BUFSIZE     256
#define CFG_TUD_MIDI_TX_BUFSIZE     64

#ifdef __cplusplus
}
#endif

#endif
