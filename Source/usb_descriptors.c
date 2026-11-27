/*
  usb_descriptors.c

  USB descriptors of the USB-MIDI variant (SKPICO_MIDI): one USB-MIDI device (1 IN + 1 OUT jack).
  Note: VID/PID are the TinyUSB test IDs, replace them if you distribute hardware/firmware.
*/
#include "tusb.h"
#include <string.h>

#define USB_VID   0xCafe
#define USB_PID   0x4D49

static const tusb_desc_device_t desc_device = {
	.bLength            = sizeof( tusb_desc_device_t ),
	.bDescriptorType    = TUSB_DESC_DEVICE,
	.bcdUSB             = 0x0200,
	.bDeviceClass       = 0x00,
	.bDeviceSubClass    = 0x00,
	.bDeviceProtocol    = 0x00,
	.bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,
	.idVendor           = USB_VID,
	.idProduct          = USB_PID,
	.bcdDevice          = 0x0100,
	.iManufacturer      = 0x01,
	.iProduct           = 0x02,
	.iSerialNumber      = 0x03,
	.bNumConfigurations = 0x01
};

const uint8_t *tud_descriptor_device_cb( void )
{
	return (const uint8_t *)&desc_device;
}

enum { ITF_NUM_MIDI = 0, ITF_NUM_MIDI_STREAMING, ITF_NUM_TOTAL };

#define CONFIG_TOTAL_LEN ( TUD_CONFIG_DESC_LEN + TUD_MIDI_DESC_LEN )
#define EPNUM_MIDI_OUT   0x01
#define EPNUM_MIDI_IN    0x81

static const uint8_t desc_configuration[] = {
	TUD_CONFIG_DESCRIPTOR( 1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN, 0x00, 100 ),
	TUD_MIDI_DESCRIPTOR( ITF_NUM_MIDI, 0, EPNUM_MIDI_OUT, EPNUM_MIDI_IN, 64 )
};

const uint8_t *tud_descriptor_configuration_cb( uint8_t index )
{
	(void)index;
	return desc_configuration;
}

static const char *string_desc[] = {
	(const char[]){ 0x09, 0x04 },	// 0: English (US)
	"SIDKick pico",					// 1: manufacturer
	"SIDKick pico MIDI",			// 2: product
	"000001",						// 3: serial
};

static uint16_t desc_str[ 32 ];

const uint16_t *tud_descriptor_string_cb( uint8_t index, uint16_t langid )
{
	(void)langid;
	uint8_t len;

	if ( index == 0 )
	{
		memcpy( &desc_str[ 1 ], string_desc[ 0 ], 2 );
		len = 1;
	} else
	{
		if ( index >= sizeof( string_desc ) / sizeof( string_desc[ 0 ] ) )
			return NULL;

		const char *s = string_desc[ index ];
		len = (uint8_t)strlen( s );
		if ( len > 31 )
			len = 31;
		for ( uint8_t i = 0; i < len; i++ )
			desc_str[ 1 + i ] = s[ i ];
	}

	desc_str[ 0 ] = (uint16_t)( ( TUSB_DESC_STRING << 8 ) | ( 2 * len + 2 ) );
	return desc_str;
}
