// USB host helper for the RP2350-USB-A, adapted from the
// Adafruit_TinyUSB_Arduino DualRole examples (MIT, Ha Thach /
// Adafruit) with two changes for this bridge:
//   - PIN_USB_HOST_DP defaults to 12 (the board's USB-A port wiring)
//   - no VBUS-enable pin handling (the board feeds the A port's 5 V
//     directly) and no Serial prints from core1 (the device-side CDC
//     is a data channel here and must stay clean)

#ifndef USBH_HELPER_H
#define USBH_HELPER_H

#ifdef ARDUINO_ARCH_RP2040
// pio-usb is required for rp2040 host
#include "pio_usb.h"

// Pin D+ for host, D- = D+ + 1
#ifndef PIN_USB_HOST_DP
#define PIN_USB_HOST_DP 12
#endif
#endif // ARDUINO_ARCH_RP2040

#include "Adafruit_TinyUSB.h"

// Native USB Host on rp2040/rp2350 (PIO-USB, rhport 1)
Adafruit_USBH_Host USBHost;

//--------------------------------------------------------------------+
// Helper Functions
//--------------------------------------------------------------------+

#ifdef ARDUINO_ARCH_RP2040
static void rp2040_configure_pio_usb(void) {
  // Check for CPU frequency, must be multiple of 12 Mhz for
  // bit-banging USB (select 120 or 240 MHz in Tools > CPU Speed).
  uint32_t cpu_hz = clock_get_hz(clk_sys);
  if (cpu_hz % 12000000UL) {
    while (1) {
      delay(1);
    }
  }

  pio_usb_configuration_t pio_cfg = PIO_USB_DEFAULT_CONFIG;
  pio_cfg.pin_dp = PIN_USB_HOST_DP;

  USBHost.configure_pio_usb(1, &pio_cfg);
}
#endif

#endif // USBH_HELPER_H
