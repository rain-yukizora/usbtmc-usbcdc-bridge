/*
 * USBTMC_USBCDC_Bridge - USBTMC (VISA) <-> USB CDC-host serial
 * bridge for the Waveshare RP2350-USB-A (RP2350).
 *
 * Derivative of the USBTMC_Serial_Bridge (UART version): the
 * instrument-side physical UART is replaced by a USB *host* port.
 * The board has two USB ports:
 *   - USB-C (native USB, device): this bridge, enumerating as the
 *     composite USBTMC + CDC device described below.
 *   - USB-A (PIO-USB on GP12/GP13, host, running on core1): a
 *     USB-serial device plugged in here - e.g. the PL2303 built
 *     into the HIOKI SS7012 - is driven by TinyUSB's CDC-host
 *     serial drivers (PL2303 / FTDI / CP210x / CH34x / standard
 *     CDC) and plays the role Serial1 played before.
 * The PC therefore never sees the serial device itself (and its
 * Windows driver problems); it only sees this bridge. Hot-plug is
 * supported (the board's R13 pull-up must be removed - see
 * README.md).
 *
 * The board enumerates as a composite USB device:
 *   - USBTMC/USB488 instrument (the bridge itself)
 *   - CDC Serial (a second, equivalent command channel)
 *
 * Behaviour:
 *   - SCPI messages received over USBTMC *or* CDC are forwarded to
 *     the instrument through the hosted USB-serial device.
 *   - Replies return to the side the command came from (USBTMC ->
 *     USBTMC, CDC -> CDC). A CDC reply ends at '\n'. A USBTMC reply
 *     is collected whole, with or without '?': '\n' inside it is
 *     data and the reply ends after a 500 ms no-data gap, so
 *     multi-line proprietary replies come back as one message. A
 *     '?'-less USBTMC command whose reply never starts within
 *     500 ms completes as send-only; CDC messages without '?' stay
 *     send-only (their replies reach the CDC port as unsolicited
 *     data anyway).
 *   - The line terminator is forwarded as sent: a message ending
 *     in "\r\n" reaches the instrument with "\r\n", likewise "\n"
 *     or "\r". A message with no terminator (common over USBTMC)
 *     is terminated with "\n". A reply to a USBTMC query is
 *     terminated the same way the query was; a reply on the CDC
 *     channel is streamed back exactly as received, terminator
 *     included (with LOG ON it is shown as one annotated line).
 *   - The instrument serves one query at a time: a message arriving
 *     while another query is in flight is queued (one slot) and
 *     forwarded once the previous reply has been delivered.
 *   - CDC doubles as a debug console: CONVerter:CDC:LOG ON enables
 *     human-readable TX/RX logs on the CDC port. With LOG OFF
 *     (default) the CDC port is a clean pass-through channel -
 *     send a line, get the reply line, nothing else.
 *   - CDC input streams: characters are forwarded to the PL2303 as
 *     they arrive, except while they could still become a CONVerter
 *     command - those are held, and flushed to the PL2303 the moment
 *     they stop matching any local command header. A local header
 *     (up to the first space) switches to collecting the argument
 *     until the terminator, judged by the local parser as a whole.
 *     USBTMC input stays whole-message, as the protocol dictates.
 *   - Which serial settings a message uses depends on its origin:
 *     USBTMC messages always use the CONVerter:SERial settings.
 *     CDC messages use the line coding the host set on the virtual
 *     serial port (baud / parity / stop / data bits) - mode LINE,
 *     the default - or the CONV settings in mode CONV. The PL2303
 *     line coding is updated on the fly whenever the needed
 *     settings differ (and re-applied whenever it is plugged in).
 *   - Messages starting with the CONVerter subsystem (short form
 *     CONV) are handled by the bridge itself and are NOT forwarded:
 *       CONVerter:SERial:BAUDRate <300..921600>  / BAUDRate?
 *       CONVerter:SERial:PARity NONE|EVEN|ODD    / PARity?
 *       CONVerter:SERial:STOPbits 1|2            / STOPbits?
 *       CONVerter:SERial?     -> e.g. "9600,NONE,1"
 *       CONVerter:CDC:LOG ON|OFF  / LOG?  (debug logs on CDC)
 *       CONVerter:CDC:SERial:MODE LINE|CONV  / MODE?
 *                             (which settings CDC traffic uses;
 *                              LINE = CDC line coding, default)
 *       CONVerter:CDC:SERial? -> settings CDC traffic actually
 *                              uses, resolved, e.g. "9600,NONE,1"
 *       CONVerter:IDN?        -> bridge identity
 *       CONVerter:ERRor?      -> bridge error queue
 *     Short forms (CONV:SER:BAUD etc.) are accepted. Settings are
 *     applied immediately and saved to flash (EEPROM emulation).
 *   - The same CONV commands can be sent over USBTMC and CDC alike.
 *
 * Arduino IDE settings (earlephilhower arduino-pico core):
 *   Board:        Generic RP2350 (the RP2350-USB-A has no
 *                 dedicated entry yet), Flash Size: 2 MB (no FS)
 *   USB Stack:    Adafruit TinyUSB
 *   CPU Speed:    240 MHz (PIO-USB needs a multiple of 12 MHz)
 *   Libraries:    Pico PIO USB (sekigon-gonnoc) must be installed
 *   (plus the one-time core patches for CFG_TUD_USBTMC and
 *    CFG_TUH_CDC_PL2303 - see README.md)
 *
 * Factory default serial format: 9600 baud, 8 data bits,
 * no parity, 1 stop bit, no flow control.
 */

#include <Adafruit_TinyUSB.h>

#if defined(USE_TINYUSB_HOST) || !defined(USE_TINYUSB)
#error "Please select Tools > USB Stack: Adafruit TinyUSB"
#endif

#include "Adafruit_USBD_USBTMC.h"
#include "usbtmc_app.h"

// For tud_cdc_get_line_coding(): the line coding the host set on the CDC
// (virtual serial) port, used when the CDC serial mode is LINE.
#include "class/cdc/cdc_device.h"

// USB host side (core1): Pico-PIO-USB on the USB-A port. The D+ pin
// must be defined before usbh_helper.h is included (D- is D+ + 1).
// On the RP2350-USB-A the A port is wired to GP12 (D+) / GP13 (D-).
// (pio_usb.h is included directly here so the Arduino library
// resolver reliably picks up the Pico PIO USB library.)
#include <pio_usb.h>
#define PIN_USB_HOST_DP 12
#include "usbh_helper.h"
#include "host/hcd.h"   // hcd_port_connect_status()
#include "ws2812_pio.h" // WS2812 PIO program (pioasm-generated)

// PIO-USB (the USB-A host) derives its bit timing from the system
// clock and needs it to be a multiple of 12 MHz. At other clocks
// (e.g. 150 MHz) the build succeeds but the host port silently
// fails to recognise devices. 240 MHz would satisfy the timing but
// overclocks the 150 MHz-rated RP2350, so the clock is pinned to
// 120 MHz: any other CPU Speed menu choice is a build error.
#if F_CPU != 120000000L
#error "CPU Speed must be 120 MHz (PIO-USB needs a multiple of 12 MHz; overclocking is not used); see README.md"
#endif

// For tuh_cdc_set_line_coding(): pushing the resolved serial
// settings into the hosted PL2303.
#include "class/cdc/cdc_host.h"

// The instrument-side serial channel: the hosted PL2303, driven by
// TinyUSB's CDC-host serial driver (CFG_TUH_CDC_PL2303). Used from
// core0 exactly like Serial1 was in the UART version; the host stack
// itself runs on core1 (setup1/loop1 at the bottom of this file).
Adafruit_USBH_CDC SerialHost;

#include <EEPROM.h>

#include <ctype.h>
#include <stdlib.h>
#include <string.h>

// VID 0xCAFE / PID 0x4023 are TinyUSB demo IDs - fine for the bench,
// NOT for a product. Get your own VID/PID before shipping anything.
// (0x4023 distinguishes this bridge from the UART version, 0x4022.)
#define BRIDGE_IDN "AmagasaLaboratory,USBTMC-USBCDC-Bridge,000001,1.0.1"

// Reply collection limits / timing (ms)
#define REPLY_TIMEOUT_MS 5000 // give up waiting for a reply
#define REPLY_GAP_MS 1000     // no-data gap that ends a reply lacking '\n'
#define USBTMC_REPLY_WINDOW_MS 500 // after a '?'-less USBTMC command, a
                                   // reply that starts within this
                                   // window is routed back to USBTMC
#define USBTMC_REPLY_GAP_MS 500    // no-data gap that ends a reply to
                                   // a USBTMC command ('\n' alone does
                                   // not: replies may span lines)
#define UART_BUF_SIZE 512     // matches the USBTMC response buffer

// USB host status RGB LED (WS2812 on GPIO16 of the RP2350-USB-A):
// orange while nothing is attached to the USB-A host port, green
// once a device is recognised (CDC mounted), red when a device is
// attached but cannot be recognised. While host traffic flows, the
// green blinks with a 100 ms period (see hostLedTask() below).
#define HOST_RGB_PIN 16
#define HOST_RGB_BLINK_HALF_MS 50 // 50 ms on + 50 ms off = 100 ms
#define HOST_RGB_ACTIVITY_HOLD_MS 250 // keep blinking this long after
                                      // the last host-side byte
#define HOST_RGB_RED_DELAY_MS 2000    // enumeration grace before red
static uint32_t g_host_led_last_activity = 0; // last host TX/RX (ms)
// hostLedActivity() is defined with the LED task below: a function
// definition here would make the Arduino prototype generator move
// every prototype above the sketch's own type definitions.

Adafruit_USBD_USBTMC usbTMC;

//--------------------------------------------------------------------+
// Serial settings (persisted in flash via EEPROM emulation)
//--------------------------------------------------------------------+

enum ParityMode : uint8_t { PAR_NONE = 0, PAR_EVEN = 1, PAR_ODD = 2 };

// Who receives an instrument reply (declared early: the Arduino
// builder generates function prototypes at the top of the file).
enum ReplyTarget : uint8_t { TGT_NONE = 0, TGT_USBTMC, TGT_CDC };

// Line terminator a message arrived with (also declared early: the
// Arduino builder generates function prototypes at the top of the
// file). Forwarding reproduces it exactly; TERM_NONE (no terminator,
// common over USBTMC) is sent as "\n".
enum TermKind : uint8_t { TERM_NONE, TERM_LF, TERM_CR, TERM_CRLF };

// A fully resolved UART configuration (also declared early, for the
// same prototype reason). The CONV settings fix the data bits at 8;
// the CDC line coding may carry 5-8 data bits.
struct UartCfg {
  uint32_t baud;
  uint8_t parity; // PAR_*
  uint8_t stop;   // 1 or 2
  uint8_t data;   // 5..8
};

struct SerialSettings {
  uint32_t baud = 9600;
  uint8_t parity = PAR_NONE;
  uint8_t stop = 1; // 1 or 2
  uint8_t log = 0;  // CDC debug logs: 0 = OFF (clean pass-through)
  // Which settings CDC-originated messages use on the UART:
  // 1 = LINE (the CDC line coding set by the host, default),
  // 0 = CONV (the CONVerter:SERial settings, like USBTMC traffic).
  uint8_t cdc_mode = 1;
};

#define CDC_MODE_CONV 0
#define CDC_MODE_LINE 1

static SerialSettings g_settings;
static char g_error[48] = "0,\"No error\"";

static bool logEnabled(void) { return g_settings.log != 0; }

#define SETTINGS_MAGIC 0x42524731u // "BRG1"
struct StoredSettings {
  uint32_t magic;
  SerialSettings s;
  uint32_t checksum;
};

static uint32_t settingsChecksum(const SerialSettings &s) {
  return SETTINGS_MAGIC ^ s.baud ^ ((uint32_t)s.parity << 8) ^
         ((uint32_t)s.stop << 16) ^ ((uint32_t)s.cdc_mode << 20) ^
         ((uint32_t)s.log << 24) ^ 0xA5A5A5A5u;
}

static void loadSettings(void) {
  EEPROM.begin(128);
  StoredSettings st;
  EEPROM.get(0, st);
  if (st.magic == SETTINGS_MAGIC &&
      st.checksum == settingsChecksum(st.s) && st.s.baud >= 300 &&
      st.s.baud <= 921600 && st.s.parity <= PAR_ODD &&
      (st.s.stop == 1 || st.s.stop == 2) && st.s.log <= 1 &&
      st.s.cdc_mode <= 1) {
    g_settings = st.s;
  }
}

static void saveSettings(void) {
  StoredSettings st;
  st.magic = SETTINGS_MAGIC;
  st.s = g_settings;
  st.checksum = settingsChecksum(st.s);
  EEPROM.put(0, st);
  EEPROM.commit();
}

static UartCfg convCfg(void) {
  UartCfg c;
  c.baud = g_settings.baud;
  c.parity = g_settings.parity;
  c.stop = g_settings.stop;
  c.data = 8;
  return c;
}

// The CDC line coding the host last set on the virtual serial port
// (SET_LINE_CODING). TinyUSB's power-on default is 115200 8N1, which is
// what this returns until the host application sets its own values.
static UartCfg cdcLineCfg(void) {
  cdc_line_coding_t lc;
  tud_cdc_get_line_coding(&lc);
  UartCfg c;
  c.baud = lc.bit_rate;
  switch (lc.parity) {
  case 1:
    c.parity = PAR_ODD;
    break;
  case 2:
    c.parity = PAR_EVEN;
    break;
  default: // 0 = none; 3/4 = mark/space, unsupported by this UART
    c.parity = PAR_NONE;
    break;
  }
  c.stop = (lc.stop_bits == 2) ? 2 : 1; // 1.5 stop bits -> 1
  c.data = (lc.data_bits >= 5 && lc.data_bits <= 8) ? lc.data_bits : 8;
  if (c.baud < 300 || c.baud > 921600) {
    c = convCfg(); // implausible host value: fall back to the CONV settings
  }
  return c;
}

// The configuration CDC-originated messages actually use.
static UartCfg cdcEffectiveCfg(void) {
  return (g_settings.cdc_mode == CDC_MODE_LINE) ? cdcLineCfg() : convCfg();
}

static bool cfgEqual(const UartCfg &a, const UartCfg &b) {
  return a.baud == b.baud && a.parity == b.parity && a.stop == b.stop &&
         a.data == b.data;
}

// The configuration the instrument link was last asked to run with,
// and the one the host side should push into the PL2303. The actual
// SET_LINE_CODING runs on core1 (pl2303ApplyTask below) because the
// host stack lives there; g_cfg_seq is bumped after g_desired has
// been stored, and acts as the change notification.
static UartCfg g_applied = {0, 0, 0, 0};
static UartCfg g_desired = {9600, PAR_NONE, 1, 8};
static volatile uint32_t g_cfg_seq = 0;

// Request a configuration change; the PL2303 is updated only when
// the wanted configuration differs from the last request.
static void ensureSerial(const UartCfg &want) {
  if (!cfgEqual(want, g_applied)) {
    g_desired = want;
    __dmb();
    g_cfg_seq++;
    g_applied = want;
  }
}

// Runs on core1: push the desired configuration into the PL2303
// whenever it changed and the device is mounted. Retried until the
// control transfer is accepted, so a change requested while the
// instrument is unplugged takes effect when it is plugged in.
static void pl2303ApplyTask(void) {
  static uint32_t applied_seq = 0;
  if (g_cfg_seq == applied_seq || !SerialHost.mounted()) {
    return;
  }
  UartCfg c = g_desired;
  __dmb();
  cdc_line_coding_t lc;
  lc.bit_rate = c.baud;
  lc.stop_bits = (c.stop == 2) ? CDC_LINE_CODING_STOP_BITS_2
                               : CDC_LINE_CODING_STOP_BITS_1;
  lc.parity = (c.parity == PAR_ODD)    ? CDC_LINE_CODING_PARITY_ODD
              : (c.parity == PAR_EVEN) ? CDC_LINE_CODING_PARITY_EVEN
                                       : CDC_LINE_CODING_PARITY_NONE;
  lc.data_bits = c.data;
  if (tuh_cdc_set_line_coding(SerialHost.getInterfaceIndex(), &lc,
                              nullptr, 0)) {
    applied_seq = g_cfg_seq;
  }
}

static const char *parityName(uint8_t p) {
  switch (p) {
  case PAR_EVEN:
    return "EVEN";
  case PAR_ODD:
    return "ODD";
  default:
    return "NONE";
  }
}

static void applySerialSettings(void) {
  UartCfg c = convCfg();
  g_desired = c;
  __dmb();
  g_cfg_seq++;
  g_applied = c;
}

// Switch the UART to the configuration a message from 'target' needs:
// USBTMC traffic always uses the CONV settings; CDC traffic uses the
// CDC line coding in LINE mode, the CONV settings in CONV mode.
static void applyOriginConfig(ReplyTarget target) {
  UartCfg want = (target == TGT_CDC) ? cdcEffectiveCfg() : convCfg();
  if (!cfgEqual(want, g_applied)) {
    if (logEnabled()) {
      char line[64];
      snprintf(line, sizeof(line), "UART cfg: %lu,%s,%u,%u (%s)",
               (unsigned long)want.baud, parityName(want.parity), want.stop,
               want.data,
               (target == TGT_CDC && g_settings.cdc_mode == CDC_MODE_LINE)
                   ? "CDC line coding"
                   : "CONV");
      Serial.println(line);
    }
    ensureSerial(want);
  }
}

static void setLocalError(const char *msg) {
  strncpy(g_error, msg, sizeof(g_error) - 1);
  g_error[sizeof(g_error) - 1] = 0;
}

//--------------------------------------------------------------------+
// Small text helpers (case-insensitive SCPI-ish matching)
//--------------------------------------------------------------------+

static bool ciEq(const char *a, const char *b) {
  while (*a && *b) {
    if (tolower((uint8_t)*a++) != tolower((uint8_t)*b++)) {
      return false;
    }
  }
  return *a == *b;
}

static bool ciStartsWith(const char *s, const char *prefix) {
  while (*prefix) {
    if (tolower((uint8_t)*s++) != tolower((uint8_t)*prefix++)) {
      return false;
    }
  }
  return true;
}

// SCPI keyword match: token must equal the long form or the short form.
static bool kwMatch(const char *tok, const char *longForm,
                    const char *shortForm) {
  return ciEq(tok, longForm) || ciEq(tok, shortForm);
}

static void trimInPlace(char *s) {
  size_t n = strlen(s);
  while (n > 0 && (s[n - 1] == '\r' || s[n - 1] == '\n' ||
                   s[n - 1] == ' ' || s[n - 1] == '\t')) {
    s[--n] = 0;
  }
  char *p = s;
  while (*p == ' ' || *p == '\t') {
    p++;
  }
  if (p != s) {
    memmove(s, p, strlen(p) + 1);
  }
}

//--------------------------------------------------------------------+
// Local (CONVerter) command handling.
// Returns true if the message was a local command. If it produces a
// response, it is written to resp (with trailing '\n').
//--------------------------------------------------------------------+

static bool handleLocalCommand(const char *raw, char *resp,
                               size_t resp_size) {
  char cmd[160];
  strncpy(cmd, raw, sizeof(cmd) - 1);
  cmd[sizeof(cmd) - 1] = 0;
  trimInPlace(cmd);
  if (cmd[0] == 0) {
    return false;
  }

  // Root keyword: CONVerter (short CONV), followed by ':', '?' or end.
  const char *p = cmd;
  if (ciStartsWith(p, "CONVERTER")) {
    p += 9;
  } else if (ciStartsWith(p, "CONV")) {
    p += 4;
  } else {
    return false; // not ours - forward to the instrument
  }
  if (*p != ':' && *p != '?' && *p != 0) {
    return false; // e.g. "CONVEX..." belongs to the instrument
  }

  // "CONV?" / "CONVerter?" -> identity (handy discovery shortcut)
  if (*p == '?' || *p == 0) {
    snprintf(resp, resp_size, "%s\n", BRIDGE_IDN);
    return true;
  }
  p++; // skip ':'

  // Token 1
  char tok1[24];
  size_t i = 0;
  while (*p && *p != ':' && *p != '?' && *p != ' ' && i < sizeof(tok1) - 1) {
    tok1[i++] = *p++;
  }
  tok1[i] = 0;

  if (kwMatch(tok1, "IDN", "IDN") && *p == '?') {
    snprintf(resp, resp_size, "%s\n", BRIDGE_IDN);
    return true;
  }
  if (kwMatch(tok1, "ERROR", "ERR") && *p == '?') {
    snprintf(resp, resp_size, "%s\n", g_error);
    strcpy(g_error, "0,\"No error\"");
    return true;
  }

  if (kwMatch(tok1, "CDC", "CDC")) {
    // "CONV:CDC?" -> current log state
    if (*p == '?') {
      snprintf(resp, resp_size, "%s\n", logEnabled() ? "ON" : "OFF");
      return true;
    }
    if (*p != ':') {
      setLocalError("-113,\"Undefined header\"");
      return true;
    }
    p++; // skip ':'
    char tok2[24];
    i = 0;
    while (*p && *p != '?' && *p != ' ' && *p != ':' &&
           i < sizeof(tok2) - 1) {
      tok2[i++] = *p++;
    }
    tok2[i] = 0;
    bool is_query = (*p == '?');
    if (is_query) {
      p++;
    }
    while (*p == ' ') {
      p++;
    }
    if (kwMatch(tok2, "SERIAL", "SER")) {
      if (is_query || *p == 0) {
        // "CONV:CDC:SER?" -> the settings CDC-originated messages
        // actually use, resolved (mode + values).
        UartCfg c = cdcEffectiveCfg();
        if (c.data == 8) {
          snprintf(resp, resp_size, "%lu,%s,%u\n", (unsigned long)c.baud,
                   parityName(c.parity), c.stop);
        } else {
          snprintf(resp, resp_size, "%lu,%s,%u,%u\n", (unsigned long)c.baud,
                   parityName(c.parity), c.stop, c.data);
        }
        return true;
      }
      if (*p != ':') {
        setLocalError("-113,\"Undefined header\"");
        return true;
      }
      p++; // skip ':'
      char tok3[24];
      i = 0;
      while (*p && *p != '?' && *p != ' ' && i < sizeof(tok3) - 1) {
        tok3[i++] = *p++;
      }
      tok3[i] = 0;
      bool q3 = (*p == '?');
      if (q3) {
        p++;
      }
      while (*p == ' ') {
        p++;
      }
      if (kwMatch(tok3, "MODE", "MODE")) {
        if (q3) {
          snprintf(resp, resp_size, "%s\n",
                   (g_settings.cdc_mode == CDC_MODE_LINE) ? "LINE" : "CONV");
          return true;
        }
        if (ciEq(p, "LINE")) {
          g_settings.cdc_mode = CDC_MODE_LINE;
        } else if (ciEq(p, "CONV")) {
          g_settings.cdc_mode = CDC_MODE_CONV;
        } else {
          setLocalError("-224,\"Illegal parameter value\"");
          return true;
        }
        saveSettings();
        return true;
      }
      setLocalError("-113,\"Undefined header\"");
      return true;
    }
    if (kwMatch(tok2, "LOG", "LOG")) {
      if (is_query) {
        snprintf(resp, resp_size, "%s\n", logEnabled() ? "ON" : "OFF");
        return true;
      }
      if (ciEq(p, "ON") || ciEq(p, "1")) {
        g_settings.log = 1;
      } else if (ciEq(p, "OFF") || ciEq(p, "0")) {
        g_settings.log = 0;
      } else {
        setLocalError("-224,\"Illegal parameter value\"");
        return true;
      }
      saveSettings();
      return true;
    }
    setLocalError("-113,\"Undefined header\"");
    return true;
  }

  if (!kwMatch(tok1, "SERIAL", "SER")) {
    setLocalError("-113,\"Undefined header\"");
    return true;
  }

  // "CONV:SER?" -> one-line summary of all settings
  if (*p == '?') {
    snprintf(resp, resp_size, "%lu,%s,%u\n", (unsigned long)g_settings.baud,
             parityName(g_settings.parity), g_settings.stop);
    return true;
  }
  if (*p != ':') {
    setLocalError("-113,\"Undefined header\"");
    return true;
  }
  p++; // skip ':'

  // Token 2
  char tok2[24];
  i = 0;
  while (*p && *p != '?' && *p != ' ' && i < sizeof(tok2) - 1) {
    tok2[i++] = *p++;
  }
  tok2[i] = 0;
  bool is_query = (*p == '?');
  if (is_query) {
    p++;
  }
  while (*p == ' ') {
    p++;
  }
  const char *arg = p; // may be ""

  if (kwMatch(tok2, "BAUDRATE", "BAUD")) {
    if (is_query) {
      snprintf(resp, resp_size, "%lu\n", (unsigned long)g_settings.baud);
      return true;
    }
    long v = strtol(arg, nullptr, 10);
    if (v < 300 || v > 921600) {
      setLocalError("-224,\"Illegal parameter value\"");
      return true;
    }
    g_settings.baud = (uint32_t)v;
    applySerialSettings();
    saveSettings();
    return true;
  }

  if (kwMatch(tok2, "PARITY", "PAR")) {
    if (is_query) {
      snprintf(resp, resp_size, "%s\n", parityName(g_settings.parity));
      return true;
    }
    if (ciEq(arg, "NONE") || ciEq(arg, "N")) {
      g_settings.parity = PAR_NONE;
    } else if (ciEq(arg, "EVEN") || ciEq(arg, "E")) {
      g_settings.parity = PAR_EVEN;
    } else if (ciEq(arg, "ODD") || ciEq(arg, "O")) {
      g_settings.parity = PAR_ODD;
    } else {
      setLocalError("-224,\"Illegal parameter value\"");
      return true;
    }
    applySerialSettings();
    saveSettings();
    return true;
  }

  if (kwMatch(tok2, "STOPBITS", "STOP")) {
    if (is_query) {
      snprintf(resp, resp_size, "%u\n", g_settings.stop);
      return true;
    }
    long v = strtol(arg, nullptr, 10);
    if (v != 1 && v != 2) {
      setLocalError("-224,\"Illegal parameter value\"");
      return true;
    }
    g_settings.stop = (uint8_t)v;
    applySerialSettings();
    saveSettings();
    return true;
  }

  setLocalError("-113,\"Undefined header\"");
  return true;
}

//--------------------------------------------------------------------+
// Bridge state machine
//--------------------------------------------------------------------+

static bool g_waiting = false;       // a query is in flight on the UART
static ReplyTarget g_target = TGT_NONE; // who gets the reply
static TermKind g_query_term = TERM_NONE; // terminator the in-flight
                                          // query arrived with; a reply
                                          // to a USBTMC query is
                                          // terminated the same way
static bool g_reply_stream = false;  // the in-flight CDC reply is
                                     // echoed to the CDC port byte by
                                     // byte as it arrives (decided when
                                     // the query starts; LOG OFF only)
static bool g_maybe_reply = false;   // the in-flight wait belongs to a
                                     // send-only USBTMC command: a reply
                                     // is optional and is only accepted
                                     // if it starts within the window
static char g_reply[UART_BUF_SIZE];
static size_t g_reply_len = 0;
static uint32_t g_query_start = 0;
static uint32_t g_last_rx = 0;

// One-slot queue for a message that arrives while another query is
// in flight; forwarded once the in-flight reply has been delivered.
static bool g_pending_valid = false;
static ReplyTarget g_pending_target = TGT_NONE;
static char g_pending_msg[256];
static TermKind g_pending_term = TERM_NONE;

// True while a USBTMC command has been consumed but not yet
// completed (query in flight or queued). The USBTMC layer keeps
// reporting that command as "ready" until it is answered or
// discarded, so the bridge task must not read it again meanwhile.
static bool g_tmc_cmd_open = false;

// True while a CDC line is being streamed byte-by-byte to the UART
// (see serialConsoleTask). The UART is owned by that line until its
// terminator, so other messages must queue meanwhile.
static bool g_cdc_streaming = false;

static void dispatchPending(void);

// Line received from the instrument while nobody asked. With LOG
// OFF it is streamed to the CDC port as it arrives; this buffer is
// only for the annotated LOG ON view.
static char g_stray[UART_BUF_SIZE];
static size_t g_stray_len = 0;

static void finishReply(void) {
  // For a USBTMC reply, g_reply holds the payload without terminator
  // and is terminated the same way the query was (TERM_NONE gets
  // '\n'). For a CDC reply, g_reply holds the reply exactly as
  // received, terminator included, and is passed through as-is.
  if (g_target == TGT_USBTMC) {
    char out[UART_BUF_SIZE + 4];
    size_t n = g_reply_len;
    if (n > UART_BUF_SIZE) {
      n = UART_BUF_SIZE;
    }
    memcpy(out, g_reply, n);
    if (g_query_term == TERM_CRLF) {
      out[n++] = '\r';
      out[n++] = '\n';
    } else if (g_query_term == TERM_CR) {
      out[n++] = '\r';
    } else {
      out[n++] = '\n';
    }
    out[n] = 0;
    usbtmcSendResponse(out);
  } else if (g_target == TGT_CDC) {
    if (g_reply_stream) {
      // Already echoed byte-by-byte as it arrived; nothing to add.
    } else if (logEnabled()) {
      Serial.print("UART RX: ");
      Serial.write((const uint8_t *)g_reply, g_reply_len);
      Serial.println();
    } else {
      // Through-pass: the reply exactly as received from the
      // instrument, terminator included; nothing added or stripped.
      Serial.write((const uint8_t *)g_reply, g_reply_len);
    }
  }
  if (g_target == TGT_USBTMC) {
    g_tmc_cmd_open = false;
  }
  g_waiting = false;
  g_maybe_reply = false;
  g_reply_stream = false;
  g_target = TGT_NONE;
  g_reply_len = 0;
  dispatchPending();
}

static void abandonReply(const char *why) {
  if (logEnabled()) {
    Serial.print("Bridge: reply abandoned (");
    Serial.print(why);
    Serial.println(")");
  }
  if (g_target == TGT_USBTMC) {
    // Nothing can be delivered; drop the pending USBTMC command so the
    // host side simply times out on its read.
    usbtmcDiscardCommand();
    g_tmc_cmd_open = false;
  }
  g_waiting = false;
  g_maybe_reply = false;
  g_reply_stream = false;
  g_target = TGT_NONE;
  g_reply_len = 0;
  dispatchPending();
}

// Terminator at the end of a received message (before any trim).
static TermKind detectTerminator(const char *s) {
  size_t n = strlen(s);
  if (n == 0) {
    return TERM_NONE;
  }
  if (s[n - 1] == '\n') {
    return (n >= 2 && s[n - 2] == '\r') ? TERM_CRLF : TERM_LF;
  }
  if (s[n - 1] == '\r') {
    return TERM_CR;
  }
  return TERM_NONE;
}

static void writeTerminator(TermKind t) {
  switch (t) {
    case TERM_LF:
    case TERM_NONE:
      SerialHost.write((uint8_t)'\n');
      break;
    case TERM_CR:
      SerialHost.write((uint8_t)'\r');
      break;
    case TERM_CRLF:
    default:
      SerialHost.write((const uint8_t *)"\r\n", 2);
      break;
  }
}

// Forward one message (already stripped of CR/LF) to the instrument.
static void forwardToInstrument(const char *msg, ReplyTarget target,
                                TermKind term) {
  bool is_query = (strchr(msg, '?') != nullptr);
  applyOriginConfig(target);
  SerialHost.write((const uint8_t *)msg, strlen(msg));
  writeTerminator(term);
  SerialHost.flush();
  hostLedActivity(millis());
  if (logEnabled()) {
    Serial.print("UART TX: ");
    Serial.println(msg);
  }
  if (is_query) {
    g_waiting = true;
    g_maybe_reply = false;
    g_target = target;
    g_query_term = term;
    g_reply_stream = (target == TGT_CDC && !logEnabled());
    g_reply_len = 0;
    g_query_start = millis();
    g_last_rx = g_query_start;
  } else if (target == TGT_USBTMC) {
    // Send-only USBTMC command. Proprietary instruments also answer
    // commands that carry no '?' (their query form), so hold the
    // route briefly: a reply that starts within USBTMC_REPLY_WINDOW_MS
    // is collected and returned to USBTMC (see uartTask()); if
    // nothing arrives, the command completes silently, exactly like
    // a plain send-only message before.
    g_waiting = true;
    g_maybe_reply = true;
    g_target = target;
    g_query_term = term;
    g_reply_stream = false;
    g_reply_len = 0;
    g_query_start = millis();
    g_last_rx = g_query_start;
  }
}

// Submit a message for forwarding: immediately if the instrument is
// idle, otherwise into the one-slot queue.
static void submitForward(const char *msg, ReplyTarget target,
                          TermKind term) {
  if ((!g_waiting || (target == TGT_CDC && g_target == TGT_CDC)) &&
      !g_cdc_streaming) {
    // Idle, or the in-flight query belongs to the CDC channel and so
    // does this message: the route is already CDC's, so it goes now
    // (a query re-arms the reply wait in forwardToInstrument()).
    forwardToInstrument(msg, target, term);
    return;
  }
  if (!g_pending_valid) {
    strncpy(g_pending_msg, msg, sizeof(g_pending_msg) - 1);
    g_pending_msg[sizeof(g_pending_msg) - 1] = 0;
    g_pending_target = target;
    g_pending_term = term;
    g_pending_valid = true;
    if (logEnabled()) {
      Serial.println("Bridge: queued behind in-flight query");
    }
    return;
  }
  if (logEnabled()) {
    Serial.println("Bridge: queue full, dropping command");
  }
  if (target == TGT_USBTMC) {
    usbtmcDiscardCommand();
    g_tmc_cmd_open = false;
  }
}

static void dispatchPending(void) {
  if (!g_pending_valid || g_waiting || g_cdc_streaming) {
    return;
  }
  char msg[256];
  ReplyTarget target = g_pending_target;
  TermKind term = g_pending_term;
  strncpy(msg, g_pending_msg, sizeof(msg) - 1);
  msg[sizeof(msg) - 1] = 0;
  g_pending_valid = false;
  g_pending_target = TGT_NONE;
  forwardToInstrument(msg, target, term);
}

// Normalise the tail of a collected USBTMC reply: drop one trailing
// '\n' and any trailing '\r'. finishReply() re-terminates the reply
// the way the command was terminated; line breaks inside the reply
// are kept.
static void stripTmcReplyTail(void) {
  if (g_reply_len > 0 && g_reply[g_reply_len - 1] == '\n') {
    g_reply_len--;
  }
  while (g_reply_len > 0 && g_reply[g_reply_len - 1] == '\r') {
    g_reply_len--;
  }
}

static void uartTask(void) {
  while (SerialHost.available()) {
    char c = (char)SerialHost.read();
    hostLedActivity(millis());
    if (g_waiting) {
      g_last_rx = millis();
      if (g_reply_stream) {
        Serial.write((uint8_t)c); // CDC reply, echoed as it arrives
      }
      if (c == '\n' && g_target == TGT_CDC) {
        // A reply to the CDC channel ends at '\n' and is passed
        // through with its terminator: keep the '\n' (a '\r' before
        // it is already in the buffer).
        if (g_reply_len < sizeof(g_reply)) {
          g_reply[g_reply_len++] = c;
        }
        finishReply();
      } else if (g_reply_len < sizeof(g_reply)) {
        // A USBTMC reply is collected whole: '\n' is ordinary data
        // here (proprietary replies may span several lines); the
        // no-data gap in the check below ends the reply.
        g_reply[g_reply_len++] = c;
      }
      // overflow bytes are dropped; the reply is truncated
    } else if (logEnabled()) {
      // Unsolicited data, debug view: collect a line and show it
      // annotated, so the log stays readable.
      if (c == '\n') {
        while (g_stray_len > 0 && g_stray[g_stray_len - 1] == '\r') {
          g_stray_len--;
        }
        Serial.print("UART (unsolicited): ");
        Serial.write((const uint8_t *)g_stray, g_stray_len);
        Serial.println();
        g_stray_len = 0;
      } else if (g_stray_len < sizeof(g_stray)) {
        g_stray[g_stray_len++] = c;
      }
    } else {
      // Unsolicited data with LOG OFF: stream it straight to the
      // CDC port as it arrives. Together with the streaming send
      // direction, the CDC port then also works as a plain
      // USB-serial receive channel whenever no reply is awaited.
      Serial.write((uint8_t)c);
    }
  }

  if (g_waiting) {
    uint32_t now = millis();
    uint32_t gap = (g_target == TGT_USBTMC) ? USBTMC_REPLY_GAP_MS
                                            : REPLY_GAP_MS;
    if (g_reply_len > 0 && (now - g_last_rx) >= gap) {
      // The instrument has gone quiet: deliver what we have. A
      // USBTMC reply is re-terminated by finishReply(), so drop its
      // trailing terminator here; a CDC reply is passed through
      // exactly as received.
      if (g_target == TGT_USBTMC) {
        stripTmcReplyTail();
      }
      finishReply();
    } else if (g_maybe_reply && g_reply_len == 0 &&
               (now - g_query_start) >= USBTMC_REPLY_WINDOW_MS) {
      // No reply to the send-only USBTMC command within the window:
      // complete it silently (nothing is sent back) and free the
      // route. Later instrument data is unsolicited again.
      if (logEnabled()) {
        Serial.println("Bridge: no reply to send-only command");
      }
      usbtmcDiscardCommand();
      g_tmc_cmd_open = false;
      g_waiting = false;
      g_maybe_reply = false;
      g_target = TGT_NONE;
      dispatchPending();
    } else if ((now - g_query_start) >= REPLY_TIMEOUT_MS) {
      if (g_reply_len > 0) {
        if (g_target == TGT_USBTMC) {
          stripTmcReplyTail();
        }
        finishReply();
      } else {
        abandonReply("timeout, no data");
      }
    }
  }
}

//--------------------------------------------------------------------+
// USBTMC side
//--------------------------------------------------------------------+

static void usbtmcBridgeTask(void) {
  if (g_tmc_cmd_open) {
    // A consumed command is still being served (query in flight or
    // queued); the layer keeps it "ready" until it completes.
    return;
  }
  if (!usbtmcCommandReady()) {
    return;
  }
  const char *raw = usbtmcCommand();
  if (logEnabled()) {
    Serial.print("USBTMC RX: ");
    Serial.println(raw);
  }

  char resp[160];
  resp[0] = 0;
  if (handleLocalCommand(raw, resp, sizeof(resp))) {
    if (resp[0]) {
      usbtmcSendResponse(resp);
    } else {
      usbtmcDiscardCommand();
    }
    return;
  }

  char msg[256];
  strncpy(msg, raw, sizeof(msg) - 1);
  msg[sizeof(msg) - 1] = 0;
  TermKind term = detectTerminator(msg);
  trimInPlace(msg);
  if (msg[0] == 0) {
    usbtmcDiscardCommand();
    return;
  }
  g_tmc_cmd_open = true; // cleared when the command completes
  submitForward(msg, TGT_USBTMC, term);
}

//--------------------------------------------------------------------+
// CDC channel: CONV commands work here too; anything else goes to
// the instrument and its reply returns on this port.
//
// Unlike the USBTMC side (whole messages by protocol), CDC input is
// sent on as it arrives ("streaming"), with one exception: while the
// characters typed so far could still become a CONVerter command,
// they are held back. The moment they can no longer match any local
// command header, the held characters are flushed to the UART and
// the rest of the line streams byte-by-byte. A line that does match
// a local header is judged as a whole: the header (up to the first
// space) decides, the argument after the space is free input that
// is collected until the terminator and judged by the parser.
// If the instrument is busy (a query in flight) when a line stops
// matching, the line falls back to being buffered whole and is
// forwarded when the instrument frees up.
//--------------------------------------------------------------------+

// Local command headers, without the CONV/CONVERTER root: the part
// after "ROOT:". A typed line is held while it is a prefix of one of
// these (or of a settable header below plus its argument).
static const char *const kSubHeaders[] = {
    "IDN?",     "ERR?",       "ERROR?",
    "SER?",     "SERIAL?",
    "SER:BAUD", "SER:BAUDRATE", "SERIAL:BAUD", "SERIAL:BAUDRATE",
    "SER:PAR",  "SER:PARITY",   "SERIAL:PAR",  "SERIAL:PARITY",
    "SER:STOP", "SER:STOPBITS", "SERIAL:STOP", "SERIAL:STOPBITS",
    "CDC?",
    "CDC:LOG",
    "CDC:SER?",    "CDC:SERIAL?",
    "CDC:SER:MODE", "CDC:SERIAL:MODE",
};

// Headers that take a free-form argument after a space.
static const char *const kSettableSubs[] = {
    "SER:BAUD",   "SER:BAUDRATE",   "SERIAL:BAUD",   "SERIAL:BAUDRATE",
    "SER:PAR",    "SER:PARITY",     "SERIAL:PAR",    "SERIAL:PARITY",
    "SER:STOP",   "SER:STOPBITS",   "SERIAL:STOP",   "SERIAL:STOPBITS",
    "CDC:LOG",
    "CDC:SER:MODE", "CDC:SERIAL:MODE",
};

// Complete query headers (including the trailing '?').
static const char *const kQuerySubs[] = {
    "IDN?",   "ERR?",        "ERROR?",     "SER?",     "SERIAL?",
    "CDC?",   "CDC:LOG?",    "CDC:SER?",   "CDC:SERIAL?",
    "CDC:SER:MODE?", "CDC:SERIAL:MODE?",
};

// True when buf[0..len) is a case-insensitive prefix of cand.
static bool ciIsPrefix(const char *buf, size_t len, const char *cand) {
  if (len > strlen(cand)) {
    return false;
  }
  for (size_t i = 0; i < len; i++) {
    if (tolower((uint8_t)buf[i]) != tolower((uint8_t)cand[i])) {
      return false;
    }
  }
  return true;
}

// Length of the local root (4 for CONV, 9 for CONVERTER) when buf
// starts with a complete root followed by ':' or '?'; else 0.
static size_t localRootLen(const char *buf) {
  size_t len = strlen(buf);
  if (len > 9 && ciStartsWith(buf, "CONVERTER") &&
      (buf[9] == ':' || buf[9] == '?')) {
    return 9;
  }
  if (len > 4 && ciStartsWith(buf, "CONV") &&
      (buf[4] == ':' || buf[4] == '?')) {
    return 4;
  }
  return 0;
}

// True while the typed text could still become a local command.
static bool isLocalPrefix(const char *buf) {
  size_t len = strlen(buf);
  if (len == 0) {
    return true;
  }
  if (ciIsPrefix(buf, len, "CONVERTER")) {
    return true; // still inside the root word (covers "CONV" too)
  }
  size_t rl = localRootLen(buf);
  if (rl == 0) {
    return false;
  }
  const char *rest = buf + rl;
  if (*rest == '?') {
    return rest[1] == 0; // bare "CONV?" / "CONVERTER?"
  }
  const char *sub = rest + 1; // skip ':'
  if (*sub == 0) {
    return true; // just typed the ':'
  }
  size_t sn = strlen(sub);
  for (size_t i = 0; i < sizeof(kSubHeaders) / sizeof(kSubHeaders[0]); i++) {
    if (ciIsPrefix(sub, sn, kSubHeaders[i])) {
      return true;
    }
  }
  return false;
}

// True when buf (a header without its argument) takes an argument.
static bool isSettableHeader(const char *buf) {
  size_t rl = localRootLen(buf);
  if (rl == 0 || buf[rl] != ':') {
    return false;
  }
  const char *sub = buf + rl + 1;
  for (size_t i = 0; i < sizeof(kSettableSubs) / sizeof(kSettableSubs[0]);
       i++) {
    if (ciEq(sub, kSettableSubs[i])) {
      return true;
    }
  }
  return false;
}

// True when buf (including the trailing '?') is a complete local
// query header.
static bool isQueryHeader(const char *buf) {
  size_t rl = localRootLen(buf);
  if (rl == 0) {
    return false;
  }
  const char *rest = buf + rl;
  if (rest[0] == '?' && rest[1] == 0) {
    return true; // bare "CONV?" / "CONVERTER?"
  }
  if (*rest != ':') {
    return false;
  }
  const char *sub = rest + 1;
  for (size_t i = 0; i < sizeof(kQuerySubs) / sizeof(kQuerySubs[0]); i++) {
    if (ciEq(sub, kQuerySubs[i])) {
      return true;
    }
  }
  // Settable headers double as queries with a trailing '?'.
  size_t sn = strlen(sub);
  if (sn > 1 && sub[sn - 1] == '?') {
    char tmp[32];
    if (sn - 1 < sizeof(tmp)) {
      memcpy(tmp, sub, sn - 1);
      tmp[sn - 1] = 0;
      for (size_t i = 0;
           i < sizeof(kSettableSubs) / sizeof(kSettableSubs[0]); i++) {
        if (ciEq(tmp, kSettableSubs[i])) {
          return true;
        }
      }
    }
  }
  return false;
}

// Judge one completed CDC line: a local command if the parser claims
// it (unless the line was already decided to be instrument traffic),
// otherwise forward it to the instrument.
static void cdcFinishLine(char *line, bool decided_forward, TermKind term) {
  char resp[160];
  resp[0] = 0;
  if (!decided_forward && handleLocalCommand(line, resp, sizeof(resp))) {
    if (resp[0]) {
      Serial.print(resp);
    } else if (logEnabled()) {
      Serial.println("(ok)");
    }
    return;
  }
  char msg[256];
  strncpy(msg, line, sizeof(msg) - 1);
  msg[sizeof(msg) - 1] = 0;
  trimInPlace(msg);
  if (msg[0]) {
    bool queued = g_waiting;
    submitForward(msg, TGT_CDC, term);
    if (logEnabled() && !strchr(msg, '?')) {
      Serial.println(queued ? "(queued, send-only)"
                            : "(sent, no reply expected)");
    }
  }
}

enum CdcLineState : uint8_t { CDC_WATCH, CDC_ARG, CDC_STREAM };

static void serialConsoleTask(void) {
  static char line[256];
  static size_t len = 0;
  static CdcLineState state = CDC_WATCH;
  static bool query_determined = false; // a '?' completed a local query
  static bool decided_forward = false;  // mismatch while busy: the
                                        // whole line goes to the UART
  static bool stream_query = false;     // streamed line contains '?'
  static bool stream_cr_pending = false; // a streamed line ended with
                                         // '\r': a '\n' right after it
                                         // is the terminator's 2nd half

  while (Serial.available()) {
    char c = (char)Serial.read();

    if (stream_cr_pending) {
      stream_cr_pending = false;
      if (c == '\n') {
        // Second half of a streamed "\r\n": pass it on as well, so
        // the instrument sees the terminator exactly as typed.
        SerialHost.write((uint8_t)'\n');
        SerialHost.flush();
        hostLedActivity(millis());
        continue;
      }
    }

    if (state == CDC_STREAM) {
      SerialHost.write((uint8_t)c);
      // The CDC host write only queues into the TX FIFO; flush()
      // starts the actual USB transfer. Without it the streamed
      // bytes sit in the FIFO until some other path flushes (the
      // whole-message path always flushed, this one originally did
      // not - found on hardware 2026-12-02).
      SerialHost.flush();
      hostLedActivity(millis());
      if (c == '?') {
        stream_query = true;
      }
      if (c == '\n' || c == '\r') {
        bool was_query = stream_query;
        stream_query = false;
        g_cdc_streaming = false;
        state = CDC_WATCH;
        if (c == '\r') {
          stream_cr_pending = true;
        }
        if (was_query) {
          // The instrument now owes us a reply on this channel.
          g_waiting = true;
          g_target = TGT_CDC;
          g_reply_stream = !logEnabled();
          g_reply_len = 0;
          g_query_start = millis();
          g_last_rx = g_query_start;
        } else {
          dispatchPending();
        }
      }
      continue;
    }

    if (c == '\n' || c == '\r') {
      if (len > 0) {
        TermKind term = TERM_LF;
        if (c == '\r') {
          term = TERM_CR;
          if (Serial.available() > 0 && Serial.peek() == '\n') {
            Serial.read(); // the '\n' of "\r\n" belongs to the
                           // terminator, not to the next line
            term = TERM_CRLF;
          }
        }
        line[len] = 0;
        cdcFinishLine(line, decided_forward, term);
      }
      len = 0;
      state = CDC_WATCH;
      query_determined = false;
      decided_forward = false;
      continue;
    }

    if (state == CDC_ARG) {
      // Free input (an argument, or a line being buffered while the
      // instrument is busy): collect until the terminator.
      if (len < sizeof(line) - 1) {
        line[len++] = c;
      }
      continue;
    }

    // CDC_WATCH: the header region, before the first space.
    if (query_determined) {
      // Trailing characters after a query '?': the parser ignores
      // them; just hold them until the terminator.
      if (len < sizeof(line) - 1) {
        line[len++] = c;
      }
      continue;
    }

    if (len < sizeof(line) - 1) {
      line[len++] = c;
    }
    line[len] = 0;
    bool mismatch = false;
    if (c == '?') {
      if (isQueryHeader(line)) {
        query_determined = true;
      } else {
        mismatch = true;
      }
    } else if (c == ' ') {
      line[len - 1] = 0; // judge the header without the space
      bool settable = isSettableHeader(line);
      line[len - 1] = ' ';
      if (settable) {
        state = CDC_ARG;
      } else {
        mismatch = true;
      }
    } else if (!isLocalPrefix(line)) {
      mismatch = true;
    }

    if (mismatch) {
      if (!g_waiting || g_target == TGT_CDC) {
        // Flush what was held; the rest of the line streams as typed.
        // Streaming is also allowed while a CDC query is in flight
        // ("TMC block mode": the route already belongs to CDC, so
        // typed data passes straight through and the reply keeps
        // flowing back to CDC; USBTMC stays blocked until the reply
        // completes. A queued USBTMC command simply waits behind
        // the stream, as it does behind any CDC stream.)
        applyOriginConfig(TGT_CDC);
        if (logEnabled()) {
          Serial.println("UART TX (stream)");
        }
        stream_query = (strchr(line, '?') != nullptr);
        for (size_t i = 0; i < len; i++) {
          SerialHost.write((uint8_t)line[i]);
        }
        SerialHost.flush();
        hostLedActivity(millis());
        len = 0;
        g_cdc_streaming = true;
        state = CDC_STREAM;
      } else {
        // Busy: cannot stream now, so buffer the whole line and
        // forward it when the instrument frees up.
        decided_forward = true;
        state = CDC_ARG;
      }
    }
  }
}

//--------------------------------------------------------------------+
// Setup / loop
//--------------------------------------------------------------------+

//--------------------------------------------------------------------+
// USB host status RGB LED (WS2812, GPIO16 of the RP2350-USB-A)
//--------------------------------------------------------------------+
static void hostLedActivity(uint32_t now) {
  g_host_led_last_activity = now;
}

static PIO g_rgb_pio = pio2; // PIO-USB uses one of the other blocks
static uint g_rgb_sm = 0;
static bool g_rgb_ready = false;
static uint32_t g_rgb_shown = 0xFFFFFFFFu; // last colour pushed (GRB)

static void hostRgbSet(uint8_t r, uint8_t g, uint8_t b) {
  if (!g_rgb_ready) {
    return;
  }
  // WS2812 output is dazzling even at the call sites' <=64 levels,
  // so scale down once more here: the actual output is <= 16/255.
  r >>= 2;
  g >>= 2;
  b >>= 2;
  // NOTE: this board's LED takes the colour bytes in R,G,B order
  // (not the WS2812's usual G,R,B): with GRB composition the
  // hardware showed orange as green and green as red (confirmed on
  // the real board 2026-12-02), so R goes out first here.
  uint32_t rgb = ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
  if (rgb == g_rgb_shown) {
    return; // unchanged: the LED keeps the last colour by itself
  }
  g_rgb_shown = rgb;
  pio_sm_put_blocking(g_rgb_pio, g_rgb_sm, rgb << 8u);
}

static void hostRgbInit(void) {
  uint offset = pio_add_program(g_rgb_pio, &ws2812_program);
  g_rgb_sm = pio_claim_unused_sm(g_rgb_pio, true);
  ws2812_program_init(g_rgb_pio, g_rgb_sm, offset, HOST_RGB_PIN,
                      800000, false);
  g_rgb_ready = true;
}

// hcd_port_connect_status() on PIO-USB glitches to "disconnected"
// for a fraction of each 1 ms SOF frame even on a healthy,
// working connection (measured: ~1000 toggles/s while a device
// was mounted and communicating), so the raw reading is unusable
// for state decisions. This retriggerable monostable treats the
// port as attached while any reading within the last
// HOST_ATTACH_HOLD_MS said "connected"; a real unplug (or a host
// reset SE0, which is much shorter) is bridged correctly.
#define HOST_ATTACH_HOLD_MS 100

static bool hostAttachedStable() {
  static bool stable = false;
  static uint32_t last_seen = 0;
  if (hcd_port_connect_status(1)) { // PIO-USB host rhport
    last_seen = millis();
    stable = true;
  } else if (stable &&
             (millis() - last_seen) >= HOST_ATTACH_HOLD_MS) {
    stable = false;
  }
  return stable;
}

static void hostLedTask(void) {
  static bool attach_timing = false;
  static uint32_t attach_since = 0;
  uint32_t now = millis();
  bool mounted = SerialHost.mounted();
  bool attached = hostAttachedStable();
  if (attached && !mounted) {
    if (!attach_timing) {
      attach_timing = true;
      attach_since = now;
    }
  } else {
    attach_timing = false;
  }
  // Colours are dimmed (hostRgbSet() scales them to <= 16/255):
  // this is an indicator, not a lamp.
  if (mounted) {
    // Recognised: green, blinking while host traffic flows.
    bool active = (now - g_host_led_last_activity) <
                  HOST_RGB_ACTIVITY_HOLD_MS;
    bool on = !active || ((now / HOST_RGB_BLINK_HALF_MS) % 2 == 0);
    if (on) {
      hostRgbSet(0, 64, 0);
    } else {
      hostRgbSet(0, 0, 0);
    }
  } else if (attach_timing &&
             (now - attach_since) >= HOST_RGB_RED_DELAY_MS) {
    hostRgbSet(64, 0, 0); // attached but not recognised
  } else if (attach_timing) {
    // Recognising (enumerating): blink orange, 100 ms period.
    bool on = ((now / HOST_RGB_BLINK_HALF_MS) % 2 == 0);
    if (on) {
      hostRgbSet(64, 26, 0);
    } else {
      hostRgbSet(0, 0, 0);
    }
  } else {
    hostRgbSet(64, 26, 0); // nothing attached
  }
}

static void ledPulseTask(void) {
  static uint32_t pulse_start = 0;
  static bool pulsing = false;
  if (usbtmcIndicatorPulseRequested()) {
    pulsing = true;
    pulse_start = millis();
    digitalWrite(LED_BUILTIN, HIGH);
  }
  if (pulsing && (millis() - pulse_start) >= 750) {
    pulsing = false;
    digitalWrite(LED_BUILTIN, LOW);
  }
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  hostRgbInit(); // host status LED: orange until a device is recognised

  loadSettings();
  applySerialSettings();

  if (!TinyUSBDevice.isInitialized()) {
    TinyUSBDevice.begin(0);
  }
  // Present device class 0 instead of the IAD class EF/02/01
  // that TinyUSBDevice.begin() sets: NI-VISA does not enumerate
  // the USBTMC function of a device presenting EF/02/01 (NI MAX
  // and viFindRsrc then show only the ASRL resource), while
  // Keysight's stack accepts either class. The interface order
  // must stay CDC first / USBTMC at interface 2, because
  // Keysight will not connect when the TMC sits at interface 0
  // (VI_ERROR_NCIC). Class 0 + this order is the combination
  // both stacks enumerate; all verified on hardware 2026-12-03.
  // Serial.end() clears the configuration (device class back
  // to 0) and resets the CDC instance; the Serial.begin() here
  // re-registers the CDC at interfaces 0/1, ahead of the TMC
  // added by usbTMC.begin() below.
  Serial.end();
  Serial.begin(115200);
  TinyUSBDevice.setID(0xCAFE, 0x4023);
  TinyUSBDevice.setManufacturerDescriptor("AmagasaLaboratory");
  TinyUSBDevice.setProductDescriptor("USBTMC USBCDC Bridge");

  usbTMC.begin();

  if (TinyUSBDevice.mounted()) {
    TinyUSBDevice.detach();
    delay(10);
    TinyUSBDevice.attach();
  }

  Serial.begin(115200);
  uint32_t start = millis();
  while (!Serial && (millis() - start) < 2000) {
    // wait a bit for the debug console, but don't block forever
  }
  if (logEnabled()) {
    Serial.println();
    Serial.println("USBTMC USBCDC Bridge started");
    Serial.print("USB serial (USB-A host, GP12/GP13): ");
    Serial.print((unsigned long)g_settings.baud);
    Serial.print(" baud, 8 data, parity=");
    Serial.print(parityName(g_settings.parity));
    Serial.print(", stop=");
    Serial.println(g_settings.stop);
    Serial.println("Local commands: CONV:SER:BAUD? / PAR? / STOP? / "
                   "CONV:SER? / CONV:CDC:LOG? / CONV:IDN?");
    Serial.println("Any other line typed here is forwarded to the "
                   "instrument.");
  }
}

//--------------------------------------------------------------------+
// Attached-device information for the debug log (LOG ON)
//--------------------------------------------------------------------+
// tuh_mount_cb() fires for every enumerated device on the USB-A
// port, recognised or not. Core1 then reads the device descriptor
// and the manufacturer / product / serial strings, and the core0
// loop prints a summary block including the recognised status, so
// an unrecognised converter can be identified (VID/PID, strings)
// from the log alone.

struct HostIfaceInfo {
  uint8_t num = 0, cls = 0, sub = 0, prot = 0, eps = 0;
};

struct HostDevInfo {
  uint16_t vid = 0, pid = 0;
  uint16_t bcd_usb = 0, bcd_device = 0;
  uint8_t cls = 0, sub = 0, prot = 0;
  char manufacturer[64] = "";
  char product[64] = "";
  char serial[64] = "";
  HostIfaceInfo ifaces[6]; // alt-0 interfaces from the config descriptor
  uint8_t iface_count = 0;
  bool cfg_truncated = false;
};

static HostDevInfo g_devinfo; // filled by core1, printed by core0
static volatile bool g_devinfo_ready = false;
static volatile bool g_devinfo_fetch_req = false;
static volatile uint8_t g_devinfo_daddr = 0;
static HostDevInfo g_last_devinfo; // core0 only: for the disconnect line
static bool g_last_devinfo_valid = false;
static bool g_devinfo_consumed = false; // core0: info arrived this attach

// Descriptor fetch state machine (core1 only).
static uint16_t g_fetch_buf[64]; // raw string descriptor (UTF-16LE)
static uint16_t g_fetch_langid = 0x0409;
static uint8_t g_fetch_stage = 0; // 0 idle, 1 langid, 2 manu, 3 prod,
// 4 serial, 5 config header, 6 config full
static uint8_t g_cfg_buf[512];
static uint16_t g_cfg_total = 0;

static void devinfoFetchStart(uint8_t daddr) {
  while (g_fetch_stage != 0) {
    bool started = false;
    switch (g_fetch_stage) {
      case 1:
        started = tuh_descriptor_get_string(daddr, 0, 0, g_fetch_buf,
                                            sizeof(g_fetch_buf),
                                            devinfoFetchCb, 0);
        if (!started) g_fetch_stage = 2;
        break;
      case 2:
        started = tuh_descriptor_get_manufacturer_string(
            daddr, g_fetch_langid, g_fetch_buf, sizeof(g_fetch_buf),
            devinfoFetchCb, 0);
        if (!started) g_fetch_stage = 3;
        break;
      case 3:
        started = tuh_descriptor_get_product_string(
            daddr, g_fetch_langid, g_fetch_buf, sizeof(g_fetch_buf),
            devinfoFetchCb, 0);
        if (!started) g_fetch_stage = 4;
        break;
      case 4:
        started = tuh_descriptor_get_serial_string(
            daddr, g_fetch_langid, g_fetch_buf, sizeof(g_fetch_buf),
            devinfoFetchCb, 0);
        if (!started) g_fetch_stage = 5;
        break;
      case 5:
        started = tuh_descriptor_get_configuration(daddr, 0, g_cfg_buf, 9,
                                                   devinfoFetchCb, 0);
        if (!started) {
          g_fetch_stage = 0;
          g_devinfo_ready = true;
        }
        break;
      case 6: {
        uint16_t len = g_cfg_total;
        if (len > sizeof(g_cfg_buf)) len = sizeof(g_cfg_buf);
        started = tuh_descriptor_get_configuration(daddr, 0, g_cfg_buf,
                                                   len, devinfoFetchCb, 0);
        if (!started) {
          g_fetch_stage = 0;
          g_devinfo_ready = true;
        }
        break;
      }
      default:
        g_fetch_stage = 0;
        break;
    }
    if (started) return;
  }
}

// Convert the fetched string descriptor to ASCII in dst.
static void devinfoStoreString(char *dst, tuh_xfer_t *xfer) {
  dst[0] = '\0';
  if (xfer->result != XFER_RESULT_SUCCESS) return;
  const uint8_t *desc = (const uint8_t *)g_fetch_buf;
  uint16_t total = xfer->actual_len;
  if (desc[0] < total) total = desc[0];
  if (total < 2) return;
  uint16_t n = (total - 2) / 2;
  if (n > 63) n = 63;
  for (uint16_t i = 0; i < n; i++) {
    uint16_t ch = g_fetch_buf[1 + i];
    dst[i] = (ch >= 0x20 && ch < 0x7F) ? (char)ch : '?';
  }
  dst[n] = '\0';
}

static void devinfoFetchCb(tuh_xfer_t *xfer) {
  (void)xfer;
  switch (g_fetch_stage) {
    case 1: // langid list: take the first language
      if (xfer->result == XFER_RESULT_SUCCESS && xfer->actual_len >= 4) {
        g_fetch_langid = g_fetch_buf[1];
      }
      g_fetch_stage = 2;
      break;
    case 2:
      devinfoStoreString(g_devinfo.manufacturer, xfer);
      g_fetch_stage = 3;
      break;
    case 3:
      devinfoStoreString(g_devinfo.product, xfer);
      g_fetch_stage = 4;
      break;
    case 4:
      devinfoStoreString(g_devinfo.serial, xfer);
      g_fetch_stage = 5;
      break;
    case 5: // config header: wTotalLength is at bytes 2-3
      if (xfer->result == XFER_RESULT_SUCCESS && xfer->actual_len >= 9) {
        g_cfg_total = (uint16_t)g_cfg_buf[2] | ((uint16_t)g_cfg_buf[3] << 8);
        g_fetch_stage = 6;
      } else {
        g_fetch_stage = 0;
        g_devinfo_ready = true;
        return;
      }
      break;
    case 6:
      if (xfer->result == XFER_RESULT_SUCCESS) {
        devinfoParseConfig(xfer->actual_len);
      }
      g_fetch_stage = 0;
      g_devinfo_ready = true;
      return;
    default:
      g_fetch_stage = 0;
      return;
  }
  devinfoFetchStart(g_devinfo_daddr);
}

// Walk the configuration descriptor and summarise its interfaces:
// for an unrecognised device this shows what it actually is (HID,
// vendor-specific, ...) even when it has no strings.
static void devinfoParseConfig(uint16_t len) {
  g_devinfo.iface_count = 0;
  g_devinfo.cfg_truncated = (g_cfg_total > len);
  uint16_t off = 0;
  while (off + 2 <= len) {
    uint8_t blen = g_cfg_buf[off];
    uint8_t btype = g_cfg_buf[off + 1];
    if (blen < 2) break;
    if (btype == 0x04 && blen >= 9 && g_cfg_buf[off + 3] == 0 &&
        g_devinfo.iface_count < 6) { // interface descriptor, alt 0
      HostIfaceInfo *it = &g_devinfo.ifaces[g_devinfo.iface_count++];
      it->num = g_cfg_buf[off + 2];
      it->eps = g_cfg_buf[off + 4];
      it->cls = g_cfg_buf[off + 5];
      it->sub = g_cfg_buf[off + 6];
      it->prot = g_cfg_buf[off + 7];
    }
    off += blen;
  }
}

// Runs on core1: starts a pending fetch (descriptor first, then the
// string chain, continued by devinfoFetchCb).
static void devinfoFetchTask() {
  if (!g_devinfo_fetch_req || g_fetch_stage != 0) return;
  g_devinfo_fetch_req = false;
  tusb_desc_device_t desc;
  if (tuh_descriptor_get_device_local(g_devinfo_daddr, &desc)) {
    g_devinfo.vid = desc.idVendor;
    g_devinfo.pid = desc.idProduct;
    g_devinfo.bcd_usb = desc.bcdUSB;
    g_devinfo.bcd_device = desc.bcdDevice;
    g_devinfo.cls = desc.bDeviceClass;
    g_devinfo.sub = desc.bDeviceSubClass;
    g_devinfo.prot = desc.bDeviceProtocol;
  }
  g_devinfo.manufacturer[0] = '\0';
  g_devinfo.product[0] = '\0';
  g_devinfo.serial[0] = '\0';
  g_devinfo.iface_count = 0;
  g_devinfo.cfg_truncated = false;
  g_fetch_langid = 0x0409;
  g_fetch_stage = 1;
  devinfoFetchStart(g_devinfo_daddr);
}

static const char *chipGuess(uint16_t vid, uint16_t pid) {
  switch (vid) {
    case 0x067B: // Prolific
      if ((pid & 0xFF0F) == 0x2303) return "Prolific PL2303 series";
      return "Prolific (VID match only)";
    case 0x0403:
      return "FTDI (VID match only)";
    case 0x10C4:
      return "Silicon Labs CP210x (VID match only)";
    case 0x1A86:
      return "WCH CH340/CH341/CH343 (VID match only)";
    default:
      break;
  }
  if (g_devinfo.cls == 0x02) return "standard CDC device (class match)";
  // Composite devices (device class EF) carry their function in the
  // interface classes: a CDC communications (02) or data (0A)
  // interface means a standard CDC device even when the device class
  // itself says nothing (e.g. YOKOGAWA CA500).
  for (uint8_t i = 0; i < g_devinfo.iface_count; i++) {
    uint8_t c = g_devinfo.ifaces[i].cls;
    if (c == 0x02 || c == 0x0A) {
      return "standard CDC device (interface class match)";
    }
  }
  return "unknown";
}

static void printDevInfo() {
  char line[96];
  Serial.println("USB serial device info:");
  snprintf(line, sizeof(line), "  VID:PID       %04X:%04X", g_devinfo.vid,
           g_devinfo.pid);
  Serial.println(line);
  Serial.print("  Manufacturer  ");
  Serial.println(g_devinfo.manufacturer[0] ? g_devinfo.manufacturer
                                           : "(none)");
  Serial.print("  Product       ");
  Serial.println(g_devinfo.product[0] ? g_devinfo.product : "(none)");
  Serial.print("  Serial        ");
  Serial.println(g_devinfo.serial[0] ? g_devinfo.serial : "(none)");
  snprintf(line, sizeof(line), "  USB / release %04X / %04X",
           g_devinfo.bcd_usb, g_devinfo.bcd_device);
  Serial.println(line);
  snprintf(line, sizeof(line), "  Class         %02X/%02X/%02X",
           g_devinfo.cls, g_devinfo.sub, g_devinfo.prot);
  Serial.println(line);
  for (uint8_t i = 0; i < g_devinfo.iface_count; i++) {
    const HostIfaceInfo &it = g_devinfo.ifaces[i];
    snprintf(line, sizeof(line),
             "  Interface %u     class %02X/%02X/%02X, %u endpoints",
             it.num, it.cls, it.sub, it.prot, it.eps);
    Serial.println(line);
  }
  if (g_devinfo.cfg_truncated) {
    Serial.println("  (configuration descriptor truncated)");
  }
  Serial.print("  Chip (guess)  ");
  Serial.println(chipGuess(g_devinfo.vid, g_devinfo.pid));
  Serial.print("  Status        ");
  Serial.println(SerialHost.mounted()
                     ? "recognised (CDC serial mounted)"
                     : "NOT recognised (no CDC driver matched)");
}

// Connect / disconnect event log (LOG ON), driven by the physical
// port status so it covers every device, recognised or not. The
// device-info block above is printed separately, once enumeration
// completes.
static void hostLogTask() {
  static bool was_attached = false;
  static uint32_t attach_since = 0;
  static bool fail_reported = false;
  bool attached = hostAttachedStable();
  uint32_t now = millis();
  if (attached && !was_attached) {
    attach_since = now;
    fail_reported = false;
    // If the device was already attached at power-up, enumeration
    // can complete (and the info block print) before this attach
    // edge is seen; don't re-arm the did-not-enumerate report for
    // info that already arrived for this attach.
    g_devinfo_consumed = g_last_devinfo_valid;
    if (logEnabled()) {
      Serial.println("USB serial: device connected");
    }
  } else if (!attached && was_attached) {
    if (logEnabled()) {
      if (g_last_devinfo_valid) {
        char line[96];
        snprintf(line, sizeof(line),
                 "USB serial: device disconnected (was VID:PID "
                 "%04X:%04X)",
                 g_last_devinfo.vid, g_last_devinfo.pid);
        Serial.println(line);
      } else {
        Serial.println("USB serial: device disconnected");
      }
    }
    g_last_devinfo_valid = false;
  }
  was_attached = attached;
  if (attached && !fail_reported && !g_devinfo_consumed &&
      (now - attach_since) >= HOST_RGB_RED_DELAY_MS) {
    fail_reported = true;
    if (logEnabled()) {
      Serial.println(
          "USB serial: device did not enumerate (no device info)");
    }
  }
}

// PL2303 plug/unplug events, set by the host callbacks (core1) and
// reported by the core0 loop so the CDC data channel stays clean:
// with LOG OFF nothing is printed here either. Connect/disconnect
// reporting lives in hostLogTask() above.
static volatile bool g_pl_mounted_event = false;
static volatile bool g_pl_umounted_event = false;

void loop() {
  if (g_pl_mounted_event) {
    g_pl_mounted_event = false; // connection is reported by the info block
  }
  if (g_devinfo_ready) {
    g_devinfo_ready = false;
    g_devinfo_consumed = true;
    g_last_devinfo = g_devinfo;
    g_last_devinfo_valid = true;
    if (logEnabled()) {
      printDevInfo();
    }
  }
  if (g_pl_umounted_event) {
    g_pl_umounted_event = false; // disconnect is reported by hostLogTask()
  }
  hostLogTask();

  usbtmcTask();
  usbtmcBridgeTask();

  if (usbtmcTriggerReceived()) {
    if (logEnabled()) {
      Serial.println("USBTMC: *TRG received, forwarding to UART");
    }
    if (!g_waiting && !g_cdc_streaming) {
      ensureSerial(convCfg()); // *TRG is USBTMC traffic: CONV settings
      SerialHost.write((const uint8_t *)"*TRG\n", 5);
      SerialHost.flush();
      hostLedActivity(millis());
    }
  }

  uartTask();
  ledPulseTask();
  hostLedTask();
  serialConsoleTask();
}

//--------------------------------------------------------------------+
// Core1: USB host stack (PIO-USB on the USB-A port)
//--------------------------------------------------------------------+

void setup1() {
  // configure pio-usb: defined in usbh_helper.h (pin_dp = GP12)
  rp2040_configure_pio_usb();

  // run host stack on controller (rhport) 1
  USBHost.begin(1);

  // Initial baud for the hosted serial device; the bridge's desired
  // line coding is pushed by pl2303ApplyTask() once mounted.
  SerialHost.begin(9600);
}

void loop1() {
  USBHost.task();
  pl2303ApplyTask();
  devinfoFetchTask();
}

//--------------------------------------------------------------------+
// TinyUSB host callbacks (run on core1)
//--------------------------------------------------------------------+

extern "C" {

// Invoked when a CDC-class (or CDC-API serial) device is mounted;
// for this bridge that means the PL2303 was plugged in.
void tuh_cdc_mount_cb(uint8_t idx) {
  SerialHost.mount(idx);
  g_pl_mounted_event = true;
}

// Invoked when the device is unmounted (unplugged).
void tuh_cdc_umount_cb(uint8_t idx) {
  SerialHost.umount(idx);
  g_pl_umounted_event = true;
}

// Invoked when any device finishes enumeration on the host port,
// whether or not a class driver recognised it: queue a device-info
// fetch for the debug log.
void tuh_mount_cb(uint8_t daddr) {
  g_devinfo_daddr = daddr;
  g_devinfo_ready = false;
  g_devinfo_fetch_req = true;
}

// Invoked when a device is removed: drop any pending info fetch.
void tuh_umount_cb(uint8_t daddr) {
  (void)daddr;
  g_devinfo_fetch_req = false;
  g_devinfo_ready = false;
}

} // extern "C"
