/* ALERT receiver: what the app's own modules share.
 *
 *   alert.c          entry/loop, keys, burst -> decode -> record, cfg
 *   alert_ui.c       every screen
 *   alert_log.c      SPI-flash ring log            (alert_log.h)
 *   alert_stn.c      station lookup                (alert_stn.h)
 *   alert_console.c  text console over USB CDC     (alert_console.h)
 *
 * Nothing outside those files includes this; the rest of the firmware sees
 * app/alert.h only. The types and the functions marked [spec] are the
 * contract of tools/alert/V2_SPEC.md section 2 and are frozen: change the
 * spec first. The rest are what the modules needed from each other when
 * alert.c was split, declared here rather than reached for through globals.
 *
 * Copyright 2026 cdomotor-g. Apache-2.0, like the egzumer base it lives in.
 */
#ifndef APP_ALERT_INT_H
#define APP_ALERT_INT_H

#ifdef ENABLE_ALERT

#include <stdbool.h>
#include <stdint.h>

#include "driver/keyboard.h"

// ---------------------------------------------------------------------------
// one decoded frame [spec]: 24 bytes, also the log payload

typedef struct {
	uint32_t epoch;          // UTC seconds if the clock was set, else 0
	uint32_t uptime_ms;      // ms since boot at squelch close
	uint16_t boot;           // boot counter (persisted by the log), 0 if no log
	uint16_t id;             // 13-bit ALERT address
	uint16_t value;          // 11-bit raw value
	uint8_t  fmt;            // ALERT_FMT_*
	uint8_t  flags;          // ALERTREC_*
	int8_t   rssi;           // dBm, peak during the burst
	int8_t   nf;             // dBm, averaged noise floor at the time
	uint16_t burst_ms;       // squelch-open duration
	uint32_t payload;        // the 32 decoded data bits (ALERT_DecodePayload32 input)
} AlertRecord_t;

// The log stores these raw, so the layout is part of the on-flash format.
_Static_assert(sizeof(AlertRecord_t) == 24, "AlertRecord_t is the 24-byte log payload");

// AlertRecord_t.flags
#define ALERTREC_POL_STD      0x01u    // framed idle-high (ALERT_POL_STANDARD)
#define ALERTREC_INV          0x02u    // decoded only with the bits complemented
#define ALERTREC_TABLE        0x04u    // the id is in the station table
#define ALERTREC_FRAME_SHIFT  4u       // <7:4> frame index within its burst, 0-15
#define ALERTREC_FRAME(f)     ((uint8_t)((f) >> ALERTREC_FRAME_SHIFT))

// ---------------------------------------------------------------------------
// settings (V2_SPEC section 5), persisted in gEeprom.ALERT_CFG by alert.c

enum {
	ALERT_SPK_OFF = 0,      // speaker path always off
	ALERT_SPK_SQL,          // on only while the squelch is open
	ALERT_SPK_ON,           // always on (listen to the channel)
};

// LAYOUT: how the readings fill the screen, in the order KEY_2 steps through
// them - fewest and biggest first.
enum {
	ALERT_LAYOUT_BIG = 0,   // one reading, its value in digits twice the frequency's size
	ALERT_LAYOUT_TWO,       // two readings, values in the frequency digits
	ALERT_LAYOUT_CLASSIC,   // three readings, two rows each: the first layout
	ALERT_LAYOUT_LIST,      // six readings, one row each
	ALERT_LAYOUT_N
};
#define ALERT_LAYOUT_DEFAULT ALERT_LAYOUT_BIG

typedef struct {
	bool    voice;          // VOICE: read new readings out loud
	uint8_t speaker;        // SPEAKER: ALERT_SPK_*
	uint8_t layout;         // LAYOUT: ALERT_LAYOUT_*
	bool    csv;            // CSV OUT: CSV lines on USB / UART
	bool    log;            // LOG: append to the SPI-flash log when it is usable
	bool    show_unknown;   // UNKNOWN: show addresses not in the station table
	bool    confirm;        // CONFIRM: require the same reading twice in one burst
	bool    gate;           // SQ GATE: a burst must peak well over the floor to count
	uint8_t snr_req;        // SNR REQ: dB over the noise floor a burst needs to decode
	uint8_t sq_delay;       // SQ DELAY: the chip's squelch-open delay, REG_4E<13:11>, 0-7
	bool    debug;          // DEBUG: D heartbeat and raw A lines
	uint8_t polarity;       // ALERT_POL_*: framing tried by the decoder (ANY normally)
	uint8_t adc_pin;        // census choice, ALERTADC_PIN_*
	bool    adc_pa8;        // ... and whether it needs PA8 on
	bool    adc_ok;         // that choice has decoded: no census at entry
} AlertCfg_t;

extern AlertCfg_t gAlertCfg;             // [spec] defined in alert.c

#define ALERT_SNR_MIN      6u
#define ALERT_SNR_MAX      20u
#define ALERT_SNR_DEFAULT  12u
#define ALERT_SQD_MAX      7u
#define ALERT_SQD_DEFAULT  5u      // what BK4819_SetupSquelch writes, and every build before this one

// ---------------------------------------------------------------------------
// alert.c exports

int8_t   ALERT_NoiseFloor(void);         // [spec] averaged NF, dBm
int8_t   ALERT_Rssi(void);               // [spec] instantaneous, dBm
bool     ALERT_SquelchOpen(void);        // [spec]
uint32_t ALERT_Epoch(void);              // [spec] UTC seconds, 0 if unset
void     ALERT_SetEpoch(uint32_t epoch); // [spec] RAM only: lost on reboot
uint8_t  ALERT_HistoryCount(void);       // [spec] RAM ring, newest first
const AlertRecord_t *ALERT_History(uint8_t back);   // [spec] NULL past the end
void     ALERT_Emit(const char *line);   // [spec] one line out (USB CDC; see alert.c)
void     ALERT_SettingsChanged(void);    // [spec] persist gAlertCfg at the next quiet moment

uint32_t ALERT_UptimeMs(void);           // ms since boot, 10 ms steps
uint16_t ALERT_Bursts(void);             // qualifying bursts since boot
uint32_t ALERT_Decodes(void);            // frames delivered since boot (never reset)
int16_t  ALERT_LastPeak(void);           // peak RSSI of the last qualifying burst
void     ALERT_RequestRedraw(void);      // redraw the screen at the next quiet moment

// Where the app is: settling the RSSI floor, running the census, receiving.
enum { ALERT_ENTRY_SETTLE = 0, ALERT_ENTRY_CENSUS, ALERT_ENTRY_RUN };
uint8_t  ALERT_EntryState(uint8_t *secsLeft);   // *secsLeft set while SETTLE (may be NULL)

// The ADC route: census result and burst confirmation.
enum { ALERT_ADC_UNTESTED = 0, ALERT_ADC_OFF, ALERT_ADC_CONFIRM, ALERT_ADC_ON, ALERT_ADC_REJECT };
uint8_t  ALERT_AdcState(void);
bool     ALERT_CensusPending(void);      // requested, or running now
const char *ALERT_AudName(void);         // census pin: "NONE", "PA4", "PA4B", "PB1"

// Settings rows, shared by the settings view and the console, in the order
// both list them: the ones changed in the field first, the diagnostics last.
// Names are at most 9 characters, values at most 8 (the settings row is 9 + 9).
//
// ALERT_SetStep: +1 UP, -1 DOWN. While APP_RunAlert runs it takes effect at
// once, receiver included. Outside the app (the console from app.c's slice)
// it never touches the BK4819 or the speaker: the rows that would - FREQ,
// SQL LEVEL, CENSUS - return false and change nothing, as does a read-only
// row, and SPEAKER changes the setting only. It saves nothing: follow it with
// ALERT_SettingsChanged, which in the app saves at the next quiet moment and
// outside it (nothing else there would) at once.
uint8_t     ALERT_SetCount(void);
const char *ALERT_SetName(uint8_t row);
void        ALERT_SetValue(uint8_t row, char *out);   // out: >= 9 bytes
bool        ALERT_SetStep(uint8_t row, int dir);      // false: not changed (see above)
// Whether the settings screen lists the row. The console has every row; the
// screen leaves out MDM MODE (it only ever reads ADC) and VOICE in a build
// without the voice prompts, where it would do nothing.
bool        ALERT_SetOnScreen(uint8_t row);
// SET <name> <value> (the console): the row straight to that value, spelt as
// ALERT_SetValue gives it ('_' for a space, either case), numbers in the
// row's own units - FREQ MHz goes to the nearest 12.5 kHz channel. Nothing
// changes unless the whole value is valid; a change is saved and sent as one
// EVT SET, the receiver retuned once. NULL when done (or already so), else
// the console's ERR reason: ARGS (no such value for this row), RANGE,
// READONLY or NOTINAPP (as ALERT_SetStep refuses outside the app).
const char *ALERT_SetTo(uint8_t row, const char *value);
// A row MENU acts on at once rather than opening for a change (SEND).
bool        ALERT_SetIsAction(uint8_t row);
// A row that only shows something (BUILD, MDM MODE): MENU does not open it.
bool        ALERT_SetReadOnly(uint8_t row);
// A whole number typed into a fixed count of places (TX ID, TX VALUE: 4), else 0.
uint8_t     ALERT_SetDigits(uint8_t row);

// True when [addr, addr + len) of the SPI flash reads all 0xFF, every byte
// (alert_log.c). The log and the station table read a region through with
// it before their first write, so the FOREIGN rule (V2_SPEC 8) is not just a
// sample of sector heads.
bool        ALERT_FlashBlank(uint32_t addr, uint32_t len);

// CSV (V2_SPEC 6), shared with the console so its CSV HDR and LOG DUMP match
// what the app emits. Every line is at most ALERT_LINE_MAX characters, CRLF
// included.
#define ALERT_LINE_MAX 200u
// The HDR block, on USB (and the UART while the app runs), whatever CSV OUT says.
void    ALERT_CsvHeader(void);
// One record in the DEC layout, "<type>,<seq>,<epoch>,...,<payload_bin>\r\n":
// type "DEC" or "LOG", seq as the log gave it. out: >= ALERT_LINE_MAX + 1
// bytes. Returns the length. Usable outside the app.
uint8_t ALERT_FormatRecord(char *out, const char *type, uint32_t seq, const AlertRecord_t *r);

// ---------------------------------------------------------------------------
// test transmission (the console's TX, docs/ALERT_SERIAL.md 7.3)

typedef struct {
	uint16_t id;          // ALERT address, 0-8191
	uint16_t value;       // 0-2047
	uint8_t  fmt;         // ALERT_FMT_ABF or ALERT_FMT_EIF
	uint8_t  copies;      // frames in the burst, 1-4
	uint16_t lead_ms;     // preamble, 100-1000 ms
	uint8_t  power;       // ALERT_TX_PWR_VFO, or an OUTPUT_POWER_LOW1..HIGH level; set when
	                      // sent to the level that went out (OUTPUT_POWER_USER included)
	uint16_t ms;          // set when sent: the burst's length on air
	uint32_t txf;         // 0: send on FREQ_MHZ; else the frequency to send on, 10 Hz units,
	                      // a 12.5 kHz channel in 130-174 MHz (ALERT_FreqParse). Never saved.
	uint32_t freq;        // set when sent: the frequency it went out on, in 10 Hz units
	uint32_t rx;          // set when sent: FREQ_MHZ, where the app listened before and after
} AlertTxReq_t;

#define ALERT_TX_PWR_VFO 0xFFu   // the power the VFO is set to, as PTT would use

// The level's name as the console writes it: LOW1..LOW5, MID, HIGH, USER.
const char *ALERT_TxPowerName(uint8_t level);
// The level a console word names (LOW1..LOW5, MID, HIGH), or ALERT_TX_PWR_VFO.
uint8_t     ALERT_TxPowerParse(const char *word);

// A frequency in MHz as SET FREQ_MHZ and TX's TXF= take it: to the nearest
// 12.5 kHz channel, then 130-174 MHz. NULL and *f (10 Hz units), or ARGS or RANGE.
const char *ALERT_FreqParse(const char *mhz, uint32_t *f);

// One burst on the frequency the app listens on (or on req->txf, the receiver
// returning to FREQ_MHZ straight after), then back to receiving, and
// an EVT TX line. Blocks for the whole burst: lead_ms + 133 ms a copy + 30.
// NULL when sent (req->ms, req->freq filled in); otherwise the console's ERR reason:
// NOTINAPP (outside the app), RANGE, BUSY (the squelch is open: the channel
// is in use; with txf, the listening channel or the txf one), WAIT (under 2 s
// since the last one ended), LOCKED (the radio's own TX rules refuse the
// frequency sent on, or the VFO is not FM), BATT (battery too low or too high
// to transmit). req->power picks the transmit power.
const char *ALERT_Transmit(AlertTxReq_t *req);
// The settings view's test burst (rows TX ID, TX VALUE, TX FORMAT, SEND):
// ALERT_SendTest sends it, NULL or the ERR word; ALERT_TxFormat is TX FORMAT,
// also what the TX console command sends when it names no format.
const char *ALERT_SendTest(void);
uint8_t     ALERT_TxFormat(void);

// ---------------------------------------------------------------------------
// alert_ui.c

enum { ALERT_VIEW_MAIN = 0, ALERT_VIEW_SETTINGS, ALERT_VIEW_DETAIL };

void    ALERTUI_Draw(void);                      // [spec] current view, then blit
void    ALERTUI_Key(KEY_Code_t key, bool held);  // [spec] UI-level keys
void    ALERTUI_Tick10ms(void);                  // [spec] marquee, idle snap-back
void    ALERTUI_DrawStatus(void);                // status line only (every 100 ms)
// The squelch has just opened: RX into the header's marker field (unless +N
// holds it) and that line alone blitted, ~1.4 ms. alert.c calls it before a
// burst's sampling starts; everything else waits for the squelch to shut.
void    ALERTUI_MarkRx(void);
uint8_t ALERTUI_View(void);                      // ALERT_VIEW_*
void    ALERTUI_Reset(void);                     // app entry: main view, top of the list
// What a key just did ("SPEAKER: ON"), for 1.5 s in big letters in a bar
// over the bottom two rows: at most 16 characters. ALERTUI_NoteRow says a
// settings row and its value so.
void    ALERTUI_Note(const char *s);
void    ALERTUI_NoteRow(uint8_t row);
// The entry the list (or the detail view) is on, as entries back from the
// newest in the list's own source (the log when usable, else ALERT_History):
// 0 = the top. alert.c keeps EXIT and KEY_0 on the list, and asks this so that
// EXIT on a scrolled list is forwarded to ALERTUI_Key (snap back to the top)
// instead of leaving, and KEY_0 replays the selected entry. 0 at the top even
// when UNKNOWN=HIDE skips the newest records there (the replay skips them too).
uint32_t ALERTUI_Selected(void);

#endif // ENABLE_ALERT

#endif
