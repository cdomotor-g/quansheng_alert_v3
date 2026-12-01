# Carrier offset ("fingerprint") on the V3 radio: can it be done?

Written 1 December 2026. The ask: show, against each burst on Flood-Net's
Quansheng serial view, how far its carrier sits off the channel centre (the
carrier offset, in hertz), and name the transmitter it most likely came from
by matching that against the offsets Flood-Net already has on record.

## Short answer

**Not today, and not certainly ever on an unmodified radio.** The radio has
no measurement of a burst's carrier offset now: the `BST` and `DEC` lines
(docs/ALERT_SERIAL.md §5.2–5.3) carry levels, length and bits, nothing about
frequency. There are two routes that might give one. Each needs an
afternoon's bench test before any real work is worth doing:

| Route | Hardware change | Likely precision | Cost to the decode | Verdict |
|---|---|---|---|---|
| **A. The chip's own frequency counter** | none | unknown; the stock scanner treats readings within 1 kHz as "the same" | the radio cannot decode while it counts (0.2 s at least) | bench test first; may be too coarse |
| **B. The audio's DC level, on a soldered wire** | one wire inside the radio | probably good (tens of Hz) | none | works in principle; needs a hardware mod per radio |

The matching half, in Flood-Net, is the easy part: the fingerprints and the
method to compare against them already exist (below).

## What the radio has now

- **The decode does not use sampled audio.** Bits come from the radio chip's
  (BK4829's) built-in data decoder. The software decoder in `App/app/alert_adc.c`
  samples audio on the processor's ADC pins, but neither candidate pin carries
  the receiver's audio on a stock radio (X1_PLAN.md §5: PB1 sits at a driven
  ~0.63 V of unknown purpose; PA4 needs a capacitor added from the chip's
  audio-out pin, EARO).
- **The chip has a frequency counter.** It is the one behind the stock "scan
  to copy another radio's frequency" feature: `BK4819_EnableFrequencyScan`
  (REG_32), result in REG_0D/0E in 10 Hz steps (`App/driver/bk4829.c`,
  `App/app/scanner.c`). Two catches: it is a separate mode, so the radio
  is not receiving while it counts, and the shortest count is 0.2 s. The stock
  scanner calls three readings within 100 steps (1 kHz) of each other a
  match, which says nothing good about how repeatable a single count is.
- **Nothing else found.** The chip's automatic frequency control (AFC, REG_73)
  must measure the error to correct it, but no register that reads that value
  back is documented. A register dump while a known carrier is on air could
  find one; that is guesswork until tried.

## Route A: the frequency counter, no hardware change

How it would work: when the squelch opens, let the data decoder have the
preamble and the frame as now; on bursts that are long enough (a repeater's
copy, `N=` copies, or a long preamble), switch to the counter for 0.2 s,
read REG_0D/0E, switch back. Or a "fingerprint mode" that counts instead of
decoding: no address, but an offset for every burst.

What decides it, on the bench (a second radio sending `TX` bursts, this one
listening):

1. **Repeatability.** Count the same steady carrier 20 times. A spread of
   ±20 Hz or better is usable (Flood-Net's base stations agree to about
   ±20 Hz burst to burst). ±100 Hz or worse is not: transmitters on one
   channel are often only 50–100 Hz apart.
2. **The AFSK.** Count a carrier carrying ALERT tones, not a plain one. The
   tones should average out; check that they do.
3. **Sharing a burst.** Count during the last 0.2 s of a long burst (for
   example `TX ... LEAD=1000`) after the decoder has its frame. Does the frame
   still decode, and does the receiver come back cleanly?

A test build for this is about a day's work: a console command, say
`CFO COUNT`, that runs one count and prints the result, plus a `CFO` field on
`BST` when it is switched on.

## Route B: the audio's DC level, one wire

An FM receiver's discriminator output carries the carrier's offset as a
steady (DC) shift: centred carrier, no shift; 500 Hz high, a fixed shift up.
The AFSK tones ride on top and average out over a burst.

- **The wire.** From the chip's audio output (EARO, pin 8 on DS-BK4829-E01)
  to PA4, **without** the 100 nF capacitor X1_PLAN.md suggests: a capacitor
  blocks exactly the DC this needs. Check the pin's voltage swing fits the
  processor's 0–3.3 V input first.
- **The firmware.** Receive in the RAW profile (`BK4819_EnterRaw`: the 300 Hz
  high-pass filter off, AFC off), which this build already has behind
  `ENABLE_BYP_RAW_DEMODULATORS`. `alert_adc.c` already keeps each burst's
  mean on the chosen pin (`sum` in `Chan_t`), so the offset is the burst's
  mean minus the idle (no-carrier) level, times a scale.
- **The scale, on the bench.** Retune the receiver 1 kHz either side of a
  steady carrier and read the shift; that gives counts per hertz, and the
  radio can do it by itself. (`FREQ_MHZ` snaps to 12.5 kHz channels today, so
  a test build needs a finer step for this.)

Each radio that should fingerprint needs the mod.
The decode keeps using the chip's own decoder as now.

## The radio's own error

A V3's reference crystal is itself a few parts per million off: a few hundred
hertz at 150 MHz, moving with temperature. Flood-Net already handles this for
its RTL-SDR base stations (`db/migrations/0075_transmitter_drift.sql` in
MegaNet): it measures every transmitter against the others the same receiver
heard. The radio can do the same. Its decoded bursts from transmitters with
an offset on record give its own error, the median of (measured − on record),
which comes off every burst. Two or three known transmitters heard in the last
hour are enough. No lab calibration is needed.

## The matching, in Flood-Net

Already in place in MegaNet:

- **Offsets on record.** Base stations running RPi ALERT 0.14 or later
  measure each legacy burst's offset (`reception.cfo_hz`). It is kept for
  good in `reception_hourly`/`reception_daily`, and per transmitter per day in
  `carrier_daily` (`0077`, `roll_up_carriers_day()`; docs/signal-routes.md
  "Whose carrier").
- **What an offset names.** It is the **last transmitter's** carrier, not the
  station's (0075, decision 1). When the radio listens on a repeater's
  output, every relayed burst carries that repeater's offset. So a match names
  the station only for bursts heard direct. For relayed ones it names the
  repeater, which is still worth knowing.
- **Matching rule.** Flood-Net uses a ±30 Hz window per carrier, and treats
  two carriers within 60 Hz as one. A Quansheng match would be: offset
  (less the radio's own error) within 30 Hz of exactly one transmitter on
  record for that channel is a name; two or more is "one of these"; none is
  "not on record".

Where it pays off most: a burst that did not decode (`BST` with no `DEC`) gets
a likely name, and a decoded address whose carrier does not match its
station's shows a corrupted copy or someone else on that address.

## Next steps, in order

1. **Bench test of route A** (test build, then about an hour with two V3
   radios). Settles whether a radio with no changes can do it.
2. If A is too coarse: **decide on route B** (it needs a wire soldered in each
   radio that should fingerprint).
3. Then the feature: a `cfo_hz` field on `BST`/`DEC` (schema bump,
   docs/ALERT_SERIAL.md), Flood-Net's `quansheng.js` parsing it, the offset on
   each burst in the serial view, and the match against `carrier_daily`.
