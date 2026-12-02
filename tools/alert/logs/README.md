# SQ_DELAY test, 2026-12-02

Radio: UV-K5 V3, firmware 8fb3a055 (main, with 000a540), FREQ_MHZ 151.5750,
SQL_LEVEL 2.0, CSV_OUT ON, DEBUG ON, SQ_GATE OFF. 15 minutes at each setting,
run back to back from 16:22 to 17:07 local. Every line is stamped HH:MM:SS.mmm.

| File | SQ_DELAY | Bursts heard | Decoded | Cut short (no frame, under 50 bits) | Frames not in table |
|---|---|---|---|---|---|
| sqdelay-5.log | 5 | 26 | 4 (15%) | 9 | 3 of 4 |
| sqdelay-2.log | 2 | 43 | 21 (49%) | 16 | 18 of 21 |
| sqdelay-0.log | 0 | 31 | 16 (52%) | 12 | 14 of 16 |

Lead-in = X-line `pos` x 3.33 ms, shortest frame position in each decoded burst.
- SQ_DELAY 5: 53 to 127 ms, median 78 (4 frames).
- SQ_DELAY 2: 43 to 160 ms, median 107 (21 frames).
- SQ_DELAY 0: 47 to 166 ms, median 73 (16 frames).

Station 1783 (reports at :05 each minute): 9, 11 and 8 bursts fell at :03 to
:07; decoded 0, 4 and 3. (The 1783 frames themselves: 0, 3 and 3.)

## What it shows
- SQ_DELAY 5 decoded almost nothing in this window and never got 1783. Both 2
  and 0 decode about half of what they hear.
- 2 and 0 are close (21 vs 16 decoded). 2 has the most decodes. The cut-short
  share is about the same for all three (35%, 37%, 39%).
- "Not in the station table" is high at every setting, but it is not noise:
  the same eight or so addresses (1764-1796, e.g. 1783, 1795, 1796) repeat,
  several on a fixed schedule, and their frames decode with the usual
  payload shape. They look like real stations missing from the radio's table
  (it holds SPI MegaNet stations). Counted strictly as asked, the rate is
  75%, 86% and 88%, but no new junk addresses appeared as the delay dropped.
- Caveat: one 15-minute run per setting, in order, so the traffic differed
  between runs (26, 43, 31 bursts heard). Treat the ranking as indicative.

## Recommendation
Leave SQ_DELAY at 2: most decodes, no rise in junk. A repeat of 2 against 0
at the same time of day would settle it. The radio was left at SQ_DELAY 2.
After the reflash FREQ_MHZ had reset to 400.0000; it was set back to 151.5750.
