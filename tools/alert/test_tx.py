#!/usr/bin/env python3
"""The TX console command's burst, end to end on the host.

What the radio sends for `TX <id> <value>` is built here exactly as the
firmware builds it (ALERT_EncodeWords and ALERT_TxBit in
App/app/alert_decode.c, the tone words and bit timing of ALERT_Transmit in
App/app/alert.c), turned into audio, and run through simdemod.py's bit-exact
model of the radio's own demodulator. Each burst must decode the way every
field station's does - polarity STD, bits inverted - and to the id and value
that were sent, with and without noise.

The C side has its own checks (tools/alert/test_decode.c section 14: the
frames against three bursts captured off air). This one covers what C cannot
check on the host: the tones and the timing.

    python3 tools/alert/test_tx.py
"""
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import alertmon as m       # noqa: E402  (decode_payload32, crc6: the decoder's Python port)
import simdemod as sd      # noqa: E402  (the radio's demodulator, operation for operation)

ABF, EIF = 1, 2
MARK_HZ, SPACE_HZ = 1300, 2100     # ALERT_TX_MARK_HZ / ALERT_TX_SPACE_HZ: line 1 / line 0


def encode_words(fmt, a, d):
    """ALERT_EncodeWords."""
    if a > 8191 or d > 2047:
        return None
    if fmt == ABF:
        return [(a & 0x3F) | 0x40, ((a >> 6) & 0x3F) | 0x40,
                ((a >> 12) & 1) | ((d & 0x1F) << 1) | 0xC0, ((d >> 5) & 0x3F) | 0xC0]
    if fmt == EIF:
        r = m.crc6((a << 11) | d, 24)
        w3 = (d >> 9) & 0x03
        for j in range(6):
            w3 |= ((r >> (5 - j)) & 1) << (2 + j)
        return [(a & 0x3F) | 0xC0, ((a >> 6) & 0x7F) | ((d & 1) << 7), (d >> 1) & 0xFF, w3]
    return None


def tx_bits(words, copies=1, lead_ms=300, gap=0, trail=9):
    """ALERT_TxLength and ALERT_TxBit, in line sense (1 = mark = 1300 Hz)."""
    lead = (lead_ms * 3 + 5) // 10
    frame = []
    for w in words:
        frame += [0] + [(w >> i) & 1 for i in range(8)] + [1]
    bits = [1] * lead
    for c in range(copies):
        if c:
            bits += [1] * gap
        bits += frame
    return bits + [1] * trail


def tone_hz(hz):
    """What the BK4819's TONE1 generator really makes for TONE_WORD(hz):
    the word is (hz * 1353245 + 2^16) >> 17, so one step is ~0.0969 Hz."""
    word = (hz * 1353245 + (1 << 16)) >> 17
    return word * 131072.0 / 1353245.0


def afsk(bits, fs=sd.ADC_FS, amp=900, noise=0.0, seed=1, rate_ppm=0):
    """Continuous phase, the frequency changed at each bit edge as the
    firmware's register write does; edges on the SysTick grid (exactly 1/300
    s, scaled by a clock error in ppm), not rounded to whole samples."""
    rnd = random.Random(seed)
    bit_s = (1.0 / 300.0) * (1.0 + rate_ppm * 1e-6)
    f = {1: tone_hz(MARK_HZ), 0: tone_hz(SPACE_HZ)}
    out, phase, t = [], 0.0, 0.0
    n_samples = int(len(bits) * bit_s * fs)
    for i in range(n_samples):
        t = i / fs
        b = bits[min(int(t / bit_s), len(bits) - 1)]
        v = amp * math.sin(phase)
        if noise:
            v += rnd.gauss(0.0, amp * noise)
        s = int(round(2048 + v))
        out.append(0 if s < 0 else (4095 if s > 4095 else s))
        phase = (phase + 2.0 * math.pi * f[b] / fs) % (2.0 * math.pi)
    return out


def radio_hears(samples):
    """The radio's demodulator (2100 Hz = 1, as alert_adc.c has it), then the
    decoder's scan with the bits complemented and STD framing (idle 1): the
    pol=STD inv=1 decode real stations give."""
    spb = sd.ADC_FS // 300
    got = sd.demod(samples, sd.inc_for(2100.0), sd.inc_for(1300.0), 16, spb)
    inv = [b ^ 1 for b in got]
    std = sd.scan_bits(inv, polarity=0)
    neg_plain = sd.scan_bits(got, polarity=1)
    return std, neg_plain


fails = 0


def check(what, ok):
    global fails
    print('%-66s %s' % (what, 'pass' if ok else 'FAIL'))
    if not ok:
        fails += 1


def main():
    # 1. the encoder is the decoder's inverse
    bad = 0
    for a in range(0, 8192, 97):
        for d in range(0, 2048, 89):
            for fmt in (ABF, EIF):
                w = encode_words(fmt, a, d)
                payload = 0
                for k in range(4):
                    for i in range(8):
                        payload |= ((w[k] >> i) & 1) << (31 - (8 * k + i))
                got = m.decode_payload32(payload)
                if not got or got[1] != a or got[2] != d:
                    bad += 1
    check('encode_words -> decode_payload32 round trip', bad == 0)
    check('encode_words refuses id 8192 and value 2048',
          encode_words(ABF, 8192, 1) is None and encode_words(EIF, 1, 2048) is None)

    # 2. the generator's tones are within a hair of the nominal ones
    check('TONE_WORD(1300) within 0.1 Hz', abs(tone_hz(1300) - 1300) < 0.1)
    check('TONE_WORD(2100) within 0.1 Hz', abs(tone_hz(2100) - 2100) < 0.1)

    # 3. clean bursts, both formats, one and several copies
    for fmt, a, d, copies in ((ABF, 4321, 1234, 1), (EIF, 6129, 1599, 1), (ABF, 2088, 143, 3),
                              (ABF, 0, 0, 1), (ABF, 8191, 2046, 2), (EIF, 5000, 2047, 1)):
        std, neg = radio_hears(afsk(tx_bits(encode_words(fmt, a, d), copies)))
        want = [(['', 'ABF', 'EIF'][fmt], a, d)] * copies
        got = [(f[0], f[1], f[2]) for f in std]
        check('%s %d=%d x%d: decodes STD inverted, every copy' % (['', 'ABF', 'EIF'][fmt], a, d, copies),
              got == want)
        check('%s %d=%d x%d: and not as NEG plain (that is not the stations\' sense)'
              % (['', 'ABF', 'EIF'][fmt], a, d, copies), neg == [])

    # 4. the shortest preamble the command takes still leaves the decoder its
    #    12 idle bits, and a SysTick clock off by 1% does not matter
    std, _ = radio_hears(afsk(tx_bits(encode_words(ABF, 1111, 222), lead_ms=100)))
    check('LEAD=100 still decodes', [(f[1], f[2]) for f in std] == [(1111, 222)])
    for ppm in (-10000, 10000):
        std, _ = radio_hears(afsk(tx_bits(encode_words(ABF, 1111, 222)), rate_ppm=ppm))
        check('bit clock %+d%%: still decodes' % (ppm // 10000), [(f[1], f[2]) for f in std] == [(1111, 222)])

    # 5. noise: as a weak signal would arrive
    ok = 0
    for seed in range(20):
        std, _ = radio_hears(afsk(tx_bits(encode_words(ABF, 4321, 1234)), noise=0.5, seed=seed))
        ok += [(f[1], f[2]) for f in std] == [(4321, 1234)]
    check('noise at half the tone amplitude: %d/20 decode' % ok, ok >= 18)

    print('\n%s (%d failure%s)' % ('FAILED' if fails else 'all tests passed', fails, '' if fails == 1 else 's'))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
