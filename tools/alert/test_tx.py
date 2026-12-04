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

It also checks the command's arguments (section 6 below): the firmware's own
parsing code - CmdTx and its helpers in App/app/alert_console.c,
ALERT_FreqParse and ALERT_TxPowerParse in App/app/alert.c - is cut out of the
source, compiled on the host with stubs for the radio, and fed command lines.
So TXF='s rounding and ranges, the other arguments' ranges and the OK,TX
line's fields are the firmware's, not a copy of them. Needs a C compiler
(cc, or $CC); without one that part is skipped and says so.

    python3 tools/alert/test_tx.py
"""
import math
import os
import random
import re
import shutil
import subprocess
import sys
import tempfile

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
        r = m.eif_fcs(a, d)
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


HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))


def c_function(src, name):
    """The whole definition of C function `name` in src, found by its
    signature at the start of a line and cut at its matching closing brace."""
    m = re.search(r'^[A-Za-z_][^;{}()]*\b%s\([^;{]*\)\s*\{' % re.escape(name), src, re.M)
    if not m:
        raise LookupError(name)
    depth, i = 0, m.end() - 1
    while True:
        depth += {'{': 1, '}': -1}.get(src[i], 0)
        i += 1
        if depth == 0:
            return src[m.start():i]


def c_lines(src, pattern):
    """Every line of src matching the regex: #defines and tables."""
    return '\n'.join(re.findall(r'^.*%s.*$' % pattern, src, re.M))


# The radio for CmdTx: ALERT_Transmit's argument checks only (the range line
# of App/app/alert.c, cut out below), then what a sent burst reports. The
# listening frequency is FREQ_MHZ 151.5000; the burst's length is the plan's.
TX_HARNESS = r"""
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

enum { ALERT_FMT_ABF = 1, ALERT_FMT_EIF = 2 };
enum { OUTPUT_POWER_USER = 0, OUTPUT_POWER_LOW1, OUTPUT_POWER_LOW2, OUTPUT_POWER_LOW3,
       OUTPUT_POWER_LOW4, OUTPUT_POWER_LOW5, OUTPUT_POWER_MID, OUTPUT_POWER_HIGH };
#define ALERT_TX_PWR_VFO 0xFFu
%(defines)s
%(typedef)s

static void Say(const char *fmt, ...)
{
	char    b[104];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(b, sizeof(b), fmt, ap);
	va_end(ap);
	fputs(b, stdout);
}
static void Err(const char *why) { Say("ERR,%%s\r\n", why); }

%(kTxPower)s
%(TxPowerName)s
%(TxPowerParse)s
%(Fixed)s
%(FreqParse)s

const char *ALERT_Transmit(AlertTxReq_t *q)
{
	const uint32_t rx = 15150000u;
	if (q->id > 8191u || q->value > 2047u || !q->copies || q->copies > 4u ||
	    q->lead_ms < 100u || q->lead_ms > 1000u ||
	    (q->power != ALERT_TX_PWR_VFO && (q->power < OUTPUT_POWER_LOW1 || q->power > OUTPUT_POWER_HIGH)) ||
	    (q->txf && (q->txf < FREQ_MIN || q->txf > FREQ_MAX || q->txf %% 1250u)))
		return "RANGE";
	if (q->power == ALERT_TX_PWR_VFO)
		q->power = OUTPUT_POWER_LOW5;
	q->ms   = (uint16_t)((((q->lead_ms * 3u + 5u) / 10u + 40u * q->copies + 9u) * 10u + 1u) / 3u);
	q->freq = q->txf ? q->txf : rx;
	q->rx   = rx;
	return NULL;
}

static uint8_t ALERT_TxFormat(void) { return ALERT_FMT_ABF; }   /* TX FORMAT as it starts */

%(HexVal)s
%(Num)s
%(Tok)s
%(Is)s
%(CmdTx)s

int main(void)
{
	char line[128];
	while (fgets(line, sizeof line, stdin)) {
		line[strcspn(line, "\r\n")] = 0;
		for (char *c = line; *c; c++)
			if (*c >= 'a' && *c <= 'z')
				*c = (char)(*c - 32);       /* the console upper-cases each line */
		CmdTx(line);
		fflush(stdout);
	}
	return 0;
}
"""


def build_cmdtx(tmp):
    """CmdTx and the helpers it calls, out of the firmware's own sources,
    compiled with TX_HARNESS. The path to the program, or None without a C
    compiler."""
    cc = os.environ.get('CC') or shutil.which('cc') or shutil.which('gcc')
    if not cc:
        return None
    con = open(os.path.join(REPO, 'App/app/alert_console.c')).read()
    alr = open(os.path.join(REPO, 'App/app/alert.c')).read()
    hdr = open(os.path.join(REPO, 'App/app/alert_int.h')).read()
    tdef = re.search(r'typedef struct \{[^}]*\} AlertTxReq_t;', hdr).group(0)
    # The range check of the real ALERT_Transmit must be the harness's: the
    # same RANGE condition, or this test is checking a copy that has drifted.
    real = c_function(alr, 'ALERT_Transmit')
    rng = re.search(r'if \(!ALERT_EncodeWords\(q->fmt, q->id, q->value, plan.words\) \|\|(.*?)\)\s*return "RANGE";',
                    real, re.S)
    if not rng:
        raise LookupError('ALERT_Transmit range check')
    ours = re.search(r'q->value > 2047u \|\|(.*?)\)\s*return "RANGE";', TX_HARNESS, re.S).group(1)
    norm = lambda x: re.sub(r'\s+', '', x.replace('%%', '%'))
    if norm(rng.group(1)) != norm(ours):
        raise AssertionError('ALERT_Transmit range check changed: update TX_HARNESS in test_tx.py')
    src = TX_HARNESS % {
        'defines': c_lines(alr, r'#define FREQ_M(?:IN|AX)\b'),
        'typedef': tdef,
        'kTxPower': c_lines(alr, r'kTxPower\[\] ='),
        'TxPowerName': c_function(alr, 'ALERT_TxPowerName'),
        'TxPowerParse': c_function(alr, 'ALERT_TxPowerParse'),
        'Fixed': c_function(alr, 'Fixed'),
        'FreqParse': c_function(alr, 'ALERT_FreqParse'),
        'HexVal': c_function(con, 'HexVal'),
        'Num': c_function(con, 'Num'),
        'Tok': c_function(con, 'Tok'),
        'Is': c_function(con, 'Is'),
        'CmdTx': c_function(con, 'CmdTx'),
    }
    c = os.path.join(tmp, 'cmdtx.c')
    exe = os.path.join(tmp, 'cmdtx')
    open(c, 'w').write(src)
    subprocess.run([cc, '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function', c, '-o', exe], check=True)
    return exe


def run_cmdtx(exe, lines):
    """Each command line's reply, in order (the 'TX ' already stripped, as
    Execute strips the command word)."""
    out = subprocess.run([exe], input='\n'.join(lines) + '\n', capture_output=True, text=True, check=True).stdout
    return out.replace('\r', '').splitlines()


def check_args():
    tmp = tempfile.mkdtemp()
    try:
        exe = build_cmdtx(tmp)
        if not exe:
            print('%-66s %s' % ('TX arguments: no C compiler, skipped', 'skip'))
            return
        cases = [
            # (arguments, the reply)
            ('4321 1234', 'OK,TX,4321,1234,ABF,1,300,463,151.5000,LOW5,151.5000'),
            ('4321 1234 PWR=LOW2', 'OK,TX,4321,1234,ABF,1,300,463,151.5000,LOW2,151.5000'),
            ('4321 1234 TXF=150.2', 'OK,TX,4321,1234,ABF,1,300,463,150.2000,LOW5,151.5000'),
            ('4321 1234 txf=150.2', 'OK,TX,4321,1234,ABF,1,300,463,150.2000,LOW5,151.5000'),
            ('4321 1234 TXF=150.206', 'OK,TX,4321,1234,ABF,1,300,463,150.2000,LOW5,151.5000'),
            ('4321 1234 TXF=150.20625', 'OK,TX,4321,1234,ABF,1,300,463,150.2125,LOW5,151.5000'),
            ('4321 1234 TXF=150.20624', 'OK,TX,4321,1234,ABF,1,300,463,150.2000,LOW5,151.5000'),
            ('4321 1234 TXF=151.5125', 'OK,TX,4321,1234,ABF,1,300,463,151.5125,LOW5,151.5000'),
            ('4321 1234 TXF=152', 'OK,TX,4321,1234,ABF,1,300,463,152.0000,LOW5,151.5000'),
            ('4321 1234 TXF=130', 'OK,TX,4321,1234,ABF,1,300,463,130.0000,LOW5,151.5000'),
            ('4321 1234 TXF=174', 'OK,TX,4321,1234,ABF,1,300,463,174.0000,LOW5,151.5000'),
            ('4321 1234 TXF=129.99375', 'OK,TX,4321,1234,ABF,1,300,463,130.0000,LOW5,151.5000'),
            ('4321 1234 TXF=174.00624', 'OK,TX,4321,1234,ABF,1,300,463,174.0000,LOW5,151.5000'),
            ('8191 2047 EIF N=4 LEAD=1000 PWR=HIGH TXF=173.9875',
             'OK,TX,8191,2047,EIF,4,1000,1563,173.9875,HIGH,151.5000'),
            ('4321 1234 TXF=150.2 PWR=MID N=2', 'OK,TX,4321,1234,ABF,2,300,597,150.2000,MID,151.5000'),
            ('4321 1234 TXF=129.99374', 'ERR,RANGE'),
            ('4321 1234 TXF=174.00625', 'ERR,RANGE'),
            ('4321 1234 TXF=180', 'ERR,RANGE'),
            ('4321 1234 TXF=0', 'ERR,RANGE'),
            ('4321 1234 TXF=450.0', 'ERR,RANGE'),
            ('4321 1234 TXF=150.2MHZ', 'ERR,ARGS'),
            ('4321 1234 TXF=150.200001', 'ERR,ARGS'),
            ('4321 1234 TXF=-150', 'ERR,ARGS'),
            ('4321 1234 TXF=150,2', 'ERR,ARGS'),
            ('4321 1234 TXF=', 'ERR,ARGS'),
            ('4321 1234 TXF=.', 'ERR,ARGS'),
            ('4321 1234 TXF=1.2.3', 'ERR,ARGS'),
            ('4321 1234 TXF 150.2', 'ERR,ARGS'),
            ('4321 1234 N=0', 'ERR,RANGE'),
            ('4321 1234 N=5', 'ERR,RANGE'),
            ('4321 1234 LEAD=99', 'ERR,RANGE'),
            ('4321 1234 LEAD=1001', 'ERR,RANGE'),
            ('4321 1234 PWR=10W', 'ERR,RANGE'),
            ('8192 1', 'ERR,RANGE'),
            ('1 2048', 'ERR,RANGE'),
            ('4321 1234 FAST', 'ERR,ARGS'),
            ('4321', 'ERR,ARGS'),
        ]
        got = run_cmdtx(exe, [a for a, _ in cases])
        for (a, want), g in zip(cases, got):
            check('TX %s -> %s' % (a, want), g == want)
        check('TX arguments: one reply a command', len(got) == len(cases))
        # The fields: ten as before TXF=, the listen frequency last.
        f = got[2].split(',')
        check('OK,TX with TXF=: 11 fields, sent on [8], listened on [10]',
              len(f) == 11 and f[8] == '150.2000' and f[10] == '151.5000')
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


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

    # 6. the arguments, through the firmware's own parsing code
    check_args()

    print('\n%s (%d failure%s)' % ('FAILED' if fails else 'all tests passed', fails, '' if fails == 1 else 's'))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
