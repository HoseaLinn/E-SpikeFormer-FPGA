#!/usr/bin/env python3
"""Pack Transformer weights into the exact order in which the engine consumes them.

    python build_tf_stream.py <weights_dir> [tf_tiles.csv]      -> <weights_dir>/tf_stream.bin

Per tile, in 128-bit words:  1 header | encoded weights (unchanged words of bpc.bin, zero padded) | biases.
Header: [31:0] logical weight address, [47:32] number of weight words, [63:48] 0xB2CD.
No weight value changes. The RTL checks every header against its own descriptor.
"""
import csv, hashlib, pathlib, struct, sys
WORDS, BASE = 265383, 0x25000000            # must equal TF_STREAM_WORDS / TF_STREAM_BASE in the RTL
d = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else pathlib.Path(__file__).resolve().parents[2] / 'weights'
t = pathlib.Path(sys.argv[2]) if len(sys.argv) > 2 else pathlib.Path(__file__).with_name('tf_tiles.csv')
bpc, bias = (d/'bpc.bin').read_bytes(), (d/'tf_bias.bin').read_bytes()
for name, data, sha in (('bpc.bin', bpc, 'e96f603af36f9174f7aee2664d801a539d224d49480111040b1335267e6eb9b7'),
                        ('tf_bias.bin', bias, 'dfb5c71b2fa0625a11d95d63ba91196f8b99cd14c95b3163fcbacd042a799ae9')):
    if hashlib.sha256(data).hexdigest() != sha: raise SystemExit(f'{name}: not the weights this table was made for')
out = bytearray()
for r in csv.DictReader(open(t)):
    a, n, b, o = int(r['encoded_addr'], 16) - 0x24000000, 8*int(r['encoded_beats64']), int(r['bias_addr'], 16) - 0x20800000, int(r['outputs'])
    w = bpc[a:a+n]; w += bytes(-len(w) % 16)
    out += struct.pack('<IHHQ', int(r['logical_weight_addr'], 16), len(w)//16, 0xB2CD, 0) + w + bias[b:b+4*o]
print(f'tiles ok, words={len(out)//16} bytes={len(out)} sha256={hashlib.sha256(out).hexdigest()}')
if len(out) != 16*WORDS: raise SystemExit(f'expected {WORDS} words')
(d/'tf_stream.bin').write_bytes(out)
print(f'wrote {d/"tf_stream.bin"}; load it at 0x{BASE:08X}')
