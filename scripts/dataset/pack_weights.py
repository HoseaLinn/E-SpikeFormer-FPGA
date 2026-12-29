#!/usr/bin/env python3
"""Runtime weight packer: any W10 weight set of this network -> files for DDR + run-time tables. No RTL change.

    python pack_weights.py <in_dir> <out_dir>
in_dir : conv_weight.bin conv_bias.bin tf_weight.bin tf_bias.bin stem_weight.bin stem_bias.bin
         (only the original spatial weights are read; the Winograd-domain weights are computed here)
out_dir: bpc.bin        DDR 0x24000000   encoded Conv weights
         tf_stream.bin  DDR 0x25000000   Transformer weights and biases in execution order
         conv_table.bin 128 x (u32 address, 128-bit record) for the run-time Conv table
         weights.json   Transformer stream length, usable Winograd mask, statistics
         load_weights.tcl   the same tables as AXI-Lite writes
"""
import csv, json, pathlib, shutil, struct, sys
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
BPC, STREAM = 0x24000000, 0x25000000
# op: (byte offset of the spatial weights, Cout, Cin, byte offset of the Winograd form, mask bit or None)
SPATIAL = {4:(29440,128,32,0,None), 5:(75520,32,128,81920,0), 10:(200960,256,64,163840,1), 11:(385280,64,256,491520,2),
           15:(625920,256,64,819200,3), 16:(810240,64,256,1146880,4), 20:(1005440,64,16,1474560,None), 21:(1018240,16,64,1495040,None)}
K7 = {2:(8960,64,0), 8:(154880,128,5120), 13:(579840,128,15360), 18:(995840,32,25600)}   # spatial offset, C, offset in 0x21110000
G2 = np.array([[2,0,0],[1,1,1],[1,-1,1],[0,0,2]])                                          # twice the F(2,3) kernel transform

def unpack(raw):
    b = np.unpackbits(np.frombuffer(raw, np.uint8).reshape(-1,40), axis=1, bitorder='little').reshape(-1,32,10).astype(np.int32)
    v = (b << np.arange(10)).sum(2); return np.where(v >= 512, v-1024, v)
def pack(rows):
    b = ((rows[:,:,None] >> np.arange(10)) & 1).astype(np.uint8).reshape(len(rows),-1)
    return np.packbits(b, axis=1, bitorder='little').tobytes()
def encode(rows, restore=None):
    """rows: n x 32 signed 10-bit. restore: 1 for a restore record (it precedes the weight record it belongs to)."""
    n = len(rows); restore = np.zeros(n,int) if restore is None else np.asarray(restore)
    bits = (rows[:,:,None] >> np.arange(10)) & 1
    bits[:,:,:9] ^= bits[:,:,1:].copy()
    planes = (bits.astype(np.uint64) << np.arange(32,dtype=np.uint64)[None,:,None]).sum(1)          # n x 10
    code = np.where(planes == 0, 0, np.where(planes == 0xffffffff, 1, 2))
    head = 0xb2c00000 | (restore << 24) | (code << (2*np.arange(10))).sum(1)
    out = []
    for i in range(n): out.append(int(head[i])); out += [int(x) for x in planes[i][code[i] == 2]]
    return out

def kernels(A, op):
    o, co, ci, *_ = SPATIAL[op]; g = -(-9*ci//32); f = A[o//40:o//40+co*g].reshape(co,-1)[:,:9*ci]
    return f.reshape(co,9,ci).transpose(0,2,1).reshape(co,ci,3,3)
def set_kernels(A, op, K):
    o, co, ci, *_ = SPATIAL[op]; g = -(-9*ci//32); f = np.zeros((co,g*32),int); f[:,:9*ci] = K.reshape(co,ci,9).transpose(0,2,1).reshape(co,-1)
    A[o//40:o//40+co*g] = f.reshape(-1,32)
def winograd_rows(K):
    """4 x (transformed kernel), as the engine reads it: component-major, 32 lanes per row."""
    co, ci = K.shape[:2]; U = np.einsum('ij,ocjk,lk->oilc', G2, K, G2); return U.reshape(co,-1,32)
def certify(U, ci):
    """Exact-arithmetic conditions of the PE: 12-bit weights, 20-bit lane sum for the largest possible tile values."""
    if U.min() < -2048 or U.max() > 2047: return f'|U| up to {np.abs(U).max()} does not fit 12 bits'
    comp = np.repeat(np.arange(16), ci).reshape(-1,32); hi = np.where(comp == 5, 16, 8); lo = np.where(comp == 5, 0, -8)
    pos = np.maximum(U*hi, U*lo).sum(2).max(); neg = np.minimum(U*hi, U*lo).sum(2).min()
    return None if pos < 2**19 and neg >= -2**19 else f'lane sum {pos}/{neg} does not fit 20 bits'
def restore_code(U):
    low = ((U + 512) & 1023) - 512; k = ((U - low) >> 10) & 3
    return low, k

def tile(rows, k):
    """One output tile, outputs x groups x 32. Rows with lost high bits get a restore record in front."""
    if not k.any(): return encode(rows.reshape(-1,32))
    R, f = [], []
    for w, c in zip(rows.reshape(-1,32), k.reshape(-1,32)):
        if c.any(): R.append(c); f.append(1)
        R.append(w); f.append(0)
    return encode(np.array(R), f)

def slot_of(key):
    B = [0x010200400058,0x010280401010,0x000384002020,0x000d06400000,0x008203000030,0x000d40000090,0x00000c002a20]
    S = [0x000e18001000,0x01020c400008,0x0100448000c0,0x000a14000500,0x000003400290,0x018008001060,0x000875000000,0x000220003028,0x000802003028,0x0001a8001400]
    p = lambda m: bin(key & m).count('1') & 1
    b = int(''.join(str(p(m)) for m in B), 2); s = int(''.join(str(p(m)) for m in S), 2); return s ^ DISP[b]
DISP = json.loads((HERE/'conv_displacement.json').read_text())

def main(src, dst, quiet=False):
    src, dst = pathlib.Path(src), pathlib.Path(dst); dst.mkdir(parents=True, exist_ok=True)
    A = unpack((src/'conv_weight.bin').read_bytes()[:1064320//40*40]); forms = {}; info = {}; bad = {}
    for op, (o, co, ci, wo, bit) in SPATIAL.items():
        U = winograd_rows(kernels(A, op)); why = certify(U, ci); low, k = restore_code(U)
        for ob in range(0, co, 24):
            n = min(24, co-ob); forms[(0x21800000+wo+ob*U.shape[1]*40, n*U.shape[1]*5)] = tile(low[ob:ob+n], k[ob:ob+n])
        info[f'op{op}'] = dict(max_abs_U=int(np.abs(U).max()), restored_weights=int((k != 0).sum()), restored_rows=int(k.any(2).sum()), winograd=why is None, reason=why)
        if why: bad[op] = why
    for op, (o, co, eo) in K7.items():
        t = A[o//40:o//40+co*7].reshape(co,7,32)[:,:,:8].reshape(co,56); e = np.zeros((co,2,32), int); e[:,0,:25] = t[:,:25]; e[:,1,:24] = t[:,25:49]
        for ob in range(0, co, 24): n = min(24, co-ob); forms[(0x21110000+eo+ob*80, n*10)] = encode(e[ob:ob+n].reshape(-1,32))
    mask = 31
    for op in bad: mask &= ~(1 << (SPATIAL[op][4] if SPATIAL[op][4] is not None else 0))   # ops 4/20/21 use Winograd only while all five bits are set
    blob, table, base = bytearray(), [], 0
    for r in csv.DictReader(open(HERE/'conv_tiles.csv')):
        key, beats = int(r['key'],16), int(r['raw_beats'])
        w = forms.get((key, beats))
        if w is None: w = encode(A[(key-0x20000000)//40:][:beats//5])
        w = list(w) + [0]*(len(w) & 1); addr, nb = BPC+len(blob), len(w)//2; blob += np.array(w, np.uint32).tobytes()
        need = -(-8*nb//9); cached = int(r['cached']) and base+need <= 8192
        k48 = key << 16 | beats
        table.append((slot_of(k48), 1<<127 | (int(cached)<<126) | ((base if cached else 0)<<108) | int(r['row'])<<96 | k48<<48 | addr<<16 | nb))
        if cached: base += need
    assert len({s for s, _ in table}) == len(table) and len(blob) <= STREAM-BPC
    (dst/'bpc.bin').write_bytes(blob); (dst/'conv_table.bin').write_bytes(b''.join(struct.pack('<I', s)+d.to_bytes(16,'little') for s, d in table))
    T, tb, out = unpack((src/'tf_weight.bin').read_bytes()), (src/'tf_bias.bin').read_bytes(), bytearray(); tiles = {}
    for r in csv.DictReader(open(HERE/'tf_tiles.csv')):
        la, g, o, ba = int(r['logical_weight_addr'],16), int(r['groups']), int(r['outputs']), int(r['bias_addr'],16)-0x20800000
        if la >= 0x21512d00:                                                       # 3x3 depthwise: 5 rows x 2 taps -> 9 taps in one row
            p = int(r['program']); first = DWBASE[p]; ob = (la-DWEXT[p])//40
            t = T[first+ob*5:first+(ob+o)*5].reshape(o,5,32)[:,:,:2].reshape(o,10)[:,:9]; rows = np.zeros((o,32), int); rows[:,:9] = t
        else: rows = T[(la-0x20200000)//40:][:g*o]
        w = np.array(encode(rows), np.uint32).tobytes(); w += bytes(-len(w) % 16)
        prog = int(r['program']); t = tiles.get(prog, 0); tiles[prog] = t+1
        out += struct.pack('<IHHBBHI', la, len(w)//16, 0xB2CD, g, o, prog << 6 | t, 24*t | (la >= 0x21512d00) << 10) + w + tb[ba:ba+4*o]
    (dst/'tf_stream.bin').write_bytes(out); words = len(out)//16
    for f in ('conv_weight.bin','conv_bias.bin','stem_weight.bin','stem_bias.bin','tf_weight.bin','tf_bias.bin'):
        if (src/f).resolve() != (dst/f).resolve(): shutil.copyfile(src/f, dst/f)
    js = dict(tf_stream_words=words, bpc_bytes=len(blob), winograd_mask=mask, layers=info); (dst/'weights.json').write_text(json.dumps(js, indent=1))
    L = ['# Write only while the accelerator is idle. BASE is the AXI-Lite base address.', f'mwr [expr $BASE+0x264] {words}']
    for s, d in table: L += [f'mwr [expr $BASE+0x{0x268+4*i:x}] 0x{d>>32*i & 0xffffffff:08x}' for i in range(4)] + [f'mwr [expr $BASE+0x278] {s}']
    (dst/'load_weights.tcl').write_text('\n'.join(L)+'\n')
    if not quiet:
        print(f'{dst}: bpc {len(blob)} B, tf_stream {words} words, cache rows {base}/8192, Winograd mask 0x{mask:02x}')
        for op, i in info.items(): print(' ', op, i)
    return js
DWEXT, DWBASE = {}, {}
for r in csv.DictReader(open(HERE/'tf_tiles.csv')):
    if int(r['logical_weight_addr'],16) >= 0x21512d00: DWEXT.setdefault(int(r['program']), int(r['logical_weight_addr'],16))
_last = {}
for r in csv.DictReader(open(HERE/'tf_tiles.csv')):
    _last[int(r['program'])] = (int(r['logical_weight_addr'],16)-0x20200000)//40 + int(r['groups'])*int(r['outputs'])
for p in DWEXT: DWBASE[p] = _last[p-1]
if __name__ == '__main__': main(*sys.argv[1:3])
