#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""AviSynth+ checks of HDRAGCNext through avs2yuv: formats, kernel tiers, Prefetch, output depth, invalid arguments,
and the same output as the VapourSynth interface.

Usage: python test_avs.py <avs2yuv64.exe> <path/to/HDRAGCNext.dll>   (Python with VapourSynth and numpy)
"""
import os
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import vapoursynth as vs

AVS2YUV, PLUGIN = sys.argv[1], os.path.abspath(sys.argv[2]).replace('\\', '/')
WORK = tempfile.TemporaryDirectory(prefix='hdragc_avs_')
W, H, FRAMES = 324, 244, 24
core = vs.core
core.std.LoadPlugin(PLUGIN)
failures = 0

# (name, conversion, VapourSynth format)
FORMATS = [
    ('Y8', 'ConvertToY8()', vs.GRAY8),
    ('YV12', 'ConvertToYV12()', vs.YUV420P8),
    ('YUV420P10', 'ConvertToYV12().ConvertBits(10)', vs.YUV420P10),
    ('YUV420P16', 'ConvertToYV12().ConvertBits(16)', vs.YUV420P16),
    ('YUV422P10', 'ConvertToYV16().ConvertBits(10)', vs.YUV422P10),
    ('YV24', 'ConvertToYV24()', vs.YUV444P8),
]


def check(ok, what):
    global failures
    if not ok:
        failures += 1
        print('FAIL', what)


def run(name, conv, tail):
    """Raw output of the script; the source moves, darkens to the left and has a cut at frame 12."""
    script, out = os.path.join(WORK.name, name + '.avs'), os.path.join(WORK.name, name + '.raw')
    with open(script, 'w', encoding='utf-8') as f:
        f.write(f'LoadPlugin("{PLUGIN}")\n'
                f'a = BlankClip(length={FRAMES}, width={W}, height={H}, pixel_type="YV24").KillAudio()\n'
                'b = a.Expr("sx sy * frameno 3 * + 61 % sx 3 / +", "sx 5 / 90 +", "sy 6 / 100 +")\n'
                'c = a.Expr("sx sy * 7 % 255 sx 2 / - +", "150 sy 9 / -", "sx 7 / 100 +")\n'
                f'b.Trim(0, 11) ++ c.Trim(12, 0)\n{conv}\n{tail}\n')
    r = subprocess.run([AVS2YUV, '-nstdr', '-raw', script, '-o', out], capture_output=True)
    return (open(out, 'rb').read() if os.path.exists(out) else b''), r


def through_vapoursynth(raw, fmt, **kwargs):
    blank = core.std.BlankClip(width=W, height=H, format=fmt, length=FRAMES)
    size = len(raw) // FRAMES

    def fill(n, f):
        out, at = f.copy(), n * size
        for p in range(out.format.num_planes):
            a = np.asarray(out[p])
            a[...] = np.frombuffer(raw, a.dtype, a.size, at).reshape(a.shape)
            at += a.nbytes
        return out

    clip = core.hlgef.HDRAGCNext(core.std.ModifyFrame(blank, blank, fill), **kwargs)
    return b''.join(np.ascontiguousarray(np.asarray(f[p])).tobytes()
                    for f in clip.frames() for p in range(f.format.num_planes))


jobs = {}
with ThreadPoolExecutor(8) as pool:
    for name, conv, _ in FORMATS:
        jobs[name, 'source'] = pool.submit(run, name + '_source', conv, '')
        jobs[name, 'plain'] = pool.submit(run, name + '_plain', conv, 'HDRAGCNext()')
        jobs[name, 'opt0'] = pool.submit(run, name + '_opt0', conv, 'HDRAGCNext(opt=0)')
        jobs[name, 'mt'] = pool.submit(run, name + '_mt', conv, 'HDRAGCNext()\nPrefetch(8)')
        jobs[name, 'window'] = pool.submit(run, name + '_window', conv, 'HDRAGCNext(temporal_mode="window")')
        jobs[name, 'to8'] = pool.submit(run, name + '_to8', conv, 'HDRAGCNext(strength=1, output_bits=8)')
    alpha = 'ConvertToYV12().AddAlphaPlane(77)'
    jobs['alpha', 'mask'] = pool.submit(run, 'alpha', alpha, 'HDRAGCNext()\nExtractA()')
    bad = {k: pool.submit(run, 'bad%d' % i, 'ConvertToYV12()' if k[0] != 'c' else k[2:], 'HDRAGCNext(%s)' % (
        k if k[0] != 'c' else '')) for i, k in enumerate(
            ['temporal=1.0', 'output_bits=9', 'dither="foo"', 'show="foo"', 'temporal_mode="foo"', 'opt=6',
             'c:ConvertToRGB32()', 'c:ConvertToPlanarRGB()', 'c:ConvertBits(32)', 'c:ConvertToYUY2()'])}
result = {k: v.result() for k, v in jobs.items()}

for name, _, fmt in FORMATS:
    source, r = result[name, 'source']
    check(len(source) > 0, f'{name}: source does not render ({(r.stderr + r.stdout)[-200:]!r})')
    plain, r = result[name, 'plain']
    check(len(plain) == len(source) and plain != source, f'{name}: no output ({(r.stderr + r.stdout)[-200:]!r})')
    check(result[name, 'opt0'][0] == plain, f'{name}: opt=0 differs')
    check(result[name, 'mt'][0] == plain, f'{name}: Prefetch changes the result')
    check(through_vapoursynth(source, fmt) == plain, f'{name}: VapourSynth output differs')
    check(through_vapoursynth(source, fmt, temporal_mode='window') == result[name, 'window'][0],
          f'{name}: VapourSynth output differs (window)')
    check(through_vapoursynth(source, fmt, strength=1.0, output_bits=8) == result[name, 'to8'][0],
          f'{name}: VapourSynth output differs (output_bits=8)')
mask = result['alpha', 'mask'][0]
check(len(mask) == W * H * FRAMES and set(mask) == {77}, 'alpha is not passed through')
for k, v in bad.items():
    out, r = v.result()
    check(not out and b'HDRAGCNext' in r.stderr + r.stdout, f'{k} accepted ({(r.stderr + r.stdout)[-200:]!r})')

print('%d failure(s)' % failures)
sys.exit(1 if failures else 0)
