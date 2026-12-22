#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""VapourSynth checks of HDRAGCNext: formats, shadow lift, kernel tiers, independence of the request order, scene
changes, map alignment, output depth, invalid arguments.

Usage: python test_hdragcnext.py [path/to/plugin]   (without a path the installed or autoloaded plugin is used)
"""
import hashlib
import random
import sys

import numpy as np
import vapoursynth as vs

core = vs.core
if len(sys.argv) > 1:
    core.std.LoadPlugin(sys.argv[1])
hdragc = core.hlgef.HDRAGCNext

failures = 0


def check(ok, what):
    global failures
    if not ok:
        failures += 1
        print('FAIL', what)


def synthetic(fmt, width=322, height=242, frames=24, cut=12):
    """Dark gradient with texture and slowly changing brightness; a brighter, different picture from frame cut on."""
    clip = core.std.BlankClip(width=width, height=height, format=fmt, length=frames)

    def fill(n, f):
        out = f.copy()
        peak = (1 << out.format.bits_per_sample) - 1
        for p in range(out.format.num_planes):
            a = np.asarray(out[p])
            h, w = a.shape
            yy, xx = np.mgrid[0:h, 0:w]
            noise = np.random.default_rng(100 * n + p).normal(0, 0.01, (h, w))
            if p:
                value = 0.5 + 0.12 * np.sin(6.0 * xx / w + p) * np.cos(5.0 * yy / h) + noise
            elif n < cut:
                value = 0.03 + 0.45 * (xx / w) * (yy / h) + 0.01 * np.sin(n * 1.3) + noise
            else:
                value = 0.35 + 0.6 * (1 - xx / w) * (yy / h) + 0.01 * np.sin(n * 1.3) + noise
            a[...] = np.clip(np.round(value * peak), 0, peak).astype(a.dtype)
        return out

    return core.std.ModifyFrame(clip, clip, fill)


def planes(frame):
    return [np.asarray(frame[p]).copy() for p in range(frame.format.num_planes)]


def frame_digest(frame):
    h = hashlib.md5()
    for a in planes(frame):
        h.update(np.ascontiguousarray(a).tobytes())
    return h.hexdigest()


def digests(clip):
    return [frame_digest(f) for f in clip.frames()]


def available(opt):
    try:
        hdragc(core.std.BlankClip(format=vs.GRAY8, width=64, height=64, length=1), opt=opt)
        return True
    except vs.Error:
        return False


tiers = [opt for opt in (1, 2, 3, 4, 5) if available(opt)]
print('kernel tiers', tiers)
check(tiers, 'no SIMD tier available')

# Formats: output format and length kept, shadows lifted, every tier gives the bits of the C kernels
for fmt in (vs.GRAY8, vs.GRAY16, vs.YUV420P8, vs.YUV420P10, vs.YUV420P16, vs.YUV422P10, vs.YUV444P12, vs.YUV411P8):
    name = core.get_video_format(fmt).name
    src = synthetic(fmt, width=324, frames=2)
    out = hdragc(src)
    check(out.format.id == src.format.id and out.num_frames == src.num_frames, name + ': format or length changed')
    lift = planes(out.get_frame(0))[0].mean() / planes(src.get_frame(0))[0].mean()
    check(1.1 < lift < 3.0, '%s: shadow lift %.2f' % (name, lift))
    reference = digests(hdragc(src, opt=0))
    for opt in tiers:
        check(digests(hdragc(src, opt=opt)) == reference, '%s: opt=%d differs from opt=0' % (name, opt))

src = synthetic(vs.YUV420P10)
variants = [dict(veil=0.5), dict(natural=1.0), dict(chroma_mode='simple', saturation=1.4), dict(show='base'),
            dict(show='mask'), dict(show='lift'), dict(strength=0.0), dict(levels=2), dict(shadow_threshold=0.0),
            dict(output_bits=8), dict(output_bits=8, dither='ordered'), dict(output_bits=8, dither='none'),
            dict(output_bits=16)]
default = digests(hdragc(src))
for kw in variants:
    reference = digests(hdragc(src, opt=0, **kw))
    check(reference != default, '%s has no effect' % kw)
    for opt in tiers:
        check(digests(hdragc(src, opt=opt, **kw)) == reference, '%s: opt=%d differs from opt=0' % (kw, opt))
check(digests(hdragc(src, gain=0.4)) == digests(hdragc(src, strength=0.4)), 'gain and strength differ')

# Output depth: the 8 bit output follows the 16 bit one
hi = planes(hdragc(src, output_bits=16).get_frame(3))
lo = planes(hdragc(src, output_bits=8, dither='none').get_frame(3))
for a, b in zip(hi, lo):
    check(np.abs(a / 65535.0 * 255.0 - b).max() <= 0.6, 'output_bits=8 and 16 differ')

# The result of a frame does not depend on the order of the requests, nor on parallel ones
for kw in (dict(), dict(temporal_mode='window'), dict(temporal=0.97)):
    linear = hdragc(src, **kw)
    reference = [frame_digest(linear.get_frame(n)) for n in range(src.num_frames)]
    order = list(range(src.num_frames))
    random.Random(1).shuffle(order)
    shuffled = hdragc(src, **kw)
    result = {n: frame_digest(shuffled.get_frame(n)) for n in order}
    check([result[n] for n in range(src.num_frames)] == reference, '%s: order of requests changes the result' % kw)
    check(digests(hdragc(src, **kw)) == reference, '%s: parallel requests change the result' % kw)

# A cut restarts the smoothing: the first frame after it looks as if the clip started there
cut = planes(hdragc(src).get_frame(12))[0].astype(int)
start = planes(hdragc(src[12:]).get_frame(0))[0].astype(int)
check(np.abs(cut - start).max() <= 1, 'smoothing crosses a scene change')

# Maps line up with the picture at sizes that do not halve evenly: a dark right half gives a mask there only
for w, h in ((1920, 1080), (854, 480), (322, 242)):
    half = w // 4 * 2
    left = core.std.BlankClip(width=half, height=h, format=vs.YUV420P8, color=[200, 128, 128], length=1)
    dark = core.std.BlankClip(left, width=w - half, color=[10, 128, 128])
    mask = planes(hdragc(core.std.StackHorizontal([left, dark]), show='mask').get_frame(0))[0]
    margin = w // 6
    check(mask[:, :half - margin].max() < 5 and mask[:, half + margin:].min() > 100,
          '%dx%d: mask not aligned with the picture' % (w, h))

# Very small frames
for w, h in ((2, 2), (16, 16), (18, 18), (34, 20), (400, 2)):
    hdragc(core.std.BlankClip(width=w, height=h, format=vs.YUV420P8, length=1, color=[40, 90, 160])).get_frame(0)


# Invalid arguments
def rejects(what, **kwargs):
    clip = kwargs.pop('clip', src)
    try:
        hdragc(clip, **kwargs)
    except vs.Error:
        return
    check(False, what + ' accepted')


rejects('RGB', clip=core.std.BlankClip(format=vs.RGB24))
rejects('float', clip=core.std.BlankClip(format=vs.YUV444PS))
rejects('9 bit', clip=core.std.BlankClip(format=vs.YUV420P9))
rejects('output_bits=9', output_bits=9)
rejects('output_bits=32', output_bits=32)
rejects('temporal=1', temporal=1.0)
rejects('temporal_radius=-1', temporal_radius=-1)
rejects('temporal_mode=foo', temporal_mode='foo')
rejects('dither=foo', dither='foo')
rejects('show=foo', show='foo')
rejects('chroma_mode=foo', chroma_mode='foo')
rejects('opt=6', opt=6)
rejects('gain and strength', gain=0.5, strength=0.5)

print('%d failure(s)' % failures)
sys.exit(1 if failures else 0)
