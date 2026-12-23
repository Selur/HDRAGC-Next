# HDRAGC-Next — adaptive shadow brightening for AviSynth+ and VapourSynth

HDRAGCNext brightens the shadows of SDR video and compresses highlights a little (local tone mapping), without
flicker, halos or lifted blacks in bright scenes. It is a modern successor to the classic HDRAGC.

This is a fork of [denmase/HDRAGC-Next](https://github.com/denmase/HDRAGC-Next): one plugin file for both hosts, SIMD
kernels chosen at run time (SSE2 to AVX2, NEON) and builds for Windows, Linux and macOS.

## How it works

- **Tone curve per frame:** black and white point come from the luma percentiles, with a guard band so that shadows
  are not crushed. The curve lifts shadows and compresses highlights.
- **Local:** the curve is applied to the coarsest level of a Laplacian pyramid. The lift follows a shadow mask,
  the compression applies everywhere; detail is added back unchanged except at strong edges near black and white.
- **Temporal:** the curve parameters are smoothed over time, not the pixels. A scene cut restarts the smoothing, a
  single flash or a fade does not.
- **Chroma:** saturation follows the local brightness gain, with a soft limit that keeps the hue. A colour cast of the
  whole frame is not amplified.

The result of a frame depends only on the clip, not on the order in which frames are requested or on the number of
threads. Every instruction set and both hosts give the same output.

Dotted lines show which parameter controls which step (`strength=0` applies only the tone curve and leaves chroma
alone):

```mermaid
flowchart TD
    IN["Input frame"] --> STAT["Measure black point, white<br/>point and shadow threshold"]
    STAT --> TIME["Smooth them over time"]
    TIME --> CURVE["Build the tone curve"]
    CURVE --> BASE["Apply it to the coarsest<br/>pyramid level, lift only<br/>in the shadow mask"]
    IN --> BASE
    BASE --> VEIL["Reduce haze<br/>(off by default)"]
    VEIL --> LUMA["Add the detail back,<br/>limit the lift"]
    LUMA --> CHROMA["Adjust the saturation"]
    CHROMA --> OUT["Output bit depth"]

    P1(["auto_points, black_point,<br/>white_point, shadow_threshold"]) -.-> STAT
    P2(["temporal, temporal_mode,<br/>temporal_radius,<br/>scene_cut, scene_cut_low"]) -.-> TIME
    P3(["strength, protect_highlights"]) -.-> CURVE
    P4(["levels, local_mix,<br/>mask_gamma"]) -.-> BASE
    P5(["veil"]) -.-> VEIL
    P6(["natural"]) -.-> LUMA
    P6 -.-> CHROMA
    P7(["saturation, auto_saturation,<br/>chroma_mode, luma_ratio_mix,<br/>chroma_softknee"]) -.-> CHROMA
    P8(["output_bits, dither"]) -.-> OUT
```

## Formats

| | AviSynth+ | VapourSynth (API 4) |
|---|---|---|
| Colour | planar Y, YUV(A); alpha is passed through | Gray, YUV |
| Samples | 8, 10, 12, 14, 16 bit integer | 8, 10, 12, 14, 16 bit integer |
| Not supported | RGB, YUY2, 32 bit float | RGB, float |

The output has the input format; `output_bits` changes the bit depth (not for clips with alpha).

## Installation

The [releases](https://github.com/Selur/HDRAGC-Next/releases) contain, per platform:

- `HDRAGCNext-<version>-<platform>.zip`: the plugin file (`HDRAGCNext.dll`, `libHDRAGCNext.so`,
  `libHDRAGCNext.dylib`) for AviSynth+ and manual VapourSynth installs; copy it into the plugin folder.
- a wheel for VapourSynth: `pip install vapoursynth_hdragcnext-<version>-py3-none-<platform>.whl` installs the plugin
  into `site-packages/vapoursynth/plugins`, where VapourSynth loads it automatically.

Windows x64, Linux x86_64 (glibc 2.28+) and macOS arm64 (11.0+). The Windows build links its runtime statically: no
Visual C++ redistributable is needed.

## Usage

```avs
# AviSynth+
ConvertBits(16)
HDRAGCNext(strength=0.8, output_bits=8)
```

```python
# VapourSynth
clip = core.resize.Point(clip, format=vs.YUV420P16)
clip = core.hlgef.HDRAGCNext(clip, strength=0.8, output_bits=8)
```

Presets to start from:

- Underexposed footage: `strength=1.0, protect_highlights=0.9, shadow_threshold=0.45, mask_gamma=1.2`
- Restrained, no "HDR look": `strength=1.0, natural=1.0`
- Very dark footage that turns hazy: add `veil=0.5`

## Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `strength` | 0.8 | Shadow lift, 0-1. 0 applies only the global curve and leaves chroma alone. VapourSynth also accepts the name `gain` |
| `protect_highlights` | 0.8 | Highlight compression, 0-1 |
| `auto_points` | true | Black and white point from the 1 % and 99 % percentiles of the frame |
| `black_point`, `white_point` | 0.0 | Fixed points (0-1) with `auto_points=false`; 0 and 0 is the full range |
| `temporal` | 0.85 | Smoothing of the curve parameters over time, 0-0.99 |
| `temporal_mode` | "iir" | "iir": recursive smoothing with scene cut detection; "window": mean over `temporal_radius` frames on both sides, across cuts |
| `temporal_radius` | 4 | Radius for `temporal_mode="window"`, 0-100 |
| `scene_cut` | 0.35 | Difference between two frames that counts as a cut |
| `scene_cut_low` | 0.20 | Two frames in a row above this also count as a cut |
| `saturation` | 1.0 | Saturation factor |
| `auto_saturation` | true | Raises the saturation of dark frames |
| `chroma_mode` | "luma_ratio" | "luma_ratio": saturation follows the local brightness gain; "simple": one factor for the frame |
| `luma_ratio_mix` | 0.7 | How far the saturation follows the brightness gain, 0-1 |
| `chroma_softknee` | 0.9 | Where the soft limit of the saturation starts, 0-1 |
| `levels` | 4 | Pyramid levels, 2-6 (fewer on small frames) |
| `local_mix` | 1.0 | 0: the same lift everywhere, 1: lift only in the shadow mask |
| `shadow_threshold` | 0.35 | Luma below which the shadow mask starts; 0 or less: from the median of the frame |
| `mask_gamma` | 2.0 | Falloff of the shadow mask. Values above 1.2 are treated as 1.2 in dark frames |
| `output_bits` | 0 | 8, 10, 12, 14 or 16; 0: as the input |
| `dither` | "blue" | Dithering when the bit depth is reduced: "none", "ordered", "blue" |
| `show` | "none" | Shows the shadow "mask", the toned "base" or the "lift" (grey: no change) as luma |
| `natural` | 0.0 | 0-1: limits the lift per pixel and the change of saturation |
| `veil` | 0.0 | 0-1: removes the low frequencies of the lift, against haze |
| `opt` | -1 | CPU kernels: -1 best available, 0 C, 1 SSE2, 2 SSE4.1, 3 AVX, 4 AVX2, 5 NEON |

`scene_cooldown`, `detail_gain` and `mask_level` are accepted for compatibility with the original and have no effect
(they have none there either).

## Differences from the original

In linear playback the picture is the same apart from rounding (differences of 1 in few pixels), except for these
fixes:

- Chroma and the `show` output were wrong at sizes that do not halve evenly (1920x1080 among them) and for YUV 4:2:2:
  the enlarged maps were not aligned with the picture.
- VapourSynth: `output_bits` corrupted memory, `temporal_mode="window"` read frames it had not requested, and parallel
  requests could change the result.
- The result after seeking differed from the one of linear playback. `temporal_radius` no longer matters in "iir" mode.
- Unknown values of string parameters are an error instead of the default.
- Gray clips, clips with alpha (AviSynth+) and the parameter name `strength` (VapourSynth) are accepted.

## Building

Meson and a C++17 compiler; all headers are included.

```
meson setup build
meson compile -C build
meson test -C build        # SIMD kernels against C
```

Windows: `build.bat` (meson + ninja, clang-cl if found, else MSVC; static runtime). Use clang-cl: MSVC does not vectorise
the kernels, so its build is correct but no faster than C. A VapourSynth wheel:
`pip wheel .`.

Tests: `meson test` (every instruction set of the CPU against C on random data), `test/test_hdragcnext.py [plugin]`
(VapourSynth), `test/test_avs.py <avs2yuv64.exe> <plugin>` (AviSynth+ on Windows, compared with VapourSynth),
`test/host.c` (AviSynth+ on Linux through the C API), `build/bench` (speed per instruction set).

The original design document is `docs/DESIGN.md` (Indonesian).

## License

GPL-3.0, see `LICENSE`. The vendored AviSynth+ and VapourSynth headers keep their own licenses (`include/`).

## Credits

- Algorithm and original implementation: [denmase/HDRAGC-Next](https://github.com/denmase/HDRAGC-Next)
