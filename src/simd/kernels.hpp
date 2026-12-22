// SPDX-License-Identifier: GPL-3.0-only
// Inner loops compiled once per instruction set (one static library each) and chosen at runtime. All tiers share one
// source (kernels_impl.hpp): the compiler vectorises the loops, and since nothing is contracted (no FMA) or
// reordered, every tier gives the same bits as the C kernels.
#pragma once

#include <cstddef>
#include <cstdint>

#if defined(__x86_64__) || defined(_M_X64)
#define HDRAGC_X86 1
#elif defined(__aarch64__) || defined(_M_ARM64)
#define HDRAGC_NEON 1
#endif

namespace hdragc {

enum class Isa { C, SSE2, SSE41, AVX, AVX2, NEON };

// Width of a dither row; the tile repeats every kDitherSize pixels.
constexpr int kDitherSize = 64;

// Constants of the chroma step for one frame.
struct ChromaArgs {
  float neutral, inMax;  // neutral value and peak of the input
  double outNeutral, outMax;
  double castU, castV;   // mean chroma offset of the frame, kept as it is
  float saturation;
  float mix, softknee;   // luma_ratio mode only
};

struct KernelTable {
  // d = s / peak
  void (*load8)(const uint8_t* s, float* d, int n, float peak);
  void (*load16)(const uint16_t* s, float* d, int n, float peak);
  // Half-size row with the taps 1 4 6 4 1 (clamped borders), dw = max(1, sw / 2)
  void (*downRow)(const float* s, int sw, float* d, int dw);
  // The same taps across five rows
  void (*downColumn)(const float* const rows[5], float* d, int n);
  // Double-size row, bilinear with pixel centres aligned (clamped borders)
  void (*upRow)(const float* s, int sw, float* d, int dw);
  // d = a * (1 - f) + b * f
  void (*blendRows)(const float* a, const float* b, float f, float* d, int n);
  // One row of the pyramid reconstruction: the detail (level minus the enlarged original) goes onto the enlarged
  // toned level; strong detail is weakened near black and white. oa/ob and na/nb: rows around y, original and toned.
  void (*reconstruct)(const float* oa, const float* ob, const float* na, const float* nb, float f, const float* level,
                      float* d, int n);
  // Sum of a row (eight interleaved partial sums)
  double (*sumRow)(const float* s, int n);
  // round(s * peak + dither), clamped to 0..peak; dither: kDitherSize values
  void (*store8)(const float* s, uint8_t* d, int n, double peak, const float* dither);
  void (*store16)(const float* s, uint16_t* d, int n, double peak, const float* dither);
  // s limited to at most original + cap
  void (*limitLift)(const float* original, float* s, int n, float cap);
  // Scaled chroma as code values (before dithering and rounding) from raw code values. ratio: brightness gain per
  // pixel, luma: output luma per pixel; both nullptr in simple mode.
  void (*chroma)(const ChromaArgs& a, const float* u, const float* v, const float* ratio, const float* luma,
                 double* du, double* dv, int n);
  // round(s + dither), clamped to 0..peak
  void (*round8)(const double* s, uint8_t* d, int n, double peak, const float* dither);
  void (*round16)(const double* s, uint16_t* d, int n, double peak, const float* dither);
  // Sum of the code values of a row
  uint64_t (*sum8)(const uint8_t* s, int n);
  uint64_t (*sum16)(const uint16_t* s, int n);
};

const KernelTable& kernelsC();
#if defined(HDRAGC_X86)
const KernelTable& kernelsSSE2();
const KernelTable& kernelsSSE41();
const KernelTable& kernelsAVX();
const KernelTable& kernelsAVX2();
#elif defined(HDRAGC_NEON)
const KernelTable& kernelsNEON();
#endif

// The kernels for opt (-1 = best available, 0 C, 1 SSE2, 2 SSE4.1, 3 AVX, 4 AVX2, 5 NEON); false if the CPU lacks
// the instruction set or it is not built for this architecture.
bool selectKernels(int opt, const KernelTable** table, Isa* isa);

const char* isaName(Isa isa);

}  // namespace hdragc
