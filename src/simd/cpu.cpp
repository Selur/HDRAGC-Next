// SPDX-License-Identifier: GPL-3.0-only
// Runtime instruction set selection.
#include "simd/kernels.hpp"

#if defined(HDRAGC_X86)
#if defined(_MSC_VER)
#include <intrin.h>
#else
#include <cpuid.h>
#endif
#endif

namespace hdragc {

#if defined(HDRAGC_X86)
namespace {

void cpuid(int leaf, int sub, unsigned r[4]) {
#if defined(_MSC_VER)
  int t[4];
  __cpuidex(t, leaf, sub);
  for (int i = 0; i < 4; i++) r[i] = unsigned(t[i]);
#else
  __cpuid_count(leaf, sub, r[0], r[1], r[2], r[3]);
#endif
}

unsigned long long xgetbv0() {
#if defined(_MSC_VER)
  return _xgetbv(0);
#else
  unsigned lo, hi;
  __asm__ volatile("xgetbv" : "=a"(lo), "=d"(hi) : "c"(0));
  return (static_cast<unsigned long long>(hi) << 32) | lo;
#endif
}

struct Features {
  bool sse41 = false, avx = false, avx2 = false;
};

Features detect() {
  Features f;
  unsigned r[4];
  cpuid(0, 0, r);
  const unsigned maxLeaf = r[0];
  cpuid(1, 0, r);
  f.sse41 = (r[2] >> 19) & 1;
  const bool osxsave = (r[2] >> 27) & 1, avx = (r[2] >> 28) & 1;
  const unsigned long long xcr0 = osxsave ? xgetbv0() : 0;
  f.avx = avx && (xcr0 & 0x06) == 0x06;  // the OS saves XMM and YMM state
  if (maxLeaf >= 7) {
    cpuid(7, 0, r);
    f.avx2 = f.avx && ((r[1] >> 5) & 1);
  }
  return f;
}

}  // namespace
#endif

const char* isaName(Isa isa) {
  switch (isa) {
    case Isa::C: return "C";
    case Isa::SSE2: return "SSE2";
    case Isa::SSE41: return "SSE4.1";
    case Isa::AVX: return "AVX";
    case Isa::AVX2: return "AVX2";
    case Isa::NEON: return "NEON";
  }
  return "?";
}

bool selectKernels(int opt, const KernelTable** table, Isa* isa) {
  auto use = [&](const KernelTable& t, Isa i) {
    *table = &t;
    *isa = i;
    return true;
  };
  if (opt == 0) return use(kernelsC(), Isa::C);
#if defined(HDRAGC_X86)
  static const Features f = detect();
  if (opt == -1) opt = f.avx2 ? 4 : (f.avx ? 3 : (f.sse41 ? 2 : 1));
  if (opt == 1) return use(kernelsSSE2(), Isa::SSE2);
  if (opt == 2 && f.sse41) return use(kernelsSSE41(), Isa::SSE41);
  if (opt == 3 && f.avx) return use(kernelsAVX(), Isa::AVX);
  if (opt == 4 && f.avx2) return use(kernelsAVX2(), Isa::AVX2);
#elif defined(HDRAGC_NEON)
  if (opt == -1 || opt == 5) return use(kernelsNEON(), Isa::NEON);  // part of the AArch64 base set
#else
  if (opt == -1) return use(kernelsC(), Isa::C);
#endif
  return false;
}

}  // namespace hdragc
