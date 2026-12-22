// SPDX-License-Identifier: GPL-3.0-only
#include "core/filter.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace hdragc {

namespace {

constexpr int kLutSize = 4096;

inline float unit(float v) { return std::min(1.0f, std::max(0.0f, v)); }

// Global tone curve: shadow lift, then highlight compression above 0.7.
void buildLut(float* lut, float black, float white, float strength, float protect) {
  const float range = std::max(1e-6f, white - black);
  const float s = unit(strength), p = unit(protect);
  for (int i = 0; i < kLutSize; i++) {
    const float x = unit((float(i) / (kLutSize - 1) - black) / range);
    float y = x * (1.0f + s * (1.0f - x));
    const float t = unit((y - 0.7f) / 0.3f);
    y = std::pow(y, 1.0f + p * (t * t * (3.0f - 2.0f * t)));
    lut[i] = unit(y);
  }
  for (int i = 1; i < kLutSize; i++) {
    if (lut[i] < lut[i - 1] - 1e-6f) {  // never invert tones
      for (int j = 0; j < kLutSize; j++) lut[j] = float(j) / (kLutSize - 1);
      return;
    }
  }
}

inline float lookup(const float* lut, float v) {
  const float pos = v * float(kLutSize - 1);
  const int i = std::min(std::max(int(pos), 0), kLutSize - 2);
  return lut[i] + (pos - float(i)) * (lut[i + 1] - lut[i]);
}

// 64x64 noise with the low frequencies reduced, in 0..1
std::vector<float> noiseTile() {
  constexpr int n = kDitherSize;
  std::vector<float> r(size_t(n) * n);
  uint32_t state = 0x12345678u;
  for (float& v : r) {
    state = state * 1664525u + 1013904223u;
    v = float(state >> 8) / float(1 << 24);
  }
  static const float k[5] = {0.061f, 0.242f, 0.383f, 0.242f, 0.061f};
  auto at = [&](int y, int x) -> float& {
    return r[size_t(std::min(std::max(y, 0), n - 1)) * n + size_t(std::min(std::max(x, 0), n - 1))];
  };
  auto highpass = [&](int y, int x) {
    float sum = 0.0f;
    for (int j = -2; j <= 2; j++) {
      float row = 0.0f;
      for (int i = -2; i <= 2; i++) row += k[i + 2] * at(y + j, x + i);
      sum += k[j + 2] * row;
    }
    return at(y, x) - sum;
  };
  for (int pass = 0; pass < 160; pass++) {
    float hi = -1e9f, lo = 1e9f;
    int hx = 0, hy = 0, lx = 0, ly = 0;
    for (int y = 0; y < n; y += 2) {
      for (int x = 0; x < n; x += 2) {
        const float e = highpass(y, x);
        if (e > hi) hi = e, hx = x, hy = y;
        if (e < lo) lo = e, lx = x, ly = y;
      }
    }
    std::swap(at(hy, hx), at(ly, lx));
  }
  const auto mm = std::minmax_element(r.begin(), r.end());
  const float lo = *mm.first, hi = *mm.second;
  for (float& v : r) v = (v - lo) / (hi - lo);
  return r;
}

std::vector<float> ditherTile(Dither mode) {
  std::vector<float> d(size_t(kDitherSize) * kDitherSize, 0.0f);
  if (mode == Dither::Blue) {
    static const std::vector<float> noise = noiseTile();
    for (size_t i = 0; i < d.size(); i++) d[i] = noise[i] - 0.5f;
  } else if (mode == Dither::Ordered) {
    static const int bayer[8][8] = {{0, 32, 8, 40, 2, 34, 10, 42},  {48, 16, 56, 24, 50, 18, 58, 26},
                                    {12, 44, 4, 36, 14, 46, 6, 38}, {60, 28, 52, 20, 62, 30, 54, 22},
                                    {3, 35, 11, 43, 1, 33, 9, 41},  {51, 19, 59, 27, 49, 17, 57, 25},
                                    {15, 47, 7, 39, 13, 45, 5, 37}, {63, 31, 55, 23, 61, 29, 53, 21}};
    for (int y = 0; y < kDitherSize; y++)
      for (int x = 0; x < kDitherSize; x++)
        d[size_t(y) * kDitherSize + size_t(x)] = (float(bayer[y & 7][x & 7]) + 0.5f) / 64.0f - 0.5f;
  }
  return d;
}

// Rows y0, y1 and the weight of y1 for row y of a plane of doubled height
struct RowPair {
  int y0, y1;
  float f;
};
RowPair rowPair(int y, int sh) {
  const int k = y >> 1;
  const int a = (y & 1) ? k : k - 1;
  return {std::min(std::max(a, 0), sh - 1), std::min(a + 1, sh - 1), (y & 1) ? 0.25f : 0.75f};
}

// Rows of a plane enlarged horizontally, each computed once while y rises
class WideRows {
 public:
  WideRows(const KernelTable& k, const float* src, int sw, int dw, std::vector<float>& buffer)
      : k_(k), src_(src), sw_(sw), dw_(dw), buffer_(buffer) {
    buffer_.resize(size_t(dw) * 2);
  }
  const float* row(int y) {
    float* d = buffer_.data() + size_t(y & 1) * size_t(dw_);
    if (have_[y & 1] != y) {
      k_.upRow(src_ + size_t(y) * size_t(sw_), sw_, d, dw_);
      have_[y & 1] = y;
    }
    return d;
  }

 private:
  const KernelTable& k_;
  const float* src_;
  int sw_, dw_;
  std::vector<float>& buffer_;
  int have_[2] = {-1, -1};
};

// Half-size plane; row(y) gives the source rows in rising order.
template <typename Row>
void downsample(const KernelTable& k, Row&& row, int sw, int sh, float* dst, int dw, int dh, std::vector<float>& ring) {
  constexpr int slots = 6;
  ring.resize(size_t(dw) * slots);
  int have[slots] = {-1, -1, -1, -1, -1, -1};
  for (int y = 0; y < dh; y++) {
    const float* rows[5];
    for (int i = 0; i < 5; i++) {
      const int sy = std::min(std::max(2 * y + i - 2, 0), sh - 1);
      float* r = ring.data() + size_t(sy % slots) * size_t(dw);
      if (have[sy % slots] != sy) {
        k.downRow(row(sy), sw, r, dw);
        have[sy % slots] = sy;
      }
      rows[i] = r;
    }
    k.downColumn(rows, dst + size_t(y) * size_t(dw), dw);
  }
}

}  // namespace

// Buffers of one frame in work, reused by later frames
struct Workspace {
  std::vector<float> lut;
  std::vector<float> level[7];  // original pyramid; level 0 only if it is the base
  std::vector<float> toned[7];
  std::vector<float> mask, map, map2, luma;
  std::vector<float> ring, wideA, wideB, row, row2, u, v;
  std::vector<double> du, dv;
};

struct Filter::Lease {
  explicit Lease(Filter& f) : filter(f) {
    std::lock_guard<std::mutex> guard(f.poolLock_);
    if (!f.pool_.empty()) {
      w = std::move(f.pool_.back());
      f.pool_.pop_back();
    }
    if (!w) w = std::make_unique<Workspace>();
  }
  ~Lease() {
    std::lock_guard<std::mutex> guard(filter.poolLock_);
    filter.pool_.push_back(std::move(w));
  }
  Filter& filter;
  std::unique_ptr<Workspace> w;
};

Filter::Filter(const Settings& s, const Format& f, int frames)
    : s_(s), f_(f), analysis_(s.temporal, f.width, f.height, f.bits, frames),
      inMax_(float((1 << f.bits) - 1)), outMax_(float((1 << f.outBits) - 1)),
      dither_(ditherTile(f.outBits < f.bits ? s.dither : Dither::None)) {
  Isa isa;
  if (!selectKernels(s.opt, &k_, &isa)) {
    static const char* const need[] = {"?", "SSE2", "SSE4.1", "AVX", "AVX2", "NEON"};
    throw std::runtime_error("opt=" + std::to_string(s.opt) + " requires " + need[std::min(std::max(s.opt, 0), 5)] +
                             ".");
  }

  // The base keeps at least 24 pixels on its short side (one level is always allowed above 16 pixels).
  const int side = std::min(f.width, f.height);
  int limit = 1;
  while ((side >> (limit + 1)) >= 24 && limit < 6) limit++;
  const int want = std::min(std::min(6, std::max(2, s.levels)), limit);
  levelW_[0] = f.width;
  levelH_[0] = f.height;
  while (levels_ < want && levelW_[levels_] > 16 && levelH_[levels_] > 16) {
    levelW_[levels_ + 1] = levelW_[levels_] / 2;
    levelH_[levels_ + 1] = levelH_[levels_] / 2;
    levels_++;
  }
}

Filter::~Filter() = default;

void Filter::loadRow(const ConstPlanes& src, int plane, int y, int n, float* d, float peak) const {
  const uint8_t* p = src.ptr[plane] + y * src.stride[plane];
  if (f_.bits == 8) {
    k_->load8(p, d, n, peak);
  } else {
    k_->load16(reinterpret_cast<const uint16_t*>(p), d, n, peak);
  }
}

void Filter::storeRow(const Planes& dst, int plane, int y, int n, const float* s) const {
  uint8_t* p = dst.ptr[plane] + y * dst.stride[plane];
  if (f_.outBits == 8) {
    k_->store8(s, p, n, double(outMax_), ditherRow(y));
  } else {
    k_->store16(s, reinterpret_cast<uint16_t*>(p), n, double(outMax_), ditherRow(y));
  }
}

void Filter::render(int n, const ConstPlanes& src, LumaSource& luma, const Planes& dst) {
  const FrameState st = analysis_.state(n, luma);
  Lease lease(*this);
  Workspace& w = *lease.w;

  float black = st.black, white = st.white;
  if (white - black < 1e-4f) {
    black = 0.0f;
    white = 1.0f;
  }
  w.lut.resize(kLutSize);
  buildLut(w.lut.data(), black, white, s_.strength, s_.protect);

  if (s_.strength <= 0.0f) {
    plain(src, dst, w.lut.data(), w);
    return;
  }
  buildPyramid(src, w);
  toneBase(st, w.lut.data(), w);
  if (s_.show != Show::None) {
    renderShow(dst, w);
    copyChroma(src, dst, w);
    return;
  }
  const double mean = renderLuma(src, dst, w);
  if (f_.planes == 3) renderChroma(src, dst, mean, w);
}

// Without shadow lift: the global curve on luma, chroma unchanged
void Filter::plain(const ConstPlanes& src, const Planes& dst, const float* lut, Workspace& w) const {
  w.row.resize(size_t(f_.width));
  for (int y = 0; y < f_.height; y++) {
    loadRow(src, 0, y, f_.width, w.row.data(), inMax_);
    for (int x = 0; x < f_.width; x++) w.row[size_t(x)] = lookup(lut, w.row[size_t(x)]);
    storeRow(dst, 0, y, f_.width, w.row.data());
  }
  copyChroma(src, dst, w);
}

void Filter::copyChroma(const ConstPlanes& src, const Planes& dst, Workspace& w) const {
  if (f_.planes < 3) return;
  const int cw = f_.width >> f_.subW, ch = f_.height >> f_.subH;
  w.row.resize(size_t(f_.width));
  for (int p = 1; p < 3; p++) {
    for (int y = 0; y < ch; y++) {
      loadRow(src, p, y, cw, w.row.data(), inMax_);
      storeRow(dst, p, y, cw, w.row.data());
    }
  }
}

void Filter::buildPyramid(const ConstPlanes& src, Workspace& w) const {
  if (levels_ == 0) {
    w.level[0].resize(size_t(f_.width) * size_t(f_.height));
    for (int y = 0; y < f_.height; y++)
      loadRow(src, 0, y, f_.width, w.level[0].data() + size_t(y) * size_t(f_.width), inMax_);
    return;
  }
  w.row.resize(size_t(f_.width));
  for (int i = 0; i < levels_; i++) {
    const int sw = levelW_[i];
    w.level[i + 1].resize(size_t(levelW_[i + 1]) * size_t(levelH_[i + 1]));
    auto row = [&](int y) -> const float* {
      if (i > 0) return w.level[i].data() + size_t(y) * size_t(sw);
      loadRow(src, 0, y, sw, w.row.data(), inMax_);
      return w.row.data();
    };
    downsample(*k_, row, sw, levelH_[i], w.level[i + 1].data(), levelW_[i + 1], levelH_[i + 1], w.ring);
  }
}

float Filter::maskGamma(const FrameState& st) const {
  return std::max(0.1f, st.dark && s_.maskGamma > 1.2f ? 1.2f : s_.maskGamma);
}

// Tone curve on the base; lift only in the shadow mask, compression everywhere
void Filter::toneBase(const FrameState& st, const float* lut, Workspace& w) const {
  const std::vector<float>& base = w.level[levels_];
  std::vector<float>& toned = w.toned[levels_];
  const float gamma = maskGamma(st);
  toned.resize(base.size());
  w.mask.resize(base.size());
  for (size_t i = 0; i < base.size(); i++) {
    const float v = base[i];
    w.mask[i] = std::pow(unit((st.tau - v) / st.tau), gamma);
    float lift = lookup(lut, v) - v;
    if (lift > 0.0f) lift *= 1.0f - s_.localMix + s_.localMix * w.mask[i];
    toned[i] = unit(v + lift);
  }

  if (s_.veil > 0.0f) {  // removes a part of the low frequencies of the lift
    const int bw = levelW_[levels_], bh = levelH_[levels_];
    const int hw = std::max(1, bw / 2), hh = std::max(1, bh / 2);
    w.map.resize(base.size());
    w.map2.resize(size_t(hw) * size_t(hh));
    w.row2.resize(size_t(bw));
    for (size_t i = 0; i < base.size(); i++) w.map[i] = toned[i] - base[i];
    downsample(*k_, [&](int y) { return w.map.data() + size_t(y) * size_t(bw); }, bw, bh, w.map2.data(), hw, hh,
               w.ring);
    WideRows wide(*k_, w.map2.data(), hw, bw, w.wideA);
    for (int y = 0; y < bh; y++) {
      const RowPair r = rowPair(y, hh);
      const float* a = wide.row(r.y0);
      k_->blendRows(a, wide.row(r.y1), r.f, w.row2.data(), bw);
      for (int x = 0; x < bw; x++) {
        const size_t i = size_t(y) * size_t(bw) + size_t(x);
        toned[i] = unit(base[i] + (w.map[i] - s_.veil * w.row2[size_t(x)]));
      }
    }
  }
}

const float* Filter::enlargeMap(int width, int height, Workspace& w) const {
  int cw = levelW_[levels_], ch = levelH_[levels_];
  if (cw > width || ch > height) {  // small frames: the base can be larger than the chroma planes
    const int nw = std::min(cw, width), nh = std::min(ch, height);
    w.map2.resize(size_t(nw) * size_t(nh));
    for (int y = 0; y < nh; y++)
      for (int x = 0; x < nw; x++)
        w.map2[size_t(y) * size_t(nw) + size_t(x)] = w.map[size_t(y * ch / nh) * size_t(cw) + size_t(x * cw / nw)];
    w.map.swap(w.map2);
    cw = nw;
    ch = nh;
  }
  // The sizes of the pyramid, each axis up to its target: odd sizes stay aligned with the picture.
  for (int i = levels_ - 1; i >= 0; i--) {
    const int nw = levelW_[i] <= width ? std::max(cw, levelW_[i]) : cw;
    const int nh = levelH_[i] <= height ? std::max(ch, levelH_[i]) : ch;
    if (nw == cw && nh == ch) continue;
    w.map2.resize(size_t(nw) * size_t(nh));
    WideRows wide(*k_, w.map.data(), cw, nw, w.wideA);
    auto row = [&](int y) { return nw == cw ? w.map.data() + size_t(y) * size_t(cw) : wide.row(y); };
    for (int y = 0; y < nh; y++) {
      float* d = w.map2.data() + size_t(y) * size_t(nw);
      if (nh == ch) {
        const float* s = row(y);
        std::copy(s, s + nw, d);
      } else {
        const RowPair r = rowPair(y, ch);
        const float* a = row(r.y0);
        k_->blendRows(a, row(r.y1), r.f, d, nw);
      }
    }
    w.map.swap(w.map2);
    cw = nw;
    ch = nh;
  }
  if (cw != width || ch != height) throw std::runtime_error("internal error: map size");
  return w.map.data();
}

void Filter::renderShow(const Planes& dst, Workspace& w) const {
  const std::vector<float>& base = w.level[levels_];
  const std::vector<float>& toned = w.toned[levels_];
  w.map.resize(base.size());
  for (size_t i = 0; i < base.size(); i++) {
    if (s_.show == Show::Mask) {
      w.map[i] = w.mask[i];
    } else if (s_.show == Show::Base) {
      w.map[i] = toned[i];
    } else {
      w.map[i] = unit(0.5f + (toned[i] - base[i]) * 2.5f);
    }
  }
  static const float noDither[kDitherSize] = {};
  const float* map = enlargeMap(f_.width, f_.height, w);
  for (int y = 0; y < f_.height; y++) {
    const float* s = map + size_t(y) * size_t(f_.width);
    uint8_t* p = dst.ptr[0] + y * dst.stride[0];
    if (f_.outBits == 8) {
      k_->store8(s, p, f_.width, double(outMax_), noDither);
    } else {
      k_->store16(s, reinterpret_cast<uint16_t*>(p), f_.width, double(outMax_), noDither);
    }
  }
}

// Reconstructs the pyramid from the toned base and writes luma; returns the mean of the result and keeps the rows
// and columns the chroma step needs in w.luma.
double Filter::renderLuma(const ConstPlanes& src, const Planes& dst, Workspace& w) const {
  for (int i = levels_ - 1; i > 0; i--) {
    const int lw = levelW_[i], lh = levelH_[i], sw = levelW_[i + 1], sh = levelH_[i + 1];
    w.toned[i].resize(size_t(lw) * size_t(lh));
    WideRows original(*k_, w.level[i + 1].data(), sw, lw, w.wideA), toned(*k_, w.toned[i + 1].data(), sw, lw, w.wideB);
    for (int y = 0; y < lh; y++) {
      const RowPair r = rowPair(y, sh);
      const size_t at = size_t(y) * size_t(lw);
      const float *oa = original.row(r.y0), *ob = original.row(r.y1), *na = toned.row(r.y0), *nb = toned.row(r.y1);
      k_->reconstruct(oa, ob, na, nb, r.f, w.level[i].data() + at, w.toned[i].data() + at, lw);
    }
  }

  const int width = f_.width, height = f_.height;
  const bool chroma = f_.planes == 3 && s_.chromaMode == ChromaMode::LumaRatio;
  const int cw = width >> f_.subW;
  if (chroma) w.luma.resize(size_t(cw) * size_t(height >> f_.subH));
  const float cap = 0.20f * (1.0f - 0.75f * s_.natural);
  w.row.resize(size_t(width));
  w.row2.resize(size_t(width));
  const int up = levels_ > 0 ? 1 : 0;
  WideRows original(*k_, w.level[up].data(), levelW_[up], width, w.wideA);
  WideRows toned(*k_, w.toned[up].data(), levelW_[up], width, w.wideB);
  double sum = 0.0;
  for (int y = 0; y < height; y++) {
    float* out = w.row2.data();
    if (levels_ > 0) {
      const RowPair r = rowPair(y, levelH_[1]);
      const float *oa = original.row(r.y0), *ob = original.row(r.y1), *na = toned.row(r.y0), *nb = toned.row(r.y1);
      loadRow(src, 0, y, width, w.row.data(), inMax_);
      k_->reconstruct(oa, ob, na, nb, r.f, w.row.data(), out, width);
    } else {
      const float* s = w.toned[0].data() + size_t(y) * size_t(width);
      std::copy(s, s + width, out);
    }
    sum += k_->sumRow(out, width);
    if (chroma && (y & ((1 << f_.subH) - 1)) == 0) {
      float* d = w.luma.data() + size_t(y >> f_.subH) * size_t(cw);
      if (f_.subW == 0) {
        std::copy(out, out + cw, d);
      } else {
        for (int x = 0; x < cw; x++) d[x] = out[size_t(x) << f_.subW];
      }
    }
    if (levels_ > 0) k_->limitLift(w.row.data(), out, width, cap);
    storeRow(dst, 0, y, width, out);
  }
  return sum / (double(width) * double(height));
}

void Filter::renderChroma(const ConstPlanes& src, const Planes& dst, double meanLuma, Workspace& w) const {
  const int cw = f_.width >> f_.subW, ch = f_.height >> f_.subH;
  ChromaArgs a;
  a.neutral = inMax_ * 0.5f;
  a.inMax = inMax_;
  a.outNeutral = double(outMax_ * 0.5f);
  a.outMax = double(outMax_);
  a.mix = s_.lumaRatioMix;
  a.softknee = s_.chromaSoftknee;
  float saturation = s_.saturation;
  if (s_.autoSaturation)
    saturation *= std::min(1.5f, std::max(0.8f, 1.0f + (1.0f - float(meanLuma)) * 0.25f));
  a.saturation = 1.0f + (saturation - 1.0f) * (1.0f - s_.natural);

  // A colour cast of the whole frame is not amplified: only the distance from the mean is scaled.
  double cast[2];
  for (int p = 1; p < 3; p++) {
    uint64_t sum = 0;
    for (int y = 0; y < ch; y++) {
      const uint8_t* s = src.ptr[p] + y * src.stride[p];
      sum += f_.bits == 8 ? k_->sum8(s, cw) : k_->sum16(reinterpret_cast<const uint16_t*>(s), cw);
    }
    cast[p - 1] = (double(sum) / (double(cw) * double(ch)) - double(a.neutral)) / double(inMax_);
  }
  a.castU = cast[0];
  a.castV = cast[1];

  const float* ratio = nullptr;
  if (s_.chromaMode == ChromaMode::LumaRatio) {
    constexpr float eps = 16.0f / 65535.0f;
    const std::vector<float>& base = w.level[levels_];
    const std::vector<float>& toned = w.toned[levels_];
    w.map.resize(base.size());
    for (size_t i = 0; i < base.size(); i++)
      w.map[i] = std::min(1.5f, std::max(0.8f, (toned[i] + eps) / (base[i] + eps)));
    ratio = enlargeMap(cw, ch, w);
  }

  w.u.resize(size_t(cw));
  w.v.resize(size_t(cw));
  w.du.resize(size_t(cw));
  w.dv.resize(size_t(cw));
  for (int y = 0; y < ch; y++) {
    const size_t at = size_t(y) * size_t(cw);
    loadRow(src, 1, y, cw, w.u.data(), 1.0f);
    loadRow(src, 2, y, cw, w.v.data(), 1.0f);
    k_->chroma(a, w.u.data(), w.v.data(), ratio ? ratio + at : nullptr, ratio ? w.luma.data() + at : nullptr,
               w.du.data(), w.dv.data(), cw);
    for (int p = 1; p < 3; p++) {
      const double* s = p == 1 ? w.du.data() : w.dv.data();
      uint8_t* d = dst.ptr[p] + y * dst.stride[p];
      if (f_.outBits == 8) {
        k_->round8(s, d, cw, a.outMax, ditherRow(y));
      } else {
        k_->round16(s, reinterpret_cast<uint16_t*>(d), cw, a.outMax, ditherRow(y));
      }
    }
  }
}

}  // namespace hdragc
