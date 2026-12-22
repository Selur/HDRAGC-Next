// SPDX-License-Identifier: GPL-3.0-only
// The filter without any host API: tone curve per frame (analysis.hpp), Laplacian pyramid, chroma, output.
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <vector>

#include "core/analysis.hpp"
#include "core/kernels.hpp"

namespace hdragc {

enum class Dither { None, Ordered, Blue };
enum class ChromaMode { Simple, LumaRatio };
enum class Show { None, Base, Mask, Lift };

struct Settings {
  float strength = 0.8f, protect = 0.8f;
  TemporalSettings temporal;
  float saturation = 1.0f;
  bool autoSaturation = true;
  ChromaMode chromaMode = ChromaMode::LumaRatio;
  float lumaRatioMix = 0.7f, chromaSoftknee = 0.9f;
  int levels = 4;
  float localMix = 1.0f, maskGamma = 2.0f;
  int outputBits = 0;  // 0: as the input
  Dither dither = Dither::Blue;
  Show show = Show::None;
  float natural = 0.0f, veil = 0.0f;
  int opt = -1;
};

// Planar Gray (planes 1) or YUV (planes 3), integer samples.
struct Format {
  int width = 0, height = 0, planes = 3;
  int bits = 8, outBits = 8;
  int subW = 0, subH = 0;  // log2 of the chroma subsampling
};

struct ConstPlanes {
  const uint8_t* ptr[3] = {};
  ptrdiff_t stride[3] = {};
};

struct Planes {
  uint8_t* ptr[3] = {};
  ptrdiff_t stride[3] = {};
};

struct Workspace;

class Filter {
 public:
  // Throws std::runtime_error if the CPU cannot run the kernels of opt.
  Filter(const Settings& s, const Format& f, int frames);
  ~Filter();

  Analysis& analysis() { return analysis_; }

  // Renders frame n; thread-safe. luma gives the first plane of the frames Analysis::missing(n) returned.
  void render(int n, const ConstPlanes& src, LumaSource& luma, const Planes& dst);

 private:
  struct Lease;
  void plain(const ConstPlanes& src, const Planes& dst, const float* lut, Workspace& w) const;
  void copyChroma(const ConstPlanes& src, const Planes& dst, Workspace& w) const;
  void buildPyramid(const ConstPlanes& src, Workspace& w) const;
  void toneBase(const FrameState& st, const float* lut, Workspace& w) const;
  void renderShow(const Planes& dst, Workspace& w) const;
  double renderLuma(const ConstPlanes& src, const Planes& dst, Workspace& w) const;
  void renderChroma(const ConstPlanes& src, const Planes& dst, double meanLuma, Workspace& w) const;
  // The map of base size in w.map enlarged along the pyramid sizes to width x height
  const float* enlargeMap(int width, int height, Workspace& w) const;
  float maskGamma(const FrameState& st) const;
  void loadRow(const ConstPlanes& src, int plane, int y, int n, float* d, float peak) const;
  void storeRow(const Planes& dst, int plane, int y, int n, const float* s) const;
  const float* ditherRow(int y) const { return dither_.data() + size_t(y & (kDitherSize - 1)) * kDitherSize; }

  Settings s_;
  Format f_;
  Analysis analysis_;
  const KernelTable* k_ = nullptr;
  float inMax_, outMax_;
  int levels_ = 0;                // enlargement steps from the base to the frame
  int levelW_[7], levelH_[7];
  std::vector<float> dither_;     // kDitherSize x kDitherSize, zero without dithering
  std::mutex poolLock_;
  std::vector<std::unique_ptr<Workspace>> pool_;
};

}  // namespace hdragc
