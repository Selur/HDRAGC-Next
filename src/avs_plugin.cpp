// SPDX-License-Identifier: GPL-3.0-only
// AviSynth+ interface: HDRAGCNext. Planar Y and YUV(A), 8-16 bit integer. Alpha is passed through, so it needs the
// input's sample size.
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>

#include "avisynth.h"
#include "core/filter.hpp"
#include "params.hpp"
#include "version.hpp"

using namespace hdragc;

namespace {

const char* const kSignature =
    "c[strength]f[protect_highlights]f[black_point]f[white_point]f[auto_points]b[temporal]f[temporal_radius]i"
    "[temporal_mode]s[scene_cut]f[scene_cut_low]f[scene_cooldown]i[detail_gain]f[saturation]f[auto_saturation]b"
    "[chroma_mode]s[luma_ratio_mix]f[chroma_softknee]f[levels]i[local_mix]f[shadow_threshold]f[mask_gamma]f"
    "[mask_level]i[output_bits]i[dither]s[show]s[natural]f[veil]f[opt]i";

const int kPlanes[3] = {PLANAR_Y, PLANAR_U, PLANAR_V};

class AvsSource : public LumaSource {
 public:
  AvsSource(PClip child, IScriptEnvironment* env) : child_(child), env_(env) {}
  LumaPlane luma(int t) override {
    frame_ = child_->GetFrame(t, env_);
    return {frame_->GetReadPtr(PLANAR_Y), frame_->GetPitch(PLANAR_Y)};
  }

 private:
  PClip child_;
  IScriptEnvironment* env_;
  PVideoFrame frame_;
};

class HDRAGCNextAvs : public GenericVideoFilter {
 public:
  HDRAGCNextAvs(PClip child, const Settings& s, bool props) : GenericVideoFilter(child), props_(props) {
    Format f;
    f.width = vi.width;
    f.height = vi.height;
    f.planes = planes_ = vi.IsY() ? 1 : 3;
    f.bits = vi.BitsPerComponent();
    f.outBits = s.outputBits;
    if (planes_ == 3) {
      f.subW = vi.GetPlaneWidthSubsampling(PLANAR_U);
      f.subH = vi.GetPlaneHeightSubsampling(PLANAR_U);
    }
    filter_ = std::make_unique<Filter>(s, f, vi.num_frames);
    if (f.outBits != f.bits) {
      const int size = f.outBits == 8    ? VideoInfo::CS_Sample_Bits_8
                       : f.outBits == 10 ? VideoInfo::CS_Sample_Bits_10
                       : f.outBits == 12 ? VideoInfo::CS_Sample_Bits_12
                       : f.outBits == 14 ? VideoInfo::CS_Sample_Bits_14
                                         : VideoInfo::CS_Sample_Bits_16;
      vi.pixel_type = (vi.pixel_type & ~VideoInfo::CS_Sample_Bits_Mask) | size;
    }
  }

  PVideoFrame __stdcall GetFrame(int n, IScriptEnvironment* env) override {
    PVideoFrame src = child->GetFrame(n, env);
    PVideoFrame dst = props_ ? env->NewVideoFrameP(vi, &src) : env->NewVideoFrame(vi);
    if (vi.IsYUVA())
      env->BitBlt(dst->GetWritePtr(PLANAR_A), dst->GetPitch(PLANAR_A), src->GetReadPtr(PLANAR_A),
                  src->GetPitch(PLANAR_A), src->GetRowSize(PLANAR_A), src->GetHeight(PLANAR_A));
    ConstPlanes in;
    Planes out;
    for (int i = 0; i < planes_; i++) {
      in.ptr[i] = src->GetReadPtr(kPlanes[i]);
      in.stride[i] = src->GetPitch(kPlanes[i]);
      out.ptr[i] = dst->GetWritePtr(kPlanes[i]);
      out.stride[i] = dst->GetPitch(kPlanes[i]);
    }
    try {
      AvsSource luma(child, env);
      filter_->render(n, in, luma, out);
    } catch (const std::exception& e) {
      env->ThrowError("HDRAGCNext: %s", e.what());
    }
    return dst;
  }

  int __stdcall SetCacheHints(int cachehints, int frame_range) override {
    (void)frame_range;
    return cachehints == CACHE_GET_MTMODE ? MT_NICE_FILTER : 0;
  }

 private:
  int planes_ = 3;
  bool props_;
  std::unique_ptr<Filter> filter_;
};

class AvsArgs : public Args {
 public:
  explicit AvsArgs(const AVSValue& a) : a_(a) {}
  bool has(const char* name) const override { return a_[index(name)].Defined(); }
  int i(const char* name, int def) const override { return has(name) ? a_[index(name)].AsInt() : def; }
  bool b(const char* name, bool def) const override { return has(name) ? a_[index(name)].AsBool() : def; }
  double f(const char* name, double def) const override { return has(name) ? a_[index(name)].AsFloat() : def; }
  std::string s(const char* name, const std::string& def) const override {
    return has(name) ? std::string(a_[index(name)].AsString()) : def;
  }

 private:
  // Position of [name] in the signature (the clip is 0)
  static int index(const char* name) {
    int k = 0;
    for (const char* p = std::strchr(kSignature, '['); p; p = std::strchr(p + 1, '[')) {
      k++;
      const size_t n = std::strlen(name);
      if (std::strncmp(p + 1, name, n) == 0 && p[1 + n] == ']') return k;
    }
    throw std::runtime_error(std::string("internal error: unknown parameter ") + name);
  }
  const AVSValue& a_;
};

AVSValue __cdecl Create(AVSValue a, void*, IScriptEnvironment* env) {
  bool props = true;
  try {
    env->CheckVersion(8);
  } catch (const AvisynthError&) {
    props = false;  // AviSynth+ before frame properties
  }
  PClip child = a[0].AsClip();
  const VideoInfo& vi = child->GetVideoInfo();
  if (!vi.HasVideo() || !vi.IsPlanar() || !(vi.IsY() || vi.IsYUV() || vi.IsYUVA()) || vi.BitsPerComponent() > 16)
    env->ThrowError("HDRAGCNext: planar Y or YUV with 8-16 bit integer samples required.");
  try {
    const Settings s = buildSettings(AvsArgs(a), vi.BitsPerComponent());
    if (vi.IsYUVA() && s.outputBits != vi.BitsPerComponent())
      throw std::runtime_error("output_bits must be the input's bit depth for clips with alpha.");
    return new HDRAGCNextAvs(child, s, props);
  } catch (const std::exception& e) {
    env->ThrowError("HDRAGCNext: %s", e.what());
  }
  return AVSValue();
}

}  // namespace

#ifdef _WIN32
#define HDRAGC_AVS_EXPORT extern "C" __declspec(dllexport)
#else
#define HDRAGC_AVS_EXPORT extern "C" __attribute__((visibility("default")))
#endif

const AVS_Linkage* AVS_linkage = nullptr;

HDRAGC_AVS_EXPORT const char* __stdcall AvisynthPluginInit3(IScriptEnvironment* env,
                                                            const AVS_Linkage* const vectors) {
  AVS_linkage = vectors;
  env->AddFunction("HDRAGCNext", kSignature, Create, nullptr);
  return "HDRAGCNext " HDRAGC_VERSION;
}
