// SPDX-License-Identifier: GPL-3.0-only
// VapourSynth (API 4) interface: hlgef.HDRAGCNext. Gray and YUV, 8-16 bit integer.
#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "VSHelper4.h"
#include "VapourSynth4.h"
#include "core/filter.hpp"
#include "params.hpp"
#include "version.hpp"

using namespace hdragc;

namespace {

struct FilterData {
  VSNode* node = nullptr;
  VSVideoInfo vi = {};
  int planes = 3;
  std::unique_ptr<Filter> filter;
};

class VsArgs : public Args {
 public:
  VsArgs(const VSMap* in, const VSAPI* vsapi) : in_(in), vsapi_(vsapi) {}
  // "gain" is another name of "strength".
  bool has(const char* name) const override { return vsapi_->mapNumElements(in_, resolve(name)) > 0; }
  int i(const char* name, int def) const override {
    return has(name) ? vsh::int64ToIntS(vsapi_->mapGetInt(in_, name, 0, nullptr)) : def;
  }
  bool b(const char* name, bool def) const override {
    return has(name) ? vsapi_->mapGetInt(in_, name, 0, nullptr) != 0 : def;
  }
  double f(const char* name, double def) const override {
    return has(name) ? vsapi_->mapGetFloat(in_, resolve(name), 0, nullptr) : def;
  }
  std::string s(const char* name, const std::string& def) const override {
    if (!has(name)) return def;
    const char* v = vsapi_->mapGetData(in_, name, 0, nullptr);
    return std::string(v, size_t(vsapi_->mapGetDataSize(in_, name, 0, nullptr)));
  }

 private:
  const char* resolve(const char* name) const {
    return std::string(name) == "strength" && vsapi_->mapNumElements(in_, "gain") > 0 ? "gain" : name;
  }
  const VSMap* in_;
  const VSAPI* vsapi_;
};

class VsSource : public LumaSource {
 public:
  VsSource(VSNode* node, VSFrameContext* ctx, const VSAPI* vsapi) : node_(node), ctx_(ctx), vsapi_(vsapi) {}
  ~VsSource() override { vsapi_->freeFrame(frame_); }
  LumaPlane luma(int t) override {
    vsapi_->freeFrame(frame_);
    frame_ = vsapi_->getFrameFilter(t, node_, ctx_);
    if (!frame_) throw std::runtime_error("internal error: frame was not requested");
    return {vsapi_->getReadPtr(frame_, 0), vsapi_->getStride(frame_, 0)};
  }

 private:
  VSNode* node_;
  VSFrameContext* ctx_;
  const VSAPI* vsapi_;
  const VSFrame* frame_ = nullptr;
};

const VSFrame* VS_CC getFrame(int n, int reason, void* instance, void**, VSFrameContext* ctx, VSCore* core,
                              const VSAPI* vsapi) {
  auto* d = static_cast<FilterData*>(instance);
  if (reason == arInitial) {
    // The frame itself and those whose luma statistics are not known yet
    for (int t : d->filter->analysis().missing(n))
      if (t != n) vsapi->requestFrameFilter(t, d->node, ctx);
    vsapi->requestFrameFilter(n, d->node, ctx);
    return nullptr;
  }
  if (reason != arAllFramesReady) return nullptr;

  const VSFrame* src = vsapi->getFrameFilter(n, d->node, ctx);
  VSFrame* dst = vsapi->newVideoFrame(&d->vi.format, d->vi.width, d->vi.height, src, core);
  ConstPlanes in;
  Planes out;
  for (int i = 0; i < d->planes; i++) {
    in.ptr[i] = vsapi->getReadPtr(src, i);
    in.stride[i] = vsapi->getStride(src, i);
    out.ptr[i] = vsapi->getWritePtr(dst, i);
    out.stride[i] = vsapi->getStride(dst, i);
  }
  try {
    VsSource luma(d->node, ctx, vsapi);
    d->filter->render(n, in, luma, out);
  } catch (const std::exception& e) {
    vsapi->freeFrame(dst);
    vsapi->freeFrame(src);
    vsapi->setFilterError((std::string("HDRAGCNext: ") + e.what()).c_str(), ctx);
    return nullptr;
  }
  vsapi->freeFrame(src);
  return dst;
}

void VS_CC freeFilter(void* instance, VSCore*, const VSAPI* vsapi) {
  auto* d = static_cast<FilterData*>(instance);
  vsapi->freeNode(d->node);
  delete d;
}

void VS_CC create(const VSMap* in, VSMap* out, void*, VSCore* core, const VSAPI* vsapi) {
  auto d = std::make_unique<FilterData>();
  d->node = vsapi->mapGetNode(in, "clip", 0, nullptr);
  auto fail = [&](const std::string& msg) {
    vsapi->mapSetError(out, ("HDRAGCNext: " + msg).c_str());
    vsapi->freeNode(d->node);
  };

  d->vi = *vsapi->getVideoInfo(d->node);
  const VSVideoFormat vf = d->vi.format;
  if (!vsh::isConstantVideoFormat(&d->vi)) return fail("only constant format input is supported.");
  if ((vf.colorFamily != cfYUV && vf.colorFamily != cfGray) || vf.sampleType != stInteger || vf.bitsPerSample < 8 ||
      vf.bitsPerSample > 16 || vf.bitsPerSample % 2)
    return fail("Gray or YUV with 8, 10, 12, 14 or 16 bit integer samples required.");
  if (vsapi->mapNumElements(in, "gain") > 0 && vsapi->mapNumElements(in, "strength") > 0)
    return fail("gain is another name of strength: use only one of them.");

  try {
    const Settings s = buildSettings(VsArgs(in, vsapi), vf.bitsPerSample);
    Format f;
    f.width = d->vi.width;
    f.height = d->vi.height;
    f.planes = d->planes = vf.numPlanes;
    f.bits = vf.bitsPerSample;
    f.outBits = s.outputBits;
    f.subW = vf.subSamplingW;
    f.subH = vf.subSamplingH;
    if (!vsapi->queryVideoFormat(&d->vi.format, vf.colorFamily, stInteger, f.outBits, f.subW, f.subH, core))
      return fail("unsupported output format.");
    d->filter = std::make_unique<Filter>(s, f, d->vi.numFrames);
  } catch (const std::exception& e) {
    return fail(e.what());
  }

  VSFilterDependency deps[1] = {{d->node, rpGeneral}};
  const VSVideoInfo vi = d->vi;
  vsapi->createVideoFilter(out, "HDRAGCNext", &vi, getFrame, freeFilter, fmParallel, deps, 1, d.release(), core);
}

}  // namespace

VS_EXTERNAL_API(void) VapourSynthPluginInit2(VSPlugin* plugin, const VSPLUGINAPI* vspapi) {
  vspapi->configPlugin("com.hdragc.next", "hlgef", "HDRAGC-Next " HDRAGC_VERSION,
                       VS_MAKE_VERSION(HDRAGC_VERSION_MAJOR, HDRAGC_VERSION_MINOR), VAPOURSYNTH_API_VERSION, 0,
                       plugin);
  vspapi->registerFunction("HDRAGCNext",
                           "clip:vnode;gain:float:opt;protect_highlights:float:opt;black_point:float:opt;"
                           "white_point:float:opt;auto_points:int:opt;temporal:float:opt;temporal_radius:int:opt;"
                           "temporal_mode:data:opt;scene_cut:float:opt;scene_cut_low:float:opt;"
                           "scene_cooldown:int:opt;detail_gain:float:opt;saturation:float:opt;"
                           "auto_saturation:int:opt;chroma_mode:data:opt;luma_ratio_mix:float:opt;"
                           "chroma_softknee:float:opt;levels:int:opt;local_mix:float:opt;"
                           "shadow_threshold:float:opt;mask_gamma:float:opt;mask_level:int:opt;"
                           "output_bits:int:opt;dither:data:opt;show:data:opt;natural:float:opt;veil:float:opt;"
                           "strength:float:opt;opt:int:opt;",
                           "clip:vnode;", create, nullptr, plugin);
}
