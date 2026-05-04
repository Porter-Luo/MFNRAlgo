#define LOG_TAG "MFNRPlugin"
static const char* __CALLERNAME__ = LOG_TAG;

#include "YuvPostPipeline.h"

#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>
#include <mtkcam-interfaces/utils/std/Format.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <atomic>
#include <chrono>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>

#include "../MFNRAlgoRequestSwitch.h"
#include "YuvPostAlgo.h"

using mcam::IImageBuffer;
using NSCam::MSize;
using NSCam::EImageFormat;
using NSCam::IMetadata;
using NSCam::eImgFmt_I420;
using NSCam::eImgFmt_NV12;
using NSCam::eImgFmt_NV21;
using NSCam::eImgFmt_YCBCR_420_888;
using NSCam::eImgFmt_YV12;
using NSCam::NSPipelinePlugin::MultiFramePlugin;
using std::unordered_map;
using std::unordered_set;

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_LIB_MFNR);
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)

namespace {

constexpr MINT32 kYuvPostLutIsoBuckets = 3;
constexpr MINT32 kYuvPostLutLumaBuckets = 4;
constexpr MINT32 kYuvPostLutGridSize =
    kYuvPostLutIsoBuckets * kYuvPostLutLumaBuckets;

struct YuvPostManualProfile {
  MINT32 lumaDenoiseStrength = 18;
  MINT32 sharpenStrength = 20;
  MINT32 edgeThreshold = 12;
  MINT32 denoiseRangeSoftness = 56;
  MBOOL enableChromaDenoise = MTRUE;
  MINT32 chromaDenoiseStrength = 12;
  MINT32 sharpenEdgeThreshold = 8;
  MINT32 sharpenDetailLimit = 36;
  MINT32 sharpenHaloSuppress = 44;
  MINT32 lowlightLumaThreshold = 72;
  MINT32 lowlightDenoiseBoost = 20;
  MBOOL directionalDenoiseEnable = MTRUE;
  MINT32 directionalDenoiseStrength = 28;
  MBOOL dualSharpenEnable = MTRUE;
  MINT32 textureSharpenStrength = 30;
  MINT32 edgeSharpenStrength = 20;
  MINT32 textureSharpenThreshold = 10;
  MINT32 negativeOvershootLimit = 3;
  MBOOL residualCleanupEnable = MTRUE;
  MINT32 residualCleanupStrength = 20;
  MINT32 residualCleanupFlatThreshold = 18;
  MINT32 residualCleanupSoftThreshold = 6;
  MBOOL chromaTwoStageEnable = MTRUE;
  MINT32 chromaStage1Strength = 38;
  MINT32 chromaStage2Strength = 18;
  MINT32 chromaStage1EdgeRelax = 10;
  MINT32 chromaStage1SoftnessBoost = 24;
  MBOOL noiseEstimationEnable = MTRUE;
  MINT32 noiseAdaptStrength = 16;
  MBOOL forceStrongMode = MFALSE;
};

struct YuvPostTuning {
  MBOOL enable = MTRUE;
  MINT32 lumaDenoiseStrength = 24;
  MINT32 sharpenStrength = 16;
  MINT32 edgeThreshold = 11;
  MINT32 denoiseRangeSoftness = 74;
  MBOOL enableChromaDenoise = MTRUE;
  MINT32 chromaDenoiseStrength = 22;
  MINT32 sharpenEdgeThreshold = 11;
  MINT32 sharpenDetailLimit = 30;
  MINT32 sharpenHaloSuppress = 56;
  MINT32 lowlightLumaThreshold = 72;
  MINT32 lowlightDenoiseBoost = 30;
  MBOOL directionalDenoiseEnable = MTRUE;
  MINT32 directionalDenoiseStrength = 24;
  MBOOL dualSharpenEnable = MTRUE;
  MINT32 textureSharpenStrength = 22;
  MINT32 edgeSharpenStrength = 14;
  MINT32 textureSharpenThreshold = 10;
  MINT32 negativeOvershootLimit = 2;
  MBOOL residualCleanupEnable = MTRUE;
  MINT32 residualCleanupStrength = 24;
  MINT32 residualCleanupFlatThreshold = 18;
  MINT32 residualCleanupSoftThreshold = 6;
  MBOOL chromaTwoStageEnable = MTRUE;
  MINT32 chromaStage1Strength = 44;
  MINT32 chromaStage2Strength = 24;
  MINT32 chromaStage1EdgeRelax = 10;
  MINT32 chromaStage1SoftnessBoost = 28;
  MBOOL guidedFilterEnable = MTRUE;
  MINT32 guidedEps = 48;
  MINT32 guidedBlendStrength = 34;
  MBOOL temporalEnable = MTRUE;
  MINT32 temporalStrength = 16;
  MINT32 temporalMotionThreshold = 10;

  MINT32 isoLowThreshold = 200;
  MINT32 isoHighThreshold = 1000;

  MINT32 denoiseScaleLowIso = 85;
  MINT32 denoiseScaleMidIso = 100;
  MINT32 denoiseScaleHighIso = 165;

  MINT32 sharpenScaleLowIso = 115;
  MINT32 sharpenScaleMidIso = 100;
  MINT32 sharpenScaleHighIso = 55;

  MINT32 chromaScaleLowIso = 90;
  MINT32 chromaScaleMidIso = 100;
  MINT32 chromaScaleHighIso = 175;

  MBOOL noiseEstimationEnable = MTRUE;
  MINT32 noiseAdaptStrength = 24;
  MBOOL forceStrongMode = MFALSE;
  MBOOL learnedLutEnable = MFALSE;
  MINT32 learnedLutIso1 = 200;
  MINT32 learnedLutIso2 = 1000;
  MINT32 learnedLutIso3 = 2400;
  MINT32 learnedDenoiseDeltaL0 = 0;
  MINT32 learnedDenoiseDeltaL1 = 0;
  MINT32 learnedDenoiseDeltaL2 = 0;
  MINT32 learnedDenoiseDeltaL3 = 0;
  MINT32 learnedSharpenDeltaL0 = 0;
  MINT32 learnedSharpenDeltaL1 = 0;
  MINT32 learnedSharpenDeltaL2 = 0;
  MINT32 learnedSharpenDeltaL3 = 0;
  MINT32 learnedChromaDeltaL0 = 0;
  MINT32 learnedChromaDeltaL1 = 0;
  MINT32 learnedChromaDeltaL2 = 0;
  MINT32 learnedChromaDeltaL3 = 0;
  MBOOL lumaIsoLutEnable = MFALSE;
  MINT32 lumaLutT1 = 48;
  MINT32 lumaLutT2 = 96;
  MINT32 lumaLutT3 = 160;
  MINT32 denoiseLutDelta[kYuvPostLutGridSize] = {0};
  MINT32 sharpenLutDelta[kYuvPostLutGridSize] = {0};
  MINT32 chromaLutDelta[kYuvPostLutGridSize] = {0};

  MBOOL manualIsoProfileEnable = MFALSE;
  MINT32 manualIsoLowUpper = 200;
  MINT32 manualIsoMidUpper = 1000;
  MBOOL manualBypassIsoScale = MTRUE;
  MBOOL manualBypassExposureAdapt = MTRUE;
  YuvPostManualProfile lowProfile;
  YuvPostManualProfile midProfile;
  YuvPostManualProfile highProfile;

  MBOOL dumpEnable = MFALSE;
  std::string dumpDir = "/data/vendor/camera_dump/mfnralgo/yuv";
};

struct FrameSceneInfo {
  MINT32 iso = 100;
  MINT32 exposureTimeUs = 10000;
};

constexpr const char* kYuvPostPushedTuningConfigPath =
    "/data/vendor/camera_dump/yuv_post_tuning.conf";
constexpr const char* kYuvPostDefaultTuningConfigPath =
    "/vendor/etc/camera/yuv_post_tuning.conf";

inline MINT32 clipI32(MINT32 value, MINT32 lo, MINT32 hi) {
  return (value < lo) ? lo : ((value > hi) ? hi : value);
}

std::string trimString(const std::string& text) {
  const auto begin = text.find_first_not_of(" \t\r\n");
  if (begin == std::string::npos) {
    return "";
  }
  const auto end = text.find_last_not_of(" \t\r\n");
  return text.substr(begin, end - begin + 1);
}

MINT32 readThirdAlgoFlagsFromRequests(
    const std::vector<MultiFramePlugin::Request::Ptr>& requests) {
  for (const auto& request : requests) {
    if (request == nullptr || request->mIMetadataApp == nullptr) {
      continue;
    }
    IMetadata* appMeta = request->mIMetadataApp->acquire();
    const MINT32 flags = mfnr::addalgo::readThirdAlgoFlags(appMeta);
    if (flags != 0) {
      return flags;
    }
  }
  return 0;
}

std::string toLowerAscii(std::string text) {
  for (char& c : text) {
    if (c >= 'A' && c <= 'Z') {
      c = static_cast<char>(c - 'A' + 'a');
    }
  }
  return text;
}

MBOOL parseBoolValue(const std::string& value, MBOOL* out) {
  if (out == nullptr) {
    return MFALSE;
  }
  const std::string lower = toLowerAscii(value);
  if (lower == "1" || lower == "true" || lower == "on" || lower == "yes") {
    *out = MTRUE;
    return MTRUE;
  }
  if (lower == "0" || lower == "false" || lower == "off" || lower == "no") {
    *out = MFALSE;
    return MTRUE;
  }
  return MFALSE;
}

MBOOL parseIntValue(const std::string& value, MINT32* out) {
  if (out == nullptr) {
    return MFALSE;
  }
  char* endptr = nullptr;
  errno = 0;
  const long parsed = strtol(value.c_str(), &endptr, 10);
  if (errno != 0 || endptr == value.c_str() || *endptr != '\0') {
    return MFALSE;
  }
  *out = static_cast<MINT32>(parsed);
  return MTRUE;
}

MBOOL parseLumaIsoLutGridSetting(const std::string& key,
                                 const std::string& value,
                                 const char* prefix,
                                 MINT32* grid,
                                 MINT32 minValue,
                                 MINT32 maxValue) {
  if (prefix == nullptr || grid == nullptr) {
    return MFALSE;
  }
  const std::string prefixStr(prefix);
  if (key.compare(0, prefixStr.size(), prefixStr) != 0) {
    return MFALSE;
  }

  const std::string suffix = key.substr(prefixStr.size());
  int isoIdx = -1;
  int lumaIdx = -1;
  if (std::sscanf(suffix.c_str(), "i%d_l%d", &isoIdx, &lumaIdx) != 2) {
    return MFALSE;
  }
  if (isoIdx < 0 || isoIdx >= kYuvPostLutIsoBuckets || lumaIdx < 0 ||
      lumaIdx >= kYuvPostLutLumaBuckets) {
    return MFALSE;
  }

  MINT32 v = 0;
  if (!parseIntValue(value, &v)) {
    return MTRUE;
  }
  const MINT32 idx = isoIdx * kYuvPostLutLumaBuckets + lumaIdx;
  grid[idx] = clipI32(v, minValue, maxValue);
  return MTRUE;
}

MBOOL parseManualProfileSetting(const std::string& key,
                                const std::string& value,
                                const std::string& prefix,
                                YuvPostManualProfile* profile) {
  if (profile == nullptr) {
    return MFALSE;
  }
  if (key.compare(0, prefix.size(), prefix) != 0) {
    return MFALSE;
  }

  const std::string subKey = key.substr(prefix.size());
  if (subKey == "luma_denoise_strength") {
    MINT32 v = profile->lumaDenoiseStrength;
    if (parseIntValue(value, &v)) {
      profile->lumaDenoiseStrength = clipI32(v, 0, 64);
    }
    return MTRUE;
  }
  if (subKey == "sharpen_strength") {
    MINT32 v = profile->sharpenStrength;
    if (parseIntValue(value, &v)) {
      profile->sharpenStrength = clipI32(v, 0, 64);
    }
    return MTRUE;
  }
  if (subKey == "edge_threshold") {
    MINT32 v = profile->edgeThreshold;
    if (parseIntValue(value, &v)) {
      profile->edgeThreshold = clipI32(v, 0, 64);
    }
    return MTRUE;
  }
  if (subKey == "denoise_range_softness") {
    MINT32 v = profile->denoiseRangeSoftness;
    if (parseIntValue(value, &v)) {
      profile->denoiseRangeSoftness = clipI32(v, 8, 192);
    }
    return MTRUE;
  }
  if (subKey == "enable_chroma_denoise") {
    MBOOL v = profile->enableChromaDenoise;
    if (parseBoolValue(value, &v)) {
      profile->enableChromaDenoise = v;
    }
    return MTRUE;
  }
  if (subKey == "chroma_denoise_strength") {
    MINT32 v = profile->chromaDenoiseStrength;
    if (parseIntValue(value, &v)) {
      profile->chromaDenoiseStrength = clipI32(v, 0, 64);
    }
    return MTRUE;
  }
  if (subKey == "sharpen_edge_threshold") {
    MINT32 v = profile->sharpenEdgeThreshold;
    if (parseIntValue(value, &v)) {
      profile->sharpenEdgeThreshold = clipI32(v, 0, 64);
    }
    return MTRUE;
  }
  if (subKey == "sharpen_detail_limit") {
    MINT32 v = profile->sharpenDetailLimit;
    if (parseIntValue(value, &v)) {
      profile->sharpenDetailLimit = clipI32(v, 4, 96);
    }
    return MTRUE;
  }
  if (subKey == "sharpen_halo_suppress") {
    MINT32 v = profile->sharpenHaloSuppress;
    if (parseIntValue(value, &v)) {
      profile->sharpenHaloSuppress = clipI32(v, 0, 64);
    }
    return MTRUE;
  }
  if (subKey == "lowlight_luma_threshold") {
    MINT32 v = profile->lowlightLumaThreshold;
    if (parseIntValue(value, &v)) {
      profile->lowlightLumaThreshold = clipI32(v, 8, 128);
    }
    return MTRUE;
  }
  if (subKey == "lowlight_denoise_boost") {
    MINT32 v = profile->lowlightDenoiseBoost;
    if (parseIntValue(value, &v)) {
      profile->lowlightDenoiseBoost = clipI32(v, 0, 64);
    }
    return MTRUE;
  }
  if (subKey == "directional_denoise_enable") {
    MBOOL v = profile->directionalDenoiseEnable;
    if (parseBoolValue(value, &v)) {
      profile->directionalDenoiseEnable = v;
    }
    return MTRUE;
  }
  if (subKey == "directional_denoise_strength") {
    MINT32 v = profile->directionalDenoiseStrength;
    if (parseIntValue(value, &v)) {
      profile->directionalDenoiseStrength = clipI32(v, 0, 64);
    }
    return MTRUE;
  }
  if (subKey == "dual_sharpen_enable") {
    MBOOL v = profile->dualSharpenEnable;
    if (parseBoolValue(value, &v)) {
      profile->dualSharpenEnable = v;
    }
    return MTRUE;
  }
  if (subKey == "texture_sharpen_strength") {
    MINT32 v = profile->textureSharpenStrength;
    if (parseIntValue(value, &v)) {
      profile->textureSharpenStrength = clipI32(v, 0, 64);
    }
    return MTRUE;
  }
  if (subKey == "edge_sharpen_strength") {
    MINT32 v = profile->edgeSharpenStrength;
    if (parseIntValue(value, &v)) {
      profile->edgeSharpenStrength = clipI32(v, 0, 64);
    }
    return MTRUE;
  }
  if (subKey == "texture_sharpen_threshold") {
    MINT32 v = profile->textureSharpenThreshold;
    if (parseIntValue(value, &v)) {
      profile->textureSharpenThreshold = clipI32(v, 1, 32);
    }
    return MTRUE;
  }
  if (subKey == "negative_overshoot_limit") {
    MINT32 v = profile->negativeOvershootLimit;
    if (parseIntValue(value, &v)) {
      profile->negativeOvershootLimit = clipI32(v, 0, 32);
    }
    return MTRUE;
  }
  if (subKey == "residual_cleanup_enable") {
    MBOOL v = profile->residualCleanupEnable;
    if (parseBoolValue(value, &v)) {
      profile->residualCleanupEnable = v;
    }
    return MTRUE;
  }
  if (subKey == "residual_cleanup_strength") {
    MINT32 v = profile->residualCleanupStrength;
    if (parseIntValue(value, &v)) {
      profile->residualCleanupStrength = clipI32(v, 0, 64);
    }
    return MTRUE;
  }
  if (subKey == "residual_cleanup_flat_threshold") {
    MINT32 v = profile->residualCleanupFlatThreshold;
    if (parseIntValue(value, &v)) {
      profile->residualCleanupFlatThreshold = clipI32(v, 2, 64);
    }
    return MTRUE;
  }
  if (subKey == "residual_cleanup_soft_threshold") {
    MINT32 v = profile->residualCleanupSoftThreshold;
    if (parseIntValue(value, &v)) {
      profile->residualCleanupSoftThreshold = clipI32(v, 0, 32);
    }
    return MTRUE;
  }
  if (subKey == "chroma_two_stage_enable") {
    MBOOL v = profile->chromaTwoStageEnable;
    if (parseBoolValue(value, &v)) {
      profile->chromaTwoStageEnable = v;
    }
    return MTRUE;
  }
  if (subKey == "chroma_stage1_strength") {
    MINT32 v = profile->chromaStage1Strength;
    if (parseIntValue(value, &v)) {
      profile->chromaStage1Strength = clipI32(v, 0, 64);
    }
    return MTRUE;
  }
  if (subKey == "chroma_stage2_strength") {
    MINT32 v = profile->chromaStage2Strength;
    if (parseIntValue(value, &v)) {
      profile->chromaStage2Strength = clipI32(v, 0, 64);
    }
    return MTRUE;
  }
  if (subKey == "chroma_stage1_edge_relax") {
    MINT32 v = profile->chromaStage1EdgeRelax;
    if (parseIntValue(value, &v)) {
      profile->chromaStage1EdgeRelax = clipI32(v, 0, 32);
    }
    return MTRUE;
  }
  if (subKey == "chroma_stage1_softness_boost") {
    MINT32 v = profile->chromaStage1SoftnessBoost;
    if (parseIntValue(value, &v)) {
      profile->chromaStage1SoftnessBoost = clipI32(v, 0, 64);
    }
    return MTRUE;
  }
  if (subKey == "noise_estimation_enable") {
    MBOOL v = profile->noiseEstimationEnable;
    if (parseBoolValue(value, &v)) {
      profile->noiseEstimationEnable = v;
    }
    return MTRUE;
  }
  if (subKey == "noise_adapt_strength") {
    MINT32 v = profile->noiseAdaptStrength;
    if (parseIntValue(value, &v)) {
      profile->noiseAdaptStrength = clipI32(v, 0, 64);
    }
    return MTRUE;
  }
  if (subKey == "force_strong_mode") {
    MBOOL v = profile->forceStrongMode;
    if (parseBoolValue(value, &v)) {
      profile->forceStrongMode = v;
    }
    return MTRUE;
  }
  return MFALSE;
}

const YuvPostManualProfile& selectManualProfile(const YuvPostTuning& tuning,
                                                MINT32 iso,
                                                const char** profileTag) {
  if (iso <= tuning.manualIsoLowUpper) {
    if (profileTag) *profileTag = "low";
    return tuning.lowProfile;
  }
  if (iso <= tuning.manualIsoMidUpper) {
    if (profileTag) *profileTag = "mid";
    return tuning.midProfile;
  }
  if (profileTag) *profileTag = "high";
  return tuning.highProfile;
}

struct TemporalHistory {
  MINT32 width = 0;
  MINT32 height = 0;
  MINT32 yStride = 0;
  MINT32 uvStride = 0;
  EImageFormat fmt = eImgFmt_NV12;
  std::vector<uint8_t> yPlane;
  std::vector<uint8_t> uvPlane;
  MBOOL validY = MFALSE;
  MBOOL validUV = MFALSE;
};

std::mutex gTemporalHistoryMx;
unordered_map<std::string, TemporalHistory> gTemporalHistoryMap;

inline MBOOL isTemporalSupportedFormat(EImageFormat fmt) {
  return fmt == eImgFmt_NV12 || fmt == eImgFmt_NV21 || fmt == eImgFmt_I420 ||
         fmt == eImgFmt_YV12 || fmt == eImgFmt_YCBCR_420_888;
}

std::string makeTemporalKey(const char* streamTag,
                            const MSize& size,
                            EImageFormat fmt,
                            MINT32 yStride,
                            MINT32 uvStride) {
  std::ostringstream oss;
  oss << ((streamTag != nullptr) ? streamTag : "yuv") << "_" << size.w << "x"
      << size.h << "_fmt0x" << std::hex << static_cast<MUINT32>(fmt)
      << std::dec << "_ys" << yStride << "_uvs" << uvStride;
  return oss.str();
}

void temporalBlendPlane(uint8_t* curr,
                        const std::vector<uint8_t>& prev,
                        MINT32 width,
                        MINT32 height,
                        MINT32 stride,
                        MINT32 strength,
                        MINT32 motionThr) {
  if (curr == nullptr || prev.empty()) {
    return;
  }
  const MINT32 halfStrength = (strength + 1) >> 1;
  const size_t needed = static_cast<size_t>(stride) * static_cast<size_t>(height);
  if (prev.size() < needed) {
    return;
  }

  for (MINT32 y = 0; y < height; ++y) {
    const MINT32 row = y * stride;
    for (MINT32 x = 0; x < width; ++x) {
      const MINT32 idx = row + x;
      const MINT32 c = curr[idx];
      const MINT32 p = prev[idx];
      const MINT32 diff = (c >= p) ? (c - p) : (p - c);
      if (diff <= motionThr) {
        curr[idx] =
            static_cast<uint8_t>((c * (64 - strength) + p * strength + 32) >> 6);
      } else if (diff <= (motionThr << 1)) {
        curr[idx] = static_cast<uint8_t>(
            (c * (64 - halfStrength) + p * halfStrength + 32) >> 6);
      }
    }
  }
}

void applyTemporalFusionBeforeAlgo(IImageBuffer* pImgBuffer,
                                   const YuvPostTuning& tuning,
                                   const char* streamTag) {
  if (pImgBuffer == nullptr || !tuning.temporalEnable ||
      tuning.temporalStrength <= 0) {
    return;
  }

  const MSize size = pImgBuffer->getImgSize();
  const auto fmt = static_cast<EImageFormat>(pImgBuffer->getImgFormat());
  if (size.w <= 0 || size.h <= 0 || !isTemporalSupportedFormat(fmt)) {
    return;
  }

  uint8_t* yPlane = reinterpret_cast<uint8_t*>(pImgBuffer->getBufVA(0));
  if (yPlane == nullptr) {
    return;
  }
  const MINT32 yStride = static_cast<MINT32>(pImgBuffer->getBufStridesInBytes(0));
  if (yStride < size.w) {
    return;
  }

  const MBOOL hasUvPlane =
      (pImgBuffer->getPlaneCount() >= 2 && pImgBuffer->getBufVA(1) != 0 &&
       (fmt == eImgFmt_NV12 || fmt == eImgFmt_NV21 ||
        fmt == eImgFmt_YCBCR_420_888));
  uint8_t* uvPlane =
      hasUvPlane ? reinterpret_cast<uint8_t*>(pImgBuffer->getBufVA(1)) : nullptr;
  const MINT32 uvStride = hasUvPlane
                              ? static_cast<MINT32>(pImgBuffer->getBufStridesInBytes(1))
                              : 0;
  const std::string key = makeTemporalKey(streamTag, size, fmt, yStride, uvStride);

  std::lock_guard<std::mutex> lk(gTemporalHistoryMx);
  auto& history = gTemporalHistoryMap[key];
  if (history.validY && history.width == size.w && history.height == size.h &&
      history.yStride == yStride) {
    temporalBlendPlane(yPlane, history.yPlane, size.w, size.h, yStride,
                       clipI32(tuning.temporalStrength, 0, 64),
                       clipI32(tuning.temporalMotionThreshold, 0, 64));
  }
  if (hasUvPlane && history.validUV && history.uvStride == uvStride) {
    temporalBlendPlane(uvPlane, history.uvPlane, size.w, size.h >> 1, uvStride,
                       clipI32(tuning.temporalStrength, 0, 64),
                       clipI32(tuning.temporalMotionThreshold * 2, 0, 128));
  }
}

void updateTemporalHistoryAfterAlgo(IImageBuffer* pImgBuffer,
                                    const YuvPostTuning& tuning,
                                    const char* streamTag) {
  if (pImgBuffer == nullptr || !tuning.temporalEnable ||
      tuning.temporalStrength <= 0) {
    return;
  }

  const MSize size = pImgBuffer->getImgSize();
  const auto fmt = static_cast<EImageFormat>(pImgBuffer->getImgFormat());
  if (size.w <= 0 || size.h <= 0 || !isTemporalSupportedFormat(fmt)) {
    return;
  }

  uint8_t* yPlane = reinterpret_cast<uint8_t*>(pImgBuffer->getBufVA(0));
  if (yPlane == nullptr) {
    return;
  }
  const MINT32 yStride = static_cast<MINT32>(pImgBuffer->getBufStridesInBytes(0));
  if (yStride < size.w) {
    return;
  }
  const size_t yBytes =
      static_cast<size_t>(yStride) * static_cast<size_t>(size.h);

  const MBOOL hasUvPlane =
      (pImgBuffer->getPlaneCount() >= 2 && pImgBuffer->getBufVA(1) != 0 &&
       (fmt == eImgFmt_NV12 || fmt == eImgFmt_NV21 ||
        fmt == eImgFmt_YCBCR_420_888));
  uint8_t* uvPlane =
      hasUvPlane ? reinterpret_cast<uint8_t*>(pImgBuffer->getBufVA(1)) : nullptr;
  const MINT32 uvStride = hasUvPlane
                              ? static_cast<MINT32>(pImgBuffer->getBufStridesInBytes(1))
                              : 0;
  const size_t uvBytes = hasUvPlane
                             ? static_cast<size_t>(uvStride) *
                                   static_cast<size_t>(size.h >> 1)
                             : 0;

  const std::string key = makeTemporalKey(streamTag, size, fmt, yStride, uvStride);
  std::lock_guard<std::mutex> lk(gTemporalHistoryMx);
  auto& history = gTemporalHistoryMap[key];
  history.width = size.w;
  history.height = size.h;
  history.yStride = yStride;
  history.uvStride = uvStride;
  history.fmt = fmt;
  history.yPlane.assign(yPlane, yPlane + yBytes);
  history.validY = MTRUE;
  if (hasUvPlane && uvPlane != nullptr && uvBytes > 0) {
    history.uvPlane.assign(uvPlane, uvPlane + uvBytes);
    history.validUV = MTRUE;
  } else {
    history.uvPlane.clear();
    history.validUV = MFALSE;
  }
}

void applyLearnedLutToParams(const YuvPostTuning& tuning,
                             MINT32 sceneIso,
                             YuvPostAlgoParams* params) {
  if (params == nullptr || !tuning.learnedLutEnable) {
    return;
  }
  MINT32 iso = (sceneIso > 0) ? sceneIso : 100;
  MINT32 i1 = tuning.learnedLutIso1;
  MINT32 i2 = tuning.learnedLutIso2;
  MINT32 i3 = tuning.learnedLutIso3;
  if (i2 <= i1) i2 = i1 + 1;
  if (i3 <= i2) i3 = i2 + 1;

  MINT32 level = 0;
  if (iso > i3)
    level = 3;
  else if (iso > i2)
    level = 2;
  else if (iso > i1)
    level = 1;

  const MINT32 denoiseDelta[4] = {tuning.learnedDenoiseDeltaL0,
                                  tuning.learnedDenoiseDeltaL1,
                                  tuning.learnedDenoiseDeltaL2,
                                  tuning.learnedDenoiseDeltaL3};
  const MINT32 sharpenDelta[4] = {tuning.learnedSharpenDeltaL0,
                                  tuning.learnedSharpenDeltaL1,
                                  tuning.learnedSharpenDeltaL2,
                                  tuning.learnedSharpenDeltaL3};
  const MINT32 chromaDelta[4] = {tuning.learnedChromaDeltaL0,
                                 tuning.learnedChromaDeltaL1,
                                 tuning.learnedChromaDeltaL2,
                                 tuning.learnedChromaDeltaL3};

  params->luma_denoise_strength =
      clipI32(params->luma_denoise_strength + denoiseDelta[level], 0, 64);
  params->sharpen_strength =
      clipI32(params->sharpen_strength + sharpenDelta[level], 0, 64);
  params->chroma_denoise_strength =
      clipI32(params->chroma_denoise_strength + chromaDelta[level], 0, 64);
}

FrameSceneInfo queryFrameSceneInfo(
    const MultiFramePlugin::Request::Ptr& req) {
  FrameSceneInfo scene;
  if (req == nullptr || req->mIMetadataHal == nullptr) {
    return scene;
  }

  IMetadata* pHalMeta = req->mIMetadataHal->acquire();
  if (pHalMeta == nullptr) {
    return scene;
  }

  IMetadata::Memory aeInfoMemory;
  if (!IMetadata::getEntry<IMetadata::Memory>(
          pHalMeta, MTK_3A_AE_PERFRAME_RESULT, aeInfoMemory)) {
    return scene;
  }

  if (aeInfoMemory.size() != sizeof(struct mtk::hal3a::mtk_hal3a_ae_info)) {
    return scene;
  }

  const auto* aeInfo =
      reinterpret_cast<const struct mtk::hal3a::mtk_hal3a_ae_info*>(
          aeInfoMemory.array());
  if (aeInfo == nullptr) {
    return scene;
  }

  scene.iso = clipI32(aeInfo->ae_iso, 50, 12800);
  scene.exposureTimeUs = clipI32(aeInfo->ae_exposure_time, 100, 1000000);
  return scene;
}

MBOOL ensureDumpDir(const std::string& path) {
  if (path.empty()) {
    return MFALSE;
  }
  std::string normalized = path;
  while (normalized.size() > 1 && normalized.back() == '/') {
    normalized.pop_back();
  }

  std::string current;
  size_t begin = 0;
  if (!normalized.empty() && normalized[0] == '/') {
    current = "/";
    begin = 1;
  }

  while (begin <= normalized.size()) {
    const size_t slashPos = normalized.find('/', begin);
    const std::string segment =
        normalized.substr(begin, (slashPos == std::string::npos) ? std::string::npos
                                                                  : slashPos - begin);
    if (!segment.empty()) {
      if (!current.empty() && current.back() != '/') {
        current.push_back('/');
      }
      current += segment;
      if (::mkdir(current.c_str(), 0775) != 0 && errno != EEXIST) {
        MY_LOGW("cannot create dump dir:%s err:%d(%s)", current.c_str(), errno,
                std::strerror(errno));
        return MFALSE;
      }
    }
    if (slashPos == std::string::npos) {
      break;
    }
    begin = slashPos + 1;
  }
  return MTRUE;
}

std::string resolveDumpSubDir(const std::string& baseDir, const char* subDir) {
  const std::string target = (subDir == nullptr) ? "" : std::string(subDir);
  if (target.empty()) {
    return baseDir;
  }
  std::string dir = baseDir;
  if (dir.empty()) {
    return target;
  }
  while (dir.size() > 1 && dir.back() == '/') {
    dir.pop_back();
  }
  if (dir.size() >= target.size()) {
    const size_t pos = dir.size() - target.size();
    if (dir.compare(pos, target.size(), target) == 0 &&
        (pos == 0 || dir[pos - 1] == '/')) {
      return dir;
    }
  }
  if (!dir.empty() && dir.back() != '/') {
    dir.push_back('/');
  }
  dir += target;
  return dir;
}

MBOOL dumpImageBufferRaw(IImageBuffer* pImgBuffer, const std::string& path) {
  if (pImgBuffer == nullptr || path.empty()) {
    return MFALSE;
  }
  std::ofstream fout(path, std::ios::binary | std::ios::out);
  if (!fout.is_open()) {
    MY_LOGW("open dump file failed: %s", path.c_str());
    return MFALSE;
  }

  const auto planeCount = pImgBuffer->getPlaneCount();
  for (MUINT32 i = 0; i < planeCount; ++i) {
    const auto va = reinterpret_cast<const char*>(pImgBuffer->getBufVA(i));
    const auto bytes = pImgBuffer->getBufSizeInBytes(i);
    if (va == nullptr || bytes == 0) {
      MY_LOGW("skip invalid plane dump, plane:%u va:%p bytes:%zu", i,
              reinterpret_cast<const void*>(va), bytes);
      continue;
    }
    fout.write(va, static_cast<std::streamsize>(bytes));
    if (!fout.good()) {
      MY_LOGW("write dump file failed at plane:%u path:%s", i, path.c_str());
      return MFALSE;
    }
  }
  fout.close();
  return MTRUE;
}

std::string makeYuvDumpFilePath(const YuvPostTuning& tuning,
                                IImageBuffer* pImgBuffer,
                                const char* phase,
                                const char* streamTag,
                                MINT32 reqIndex,
                                MINT32 reqCount) {
  static std::atomic<int> seq{0};
  const int id = seq.fetch_add(1, std::memory_order_relaxed);
  const auto size = pImgBuffer->getImgSize();
  const auto fmt = static_cast<EImageFormat>(pImgBuffer->getImgFormat());
  const std::string dumpDir = resolveDumpSubDir(tuning.dumpDir, "yuv");
  std::ostringstream oss;
  oss << dumpDir << "/mfnr_yuvpost_" << phase << "_s" << id
      << "_req" << reqIndex << "of" << reqCount << "_" << streamTag << "_"
      << size.w << "x" << size.h << "_fmt0x" << std::hex
      << static_cast<MUINT32>(fmt) << std::dec << ".yuv";
  return oss.str();
}

YuvPostTuning queryYuvPostTuning() {
  YuvPostTuning tuning;
  std::vector<std::string> configLines;
  auto appendConfigFile = [&configLines](const char* path) -> MBOOL {
    std::ifstream fin(path);
    if (!fin.good()) {
      return MFALSE;
    }
    std::string line;
    while (std::getline(fin, line)) {
      configLines.push_back(line);
    }
    return MTRUE;
  };
  const MBOOL defaultTuningLoaded =
      appendConfigFile(kYuvPostDefaultTuningConfigPath);
  const MBOOL pushedTuningLoaded =
      appendConfigFile(kYuvPostPushedTuningConfigPath);
  if (!defaultTuningLoaded && !pushedTuningLoaded) {
    MY_LOGD("yuv post tuning not found, using built-in defaults");
    return tuning;
  }

  for (std::string line : configLines) {
    const auto commentPos = line.find('#');
    if (commentPos != std::string::npos) {
      line.erase(commentPos);
    }

    line = trimString(line);
    if (line.empty()) {
      continue;
    }

    const auto eqPos = line.find('=');
    if (eqPos == std::string::npos) {
      MY_LOGW("ignore invalid yuv post config line: %s", line.c_str());
      continue;
    }

    const std::string key = trimString(line.substr(0, eqPos));
    const std::string value = trimString(line.substr(eqPos + 1));
    if (key.empty() || value.empty()) {
      continue;
    }

    if (key == "enable") {
      MBOOL v = tuning.enable;
      if (parseBoolValue(value, &v)) {
        tuning.enable = v;
      }
      continue;
    }
    if (key == "luma_denoise_strength") {
      MINT32 v = tuning.lumaDenoiseStrength;
      if (parseIntValue(value, &v)) {
        tuning.lumaDenoiseStrength = clipI32(v, 0, 64);
      }
      continue;
    }
    if (key == "sharpen_strength") {
      MINT32 v = tuning.sharpenStrength;
      if (parseIntValue(value, &v)) {
        tuning.sharpenStrength = clipI32(v, 0, 64);
      }
      continue;
    }
    if (key == "edge_threshold") {
      MINT32 v = tuning.edgeThreshold;
      if (parseIntValue(value, &v)) {
        tuning.edgeThreshold = clipI32(v, 0, 64);
      }
      continue;
    }
    if (key == "denoise_range_softness") {
      MINT32 v = tuning.denoiseRangeSoftness;
      if (parseIntValue(value, &v)) {
        tuning.denoiseRangeSoftness = clipI32(v, 8, 192);
      }
      continue;
    }
    if (key == "enable_chroma_denoise") {
      MBOOL v = tuning.enableChromaDenoise;
      if (parseBoolValue(value, &v)) {
        tuning.enableChromaDenoise = v;
      }
      continue;
    }
    if (key == "chroma_denoise_strength") {
      MINT32 v = tuning.chromaDenoiseStrength;
      if (parseIntValue(value, &v)) {
        tuning.chromaDenoiseStrength = clipI32(v, 0, 64);
      }
      continue;
    }
    if (key == "sharpen_edge_threshold") {
      MINT32 v = tuning.sharpenEdgeThreshold;
      if (parseIntValue(value, &v)) {
        tuning.sharpenEdgeThreshold = clipI32(v, 0, 64);
      }
      continue;
    }
    if (key == "sharpen_detail_limit") {
      MINT32 v = tuning.sharpenDetailLimit;
      if (parseIntValue(value, &v)) {
        tuning.sharpenDetailLimit = clipI32(v, 4, 96);
      }
      continue;
    }
    if (key == "sharpen_halo_suppress") {
      MINT32 v = tuning.sharpenHaloSuppress;
      if (parseIntValue(value, &v)) {
        tuning.sharpenHaloSuppress = clipI32(v, 0, 64);
      }
      continue;
    }
    if (key == "lowlight_luma_threshold") {
      MINT32 v = tuning.lowlightLumaThreshold;
      if (parseIntValue(value, &v)) {
        tuning.lowlightLumaThreshold = clipI32(v, 8, 128);
      }
      continue;
    }
    if (key == "lowlight_denoise_boost") {
      MINT32 v = tuning.lowlightDenoiseBoost;
      if (parseIntValue(value, &v)) {
        tuning.lowlightDenoiseBoost = clipI32(v, 0, 64);
      }
      continue;
    }
    if (key == "directional_denoise_enable") {
      MBOOL v = tuning.directionalDenoiseEnable;
      if (parseBoolValue(value, &v)) {
        tuning.directionalDenoiseEnable = v;
      }
      continue;
    }
    if (key == "directional_denoise_strength") {
      MINT32 v = tuning.directionalDenoiseStrength;
      if (parseIntValue(value, &v)) {
        tuning.directionalDenoiseStrength = clipI32(v, 0, 64);
      }
      continue;
    }
    if (key == "dual_sharpen_enable") {
      MBOOL v = tuning.dualSharpenEnable;
      if (parseBoolValue(value, &v)) {
        tuning.dualSharpenEnable = v;
      }
      continue;
    }
    if (key == "texture_sharpen_strength") {
      MINT32 v = tuning.textureSharpenStrength;
      if (parseIntValue(value, &v)) {
        tuning.textureSharpenStrength = clipI32(v, 0, 64);
      }
      continue;
    }
    if (key == "edge_sharpen_strength") {
      MINT32 v = tuning.edgeSharpenStrength;
      if (parseIntValue(value, &v)) {
        tuning.edgeSharpenStrength = clipI32(v, 0, 64);
      }
      continue;
    }
    if (key == "texture_sharpen_threshold") {
      MINT32 v = tuning.textureSharpenThreshold;
      if (parseIntValue(value, &v)) {
        tuning.textureSharpenThreshold = clipI32(v, 1, 32);
      }
      continue;
    }
    if (key == "negative_overshoot_limit") {
      MINT32 v = tuning.negativeOvershootLimit;
      if (parseIntValue(value, &v)) {
        tuning.negativeOvershootLimit = clipI32(v, 0, 32);
      }
      continue;
    }
    if (key == "residual_cleanup_enable") {
      MBOOL v = tuning.residualCleanupEnable;
      if (parseBoolValue(value, &v)) {
        tuning.residualCleanupEnable = v;
      }
      continue;
    }
    if (key == "residual_cleanup_strength") {
      MINT32 v = tuning.residualCleanupStrength;
      if (parseIntValue(value, &v)) {
        tuning.residualCleanupStrength = clipI32(v, 0, 64);
      }
      continue;
    }
    if (key == "residual_cleanup_flat_threshold") {
      MINT32 v = tuning.residualCleanupFlatThreshold;
      if (parseIntValue(value, &v)) {
        tuning.residualCleanupFlatThreshold = clipI32(v, 2, 64);
      }
      continue;
    }
    if (key == "residual_cleanup_soft_threshold") {
      MINT32 v = tuning.residualCleanupSoftThreshold;
      if (parseIntValue(value, &v)) {
        tuning.residualCleanupSoftThreshold = clipI32(v, 0, 32);
      }
      continue;
    }
    if (key == "chroma_two_stage_enable") {
      MBOOL v = tuning.chromaTwoStageEnable;
      if (parseBoolValue(value, &v)) {
        tuning.chromaTwoStageEnable = v;
      }
      continue;
    }
    if (key == "chroma_stage1_strength") {
      MINT32 v = tuning.chromaStage1Strength;
      if (parseIntValue(value, &v)) {
        tuning.chromaStage1Strength = clipI32(v, 0, 64);
      }
      continue;
    }
    if (key == "chroma_stage2_strength") {
      MINT32 v = tuning.chromaStage2Strength;
      if (parseIntValue(value, &v)) {
        tuning.chromaStage2Strength = clipI32(v, 0, 64);
      }
      continue;
    }
    if (key == "chroma_stage1_edge_relax") {
      MINT32 v = tuning.chromaStage1EdgeRelax;
      if (parseIntValue(value, &v)) {
        tuning.chromaStage1EdgeRelax = clipI32(v, 0, 32);
      }
      continue;
    }
    if (key == "chroma_stage1_softness_boost") {
      MINT32 v = tuning.chromaStage1SoftnessBoost;
      if (parseIntValue(value, &v)) {
        tuning.chromaStage1SoftnessBoost = clipI32(v, 0, 64);
      }
      continue;
    }
    if (key == "guided_filter_enable") {
      MBOOL v = tuning.guidedFilterEnable;
      if (parseBoolValue(value, &v)) {
        tuning.guidedFilterEnable = v;
      }
      continue;
    }
    if (key == "guided_eps") {
      MINT32 v = tuning.guidedEps;
      if (parseIntValue(value, &v)) {
        tuning.guidedEps = clipI32(v, 1, 1024);
      }
      continue;
    }
    if (key == "guided_blend_strength") {
      MINT32 v = tuning.guidedBlendStrength;
      if (parseIntValue(value, &v)) {
        tuning.guidedBlendStrength = clipI32(v, 0, 64);
      }
      continue;
    }
    if (key == "temporal_enable") {
      MBOOL v = tuning.temporalEnable;
      if (parseBoolValue(value, &v)) {
        tuning.temporalEnable = v;
      }
      continue;
    }
    if (key == "temporal_strength") {
      MINT32 v = tuning.temporalStrength;
      if (parseIntValue(value, &v)) {
        tuning.temporalStrength = clipI32(v, 0, 64);
      }
      continue;
    }
    if (key == "temporal_motion_threshold") {
      MINT32 v = tuning.temporalMotionThreshold;
      if (parseIntValue(value, &v)) {
        tuning.temporalMotionThreshold = clipI32(v, 0, 64);
      }
      continue;
    }
    if (key == "iso_low_threshold") {
      MINT32 v = tuning.isoLowThreshold;
      if (parseIntValue(value, &v)) {
        tuning.isoLowThreshold = clipI32(v, 50, 6400);
      }
      continue;
    }
    if (key == "iso_high_threshold") {
      MINT32 v = tuning.isoHighThreshold;
      if (parseIntValue(value, &v)) {
        tuning.isoHighThreshold = clipI32(v, 100, 12800);
      }
      continue;
    }
    if (key == "denoise_scale_low_iso") {
      MINT32 v = tuning.denoiseScaleLowIso;
      if (parseIntValue(value, &v)) {
        tuning.denoiseScaleLowIso = clipI32(v, 50, 200);
      }
      continue;
    }
    if (key == "denoise_scale_mid_iso") {
      MINT32 v = tuning.denoiseScaleMidIso;
      if (parseIntValue(value, &v)) {
        tuning.denoiseScaleMidIso = clipI32(v, 50, 200);
      }
      continue;
    }
    if (key == "denoise_scale_high_iso") {
      MINT32 v = tuning.denoiseScaleHighIso;
      if (parseIntValue(value, &v)) {
        tuning.denoiseScaleHighIso = clipI32(v, 50, 220);
      }
      continue;
    }
    if (key == "sharpen_scale_low_iso") {
      MINT32 v = tuning.sharpenScaleLowIso;
      if (parseIntValue(value, &v)) {
        tuning.sharpenScaleLowIso = clipI32(v, 50, 200);
      }
      continue;
    }
    if (key == "sharpen_scale_mid_iso") {
      MINT32 v = tuning.sharpenScaleMidIso;
      if (parseIntValue(value, &v)) {
        tuning.sharpenScaleMidIso = clipI32(v, 50, 200);
      }
      continue;
    }
    if (key == "sharpen_scale_high_iso") {
      MINT32 v = tuning.sharpenScaleHighIso;
      if (parseIntValue(value, &v)) {
        tuning.sharpenScaleHighIso = clipI32(v, 50, 200);
      }
      continue;
    }
    if (key == "chroma_scale_low_iso") {
      MINT32 v = tuning.chromaScaleLowIso;
      if (parseIntValue(value, &v)) {
        tuning.chromaScaleLowIso = clipI32(v, 50, 200);
      }
      continue;
    }
    if (key == "chroma_scale_mid_iso") {
      MINT32 v = tuning.chromaScaleMidIso;
      if (parseIntValue(value, &v)) {
        tuning.chromaScaleMidIso = clipI32(v, 50, 200);
      }
      continue;
    }
    if (key == "chroma_scale_high_iso") {
      MINT32 v = tuning.chromaScaleHighIso;
      if (parseIntValue(value, &v)) {
        tuning.chromaScaleHighIso = clipI32(v, 50, 220);
      }
      continue;
    }
    if (key == "noise_estimation_enable") {
      MBOOL v = tuning.noiseEstimationEnable;
      if (parseBoolValue(value, &v)) {
        tuning.noiseEstimationEnable = v;
      }
      continue;
    }
    if (key == "noise_adapt_strength") {
      MINT32 v = tuning.noiseAdaptStrength;
      if (parseIntValue(value, &v)) {
        tuning.noiseAdaptStrength = clipI32(v, 0, 64);
      }
      continue;
    }
    if (key == "force_strong_mode") {
      MBOOL v = tuning.forceStrongMode;
      if (parseBoolValue(value, &v)) {
        tuning.forceStrongMode = v;
      }
      continue;
    }
    if (key == "learned_lut_enable") {
      MBOOL v = tuning.learnedLutEnable;
      if (parseBoolValue(value, &v)) {
        tuning.learnedLutEnable = v;
      }
      continue;
    }
    if (key == "learned_lut_iso1") {
      MINT32 v = tuning.learnedLutIso1;
      if (parseIntValue(value, &v)) {
        tuning.learnedLutIso1 = clipI32(v, 50, 6400);
      }
      continue;
    }
    if (key == "learned_lut_iso2") {
      MINT32 v = tuning.learnedLutIso2;
      if (parseIntValue(value, &v)) {
        tuning.learnedLutIso2 = clipI32(v, 100, 12800);
      }
      continue;
    }
    if (key == "learned_lut_iso3") {
      MINT32 v = tuning.learnedLutIso3;
      if (parseIntValue(value, &v)) {
        tuning.learnedLutIso3 = clipI32(v, 200, 25600);
      }
      continue;
    }
    if (key == "learned_denoise_delta_l0") {
      MINT32 v = tuning.learnedDenoiseDeltaL0;
      if (parseIntValue(value, &v)) {
        tuning.learnedDenoiseDeltaL0 = clipI32(v, -32, 32);
      }
      continue;
    }
    if (key == "learned_denoise_delta_l1") {
      MINT32 v = tuning.learnedDenoiseDeltaL1;
      if (parseIntValue(value, &v)) {
        tuning.learnedDenoiseDeltaL1 = clipI32(v, -32, 32);
      }
      continue;
    }
    if (key == "learned_denoise_delta_l2") {
      MINT32 v = tuning.learnedDenoiseDeltaL2;
      if (parseIntValue(value, &v)) {
        tuning.learnedDenoiseDeltaL2 = clipI32(v, -32, 32);
      }
      continue;
    }
    if (key == "learned_denoise_delta_l3") {
      MINT32 v = tuning.learnedDenoiseDeltaL3;
      if (parseIntValue(value, &v)) {
        tuning.learnedDenoiseDeltaL3 = clipI32(v, -32, 32);
      }
      continue;
    }
    if (key == "learned_sharpen_delta_l0") {
      MINT32 v = tuning.learnedSharpenDeltaL0;
      if (parseIntValue(value, &v)) {
        tuning.learnedSharpenDeltaL0 = clipI32(v, -32, 32);
      }
      continue;
    }
    if (key == "learned_sharpen_delta_l1") {
      MINT32 v = tuning.learnedSharpenDeltaL1;
      if (parseIntValue(value, &v)) {
        tuning.learnedSharpenDeltaL1 = clipI32(v, -32, 32);
      }
      continue;
    }
    if (key == "learned_sharpen_delta_l2") {
      MINT32 v = tuning.learnedSharpenDeltaL2;
      if (parseIntValue(value, &v)) {
        tuning.learnedSharpenDeltaL2 = clipI32(v, -32, 32);
      }
      continue;
    }
    if (key == "learned_sharpen_delta_l3") {
      MINT32 v = tuning.learnedSharpenDeltaL3;
      if (parseIntValue(value, &v)) {
        tuning.learnedSharpenDeltaL3 = clipI32(v, -32, 32);
      }
      continue;
    }
    if (key == "learned_chroma_delta_l0") {
      MINT32 v = tuning.learnedChromaDeltaL0;
      if (parseIntValue(value, &v)) {
        tuning.learnedChromaDeltaL0 = clipI32(v, -32, 32);
      }
      continue;
    }
    if (key == "learned_chroma_delta_l1") {
      MINT32 v = tuning.learnedChromaDeltaL1;
      if (parseIntValue(value, &v)) {
        tuning.learnedChromaDeltaL1 = clipI32(v, -32, 32);
      }
      continue;
    }
    if (key == "learned_chroma_delta_l2") {
      MINT32 v = tuning.learnedChromaDeltaL2;
      if (parseIntValue(value, &v)) {
        tuning.learnedChromaDeltaL2 = clipI32(v, -32, 32);
      }
      continue;
    }
    if (key == "learned_chroma_delta_l3") {
      MINT32 v = tuning.learnedChromaDeltaL3;
      if (parseIntValue(value, &v)) {
        tuning.learnedChromaDeltaL3 = clipI32(v, -32, 32);
      }
      continue;
    }
    if (key == "luma_iso_lut_enable") {
      MBOOL v = tuning.lumaIsoLutEnable;
      if (parseBoolValue(value, &v)) {
        tuning.lumaIsoLutEnable = v;
      }
      continue;
    }
    if (key == "luma_lut_t1") {
      MINT32 v = tuning.lumaLutT1;
      if (parseIntValue(value, &v)) {
        tuning.lumaLutT1 = clipI32(v, 8, 96);
      }
      continue;
    }
    if (key == "luma_lut_t2") {
      MINT32 v = tuning.lumaLutT2;
      if (parseIntValue(value, &v)) {
        tuning.lumaLutT2 = clipI32(v, 32, 176);
      }
      continue;
    }
    if (key == "luma_lut_t3") {
      MINT32 v = tuning.lumaLutT3;
      if (parseIntValue(value, &v)) {
        tuning.lumaLutT3 = clipI32(v, 64, 240);
      }
      continue;
    }
    if (parseLumaIsoLutGridSetting(key, value, "denoise_lut_",
                                   tuning.denoiseLutDelta, -32, 32) ||
        parseLumaIsoLutGridSetting(key, value, "sharpen_lut_",
                                   tuning.sharpenLutDelta, -32, 32) ||
        parseLumaIsoLutGridSetting(key, value, "chroma_lut_",
                                   tuning.chromaLutDelta, -32, 32)) {
      continue;
    }
    if (key == "manual_iso_profile_enable") {
      MBOOL v = tuning.manualIsoProfileEnable;
      if (parseBoolValue(value, &v)) {
        tuning.manualIsoProfileEnable = v;
      }
      continue;
    }
    if (key == "manual_iso_low_upper") {
      MINT32 v = tuning.manualIsoLowUpper;
      if (parseIntValue(value, &v)) {
        tuning.manualIsoLowUpper = clipI32(v, 50, 6400);
      }
      continue;
    }
    if (key == "manual_iso_mid_upper") {
      MINT32 v = tuning.manualIsoMidUpper;
      if (parseIntValue(value, &v)) {
        tuning.manualIsoMidUpper = clipI32(v, 100, 12800);
      }
      continue;
    }
    if (key == "manual_bypass_iso_scale") {
      MBOOL v = tuning.manualBypassIsoScale;
      if (parseBoolValue(value, &v)) {
        tuning.manualBypassIsoScale = v;
      }
      continue;
    }
    if (key == "manual_bypass_exposure_adapt") {
      MBOOL v = tuning.manualBypassExposureAdapt;
      if (parseBoolValue(value, &v)) {
        tuning.manualBypassExposureAdapt = v;
      }
      continue;
    }
    if (parseManualProfileSetting(key, value, "low_", &tuning.lowProfile) ||
        parseManualProfileSetting(key, value, "mid_", &tuning.midProfile) ||
        parseManualProfileSetting(key, value, "high_", &tuning.highProfile)) {
      continue;
    }
    if (key == "dump_enable") {
      MBOOL v = tuning.dumpEnable;
      if (parseBoolValue(value, &v)) {
        tuning.dumpEnable = v;
      }
      continue;
    }
    if (key == "dump_dir") {
      tuning.dumpDir = value;
      continue;
    }

    MY_LOGD("ignore unknown yuv post config key: %s", key.c_str());
  }

  if (tuning.isoHighThreshold <= tuning.isoLowThreshold) {
    tuning.isoHighThreshold = tuning.isoLowThreshold + 1;
  }
  if (tuning.manualIsoMidUpper <= tuning.manualIsoLowUpper) {
    tuning.manualIsoMidUpper = tuning.manualIsoLowUpper + 1;
  }
  if (tuning.learnedLutIso2 <= tuning.learnedLutIso1) {
    tuning.learnedLutIso2 = tuning.learnedLutIso1 + 1;
  }
  if (tuning.learnedLutIso3 <= tuning.learnedLutIso2) {
    tuning.learnedLutIso3 = tuning.learnedLutIso2 + 1;
  }
  if (tuning.lumaLutT2 <= tuning.lumaLutT1) {
    tuning.lumaLutT2 = tuning.lumaLutT1 + 1;
  }
  if (tuning.lumaLutT3 <= tuning.lumaLutT2) {
    tuning.lumaLutT3 = tuning.lumaLutT2 + 1;
  }

  MY_LOGD(
      "load yuv post tuning: vendorDefault=%d pushedTuning=%d activeSource=%s "
      "en=%d denoise=%d sharpen=%d edge=%d "
      "soft=%d sharpEdge=%d sharpLimit=%d "
      "chroma_en=%d chroma=%d isoLow=%d isoHigh=%d denScale(L/M/H)=%d/%d/%d "
      "sharpScale(L/M/H)=%d/%d/%d chromaScale(L/M/H)=%d/%d/%d "
      "dirDn=%d/%d dualSharp=%d texSharp=%d edgeSharp=%d texThr=%d negClamp=%d "
      "residual=%d/%d/%d/%d chroma2=%d/%d/%d/%d/%d "
      "lumaIsoLut=%d lumaThr=%d/%d/%d "
      "noiseEst=%d noiseAdapt=%d strong=%d "
      "manual=%d manualLow=%d manualMid=%d bypassIsoScale=%d bypassExp=%d "
      "dump_en=%d dump_dir=%s",
      defaultTuningLoaded ? 1 : 0, pushedTuningLoaded ? 1 : 0,
      pushedTuningLoaded ? "pushed" :
          (defaultTuningLoaded ? "vendor-default" : "built-in"),
      tuning.enable, tuning.lumaDenoiseStrength,
      tuning.sharpenStrength, tuning.edgeThreshold, tuning.denoiseRangeSoftness,
      tuning.sharpenEdgeThreshold, tuning.sharpenDetailLimit,
      tuning.enableChromaDenoise, tuning.chromaDenoiseStrength, tuning.isoLowThreshold,
      tuning.isoHighThreshold, tuning.denoiseScaleLowIso,
      tuning.denoiseScaleMidIso, tuning.denoiseScaleHighIso,
      tuning.sharpenScaleLowIso, tuning.sharpenScaleMidIso,
      tuning.sharpenScaleHighIso, tuning.chromaScaleLowIso,
      tuning.chromaScaleMidIso, tuning.chromaScaleHighIso,
      tuning.directionalDenoiseEnable, tuning.directionalDenoiseStrength,
      tuning.dualSharpenEnable, tuning.textureSharpenStrength,
      tuning.edgeSharpenStrength, tuning.textureSharpenThreshold,
      tuning.negativeOvershootLimit,
      tuning.residualCleanupEnable, tuning.residualCleanupStrength,
      tuning.residualCleanupFlatThreshold, tuning.residualCleanupSoftThreshold,
      tuning.chromaTwoStageEnable, tuning.chromaStage1Strength,
      tuning.chromaStage2Strength, tuning.chromaStage1EdgeRelax,
      tuning.chromaStage1SoftnessBoost,
      tuning.lumaIsoLutEnable, tuning.lumaLutT1, tuning.lumaLutT2,
      tuning.lumaLutT3,
      tuning.noiseEstimationEnable, tuning.noiseAdaptStrength,
      tuning.forceStrongMode,
      tuning.manualIsoProfileEnable, tuning.manualIsoLowUpper,
      tuning.manualIsoMidUpper, tuning.manualBypassIsoScale,
      tuning.manualBypassExposureAdapt,
      tuning.dumpEnable, tuning.dumpDir.c_str());
  return tuning;
}

inline MBOOL is420SpFormat(EImageFormat fmt) {
  return fmt == eImgFmt_NV12 || fmt == eImgFmt_NV21 ||
         fmt == eImgFmt_YCBCR_420_888;
}

inline MBOOL isLumaProcessableFormat(EImageFormat fmt) {
  return is420SpFormat(fmt) || fmt == eImgFmt_I420 || fmt == eImgFmt_YV12;
}

MBOOL runYuvPostAlgoOnImageBuffer(IImageBuffer* pImgBuffer,
                                  const YuvPostTuning& tuning,
                                  const FrameSceneInfo& scene,
                                  const char* streamTag,
                                  MINT32 reqIndex,
                                  MINT32 reqCount) {
  const auto bufferStart = std::chrono::steady_clock::now();
  if (pImgBuffer == nullptr || !tuning.enable) {
    return MFALSE;
  }

  const MSize size = pImgBuffer->getImgSize();
  if (size.w <= 0 || size.h <= 0 || pImgBuffer->getPlaneCount() <= 0) {
    return MFALSE;
  }

  auto* yPlane = reinterpret_cast<uint8_t*>(pImgBuffer->getBufVA(0));
  if (yPlane == nullptr) {
    return MFALSE;
  }

  const MINT32 yStride = static_cast<MINT32>(pImgBuffer->getBufStridesInBytes(0));
  if (yStride < size.w) {
    MY_LOGW("skip yuv post due to invalid y stride(%d) for %dx%d",
            yStride, size.w, size.h);
    return MFALSE;
  }

  YuvPostAlgoParams params = {};
  params.luma_denoise_strength = tuning.lumaDenoiseStrength;
  params.sharpen_strength = tuning.sharpenStrength;
  params.edge_threshold = tuning.edgeThreshold;
  params.denoise_range_softness = tuning.denoiseRangeSoftness;
  params.enable_chroma_denoise = tuning.enableChromaDenoise;
  params.chroma_denoise_strength = tuning.chromaDenoiseStrength;
  params.sharpen_edge_threshold = tuning.sharpenEdgeThreshold;
  params.sharpen_detail_limit = tuning.sharpenDetailLimit;
  params.sharpen_halo_suppress = tuning.sharpenHaloSuppress;
  params.lowlight_luma_threshold = tuning.lowlightLumaThreshold;
  params.lowlight_denoise_boost = tuning.lowlightDenoiseBoost;
  params.directional_denoise_enable = tuning.directionalDenoiseEnable;
  params.directional_denoise_strength = tuning.directionalDenoiseStrength;
  params.dual_sharpen_enable = tuning.dualSharpenEnable;
  params.texture_sharpen_strength = tuning.textureSharpenStrength;
  params.edge_sharpen_strength = tuning.edgeSharpenStrength;
  params.texture_sharpen_threshold = tuning.textureSharpenThreshold;
  params.negative_overshoot_limit = tuning.negativeOvershootLimit;
  params.residual_cleanup_enable = tuning.residualCleanupEnable;
  params.residual_cleanup_strength = tuning.residualCleanupStrength;
  params.residual_cleanup_flat_threshold = tuning.residualCleanupFlatThreshold;
  params.residual_cleanup_soft_threshold = tuning.residualCleanupSoftThreshold;
  params.chroma_two_stage_enable = tuning.chromaTwoStageEnable;
  params.chroma_stage1_strength = tuning.chromaStage1Strength;
  params.chroma_stage2_strength = tuning.chromaStage2Strength;
  params.chroma_stage1_edge_relax = tuning.chromaStage1EdgeRelax;
  params.chroma_stage1_softness_boost = tuning.chromaStage1SoftnessBoost;
  params.guided_filter_enable = tuning.guidedFilterEnable;
  params.guided_eps = tuning.guidedEps;
  params.guided_blend_strength = tuning.guidedBlendStrength;
  params.luma_iso_lut_enable = tuning.lumaIsoLutEnable;
  params.luma_lut_t1 = tuning.lumaLutT1;
  params.luma_lut_t2 = tuning.lumaLutT2;
  params.luma_lut_t3 = tuning.lumaLutT3;
  params.scene_iso = scene.iso;
  params.exposure_time_us = scene.exposureTimeUs;
  params.iso_low_threshold = tuning.isoLowThreshold;
  params.iso_high_threshold = tuning.isoHighThreshold;
  params.denoise_scale_low_iso = tuning.denoiseScaleLowIso;
  params.denoise_scale_mid_iso = tuning.denoiseScaleMidIso;
  params.denoise_scale_high_iso = tuning.denoiseScaleHighIso;
  params.sharpen_scale_low_iso = tuning.sharpenScaleLowIso;
  params.sharpen_scale_mid_iso = tuning.sharpenScaleMidIso;
  params.sharpen_scale_high_iso = tuning.sharpenScaleHighIso;
  params.chroma_scale_low_iso = tuning.chromaScaleLowIso;
  params.chroma_scale_mid_iso = tuning.chromaScaleMidIso;
  params.chroma_scale_high_iso = tuning.chromaScaleHighIso;
  params.noise_estimation_enable = tuning.noiseEstimationEnable;
  params.noise_adapt_strength = tuning.noiseAdaptStrength;
  params.force_strong_mode = tuning.forceStrongMode;
  for (MINT32 i = 0; i < kYuvPostLutGridSize; ++i) {
    params.denoise_lut_delta[i] = tuning.denoiseLutDelta[i];
    params.sharpen_lut_delta[i] = tuning.sharpenLutDelta[i];
    params.chroma_lut_delta[i] = tuning.chromaLutDelta[i];
  }

  if (tuning.manualIsoProfileEnable) {
    const char* profileTag = "mid";
    const auto& profile = selectManualProfile(tuning, scene.iso, &profileTag);

    params.luma_denoise_strength = profile.lumaDenoiseStrength;
    params.sharpen_strength = profile.sharpenStrength;
    params.edge_threshold = profile.edgeThreshold;
    params.denoise_range_softness = profile.denoiseRangeSoftness;
    params.enable_chroma_denoise = profile.enableChromaDenoise;
    params.chroma_denoise_strength = profile.chromaDenoiseStrength;
    params.sharpen_edge_threshold = profile.sharpenEdgeThreshold;
    params.sharpen_detail_limit = profile.sharpenDetailLimit;
    params.sharpen_halo_suppress = profile.sharpenHaloSuppress;
    params.lowlight_luma_threshold = profile.lowlightLumaThreshold;
    params.lowlight_denoise_boost = profile.lowlightDenoiseBoost;
    params.directional_denoise_enable = profile.directionalDenoiseEnable;
    params.directional_denoise_strength = profile.directionalDenoiseStrength;
    params.dual_sharpen_enable = profile.dualSharpenEnable;
    params.texture_sharpen_strength = profile.textureSharpenStrength;
    params.edge_sharpen_strength = profile.edgeSharpenStrength;
    params.texture_sharpen_threshold = profile.textureSharpenThreshold;
    params.negative_overshoot_limit = profile.negativeOvershootLimit;
    params.residual_cleanup_enable = profile.residualCleanupEnable;
    params.residual_cleanup_strength = profile.residualCleanupStrength;
    params.residual_cleanup_flat_threshold =
        profile.residualCleanupFlatThreshold;
    params.residual_cleanup_soft_threshold =
        profile.residualCleanupSoftThreshold;
    params.chroma_two_stage_enable = profile.chromaTwoStageEnable;
    params.chroma_stage1_strength = profile.chromaStage1Strength;
    params.chroma_stage2_strength = profile.chromaStage2Strength;
    params.chroma_stage1_edge_relax = profile.chromaStage1EdgeRelax;
    params.chroma_stage1_softness_boost = profile.chromaStage1SoftnessBoost;
    params.noise_estimation_enable = profile.noiseEstimationEnable;
    params.noise_adapt_strength = profile.noiseAdaptStrength;
    params.force_strong_mode = profile.forceStrongMode;

    if (tuning.manualBypassIsoScale) {
      params.scene_iso = 0;
      params.denoise_scale_low_iso = 100;
      params.denoise_scale_mid_iso = 100;
      params.denoise_scale_high_iso = 100;
      params.sharpen_scale_low_iso = 100;
      params.sharpen_scale_mid_iso = 100;
      params.sharpen_scale_high_iso = 100;
      params.chroma_scale_low_iso = 100;
      params.chroma_scale_mid_iso = 100;
      params.chroma_scale_high_iso = 100;
    }
    if (tuning.manualBypassExposureAdapt) {
      params.exposure_time_us = 0;
    }

    MY_LOGD("manual iso profile applied: %s (sceneIso:%d)", profileTag,
            scene.iso);
  }

  applyLearnedLutToParams(tuning, scene.iso, &params);

  const auto fmt = static_cast<EImageFormat>(pImgBuffer->getImgFormat());
  MINT32 ret = -1;

  const std::string yuvDumpDir = resolveDumpSubDir(tuning.dumpDir, "yuv");
  if (tuning.dumpEnable && ensureDumpDir(yuvDumpDir)) {
    pImgBuffer->syncCache(mcam::eCACHECTRL_INVALID);
    const std::string inPath = makeYuvDumpFilePath(
        tuning, pImgBuffer, "in", (streamTag != nullptr) ? streamTag : "yuv",
        reqIndex, reqCount);
    dumpImageBufferRaw(pImgBuffer, inPath);
  }

  const auto temporalInStart = std::chrono::steady_clock::now();
  applyTemporalFusionBeforeAlgo(pImgBuffer, tuning, streamTag);
  const auto algoStart = std::chrono::steady_clock::now();

  if (is420SpFormat(fmt) && pImgBuffer->getPlaneCount() >= 2 &&
      pImgBuffer->getBufVA(1) != 0) {
    auto* uvPlane = reinterpret_cast<uint8_t*>(pImgBuffer->getBufVA(1));
    const MINT32 uvStride =
        static_cast<MINT32>(pImgBuffer->getBufStridesInBytes(1));
    if (uvPlane == nullptr || uvStride < size.w) {
      MY_LOGW("skip chroma yuv post due to invalid uv plane/stride");
      ret = yuv_post_algo_process_luma(yPlane, size.w, size.h, yStride, &params);
    } else {
      ret = yuv_post_algo_process_420sp(yPlane, uvPlane, fmt == eImgFmt_NV21,
                                        size.w, size.h, yStride, uvStride,
                                        &params);
    }
  } else if (isLumaProcessableFormat(fmt)) {
    ret = yuv_post_algo_process_luma(yPlane, size.w, size.h, yStride, &params);
  } else {
    MY_LOGD("skip yuv post unsupported fmt(0x%x)", fmt);
    return MFALSE;
  }
  const auto algoEnd = std::chrono::steady_clock::now();

  if (ret != 0) {
    MY_LOGW("yuv post algo failed, ret:%d fmt:0x%x", ret, fmt);
    return MFALSE;
  }

  if (tuning.dumpEnable && ensureDumpDir(yuvDumpDir)) {
    const std::string outPath = makeYuvDumpFilePath(
        tuning, pImgBuffer, "out", (streamTag != nullptr) ? streamTag : "yuv",
        reqIndex, reqCount);
    dumpImageBufferRaw(pImgBuffer, outPath);
  }

  const auto temporalHistoryStart = std::chrono::steady_clock::now();
  updateTemporalHistoryAfterAlgo(pImgBuffer, tuning, streamTag);
  const auto flushStart = std::chrono::steady_clock::now();

  pImgBuffer->syncCache(mcam::eCACHECTRL_FLUSH);
  const auto done = std::chrono::steady_clock::now();
  MY_LOGD("YUV post buffer done: stream=%s fmt=0x%x size=%dx%d costMs total=%lld "
          "temporalIn=%lld algo=%lld history=%lld flush=%lld",
          (streamTag != nullptr) ? streamTag : "yuv", fmt, size.w, size.h,
          static_cast<long long>(
              std::chrono::duration_cast<std::chrono::milliseconds>(
                  done - bufferStart)
                  .count()),
          static_cast<long long>(
              std::chrono::duration_cast<std::chrono::milliseconds>(
                  algoStart - temporalInStart)
                  .count()),
          static_cast<long long>(
              std::chrono::duration_cast<std::chrono::milliseconds>(
                  algoEnd - algoStart)
                  .count()),
          static_cast<long long>(
              std::chrono::duration_cast<std::chrono::milliseconds>(
                  flushStart - temporalHistoryStart)
                  .count()),
          static_cast<long long>(
              std::chrono::duration_cast<std::chrono::milliseconds>(
                  done - flushStart)
                  .count()));
  return MTRUE;
}

void runYuvPostAlgoOnRequestsImpl(const std::vector<MultiFramePlugin::Request::Ptr>& requests) {
  const auto tuning = queryYuvPostTuning();
  if (!tuning.enable) {
    return;
  }

  unordered_set<uintptr_t> processedYPlane;
  MINT32 appliedCount = 0;

  for (const auto& req : requests) {
    if (req == nullptr) {
      continue;
    }

#if (SUPPORT_YUV_BSS == 0)
    const MINT32 reqIndex = req->mRequestBSSIndex;
    const MINT32 reqCount = req->mRequestBSSCount;
#else
    const MINT32 reqIndex = req->mRequestIndex;
    const MINT32 reqCount = req->mRequestCount;
#endif
    const FrameSceneInfo scene = queryFrameSceneInfo(req);

    if (req->mOBufferFull != nullptr) {
      auto* pImgBuffer = req->mOBufferFull->acquire();
      uintptr_t key = (pImgBuffer != nullptr)
                          ? static_cast<uintptr_t>(pImgBuffer->getBufVA(0))
                          : 0;
      if (key != 0 && processedYPlane.insert(key).second &&
          runYuvPostAlgoOnImageBuffer(pImgBuffer, tuning, scene, "full",
                                      reqIndex, reqCount)) {
        ++appliedCount;
      }
    }

    if (req->mOBufferFull2 != nullptr) {
      auto* pImgBuffer = req->mOBufferFull2->acquire();
      uintptr_t key = (pImgBuffer != nullptr)
                          ? static_cast<uintptr_t>(pImgBuffer->getBufVA(0))
                          : 0;
      if (key != 0 && processedYPlane.insert(key).second &&
          runYuvPostAlgoOnImageBuffer(pImgBuffer, tuning, scene, "full2",
                                      reqIndex, reqCount)) {
        ++appliedCount;
      }
    }
  }

  MY_LOGD("YUV post algo applied on %d buffer(s), reqCount:%zu", appliedCount,
          requests.size());
}

}  // namespace

namespace NSCam {
namespace plugin {
namespace mfnr {

void runYuvPostAlgoOnRequests(
    const std::vector<NSCam::NSPipelinePlugin::MultiFramePlugin::Request::Ptr>&
        requests) {
  const MINT32 thirdAlgoFlags = readThirdAlgoFlagsFromRequests(requests);
  const bool coupledModeEnabled =
      ::mfnr::addalgo::isThirdAlgoFlagEnabled(
          thirdAlgoFlags, ::mfnr::addalgo::kThirdAlgoFlagCoupledMode);
  const bool yuvPostAlgoEnabled =
      ::mfnr::addalgo::isThirdAlgoFlagEnabled(
          thirdAlgoFlags, ::mfnr::addalgo::kThirdAlgoFlagYuvPost);
  if (!coupledModeEnabled || !yuvPostAlgoEnabled) {
    MY_LOGD("YUV post algo skipped: thirdAlgoFlags=%d coupled=%d yuvPost=%d",
            thirdAlgoFlags, coupledModeEnabled, yuvPostAlgoEnabled);
    return;
  }
  runYuvPostAlgoOnRequestsImpl(requests);
}

}  // namespace mfnr
}  // namespace plugin
}  // namespace NSCam
