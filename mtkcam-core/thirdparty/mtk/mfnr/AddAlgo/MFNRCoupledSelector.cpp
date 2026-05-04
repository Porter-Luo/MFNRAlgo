#include "MFNRCoupledSelector.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <climits>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <utility>
#include <vector>
#ifdef __ANDROID__
#include <android/log.h>
#endif

#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/std/Format.h>

#include <MFNRShotInfo/MFNRShotInfo.h>
#include <MFNRMonitor/MFNRMonitor.h>

#include "MFNRAlgoRequestSwitch.h"
#include "MFNRAlgo-lite/MFNRAlgoLite.h"
#include "RawConditioner/RawConditioner.h"

namespace {

using RequestPtr = NSCam::NSPipelinePlugin::MultiFramePlugin::Request::Ptr;
using FrameInput = mfnr::coupled::FrameInput;
using RawFrame = mfnr::coupled::RawFrame;
using BayerPattern = mfnr::coupled::BayerPattern;
using MetadataSource = mfnr::coupled::MetadataSource;

constexpr const char* kRawConditionerPushedTuningPath =
    "/data/vendor/camera_dump/rawconditioner_tuning.conf";
constexpr const char* kRawConditionerDefaultTuningPath =
    "/vendor/etc/camera/rawconditioner_tuning.conf";
constexpr const char* kMfnrLitePushedTuningPath =
    "/data/vendor/camera_dump/mfnr_lite_tuning.conf";
constexpr const char* kMfnrLiteDefaultTuningPath =
    "/vendor/etc/camera/mfnr_lite_tuning.conf";
constexpr MUINT32 kAndroidTagColorCorrectionGains = 0x00000002u;
constexpr MUINT32 kAndroidTagSensorTimestamp = 0x000e0010u;
constexpr MUINT32 kAndroidTagSensorDynamicBlackLevel = 0x000e001cu;

struct SelectorTuningConfig {
  int minSelectedCount = -1;
  float reserveMinScore = 0.0f;
  float emergencyReserveMinScore = -0.18f;
};

void selectorLogI(const char* fmt, ...) {
  va_list args;
  va_start(args, fmt);
#ifdef __ANDROID__
  __android_log_vprint(ANDROID_LOG_INFO, "MFNRCoupledSelector", fmt, args);
#else
  std::vfprintf(stderr, fmt, args);
#endif
  va_end(args);
}

int clampInt(int value, int minValue, int maxValue) {
  return std::max(minValue, std::min(value, maxValue));
}

float clampFloat(float value, float minValue, float maxValue) {
  return std::max(minValue, std::min(value, maxValue));
}

int getPropertyInt(const char* key, int defaultValue) {
  return NSCam::Utils::Properties::property_get_int32(key, defaultValue);
}

MINT32 readThirdAlgoFlagsFromRequests(const std::vector<RequestPtr>& requests) {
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

bool isMetaTraceEnabled() {
  return getPropertyInt("vendor.debug.mfnralgo.trace_meta", 0) > 0;
}

bool isDecisionTraceEnabled() {
  return getPropertyInt("vendor.debug.mfnralgo.trace_decision", 0) > 0;
}

const char* metadataSourceToString(MetadataSource source) {
  switch (source) {
    case MetadataSource::Dynamic:
      return "dynamic";
    case MetadataSource::Hal:
      return "hal";
    case MetadataSource::App:
      return "app";
    case MetadataSource::AePerframe:
      return "ae_perframe";
    case MetadataSource::Static:
      return "static";
    case MetadataSource::AwbPerframe:
      return "awb_perframe";
    case MetadataSource::Property:
      return "property";
    case MetadataSource::ShotInfo:
      return "shotinfo";
    case MetadataSource::None:
    default:
      return "none";
  }
}

bool hasMetadataTag(IMetadata* metadata, MUINT32 tag, size_t* outCount = nullptr) {
  if (outCount != nullptr) {
    *outCount = 0;
  }
  if (metadata == nullptr) {
    return false;
  }
  IMetadata::IEntry entry = metadata->entryFor(tag);
  if (entry.isEmpty()) {
    return false;
  }
  if (outCount != nullptr) {
    *outCount = static_cast<size_t>(entry.count());
  }
  return true;
}

std::string formatMetadataTagChunk(IMetadata* metadata, size_t begin, size_t end) {
  std::string text;
  if (metadata == nullptr || begin >= end) {
    return text;
  }
  char buffer[64] = {0};
  for (size_t i = begin; i < end; ++i) {
    const IMetadata::IEntry entry = metadata->entryAt(static_cast<MUINT>(i));
    if (!text.empty()) {
      text += " ";
    }
    std::snprintf(buffer, sizeof(buffer), "0x%08x[n=%d]",
                  static_cast<unsigned int>(entry.tag()), entry.count());
    text += buffer;
  }
  return text;
}

void dumpMetadataTagList(const char* label, IMetadata* metadata) {
  if (label == nullptr) {
    label = "unknown";
  }
  if (metadata == nullptr) {
    selectorLogI("[SelectorMetaDump] %s tags: null\n", label);
    return;
  }
  const size_t total = static_cast<size_t>(metadata->count());
  constexpr size_t kChunkSize = 12;
  for (size_t begin = 0; begin < total; begin += kChunkSize) {
    const size_t end = std::min(total, begin + kChunkSize);
    selectorLogI("[SelectorMetaDump] %s tags[%zu..%zu)/%zu: %s\n", label, begin,
                 end, total,
                 formatMetadataTagChunk(metadata, begin, end).c_str());
  }
}

std::string joinIndexList(const std::vector<size_t>& values) {
  std::string text;
  for (size_t i = 0; i < values.size(); ++i) {
    if (!text.empty()) {
      text += ",";
    }
    text += std::to_string(values[i]);
  }
  return text;
}

std::string trimString(const std::string& text) {
  const size_t begin = text.find_first_not_of(" \t\r\n");
  if (begin == std::string::npos) {
    return "";
  }
  const size_t end = text.find_last_not_of(" \t\r\n");
  return text.substr(begin, end - begin + 1);
}

std::string toLowerAscii(std::string text) {
  for (char& c : text) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return text;
}

template <typename T>
bool getMetadataEntryWithFallback(IMetadata* primary,
                                  MetadataSource primarySource,
                                  IMetadata* secondary,
                                  MetadataSource secondarySource,
                                  IMetadata* tertiary,
                                  MetadataSource tertiarySource,
                                  MUINT32 tag,
                                  T* out,
                                  MetadataSource* outSource = nullptr) {
  if (out == nullptr) {
    return false;
  }
  if (primary != nullptr && IMetadata::getEntry<T>(primary, tag, *out)) {
    if (outSource != nullptr) {
      *outSource = primarySource;
    }
    return true;
  }
  if (secondary != nullptr && IMetadata::getEntry<T>(secondary, tag, *out)) {
    if (outSource != nullptr) {
      *outSource = secondarySource;
    }
    return true;
  }
  if (tertiary != nullptr && IMetadata::getEntry<T>(tertiary, tag, *out)) {
    if (outSource != nullptr) {
      *outSource = tertiarySource;
    }
    return true;
  }
  return false;
}

template <typename T, size_t N>
bool getMetadataArray(IMetadata* metadata, MUINT32 tag, std::array<T, N>* out) {
  if (metadata == nullptr || out == nullptr) {
    return false;
  }
  IMetadata::IEntry entry = metadata->entryFor(tag);
  if (entry.tag() == IMetadata::IEntry::BAD_TAG ||
      static_cast<size_t>(entry.count()) < N) {
    return false;
  }
  for (size_t i = 0; i < N; ++i) {
    (*out)[i] = entry.itemAt(static_cast<int>(i), NSCam::Type2Type<T>());
  }
  return true;
}

template <typename T, size_t N>
bool getMetadataArrayWithFallback(IMetadata* primary,
                                  MetadataSource primarySource,
                                  IMetadata* secondary,
                                  MetadataSource secondarySource,
                                  IMetadata* tertiary,
                                  MetadataSource tertiarySource,
                                  MUINT32 tag,
                                  std::array<T, N>* out,
                                  MetadataSource* outSource = nullptr) {
  if (out == nullptr) {
    return false;
  }
  if (getMetadataArray<T, N>(primary, tag, out)) {
    if (outSource != nullptr) {
      *outSource = primarySource;
    }
    return true;
  }
  if (getMetadataArray<T, N>(secondary, tag, out)) {
    if (outSource != nullptr) {
      *outSource = secondarySource;
    }
    return true;
  }
  if (getMetadataArray<T, N>(tertiary, tag, out)) {
    if (outSource != nullptr) {
      *outSource = tertiarySource;
    }
    return true;
  }
  return false;
}

bool fillIsoExposureFromAePerframe(IMetadata* halMeta, FrameInput* frame) {
  if (halMeta == nullptr || frame == nullptr) {
    return false;
  }

  IMetadata::Memory aeInfoMemory;
  if (!IMetadata::getEntry<IMetadata::Memory>(
          halMeta, MTK_3A_AE_PERFRAME_RESULT, aeInfoMemory)) {
    return false;
  }
  frame->meta.hasAePerframeResult = true;
  frame->meta.aePerframeResultSize =
      static_cast<int32_t>(std::min<size_t>(aeInfoMemory.size(), INT32_MAX));
  if (aeInfoMemory.size() != sizeof(struct mtk::hal3a::mtk_hal3a_ae_info)) {
    return false;
  }

  const auto* aeInfo =
      reinterpret_cast<const struct mtk::hal3a::mtk_hal3a_ae_info*>(
          aeInfoMemory.array());
  if (aeInfo == nullptr) {
    return false;
  }
  frame->meta.aePerframeParsed = true;
  frame->meta.aePerframeIso = aeInfo->ae_iso;
  frame->meta.aePerframeExposureUs = aeInfo->ae_exposure_time;

  bool updated = false;
  if (frame->meta.iso <= 0 && aeInfo->ae_iso > 0) {
    frame->meta.iso = aeInfo->ae_iso;
    frame->meta.isoSource = MetadataSource::AePerframe;
    updated = true;
  }

  if (frame->meta.exposureNs <= 0 && aeInfo->ae_exposure_time > 0) {
    // Platforms differ on ae_exposure_time unit. On this target, values like
    // 70002804 / 99995376 are clearly already in ns. Keep us fallback for
    // smaller values so older builds still work.
    const MINT64 exposureRaw = static_cast<MINT64>(aeInfo->ae_exposure_time);
    const MINT64 exposureNs64 =
        (exposureRaw > 2000000LL) ? exposureRaw : (exposureRaw * 1000LL);
    frame->meta.exposureNs =
        static_cast<int32_t>(std::max<MINT64>(0, std::min<MINT64>(exposureNs64, INT32_MAX)));
    frame->meta.exposureSource = MetadataSource::AePerframe;
    updated = true;
  }

  return updated;
}

bool fillWhiteBalanceFromAwbPerframe(IMetadata* halMeta, FrameInput* frame) {
  if (halMeta == nullptr || frame == nullptr) {
    return false;
  }

  IMetadata::Memory awbInfoMemory;
#ifdef MTK_3A_AWB_PERFRAME_RESULT
  if (!IMetadata::getEntry<IMetadata::Memory>(
          halMeta, MTK_3A_AWB_PERFRAME_RESULT, awbInfoMemory)) {
    if (isMetaTraceEnabled()) {
      selectorLogI("[SelectorMeta] AWB perframe tag missing in hal meta\n");
    }
    return false;
  }
#else
  return false;
#endif

  if (awbInfoMemory.size() != sizeof(struct mtk::hal3a::mtk_hal3a_awb_info)) {
    if (isMetaTraceEnabled()) {
      selectorLogI("[SelectorMeta] AWB perframe size mismatch: %zu vs %zu\n",
                   awbInfoMemory.size(),
                   sizeof(struct mtk::hal3a::mtk_hal3a_awb_info));
    }
    return false;
  }

  const auto* awbInfo =
      reinterpret_cast<const struct mtk::hal3a::mtk_hal3a_awb_info*>(
          awbInfoMemory.array());
  if (awbInfo == nullptr || awbInfo->full_gain.g_x512 <= 0) {
    if (isMetaTraceEnabled()) {
      selectorLogI("[SelectorMeta] AWB perframe invalid payload: ptr=%p g=%d\n",
                   awbInfo,
                   awbInfo ? awbInfo->full_gain.g_x512 : -1);
    }
    return false;
  }

  const float scale = 1.0f / 512.0f;
  const float r = std::max(0.0f, awbInfo->full_gain.r_x512 * scale);
  const float g = std::max(0.0f, awbInfo->full_gain.g_x512 * scale);
  const float b = std::max(0.0f, awbInfo->full_gain.b_x512 * scale);
  if (r <= 0.0f || g <= 0.0f || b <= 0.0f) {
    if (isMetaTraceEnabled()) {
      selectorLogI("[SelectorMeta] AWB perframe invalid gains: r=%.3f g=%.3f b=%.3f\n",
                   r, g, b);
    }
    return false;
  }

  frame->meta.whiteBalanceGain = {r, g, g, b};
  frame->meta.whiteBalanceGainSource = MetadataSource::AwbPerframe;
  return true;
}

bool fillWhiteBalanceFromAwbGainTags(IMetadata* halMeta, FrameInput* frame) {
  if (halMeta == nullptr || frame == nullptr) {
    return false;
  }

#if defined(MTK_AWB_RGAIN) && defined(MTK_AWB_GGAIN) && defined(MTK_AWB_BGAIN)
  MINT32 rGain = 0;
  MINT32 gGain = 0;
  MINT32 bGain = 0;
  if (!IMetadata::getEntry<MINT32>(halMeta, MTK_AWB_RGAIN, rGain) ||
      !IMetadata::getEntry<MINT32>(halMeta, MTK_AWB_GGAIN, gGain) ||
      !IMetadata::getEntry<MINT32>(halMeta, MTK_AWB_BGAIN, bGain)) {
    return false;
  }

  if (rGain <= 0 || gGain <= 0 || bGain <= 0) {
    return false;
  }

  const float scale = 1.0f / 512.0f;
  frame->meta.whiteBalanceGain = {
      std::max(0.0f, static_cast<float>(rGain) * scale),
      std::max(0.0f, static_cast<float>(gGain) * scale),
      std::max(0.0f, static_cast<float>(gGain) * scale),
      std::max(0.0f, static_cast<float>(bGain) * scale)};
  frame->meta.whiteBalanceGainSource = MetadataSource::Hal;
  return true;
#else
  (void)halMeta;
  (void)frame;
  return false;
#endif
}

bool getStaticSensorInfo(int sensorId, NSCam::SensorStaticInfo* out) {
  if (out == nullptr || sensorId < 0) {
    return false;
  }
  const auto* sensorList = NSCam::IHalSensorList::get();
  if (sensorList == nullptr) {
    return false;
  }
  const MUINT32 sensorDev =
      static_cast<MUINT32>(sensorList->querySensorDevIdx(sensorId));
  sensorList->querySensorStaticInfo(sensorDev, out);
  return true;
}

std::array<float, 4> remapCfaQuadToChannelOrder(const std::array<float, 4>& cfaValues,
                                                int32_t bayerPattern) {
  switch (static_cast<BayerPattern>(bayerPattern)) {
    case BayerPattern::RGGB:
      return {cfaValues[0], cfaValues[1], cfaValues[2], cfaValues[3]};
    case BayerPattern::GRBG:
      return {cfaValues[1], cfaValues[0], cfaValues[3], cfaValues[2]};
    case BayerPattern::GBRG:
      return {cfaValues[2], cfaValues[3], cfaValues[0], cfaValues[1]};
    case BayerPattern::BGGR:
      return {cfaValues[3], cfaValues[2], cfaValues[1], cfaValues[0]};
    case BayerPattern::Unknown:
    default:
      return cfaValues;
  }
}

bool parseBoolValue(const std::string& text, bool* out) {
  if (out == nullptr) {
    return false;
  }
  const std::string v = toLowerAscii(trimString(text));
  if (v == "1" || v == "true" || v == "on" || v == "yes") {
    *out = true;
    return true;
  }
  if (v == "0" || v == "false" || v == "off" || v == "no") {
    *out = false;
    return true;
  }
  return false;
}

bool parseIntValue(const std::string& text, int* out) {
  if (out == nullptr) {
    return false;
  }
  errno = 0;
  char* end = nullptr;
  const long v = std::strtol(text.c_str(), &end, 10);
  if (errno != 0 || end == text.c_str() || *end != '\0') {
    return false;
  }
  *out = static_cast<int>(v);
  return true;
}

bool parseInt64Value(const std::string& text, int64_t* out) {
  if (out == nullptr) {
    return false;
  }
  errno = 0;
  char* end = nullptr;
  const long long v = std::strtoll(text.c_str(), &end, 10);
  if (errno != 0 || end == text.c_str() || *end != '\0') {
    return false;
  }
  *out = static_cast<int64_t>(v);
  return true;
}

bool parseFloatValue(const std::string& text, float* out) {
  if (out == nullptr) {
    return false;
  }
  errno = 0;
  char* end = nullptr;
  const float v = std::strtof(text.c_str(), &end);
  if (errno != 0 || end == text.c_str() || *end != '\0') {
    return false;
  }
  *out = v;
  return true;
}

bool loadKeyValueConfigFile(
    const char* path, std::vector<std::pair<std::string, std::string>>* outItems) {
  if (path == nullptr || outItems == nullptr) {
    return false;
  }
  std::ifstream fin(path);
  if (!fin.good()) {
    return false;
  }

  std::string line;
  while (std::getline(fin, line)) {
    const size_t comment = line.find('#');
    if (comment != std::string::npos) {
      line.erase(comment);
    }
    line = trimString(line);
    if (line.empty()) {
      continue;
    }
    const size_t eq = line.find('=');
    if (eq == std::string::npos) {
      continue;
    }
    const std::string key = trimString(line.substr(0, eq));
    const std::string value = trimString(line.substr(eq + 1));
    if (!key.empty() && !value.empty()) {
      outItems->push_back({key, value});
    }
  }
  return true;
}

bool parseMfbMode(const std::string& text, mfnr::coupled::MfbMode* outMode) {
  if (outMode == nullptr) {
    return false;
  }
  const std::string v = toLowerAscii(trimString(text));
  if (v == "0" || v == "off") {
    *outMode = mfnr::coupled::MfbMode::Off;
    return true;
  }
  if (v == "1" || v == "mfll" || v == "mfb" || v == "mfll(mfb:1)") {
    *outMode = mfnr::coupled::MfbMode::Mfll;
    return true;
  }
  if (v == "2" || v == "ais") {
    *outMode = mfnr::coupled::MfbMode::Ais;
    return true;
  }
  return false;
}

bool applyRawConditionerTuningKey(
    const std::string& key,
    const std::string& value,
    mfnr::precondition::ConditionerConfig* cfg) {
  if (cfg == nullptr) {
    return false;
  }

#define APPLY_BOOL(field, name)                          \
  if (key == name) {                                     \
    bool v = cfg->field;                                 \
    if (parseBoolValue(value, &v)) cfg->field = v;       \
    return true;                                         \
  }
#define APPLY_INT(field, name, lo, hi)                   \
  if (key == name) {                                     \
    int v = cfg->field;                                  \
    if (parseIntValue(value, &v)) cfg->field = clampInt(v, lo, hi); \
    return true;                                         \
  }
#define APPLY_FLOAT(field, name, lo, hi)                 \
  if (key == name) {                                     \
    float v = cfg->field;                                \
    if (parseFloatValue(value, &v))                      \
      cfg->field = clampFloat(v, lo, hi);               \
    return true;                                         \
  }

  APPLY_BOOL(enableRowColumnCorrection, "enableRowColumnCorrection");
  APPLY_FLOAT(rowCorrectionStrength, "rowCorrectionStrength", 0.0f, 1.0f);
  APPLY_FLOAT(columnCorrectionStrength, "columnCorrectionStrength", 0.0f, 1.0f);
  APPLY_FLOAT(maxRowOffset, "maxRowOffset", 0.0f, 256.0f);
  APPLY_FLOAT(maxColumnOffset, "maxColumnOffset", 0.0f, 256.0f);

  APPLY_BOOL(enableStripeSuppression, "enableStripeSuppression");
  APPLY_FLOAT(stripeSuppressionStrength, "stripeSuppressionStrength", 0.0f, 1.0f);

  APPLY_BOOL(enableHotPixelRepair, "enableHotPixelRepair");
  APPLY_FLOAT(hotPixelThreshold, "hotPixelThreshold", 8.0f, 2048.0f);
  APPLY_BOOL(enableHotPixelHighIsoOnly, "enableHotPixelHighIsoOnly");
  APPLY_FLOAT(hotPixelMinIso, "hotPixelMinIso", 0.0f, 12800.0f);
  APPLY_FLOAT(hotPixelMinExposureMs, "hotPixelMinExposureMs", 0.0f, 1000.0f);
  APPLY_BOOL(hotPixelGateUseAnd, "hotPixelGateUseAnd");
  APPLY_INT(hotPixelRepairMaxThreads, "hotPixelRepairMaxThreads", 0, 16);
  APPLY_INT(hotPixelRepairRowBlock, "hotPixelRepairRowBlock", 16, 256);

  APPLY_BOOL(enableIsoExposureGate, "enableIsoExposureGate");
  APPLY_FLOAT(isoExposureGateMinIso, "isoExposureGateMinIso", 0.0f, 12800.0f);
  APPLY_FLOAT(isoExposureGateMinExposureMs, "isoExposureGateMinExposureMs", 0.0f, 1000.0f);
  APPLY_BOOL(isoExposureGateUseAnd, "isoExposureGateUseAnd");

  APPLY_BOOL(enableBlackLevelResidualCorrection, "enableBlackLevelResidualCorrection");
  APPLY_FLOAT(maxBlackLevelResidual, "maxBlackLevelResidual", 0.0f, 128.0f);
  APPLY_BOOL(enableCrossFrameSignalNormalize, "enableCrossFrameSignalNormalize");
  APPLY_FLOAT(signalNormalizeStrength, "signalNormalizeStrength", 0.0f, 1.0f);
  APPLY_FLOAT(signalNormalizeDarkPercentile, "signalNormalizeDarkPercentile", 0.02f, 0.60f);
  APPLY_FLOAT(signalNormalizeMidPercentile, "signalNormalizeMidPercentile", 0.20f, 0.90f);
  APPLY_FLOAT(signalNormalizeMaxScaleDelta, "signalNormalizeMaxScaleDelta", 0.0f, 0.50f);
  APPLY_FLOAT(signalNormalizeMaxOffset, "signalNormalizeMaxOffset", 0.0f, 128.0f);
  APPLY_BOOL(signalNormalizeApplyToBase, "signalNormalizeApplyToBase");
  APPLY_BOOL(enableGainAwareNormalization, "enableGainAwareNormalization");
  APPLY_FLOAT(gainAnchor, "gainAnchor", 1.0f, 64.0f);
  APPLY_FLOAT(gainNormalizationStrength, "gainNormalizationStrength", 0.0f, 1.0f);
  APPLY_FLOAT(maxGainAdjustment, "maxGainAdjustment", 0.0f, 256.0f);
  APPLY_BOOL(enableHighFrequencySuppression, "enableHighFrequencySuppression");
  APPLY_FLOAT(highFrequencyThreshold, "highFrequencyThreshold", 1.0f, 2048.0f);
  APPLY_FLOAT(highFrequencyStrength, "highFrequencyStrength", 0.0f, 1.0f);
  APPLY_FLOAT(maxHighFrequencyAdjustment, "maxHighFrequencyAdjustment", 0.0f, 256.0f);
  APPLY_FLOAT(highFrequencyMinWritebackDelta, "highFrequencyMinWritebackDelta", 0.0f, 16.0f);

  APPLY_BOOL(enableDarkRegionProtection, "enableDarkRegionProtection");
  APPLY_FLOAT(darkProtectionSigma, "darkProtectionSigma", 0.5f, 32.0f);
  APPLY_FLOAT(colorConsistencyStrength, "colorConsistencyStrength", 0.0f, 1.0f);
  APPLY_BOOL(enableLocalChromaRatioConstraint, "enableLocalChromaRatioConstraint");
  APPLY_FLOAT(chromaRatioConstraintStrength, "chromaRatioConstraintStrength", 0.0f, 1.0f);
  APPLY_FLOAT(chromaRatioDeltaLimit, "chromaRatioDeltaLimit", 0.0f, 1.0f);
  APPLY_FLOAT(chromaRatioMinGreen, "chromaRatioMinGreen", 0.0f, 128.0f);

  APPLY_FLOAT(tileTemporalSmoothing, "tileTemporalSmoothing", 0.0f, 0.95f);
  APPLY_INT(analysisSampleStep, "analysisSampleStep", 1, 8);
  APPLY_BOOL(enableTileSceneGrading, "enableTileSceneGrading");
  APPLY_FLOAT(sceneDarkLumaThreshold, "sceneDarkLumaThreshold", 8.0f, 255.0f);
  APPLY_FLOAT(sceneDarkLowTextureScale, "sceneDarkLowTextureScale", 0.1f, 2.0f);
  APPLY_FLOAT(sceneDarkHighTextureScale, "sceneDarkHighTextureScale", 0.1f, 2.0f);
  APPLY_FLOAT(sceneBrightLowTextureScale, "sceneBrightLowTextureScale", 0.1f, 2.0f);
  APPLY_FLOAT(sceneBrightHighTextureScale, "sceneBrightHighTextureScale", 0.1f, 2.0f);
  APPLY_FLOAT(sceneHighMotionThreshold, "sceneHighMotionThreshold", 0.0f, 1.0f);
  APPLY_FLOAT(sceneHighMotionScale, "sceneHighMotionScale", 0.1f, 2.0f);
  APPLY_FLOAT(noiseModelLumaPivot, "noiseModelLumaPivot", 8.0f, 255.0f);
  APPLY_FLOAT(darkChannelSigmaBoost, "darkChannelSigmaBoost", 0.5f, 4.0f);
  APPLY_FLOAT(brightChannelSigmaScale, "brightChannelSigmaScale", 0.1f, 2.0f);
  APPLY_FLOAT(isoSigmaReference, "isoSigmaReference", 100.0f, 12800.0f);
  APPLY_FLOAT(isoSigmaScaleStrength, "isoSigmaScaleStrength", 0.0f, 2.0f);

  APPLY_FLOAT(maxRewriteRatio, "maxRewriteRatio", 0.001f, 0.2f);
  APPLY_FLOAT(maxStrongRewriteRatio, "maxStrongRewriteRatio", 0.001f, 0.2f);
  APPLY_BOOL(enableTextureAwareControl, "enableTextureAwareControl");
  APPLY_FLOAT(lowTextureRatioThreshold, "lowTextureRatioThreshold", 0.1f, 4.0f);
  APPLY_FLOAT(highTextureRatioThreshold, "highTextureRatioThreshold", 0.1f, 4.0f);
  APPLY_FLOAT(lowTextureDarkStrengthScale, "lowTextureDarkStrengthScale", 0.1f, 2.0f);
  APPLY_FLOAT(highTextureEdgeProtectBoost, "highTextureEdgeProtectBoost", 0.0f, 1.0f);
  APPLY_BOOL(enableDirectionalHfSuppression, "enableDirectionalHfSuppression");
  APPLY_FLOAT(directionalHfEdgePreserve, "directionalHfEdgePreserve", 0.0f, 1.0f);
  APPLY_BOOL(enablePersistentDefectMap, "enablePersistentDefectMap");
  APPLY_INT(persistentDefectHitThreshold, "persistentDefectHitThreshold", 1, 15);
  APPLY_INT(persistentDefectMaxCount, "persistentDefectMaxCount", 1, 15);
  APPLY_INT(persistentDefectDecayStep, "persistentDefectDecayStep", 0, 4);
  APPLY_FLOAT(persistentDefectPullBoost, "persistentDefectPullBoost", 0.0f, 1.0f);
  APPLY_BOOL(enableQualityGuard, "enableQualityGuard");
  APPLY_FLOAT(qualityGuardDarkChromaThreshold, "qualityGuardDarkChromaThreshold", 1.0f, 64.0f);
  APPLY_FLOAT(qualityGuardChromaIncreaseThreshold, "qualityGuardChromaIncreaseThreshold", 0.05f, 1.0f);
  APPLY_FLOAT(qualityGuardEdgeLossThreshold, "qualityGuardEdgeLossThreshold", 0.05f, 1.0f);
  APPLY_FLOAT(qualityGuardMaxBlendBack, "qualityGuardMaxBlendBack", 0.0f, 1.0f);
  APPLY_FLOAT(qualityGuardDarkLumaThreshold, "qualityGuardDarkLumaThreshold", 8.0f, 255.0f);

  APPLY_BOOL(enableBoundaryGuard, "enableBoundaryGuard");
  APPLY_FLOAT(boundaryGradientThreshold, "boundaryGradientThreshold", 16.0f, 1024.0f);
  APPLY_FLOAT(boundaryProtectionStrength, "boundaryProtectionStrength", 0.0f, 1.0f);
  APPLY_FLOAT(boundaryMinScale, "boundaryMinScale", 0.0f, 1.0f);

  APPLY_BOOL(enableDarkChromaStabilization, "enableDarkChromaStabilization");
  APPLY_FLOAT(darkChromaStabilizationStrength, "darkChromaStabilizationStrength", 0.0f, 1.0f);
  APPLY_FLOAT(darkChromaLumaThreshold, "darkChromaLumaThreshold", 8.0f, 255.0f);
  APPLY_FLOAT(darkChromaMaxAdjustment, "darkChromaMaxAdjustment", 1.0f, 64.0f);
  APPLY_FLOAT(darkChromaMinWritebackDelta, "darkChromaMinWritebackDelta", 0.0f, 16.0f);
  APPLY_BOOL(enableResidualShrink, "enableResidualShrink");
  APPLY_FLOAT(residualShrinkStrength, "residualShrinkStrength", 0.0f, 1.0f);
  APPLY_FLOAT(residualShrinkSigmaMul, "residualShrinkSigmaMul", 0.5f, 3.0f);
  APPLY_FLOAT(residualShrinkMaxAdjustment, "residualShrinkMaxAdjustment", 1.0f, 64.0f);
  APPLY_FLOAT(residualShrinkMinWritebackDelta, "residualShrinkMinWritebackDelta", 0.0f, 16.0f);
  APPLY_BOOL(enableResidualQuantileAdaptation, "enableResidualQuantileAdaptation");
  APPLY_FLOAT(residualQuantileP50Scale, "residualQuantileP50Scale", 0.5f, 3.0f);
  APPLY_FLOAT(residualQuantileSpanInfluence, "residualQuantileSpanInfluence", 0.0f, 2.0f);
  APPLY_BOOL(enableDarkFlatDenoise, "enableDarkFlatDenoise");
  APPLY_FLOAT(darkFlatDenoiseStrength, "darkFlatDenoiseStrength", 0.0f, 1.0f);
  APPLY_FLOAT(darkFlatLumaThreshold, "darkFlatLumaThreshold", 8.0f, 4096.0f);
  APPLY_FLOAT(darkFlatGradientThreshold, "darkFlatGradientThreshold", 4.0f, 1024.0f);
  APPLY_FLOAT(darkFlatMaxAdjustment, "darkFlatMaxAdjustment", 1.0f, 128.0f);
  APPLY_FLOAT(darkFlatMinPull, "darkFlatMinPull", 0.0f, 64.0f);
  APPLY_FLOAT(darkFlatMinWritebackDelta, "darkFlatMinWritebackDelta", 0.0f, 16.0f);
  APPLY_BOOL(darkFlatApplyToRefFrames, "darkFlatApplyToRefFrames");
  APPLY_BOOL(enableFastBayerDenoise, "enableFastBayerDenoise");
  APPLY_FLOAT(fastBayerDenoiseStrength, "fastBayerDenoiseStrength", 0.0f, 1.0f);
  APPLY_FLOAT(fastBayerDenoiseDarkLumaThreshold, "fastBayerDenoiseDarkLumaThreshold", 8.0f, 4096.0f);
  APPLY_FLOAT(fastBayerDenoiseLumaThreshold, "fastBayerDenoiseLumaThreshold", 8.0f, 4096.0f);
  APPLY_FLOAT(fastBayerDenoiseBrightLumaThreshold, "fastBayerDenoiseBrightLumaThreshold", 8.0f, 4096.0f);
  APPLY_FLOAT(fastBayerDenoiseDarkStrengthScale, "fastBayerDenoiseDarkStrengthScale", 0.0f, 2.0f);
  APPLY_FLOAT(fastBayerDenoiseMidStrengthScale, "fastBayerDenoiseMidStrengthScale", 0.0f, 2.0f);
  APPLY_FLOAT(fastBayerDenoiseBrightStrengthScale, "fastBayerDenoiseBrightStrengthScale", 0.0f, 2.0f);
  APPLY_FLOAT(fastBayerDenoiseIsoStart, "fastBayerDenoiseIsoStart", 0.0f, 12800.0f);
  APPLY_FLOAT(fastBayerDenoiseIsoFull, "fastBayerDenoiseIsoFull", 0.0f, 12800.0f);
  APPLY_FLOAT(fastBayerDenoiseExposureStartMs, "fastBayerDenoiseExposureStartMs", 0.0f, 1000.0f);
  APPLY_FLOAT(fastBayerDenoiseExposureFullMs, "fastBayerDenoiseExposureFullMs", 0.0f, 1000.0f);
  APPLY_FLOAT(fastBayerDenoiseLowLightMinScale, "fastBayerDenoiseLowLightMinScale", 0.0f, 2.0f);
  APPLY_FLOAT(fastBayerDenoiseLowLightMaxScale, "fastBayerDenoiseLowLightMaxScale", 0.0f, 2.0f);
  APPLY_FLOAT(fastBayerDenoiseGradientThreshold, "fastBayerDenoiseGradientThreshold", 4.0f, 1024.0f);
  APPLY_FLOAT(fastBayerDenoiseHardEdgeThreshold, "fastBayerDenoiseHardEdgeThreshold", 4.0f, 2048.0f);
  APPLY_FLOAT(fastBayerDenoiseMaxAdjustment, "fastBayerDenoiseMaxAdjustment", 1.0f, 128.0f);
  APPLY_FLOAT(fastBayerDenoiseMinDelta, "fastBayerDenoiseMinDelta", 0.0f, 16.0f);
  APPLY_FLOAT(fastBayerDenoiseRefStrengthScale, "fastBayerDenoiseRefStrengthScale", 0.0f, 1.5f);
  APPLY_FLOAT(fastBayerDenoiseRedBlueScale, "fastBayerDenoiseRedBlueScale", 0.0f, 1.5f);
  APPLY_INT(fastBayerDenoiseFrameStride, "fastBayerDenoiseFrameStride", 1, 16);
  APPLY_INT(fastBayerDenoiseMaxFrameMs, "fastBayerDenoiseMaxFrameMs", 0, 2000);
  APPLY_FLOAT(fastBayerDenoiseMaxRewriteRatio, "fastBayerDenoiseMaxRewriteRatio", 0.001f, 0.5f);
  APPLY_FLOAT(fastBayerDenoiseMaxStrongRewriteRatio, "fastBayerDenoiseMaxStrongRewriteRatio", 0.001f, 0.2f);

  APPLY_FLOAT(cfaStrengthScaleR, "cfaStrengthScaleR", 0.5f, 2.0f);
  APPLY_FLOAT(cfaStrengthScaleGr, "cfaStrengthScaleGr", 0.5f, 2.0f);
  APPLY_FLOAT(cfaStrengthScaleGb, "cfaStrengthScaleGb", 0.5f, 2.0f);
  APPLY_FLOAT(cfaStrengthScaleB, "cfaStrengthScaleB", 0.5f, 2.0f);
  APPLY_FLOAT(wbThresholdInfluence, "wbThresholdInfluence", 0.0f, 1.0f);
  APPLY_FLOAT(blackLevelSigmaInfluence, "blackLevelSigmaInfluence", 0.0f, 1.0f);
  APPLY_BOOL(enableTemporalConsistency, "enableTemporalConsistency");
  APPLY_FLOAT(temporalConsistencyAlpha, "temporalConsistencyAlpha", 0.0f, 0.95f);
  APPLY_FLOAT(temporalDarkChromaMinScale, "temporalDarkChromaMinScale", 0.4f, 1.5f);
  APPLY_FLOAT(temporalDarkChromaMaxScale, "temporalDarkChromaMaxScale", 0.6f, 2.0f);
  APPLY_FLOAT(temporalResidualMinScale, "temporalResidualMinScale", 0.4f, 1.5f);
  APPLY_FLOAT(temporalResidualMaxScale, "temporalResidualMaxScale", 0.6f, 2.0f);

  APPLY_BOOL(enableInputShaperMode, "enableInputShaperMode");
  APPLY_FLOAT(inputShaperStrengthScale, "inputShaperStrengthScale", 0.3f, 1.0f);
  APPLY_FLOAT(inputShaperMinIsoForPostPass, "inputShaperMinIsoForPostPass", 0.0f, 6400.0f);
  APPLY_FLOAT(inputShaperEdgeHardThreshold, "inputShaperEdgeHardThreshold", 16.0f, 1024.0f);
  APPLY_FLOAT(inputShaperMaxPostPassRewriteRatio, "inputShaperMaxPostPassRewriteRatio", 0.001f, 0.1f);
  APPLY_FLOAT(inputShaperMaxPostPassEdgeLoss, "inputShaperMaxPostPassEdgeLoss", 0.01f, 0.5f);
  APPLY_BOOL(inputShaperLightRefFrames, "inputShaperLightRefFrames");
  APPLY_BOOL(inputShaperDisablePersistentDefectMap, "inputShaperDisablePersistentDefectMap");
  APPLY_BOOL(inputShaperBaseFastPath, "inputShaperBaseFastPath");
  APPLY_BOOL(inputShaperBaseEnableBlackLevelResidual, "inputShaperBaseEnableBlackLevelResidual");
  APPLY_BOOL(inputShaperBaseEnableRowColumn, "inputShaperBaseEnableRowColumn");
  APPLY_BOOL(inputShaperBaseEnableHotPixel, "inputShaperBaseEnableHotPixel");
  APPLY_FLOAT(inputShaperBaseGainNormalizationScale, "inputShaperBaseGainNormalizationScale", 0.0f, 2.0f);
  APPLY_FLOAT(inputShaperBaseMaxGainAdjustmentScale, "inputShaperBaseMaxGainAdjustmentScale", 0.0f, 2.0f);
  APPLY_FLOAT(inputShaperBaseHighFrequencyScale, "inputShaperBaseHighFrequencyScale", 0.0f, 2.0f);
  APPLY_FLOAT(inputShaperBaseMaxHighFrequencyAdjustmentScale, "inputShaperBaseMaxHighFrequencyAdjustmentScale", 0.0f, 2.0f);
  APPLY_FLOAT(inputShaperBaseDarkFlatStrengthScale, "inputShaperBaseDarkFlatStrengthScale", 0.0f, 2.0f);
  APPLY_FLOAT(inputShaperBaseDarkFlatMaxAdjustment, "inputShaperBaseDarkFlatMaxAdjustment", 0.0f, 128.0f);
  APPLY_BOOL(inputShaperBaseEnableDarkChroma, "inputShaperBaseEnableDarkChroma");
  APPLY_FLOAT(inputShaperBaseDarkChromaStrengthScale, "inputShaperBaseDarkChromaStrengthScale", 0.0f, 2.0f);
  APPLY_BOOL(inputShaperBaseEnableResidualShrink, "inputShaperBaseEnableResidualShrink");
  APPLY_FLOAT(inputShaperBaseResidualShrinkStrengthScale, "inputShaperBaseResidualShrinkStrengthScale", 0.0f, 2.0f);
  APPLY_FLOAT(inputShaperBaseResidualShrinkMaxAdjustment, "inputShaperBaseResidualShrinkMaxAdjustment", 0.0f, 128.0f);
  APPLY_FLOAT(inputShaperBasePostPassRewriteRatio, "inputShaperBasePostPassRewriteRatio", 0.0f, 0.5f);
  APPLY_FLOAT(inputShaperBasePostPassEdgeLoss, "inputShaperBasePostPassEdgeLoss", 0.0f, 0.5f);
  APPLY_BOOL(captureSafeMode, "captureSafeMode");
  APPLY_INT(captureMaxRunMs, "captureMaxRunMs", 0, 10000);
  APPLY_INT(captureMaxFullFrames, "captureMaxFullFrames", 0, 16);
  APPLY_INT(captureMaxLightRefFrames, "captureMaxLightRefFrames", 0, 16);
  APPLY_BOOL(enableFastDarkFlatDenoise, "enableFastDarkFlatDenoise");

  APPLY_BOOL(enableDebugDump, "enableDebugDump");
  if (key == "debugDumpDir") {
    cfg->debugDumpDir = value;
    return true;
  }
  APPLY_INT(debugDumpMaxFrames, "debugDumpMaxFrames", 0, 512);
  APPLY_INT(debugDumpFrameStride, "debugDumpFrameStride", 1, 64);
  APPLY_BOOL(debugDumpPgm, "debugDumpPgm");
  APPLY_BOOL(debugDumpRaw, "debugDumpRaw");

#undef APPLY_BOOL
#undef APPLY_INT
#undef APPLY_FLOAT
  return false;
}

bool loadRawConditionerTuning(
    const char* path,
    mfnr::precondition::ConditionerConfig* cfg,
    bool enableLog) {
  std::vector<std::pair<std::string, std::string>> kv;
  if (!loadKeyValueConfigFile(path, &kv)) {
    if (enableLog) {
      selectorLogI("[Selector] RawConditioner tuning not found: %s\n", path);
    }
    return false;
  }
  int applied = 0;
  for (const auto& item : kv) {
    if (applyRawConditionerTuningKey(item.first, item.second, cfg)) {
      ++applied;
    }
  }
  if (enableLog) {
    selectorLogI("[Selector] RawConditioner tuning loaded: %s (keys=%d)\n", path, applied);
  }
  return true;
}

void applyRawConditionerCaptureSafetyProfile(
    mfnr::precondition::ConditionerConfig* cfg) {
  if (cfg == nullptr) {
    return;
  }

  cfg->enableDebugDump =
      getPropertyInt("vendor.debug.rawcond.dump",
                     cfg->enableDebugDump ? 1 : 0) > 0;
  cfg->debugDumpMaxFrames =
      clampInt(getPropertyInt("vendor.debug.rawcond.dump_max_frames",
                              cfg->debugDumpMaxFrames),
               0, 6);
  cfg->debugDumpFrameStride =
      clampInt(getPropertyInt("vendor.debug.rawcond.dump_stride",
                              cfg->debugDumpFrameStride),
               1, 64);

  cfg->enableInputShaperMode = true;
  cfg->inputShaperLightRefFrames = true;
  cfg->inputShaperBaseFastPath = true;
  cfg->inputShaperDisablePersistentDefectMap = true;
  cfg->enablePersistentDefectMap = false;

  cfg->captureSafeMode =
      getPropertyInt("vendor.debug.rawcond.capture_safe",
                     cfg->captureSafeMode ? 1 : 0) > 0;
  cfg->captureMaxRunMs =
      clampInt(getPropertyInt("vendor.debug.rawcond.max_run_ms",
                              cfg->captureMaxRunMs),
               0, 10000);
  cfg->captureMaxFullFrames =
      clampInt(getPropertyInt("vendor.debug.rawcond.max_full_frames",
                              cfg->captureMaxFullFrames),
               0, 16);
  cfg->captureMaxLightRefFrames =
      clampInt(getPropertyInt("vendor.debug.rawcond.max_light_ref_frames",
                              cfg->captureMaxLightRefFrames),
               0, 16);
  cfg->enableFastDarkFlatDenoise =
      getPropertyInt("vendor.debug.rawcond.fast_darkflat",
                     cfg->enableFastDarkFlatDenoise ? 1 : 0) > 0;
  cfg->enableFastBayerDenoise =
      getPropertyInt("vendor.debug.rawcond.fast_bayer",
                     cfg->enableFastBayerDenoise ? 1 : 0) > 0;
  cfg->fastBayerDenoiseMaxFrameMs =
      clampInt(getPropertyInt("vendor.debug.rawcond.fast_bayer_max_frame_ms",
                              cfg->fastBayerDenoiseMaxFrameMs),
               0, 2000);

  const bool allowSlowHeavyPost =
      getPropertyInt("vendor.debug.rawcond.allow_slow_heavy_post", 0) > 0;
  const bool enableHeavyPost =
      !cfg->captureSafeMode && allowSlowHeavyPost &&
      getPropertyInt("vendor.debug.rawcond.heavy_post", 0) > 0;
  if (!enableHeavyPost) {
    cfg->enableGainAwareNormalization = false;
    cfg->enableHighFrequencySuppression = false;
    cfg->enableDarkChromaStabilization = false;
    cfg->enableResidualShrink = false;
    cfg->enableQualityGuard = false;
    cfg->enableCrossFrameSignalNormalize = false;
  }
  if (cfg->captureSafeMode) {
    cfg->captureMaxFullFrames = std::max(1, cfg->captureMaxFullFrames);
    cfg->darkFlatApplyToRefFrames = cfg->captureMaxLightRefFrames > 0 &&
                                    cfg->darkFlatApplyToRefFrames;
    cfg->enableFastDarkFlatDenoise = true;
  }
}

bool applyMfnrLiteTuningKey(
    const std::string& key,
    const std::string& value,
    mfnr::coupled::EngineConfig* cfg,
    SelectorTuningConfig* selectorCfg) {
  if (cfg == nullptr || selectorCfg == nullptr) {
    return false;
  }

#define APPLY_BOOL(field, name)                          \
  if (key == name) {                                     \
    bool v = cfg->field;                                 \
    if (parseBoolValue(value, &v)) cfg->field = v;       \
    return true;                                         \
  }
#define APPLY_INT(field, name, lo, hi)                   \
  if (key == name) {                                     \
    int v = cfg->field;                                  \
    if (parseIntValue(value, &v)) cfg->field = clampInt(v, lo, hi); \
    return true;                                         \
  }
#define APPLY_FLOAT(field, name, lo, hi)                 \
  if (key == name) {                                     \
    float v = cfg->field;                                \
    if (parseFloatValue(value, &v))                      \
      cfg->field = clampFloat(v, lo, hi);               \
    return true;                                         \
  }

  APPLY_INT(alignment.pyramidLevels, "pyramidLevels", 1, 5);
  APPLY_INT(alignment.searchRadius, "searchRadius", 2, 24);
  APPLY_INT(alignment.patchRadius, "patchRadius", 2, 8);
  APPLY_INT(alignment.sampleStep, "sampleStep", 1, 8);
  APPLY_INT(alignment.motionSampleStep, "motionSampleStep", 1, 8);

  APPLY_FLOAT(motion.diffThreshold, "diffThreshold", 16.0f, 512.0f);
  APPLY_FLOAT(motion.motionThreshold, "motionThreshold", 0.05f, 1.0f);
  APPLY_FLOAT(motion.confidenceFloor, "confidenceFloor", 0.01f, 1.0f);
  APPLY_INT(motion.motionTileSize, "motionTileSize", 16, 256);
  APPLY_FLOAT(motion.motionHardRejectP90, "motionHardRejectP90", 0.1f, 1.0f);
  APPLY_FLOAT(motion.severeSaturationRatio, "severeSaturationRatio", 0.05f, 1.0f);
  APPLY_FLOAT(motion.minQualityScore, "minQualityScore", -2.0f, 1.0f);
  APPLY_FLOAT(motion.minQualitySoftFloor, "minQualitySoftFloor", -2.0f, 1.0f);
  APPLY_FLOAT(motion.minQualityRelaxMargin, "minQualityRelaxMargin", 0.0f, 1.0f);
  APPLY_FLOAT(motion.scoreWeightConfidence, "scoreWeightConfidence", 0.0f, 4.0f);
  APPLY_FLOAT(motion.scoreWeightMotion, "scoreWeightMotion", 0.0f, 4.0f);
  APPLY_FLOAT(motion.scoreWeightBlur, "scoreWeightBlur", 0.0f, 4.0f);
  APPLY_FLOAT(motion.scoreWeightExposureDiff, "scoreWeightExposureDiff", 0.0f, 4.0f);
  APPLY_FLOAT(motion.scoreWeightSaturation, "scoreWeightSaturation", 0.0f, 4.0f);
  APPLY_FLOAT(motion.scoreWeightPrior, "scoreWeightPrior", 0.0f, 4.0f);
  APPLY_FLOAT(motion.scoreWeightNoise, "scoreWeightNoise", 0.0f, 4.0f);
  APPLY_FLOAT(motion.noiseSoftThreshold, "noiseSoftThreshold", 0.0f, 1.0f);
  APPLY_FLOAT(motion.noiseHardReject, "noiseHardReject", 0.02f, 1.0f);
  APPLY_FLOAT(motion.noiseDarkLumaRatio, "noiseDarkLumaRatio", 0.01f, 0.80f);
  APPLY_FLOAT(motion.noiseFlatGradientThreshold, "noiseFlatGradientThreshold", 8.0f, 1024.0f);
  APPLY_BOOL(motion.enableDynamicTarget, "enableDynamicTarget");
  APPLY_INT(motion.dynamicLowLightIso, "dynamicLowLightIso", 100, 12800);
  APPLY_INT(motion.dynamicLowLightExposureNs, "dynamicLowLightExposureNs", 1000000, 1000000000);
  APPLY_FLOAT(motion.dynamicHighMotionP90, "dynamicHighMotionP90", 0.1f, 1.0f);
  APPLY_FLOAT(motion.dynamicVeryHighMotionP90, "dynamicVeryHighMotionP90", 0.1f, 1.0f);
  APPLY_INT(motion.dynamicNightTargetMin, "dynamicNightTargetMin", 1, 12);
  APPLY_INT(motion.dynamicNightTargetMax, "dynamicNightTargetMax", 1, 12);
  APPLY_INT(motion.dynamicHighMotionTarget, "dynamicHighMotionTarget", 1, 12);
  APPLY_INT(motion.dynamicVeryHighMotionTarget, "dynamicVeryHighMotionTarget", 1, 12);
  APPLY_BOOL(motion.enableAggressiveRescue, "enableAggressiveRescue");

  APPLY_BOOL(platform.enableMFNRAlgo, "enableMFNRAlgo");
  APPLY_INT(platform.targetFrameCount, "targetFrameCount", 1, 12);
  APPLY_BOOL(platform.requirePureRaw, "requirePureRaw");
  APPLY_BOOL(platform.requireRrzo, "requireRrzo");
  APPLY_BOOL(platform.forceMfbMfll, "forceMfbMfll");
  APPLY_INT(platform.frontDummy, "frontDummy", 0, 8);
  APPLY_INT(platform.postDummy, "postDummy", 0, 8);
  if (key == "nvramQueryIndex") {
    int v = cfg->platform.nvramQueryIndex;
    if (parseIntValue(value, &v)) cfg->platform.nvramQueryIndex = v;
    return true;
  }
  if (key == "tuningIndexHint") {
    int64_t v = cfg->platform.tuningIndexHint;
    if (parseInt64Value(value, &v)) cfg->platform.tuningIndexHint = v;
    return true;
  }
  if (key == "mfbMode") {
    mfnr::coupled::MfbMode mode = cfg->platform.mfbMode;
    if (parseMfbMode(value, &mode)) cfg->platform.mfbMode = mode;
    return true;
  }
  APPLY_BOOL(platform.enableDebugDump, "enableDebugDump");
  APPLY_BOOL(platform.enableDebugDumpProperty, "enableDebugDumpProperty");
  if (key == "debugDumpPropertyKey") {
    cfg->platform.debugDumpPropertyKey = value;
    return true;
  }
  APPLY_BOOL(platform.dumpAlignedRaw, "dumpAlignedRaw");
  if (key == "debugDumpDir") {
    cfg->platform.debugDumpDir = value;
    return true;
  }

#undef APPLY_BOOL
#undef APPLY_INT
#undef APPLY_FLOAT

  if (key == "minSelectedCount" || key == "selectorMinSelectedCount") {
    int v = selectorCfg->minSelectedCount;
    if (parseIntValue(value, &v)) selectorCfg->minSelectedCount = v;
    return true;
  }
  if (key == "reserveMinScore" || key == "selectorReserveMinScore") {
    float v = selectorCfg->reserveMinScore;
    if (parseFloatValue(value, &v)) selectorCfg->reserveMinScore = v;
    return true;
  }
  if (key == "emergencyReserveMinScore" ||
      key == "selectorEmergencyReserveMinScore") {
    float v = selectorCfg->emergencyReserveMinScore;
    if (parseFloatValue(value, &v)) selectorCfg->emergencyReserveMinScore = v;
    return true;
  }
  return false;
}

bool loadMfnrLiteTuning(
    const char* path,
    mfnr::coupled::EngineConfig* cfg,
    SelectorTuningConfig* selectorCfg,
    bool enableLog) {
  std::vector<std::pair<std::string, std::string>> kv;
  if (!loadKeyValueConfigFile(path, &kv)) {
    if (enableLog) {
      selectorLogI("[Selector] MFNRAlgo-lite tuning not found: %s\n", path);
    }
    return false;
  }
  int applied = 0;
  for (const auto& item : kv) {
    if (applyMfnrLiteTuningKey(item.first, item.second, cfg, selectorCfg)) {
      ++applied;
    }
  }
  if (enableLog) {
    selectorLogI("[Selector] MFNRAlgo-lite tuning loaded: %s (keys=%d)\n", path, applied);
  }
  return true;
}

std::vector<size_t> fallbackOrder(const std::vector<RequestPtr>& requests) {
  std::vector<size_t> order;
  order.reserve(requests.size());
  for (size_t i = 0; i < requests.size(); ++i) {
    if (requests[i] != nullptr) {
      order.push_back(i);
    }
  }
  return order;
}

bool unpackRaw10MipiRow(const uint8_t* srcRow,
                        int srcBytes,
                        uint16_t* dstRow,
                        int pixelCount) {
  const int groups = pixelCount / 4;
  const int remain = pixelCount % 4;
  const int requiredBytes = groups * 5 + (remain > 0 ? (remain + 1) : 0);
  if (srcBytes < requiredBytes) {
    return false;
  }

  int srcIndex = 0;
  int dstIndex = 0;
  for (int g = 0; g < groups; ++g) {
    const uint8_t b0 = srcRow[srcIndex + 0];
    const uint8_t b1 = srcRow[srcIndex + 1];
    const uint8_t b2 = srcRow[srcIndex + 2];
    const uint8_t b3 = srcRow[srcIndex + 3];
    const uint8_t b4 = srcRow[srcIndex + 4];
    dstRow[dstIndex + 0] =
        static_cast<uint16_t>((static_cast<uint16_t>(b0) << 2) | (b4 & 0x03));
    dstRow[dstIndex + 1] = static_cast<uint16_t>(
        (static_cast<uint16_t>(b1) << 2) | ((b4 >> 2) & 0x03));
    dstRow[dstIndex + 2] = static_cast<uint16_t>(
        (static_cast<uint16_t>(b2) << 2) | ((b4 >> 4) & 0x03));
    dstRow[dstIndex + 3] = static_cast<uint16_t>(
        (static_cast<uint16_t>(b3) << 2) | ((b4 >> 6) & 0x03));
    srcIndex += 5;
    dstIndex += 4;
  }

  if (remain > 0) {
    const uint16_t byte1 = static_cast<uint16_t>(srcRow[srcIndex + 0]);
    const uint16_t byte2 = static_cast<uint16_t>(srcRow[srcIndex + 1]);
    dstRow[dstIndex + 0] = static_cast<uint16_t>(((byte2 & 0x03) << 8) | byte1);
    if (remain > 1) {
      const uint16_t byte3 = static_cast<uint16_t>(srcRow[srcIndex + 2]);
      dstRow[dstIndex + 1] = static_cast<uint16_t>(
          ((byte3 & 0x0F) << 6) | ((byte2 & 0xFC) >> 2));
      if (remain > 2) {
        const uint16_t byte4 = static_cast<uint16_t>(srcRow[srcIndex + 3]);
        dstRow[dstIndex + 2] = static_cast<uint16_t>(
            ((byte4 & 0x3F) << 4) | ((byte3 & 0xF0) >> 4));
      }
    }
  }
  return true;
}

bool unpackRaw10MtkRow(const uint8_t* srcRow,
                       int srcBytes,
                       uint16_t* dstRow,
                       int pixelCount) {
  const int groups = pixelCount / 4;
  const int remain = pixelCount % 4;
  const int requiredBytes = groups * 5 + (remain > 0 ? (remain + 1) : 0);
  if (srcBytes < requiredBytes) {
    return false;
  }

  int srcIndex = 0;
  int dstIndex = 0;
  for (int g = 0; g < groups; ++g) {
    const uint16_t byte1 = static_cast<uint16_t>(srcRow[srcIndex + 0]);
    const uint16_t byte2 = static_cast<uint16_t>(srcRow[srcIndex + 1]);
    const uint16_t byte3 = static_cast<uint16_t>(srcRow[srcIndex + 2]);
    const uint16_t byte4 = static_cast<uint16_t>(srcRow[srcIndex + 3]);
    const uint16_t byte5 = static_cast<uint16_t>(srcRow[srcIndex + 4]);
    dstRow[dstIndex + 0] = static_cast<uint16_t>(((byte2 & 0x03) << 8) | byte1);
    dstRow[dstIndex + 1] = static_cast<uint16_t>(
        ((byte3 & 0x0F) << 6) | ((byte2 & 0xFC) >> 2));
    dstRow[dstIndex + 2] = static_cast<uint16_t>(
        ((byte4 & 0x3F) << 4) | ((byte3 & 0xF0) >> 4));
    dstRow[dstIndex + 3] = static_cast<uint16_t>(
        ((byte5 & 0xFF) << 2) | ((byte4 & 0xC0) >> 6));
    srcIndex += 5;
    dstIndex += 4;
  }

  if (remain > 0) {
    const uint16_t byte1 = static_cast<uint16_t>(srcRow[srcIndex + 0]);
    const uint16_t byte2 = static_cast<uint16_t>(srcRow[srcIndex + 1]);
    dstRow[dstIndex + 0] = static_cast<uint16_t>(((byte2 & 0x03) << 8) | byte1);
    if (remain > 1) {
      const uint16_t byte3 = static_cast<uint16_t>(srcRow[srcIndex + 2]);
      dstRow[dstIndex + 1] = static_cast<uint16_t>(
          ((byte3 & 0x0F) << 6) | ((byte2 & 0xFC) >> 2));
      if (remain > 2) {
        const uint16_t byte4 = static_cast<uint16_t>(srcRow[srcIndex + 3]);
        dstRow[dstIndex + 2] = static_cast<uint16_t>(
            ((byte4 & 0x3F) << 4) | ((byte3 & 0xF0) >> 4));
      }
    }
  }
  return true;
}

bool packRaw10MipiRow(const uint16_t* srcRow,
                      int pixelCount,
                      uint8_t* dstRow,
                      int dstBytes) {
  const int groups = pixelCount / 4;
  const int remain = pixelCount % 4;
  const int requiredBytes = groups * 5 + (remain > 0 ? (remain + 1) : 0);
  if (srcRow == nullptr || dstRow == nullptr || dstBytes < requiredBytes) {
    return false;
  }

  int srcIndex = 0;
  int dstIndex = 0;
  for (int g = 0; g < groups; ++g) {
    const uint16_t p0 = static_cast<uint16_t>(std::min<int>(srcRow[srcIndex + 0], 1023));
    const uint16_t p1 = static_cast<uint16_t>(std::min<int>(srcRow[srcIndex + 1], 1023));
    const uint16_t p2 = static_cast<uint16_t>(std::min<int>(srcRow[srcIndex + 2], 1023));
    const uint16_t p3 = static_cast<uint16_t>(std::min<int>(srcRow[srcIndex + 3], 1023));
    dstRow[dstIndex + 0] = static_cast<uint8_t>((p0 >> 2) & 0xFF);
    dstRow[dstIndex + 1] = static_cast<uint8_t>((p1 >> 2) & 0xFF);
    dstRow[dstIndex + 2] = static_cast<uint8_t>((p2 >> 2) & 0xFF);
    dstRow[dstIndex + 3] = static_cast<uint8_t>((p3 >> 2) & 0xFF);
    dstRow[dstIndex + 4] = static_cast<uint8_t>(
        (p0 & 0x03) | ((p1 & 0x03) << 2) |
        ((p2 & 0x03) << 4) | ((p3 & 0x03) << 6));
    srcIndex += 4;
    dstIndex += 5;
  }

  if (remain > 0) {
    dstRow[dstIndex + remain] = 0;
    for (int i = 0; i < remain; ++i) {
      const uint16_t p = static_cast<uint16_t>(std::min<int>(srcRow[srcIndex + i], 1023));
      dstRow[dstIndex + i] = static_cast<uint8_t>((p >> 2) & 0xFF);
      dstRow[dstIndex + remain] |= static_cast<uint8_t>((p & 0x03) << (2 * i));
    }
  }
  return true;
}

bool packRaw10MtkRow(const uint16_t* srcRow,
                     int pixelCount,
                     uint8_t* dstRow,
                     int dstBytes) {
  const int groups = pixelCount / 4;
  const int remain = pixelCount % 4;
  const int requiredBytes = groups * 5 + (remain > 0 ? (remain + 1) : 0);
  if (srcRow == nullptr || dstRow == nullptr || dstBytes < requiredBytes) {
    return false;
  }

  int srcIndex = 0;
  int dstIndex = 0;
  for (int g = 0; g < groups; ++g) {
    const uint16_t p0 = static_cast<uint16_t>(std::min<int>(srcRow[srcIndex + 0], 1023));
    const uint16_t p1 = static_cast<uint16_t>(std::min<int>(srcRow[srcIndex + 1], 1023));
    const uint16_t p2 = static_cast<uint16_t>(std::min<int>(srcRow[srcIndex + 2], 1023));
    const uint16_t p3 = static_cast<uint16_t>(std::min<int>(srcRow[srcIndex + 3], 1023));
    dstRow[dstIndex + 0] = static_cast<uint8_t>(p0 & 0xFF);
    dstRow[dstIndex + 1] =
        static_cast<uint8_t>(((p0 >> 8) & 0x03) | ((p1 & 0x3F) << 2));
    dstRow[dstIndex + 2] =
        static_cast<uint8_t>(((p1 >> 6) & 0x0F) | ((p2 & 0x0F) << 4));
    dstRow[dstIndex + 3] =
        static_cast<uint8_t>(((p2 >> 4) & 0x3F) | ((p3 & 0x03) << 6));
    dstRow[dstIndex + 4] = static_cast<uint8_t>((p3 >> 2) & 0xFF);
    srcIndex += 4;
    dstIndex += 5;
  }

  if (remain > 0) {
    const uint16_t p0 = static_cast<uint16_t>(std::min<int>(srcRow[srcIndex + 0], 1023));
    dstRow[dstIndex + 0] = static_cast<uint8_t>(p0 & 0xFF);
    dstRow[dstIndex + 1] = static_cast<uint8_t>((p0 >> 8) & 0x03);
    if (remain > 1) {
      const uint16_t p1 = static_cast<uint16_t>(std::min<int>(srcRow[srcIndex + 1], 1023));
      dstRow[dstIndex + 1] |= static_cast<uint8_t>((p1 & 0x3F) << 2);
      dstRow[dstIndex + 2] = static_cast<uint8_t>((p1 >> 6) & 0x0F);
      if (remain > 2) {
        const uint16_t p2 = static_cast<uint16_t>(std::min<int>(srcRow[srcIndex + 2], 1023));
        dstRow[dstIndex + 2] |= static_cast<uint8_t>((p2 & 0x0F) << 4);
        dstRow[dstIndex + 3] = static_cast<uint8_t>((p2 >> 4) & 0x3F);
      }
    }
  }
  return true;
}

bool unpackRaw12Row(const uint8_t* srcRow,
                    int srcBytes,
                    uint16_t* dstRow,
                    int pixelCount) {
  const int pairs = pixelCount / 2;
  const int remain = pixelCount % 2;
  const int requiredBytes = pairs * 3 + (remain > 0 ? 2 : 0);
  if (srcBytes < requiredBytes) {
    return false;
  }

  int srcIndex = 0;
  int dstIndex = 0;
  for (int p = 0; p < pairs; ++p) {
    const uint8_t b0 = srcRow[srcIndex + 0];
    const uint8_t b1 = srcRow[srcIndex + 1];
    const uint8_t b2 = srcRow[srcIndex + 2];
    dstRow[dstIndex + 0] =
        static_cast<uint16_t>((static_cast<uint16_t>(b0) << 4) | (b2 & 0x0F));
    dstRow[dstIndex + 1] = static_cast<uint16_t>(
        (static_cast<uint16_t>(b1) << 4) | ((b2 >> 4) & 0x0F));
    srcIndex += 3;
    dstIndex += 2;
  }
  if (remain > 0) {
    const uint8_t b0 = srcRow[srcIndex + 0];
    const uint8_t b1 = srcRow[srcIndex + 1];
    dstRow[dstIndex] =
        static_cast<uint16_t>((static_cast<uint16_t>(b0) << 4) | (b1 & 0x0F));
  }
  return true;
}

bool packRaw12Row(const uint16_t* srcRow,
                  int pixelCount,
                  uint8_t* dstRow,
                  int dstBytes) {
  const int pairs = pixelCount / 2;
  const int remain = pixelCount % 2;
  const int requiredBytes = pairs * 3 + (remain > 0 ? 2 : 0);
  if (srcRow == nullptr || dstRow == nullptr || dstBytes < requiredBytes) {
    return false;
  }

  int srcIndex = 0;
  int dstIndex = 0;
  for (int p = 0; p < pairs; ++p) {
    const uint16_t p0 = static_cast<uint16_t>(std::min<int>(srcRow[srcIndex + 0], 4095));
    const uint16_t p1 = static_cast<uint16_t>(std::min<int>(srcRow[srcIndex + 1], 4095));
    dstRow[dstIndex + 0] = static_cast<uint8_t>((p0 >> 4) & 0xFF);
    dstRow[dstIndex + 1] = static_cast<uint8_t>((p1 >> 4) & 0xFF);
    dstRow[dstIndex + 2] = static_cast<uint8_t>((p0 & 0x0F) | ((p1 & 0x0F) << 4));
    srcIndex += 2;
    dstIndex += 3;
  }
  if (remain > 0) {
    const uint16_t p0 = static_cast<uint16_t>(std::min<int>(srcRow[srcIndex], 4095));
    dstRow[dstIndex + 0] = static_cast<uint8_t>((p0 >> 4) & 0xFF);
    dstRow[dstIndex + 1] = static_cast<uint8_t>(p0 & 0x0F);
  }
  return true;
}

bool decodeRawToFrame(mcam::IImageBuffer* imageBuffer, RawFrame* rawOut) {
  if (imageBuffer == nullptr || rawOut == nullptr) {
    return false;
  }

  const NSCam::MSize size = imageBuffer->getImgSize();
  const int width = size.w;
  const int height = size.h;
  const int format = imageBuffer->getImgFormat();
  const int strideBytes = static_cast<int>(imageBuffer->getBufStridesInBytes(0));
  const uintptr_t va = static_cast<uintptr_t>(imageBuffer->getBufVA(0));
  if (width <= 0 || height <= 0 || strideBytes <= 0 || va == 0U) {
    return false;
  }

  rawOut->resize(width, height);
  const uint8_t* srcBase = reinterpret_cast<const uint8_t*>(va);
  const int packed10Bytes = (width * 10 + 7) / 8;
  const int packed12Bytes = (width * 12 + 7) / 8;

  const bool raw10ByFormat = (format == NSCam::eImgFmt_BAYER10 ||
                              format == NSCam::eImgFmt_BAYER10_MIPI);
  const bool raw12ByFormat = (format == NSCam::eImgFmt_BAYER12);
  const bool unpackedByFormat = (format == NSCam::eImgFmt_BAYER10_UNPAK ||
                                 format == NSCam::eImgFmt_BAYER12_UNPAK);

  const bool raw10ByStride =
      (!raw10ByFormat && !raw12ByFormat && !unpackedByFormat &&
       strideBytes >= packed10Bytes && strideBytes < packed12Bytes);
  const bool raw12ByStride =
      (!raw10ByFormat && !raw12ByFormat && !unpackedByFormat &&
       strideBytes >= packed12Bytes && strideBytes < width * 2);

  if (raw10ByFormat || raw10ByStride) {
    const bool useMtkRaw10Layout =
        getPropertyInt("vendor.debug.mfnralgo.raw10_layout", 1) != 0;
    for (int y = 0; y < height; ++y) {
      const uint8_t* srcRow = srcBase + static_cast<size_t>(y) * strideBytes;
      uint16_t* dstRow =
          &rawOut->pixels[static_cast<size_t>(y) * rawOut->stride];
      const bool ok = useMtkRaw10Layout
                          ? unpackRaw10MtkRow(srcRow, strideBytes, dstRow, width)
                          : unpackRaw10MipiRow(srcRow, strideBytes, dstRow, width);
      if (!ok) {
        return false;
      }
    }
    return true;
  }

  if (raw12ByFormat || raw12ByStride) {
    for (int y = 0; y < height; ++y) {
      const uint8_t* srcRow = srcBase + static_cast<size_t>(y) * strideBytes;
      uint16_t* dstRow =
          &rawOut->pixels[static_cast<size_t>(y) * rawOut->stride];
      if (!unpackRaw12Row(srcRow, strideBytes, dstRow, width)) {
        return false;
      }
    }
    return true;
  }

  if (unpackedByFormat || strideBytes >= width * 2) {
    for (int y = 0; y < height; ++y) {
      const uint16_t* srcRow16 =
          reinterpret_cast<const uint16_t*>(srcBase + static_cast<size_t>(y) * strideBytes);
      uint16_t* dstRow =
          &rawOut->pixels[static_cast<size_t>(y) * rawOut->stride];
      for (int x = 0; x < width; ++x) {
        dstRow[x] = srcRow16[x];
      }
    }
    return true;
  }

  return false;
}

bool encodeRawFrameToBuffer(const RawFrame& raw, mcam::IImageBuffer* imageBuffer) {
  if (imageBuffer == nullptr || !raw.isValid()) {
    return false;
  }

  const NSCam::MSize size = imageBuffer->getImgSize();
  const int width = size.w;
  const int height = size.h;
  const int format = imageBuffer->getImgFormat();
  const int strideBytes = static_cast<int>(imageBuffer->getBufStridesInBytes(0));
  const uintptr_t va = static_cast<uintptr_t>(imageBuffer->getBufVA(0));
  if (width <= 0 || height <= 0 || strideBytes <= 0 || va == 0U ||
      raw.width != width || raw.height != height) {
    return false;
  }

  uint8_t* dstBase = reinterpret_cast<uint8_t*>(va);
  const int packed10Bytes = (width * 10 + 7) / 8;
  const int packed12Bytes = (width * 12 + 7) / 8;

  const bool raw10ByFormat = (format == NSCam::eImgFmt_BAYER10 ||
                              format == NSCam::eImgFmt_BAYER10_MIPI);
  const bool raw12ByFormat = (format == NSCam::eImgFmt_BAYER12);
  const bool unpackedRaw10ByFormat = (format == NSCam::eImgFmt_BAYER10_UNPAK);
  const bool unpackedRaw12ByFormat = (format == NSCam::eImgFmt_BAYER12_UNPAK);
  const bool unpackedByFormat = unpackedRaw10ByFormat || unpackedRaw12ByFormat;

  const bool raw10ByStride =
      (!raw10ByFormat && !raw12ByFormat && !unpackedByFormat &&
       strideBytes >= packed10Bytes && strideBytes < packed12Bytes);
  const bool raw12ByStride =
      (!raw10ByFormat && !raw12ByFormat && !unpackedByFormat &&
       strideBytes >= packed12Bytes && strideBytes < width * 2);

  if (raw10ByFormat || raw10ByStride) {
    const bool useMtkRaw10Layout =
        getPropertyInt("vendor.debug.mfnralgo.raw10_layout", 1) != 0;
    for (int y = 0; y < height; ++y) {
      const uint16_t* srcRow = &raw.pixels[static_cast<size_t>(y) * raw.stride];
      uint8_t* dstRow = dstBase + static_cast<size_t>(y) * strideBytes;
      const bool ok = useMtkRaw10Layout
                          ? packRaw10MtkRow(srcRow, width, dstRow, strideBytes)
                          : packRaw10MipiRow(srcRow, width, dstRow, strideBytes);
      if (!ok) {
        return false;
      }
    }
    imageBuffer->syncCache(mcam::eCACHECTRL_FLUSH);
    return true;
  }

  if (raw12ByFormat || raw12ByStride) {
    for (int y = 0; y < height; ++y) {
      const uint16_t* srcRow = &raw.pixels[static_cast<size_t>(y) * raw.stride];
      uint8_t* dstRow = dstBase + static_cast<size_t>(y) * strideBytes;
      if (!packRaw12Row(srcRow, width, dstRow, strideBytes)) {
        return false;
      }
    }
    imageBuffer->syncCache(mcam::eCACHECTRL_FLUSH);
    return true;
  }

  if (unpackedByFormat || strideBytes >= width * 2) {
    const int maxValue = unpackedRaw10ByFormat ? 1023 : 4095;
    for (int y = 0; y < height; ++y) {
      const uint16_t* srcRow = &raw.pixels[static_cast<size_t>(y) * raw.stride];
      uint16_t* dstRow16 = reinterpret_cast<uint16_t*>(
          dstBase + static_cast<size_t>(y) * strideBytes);
      for (int x = 0; x < width; ++x) {
        dstRow16[x] = static_cast<uint16_t>(std::min<int>(srcRow[x], maxValue));
      }
    }
    imageBuffer->syncCache(mcam::eCACHECTRL_FLUSH);
    return true;
  }

  return false;
}

bool writeRawFrameToRequest(const RequestPtr& request, const RawFrame& raw) {
  if (request == nullptr || request->mIBufferFull == nullptr) {
    return false;
  }
  mcam::IImageBuffer* imageBuffer = request->mIBufferFull->acquire();
  return encodeRawFrameToBuffer(raw, imageBuffer);
}

int32_t toBayerPattern(MINT32 cfa) {
  switch (cfa) {
#ifdef MTK_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT_RGGB
    case MTK_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT_RGGB:
      return static_cast<int32_t>(BayerPattern::RGGB);
#endif
#ifdef MTK_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT_GRBG
    case MTK_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT_GRBG:
      return static_cast<int32_t>(BayerPattern::GRBG);
#endif
#ifdef MTK_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT_GBRG
    case MTK_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT_GBRG:
      return static_cast<int32_t>(BayerPattern::GBRG);
#endif
#ifdef MTK_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT_BGGR
    case MTK_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT_BGGR:
      return static_cast<int32_t>(BayerPattern::BGGR);
#endif
    default:
      return static_cast<int32_t>(BayerPattern::Unknown);
  }
}

int32_t toBayerPatternFromDebugValue(int value) {
  if (value >= static_cast<int>(BayerPattern::RGGB) &&
      value <= static_cast<int>(BayerPattern::BGGR)) {
    return value;
  }
  switch (value) {
    case 0:
      return static_cast<int32_t>(BayerPattern::RGGB);
    case 1:
      return static_cast<int32_t>(BayerPattern::GRBG);
    case 2:
      return static_cast<int32_t>(BayerPattern::GBRG);
    case 3:
      return static_cast<int32_t>(BayerPattern::BGGR);
    default:
      return static_cast<int32_t>(BayerPattern::Unknown);
  }
}

int32_t toBayerPatternFromSensorFormatOrder(MUINT32 order) {
#ifdef SENSOR_FORMAT_ORDER_RAW_R
  if (order == SENSOR_FORMAT_ORDER_RAW_R) {
    return static_cast<int32_t>(BayerPattern::RGGB);
  }
#endif
#ifdef SENSOR_FORMAT_ORDER_RAW_Gr
  if (order == SENSOR_FORMAT_ORDER_RAW_Gr) {
    return static_cast<int32_t>(BayerPattern::GRBG);
  }
#endif
#ifdef SENSOR_FORMAT_ORDER_RAW_Gb
  if (order == SENSOR_FORMAT_ORDER_RAW_Gb) {
    return static_cast<int32_t>(BayerPattern::GBRG);
  }
#endif
#ifdef SENSOR_FORMAT_ORDER_RAW_B
  if (order == SENSOR_FORMAT_ORDER_RAW_B) {
    return static_cast<int32_t>(BayerPattern::BGGR);
  }
#endif
  switch (order) {
    case 0:
      return static_cast<int32_t>(BayerPattern::BGGR);
    case 1:
      return static_cast<int32_t>(BayerPattern::GBRG);
    case 2:
      return static_cast<int32_t>(BayerPattern::GRBG);
    case 3:
      return static_cast<int32_t>(BayerPattern::RGGB);
    default:
      break;
  }
  return static_cast<int32_t>(BayerPattern::Unknown);
}

void fillMetadata(const RequestPtr& request,
                  int fallbackSensorMode,
                  FrameInput* frame) {
  if (request == nullptr || frame == nullptr) {
    return;
  }

  IMetadata* appMeta = request->mIMetadataApp ? request->mIMetadataApp->acquire() : nullptr;
  IMetadata* halMeta = request->mIMetadataHal ? request->mIMetadataHal->acquire() : nullptr;
  IMetadata* dynamicMeta =
      request->mIMetadataDynamic ? request->mIMetadataDynamic->acquire() : nullptr;
  const bool traceMeta = isMetaTraceEnabled();
  frame->meta.hasAppMetadataHandle = (request->mIMetadataApp != nullptr);
  frame->meta.hasHalMetadataHandle = (request->mIMetadataHal != nullptr);
  frame->meta.hasDynamicMetadataHandle = (request->mIMetadataDynamic != nullptr);
  frame->meta.hasAppMetadata = (appMeta != nullptr);
  frame->meta.hasHalMetadata = (halMeta != nullptr);
  frame->meta.hasDynamicMetadata = (dynamicMeta != nullptr);
  NSCam::SensorStaticInfo staticSensorInfo;
  const bool hasStaticSensorInfo =
      getStaticSensorInfo(request->mSensorId, &staticSensorInfo);

  MINT64 timestampNs = 0;
#ifdef MTK_SENSOR_TIMESTAMP
  if (getMetadataEntryWithFallback<MINT64>(
          dynamicMeta, MetadataSource::Dynamic,
          halMeta, MetadataSource::Hal,
          appMeta, MetadataSource::App,
          MTK_SENSOR_TIMESTAMP, &timestampNs, &frame->meta.timestampSource)) {
    frame->meta.timestampNs = timestampNs;
  }
#endif
  if (frame->meta.timestampSource == MetadataSource::None &&
      getMetadataEntryWithFallback<MINT64>(
          dynamicMeta, MetadataSource::Dynamic,
          halMeta, MetadataSource::Hal,
          appMeta, MetadataSource::App,
          kAndroidTagSensorTimestamp, &timestampNs, &frame->meta.timestampSource)) {
    frame->meta.timestampNs = timestampNs;
    selectorLogI("[Selector] numeric timestamp fallback: ts=%lld\n",
                 static_cast<long long>(frame->meta.timestampNs));
  }

  MINT32 iso = 0;
#ifdef MTK_SENSOR_SENSITIVITY
  if (getMetadataEntryWithFallback<MINT32>(
          dynamicMeta, MetadataSource::Dynamic,
          halMeta, MetadataSource::Hal,
          appMeta, MetadataSource::App,
          MTK_SENSOR_SENSITIVITY, &iso, &frame->meta.isoSource)) {
    frame->meta.iso = iso;
  }
#endif

  MINT64 exposureNs64 = 0;
#ifdef MTK_SENSOR_EXPOSURE_TIME
  if (getMetadataEntryWithFallback<MINT64>(
          dynamicMeta, MetadataSource::Dynamic,
          halMeta, MetadataSource::Hal,
          appMeta, MetadataSource::App,
          MTK_SENSOR_EXPOSURE_TIME, &exposureNs64, &frame->meta.exposureSource)) {
    frame->meta.exposureNs =
        static_cast<int32_t>(std::max<MINT64>(0, std::min<MINT64>(exposureNs64, INT32_MAX)));
  }
#endif

  if (fillIsoExposureFromAePerframe(halMeta, frame)) {
    selectorLogI("[Selector] AE perframe fallback: iso=%d expNs=%d rawIso=%d rawExp=%lld\n",
                 frame->meta.iso, frame->meta.exposureNs, frame->meta.aePerframeIso,
                 static_cast<long long>(frame->meta.aePerframeExposureUs));
  } else if (halMeta != nullptr && !frame->meta.hasAePerframeResult) {
    selectorLogI("[Selector] AE perframe result missing in halMeta\n");
  } else if (frame->meta.hasAePerframeResult && !frame->meta.aePerframeParsed) {
    selectorLogI("[Selector] AE perframe result invalid: size=%d\n",
                 frame->meta.aePerframeResultSize);
  }

  MINT32 sensorMode = 0;
#ifdef MTK_P1NODE_SENSOR_MODE
  if (getMetadataEntryWithFallback<MINT32>(
          halMeta, MetadataSource::Hal,
          dynamicMeta, MetadataSource::Dynamic,
          appMeta, MetadataSource::App,
          MTK_P1NODE_SENSOR_MODE, &sensorMode,
          &frame->meta.sensorModeSource)) {
    frame->meta.sensorMode = sensorMode;
  }
#endif
  if (frame->meta.sensorModeSource == MetadataSource::None &&
      fallbackSensorMode >= 0) {
    frame->meta.sensorMode = fallbackSensorMode;
    frame->meta.sensorModeSource = MetadataSource::ShotInfo;
  }

  MINT32 cfa = -1;
#ifdef MTK_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT
  if (getMetadataEntryWithFallback<MINT32>(
          halMeta, MetadataSource::Hal,
          dynamicMeta, MetadataSource::Dynamic,
          appMeta, MetadataSource::App,
          MTK_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT, &cfa,
          &frame->meta.bayerPatternSource)) {
    frame->meta.bayerPattern = toBayerPattern(cfa);
  }
#endif
  if (frame->meta.bayerPattern == static_cast<int32_t>(BayerPattern::Unknown) &&
      hasStaticSensorInfo) {
    frame->meta.bayerPattern =
        toBayerPatternFromSensorFormatOrder(staticSensorInfo.sensorFormatOrder);
    if (frame->meta.bayerPattern != static_cast<int32_t>(BayerPattern::Unknown)) {
      frame->meta.bayerPatternSource = MetadataSource::Static;
    }
  }
  if (frame->meta.bayerPattern == static_cast<int32_t>(BayerPattern::Unknown)) {
    const int propBayerPattern =
        getPropertyInt("vendor.debug.mfnralgo.bayer_pattern", -1);
    const int32_t propPattern = toBayerPatternFromDebugValue(propBayerPattern);
    if (propPattern != static_cast<int32_t>(BayerPattern::Unknown)) {
      frame->meta.bayerPattern = propPattern;
      frame->meta.bayerPatternSource = MetadataSource::Property;
    }
  }

  bool hasWhiteBalanceGain = false;
  std::array<MFLOAT, 4> wbGains = {1.f, 1.f, 1.f, 1.f};
  if (fillWhiteBalanceFromAwbPerframe(halMeta, frame)) {
    hasWhiteBalanceGain = true;
    selectorLogI(
        "[Selector] AWB perframe fallback: wb=(%.3f, %.3f, %.3f, %.3f)\n",
        frame->meta.whiteBalanceGain[0], frame->meta.whiteBalanceGain[1],
        frame->meta.whiteBalanceGain[2], frame->meta.whiteBalanceGain[3]);
  }
  if (!hasWhiteBalanceGain && fillWhiteBalanceFromAwbGainTags(halMeta, frame)) {
    hasWhiteBalanceGain = true;
    selectorLogI(
        "[Selector] AWB gain-tag fallback: wb=(%.3f, %.3f, %.3f, %.3f)\n",
        frame->meta.whiteBalanceGain[0], frame->meta.whiteBalanceGain[1],
        frame->meta.whiteBalanceGain[2], frame->meta.whiteBalanceGain[3]);
  }
#ifdef MTK_COLOR_CORRECTION_GAINS
  if (!hasWhiteBalanceGain &&
      getMetadataArrayWithFallback<MFLOAT, 4>(
          dynamicMeta, MetadataSource::Dynamic,
          halMeta, MetadataSource::Hal,
          appMeta, MetadataSource::App,
          MTK_COLOR_CORRECTION_GAINS, &wbGains,
          &frame->meta.whiteBalanceGainSource)) {
    for (size_t i = 0; i < wbGains.size(); ++i) {
      frame->meta.whiteBalanceGain[i] =
          std::max(0.0f, static_cast<float>(wbGains[i]));
    }
    hasWhiteBalanceGain = true;
  }
#endif
  if (!hasWhiteBalanceGain &&
      getMetadataArrayWithFallback<MFLOAT, 4>(
          dynamicMeta, MetadataSource::Dynamic,
          halMeta, MetadataSource::Hal,
          appMeta, MetadataSource::App,
          kAndroidTagColorCorrectionGains, &wbGains,
          &frame->meta.whiteBalanceGainSource)) {
    for (size_t i = 0; i < wbGains.size(); ++i) {
      frame->meta.whiteBalanceGain[i] =
          std::max(0.0f, static_cast<float>(wbGains[i]));
    }
    hasWhiteBalanceGain = true;
    selectorLogI(
        "[Selector] numeric CCG fallback: wb=(%.3f, %.3f, %.3f, %.3f)\n",
        frame->meta.whiteBalanceGain[0], frame->meta.whiteBalanceGain[1],
        frame->meta.whiteBalanceGain[2], frame->meta.whiteBalanceGain[3]);
  }

  bool hasBlackLevel = false;
  std::array<float, 4> blackLevelCfa = {0.f, 0.f, 0.f, 0.f};
  std::array<MFLOAT, 4> dynamicBlackLevel = {0.f, 0.f, 0.f, 0.f};
#ifdef MTK_SENSOR_DYNAMIC_BLACK_LEVEL
  if (getMetadataArrayWithFallback<MFLOAT, 4>(
          appMeta, MetadataSource::App,
          dynamicMeta, MetadataSource::Dynamic,
          halMeta, MetadataSource::Hal,
          MTK_SENSOR_DYNAMIC_BLACK_LEVEL, &dynamicBlackLevel,
          &frame->meta.blackLevelSource)) {
    for (size_t i = 0; i < dynamicBlackLevel.size(); ++i) {
      blackLevelCfa[i] = std::max(0.0f, static_cast<float>(dynamicBlackLevel[i]));
    }
    hasBlackLevel = true;
  }
#endif
  if (!hasBlackLevel &&
      getMetadataArrayWithFallback<MFLOAT, 4>(
          dynamicMeta, MetadataSource::Dynamic,
          appMeta, MetadataSource::App,
          halMeta, MetadataSource::Hal,
          kAndroidTagSensorDynamicBlackLevel, &dynamicBlackLevel,
          &frame->meta.blackLevelSource)) {
    for (size_t i = 0; i < dynamicBlackLevel.size(); ++i) {
      blackLevelCfa[i] = std::max(0.0f, static_cast<float>(dynamicBlackLevel[i]));
    }
    hasBlackLevel = true;
    selectorLogI("[Selector] numeric dynamic black fallback: black=(%.3f, %.3f, %.3f, %.3f)\n",
                 blackLevelCfa[0], blackLevelCfa[1], blackLevelCfa[2], blackLevelCfa[3]);
  }
#ifdef MTK_SENSOR_BLACK_LEVEL_PATTERN
  if (!hasBlackLevel) {
    std::array<MINT32, 4> blackLevelPattern = {0, 0, 0, 0};
    if (getMetadataArrayWithFallback<MINT32, 4>(
            appMeta, MetadataSource::App,
            dynamicMeta, MetadataSource::Dynamic,
            halMeta, MetadataSource::Hal,
            MTK_SENSOR_BLACK_LEVEL_PATTERN, &blackLevelPattern,
            &frame->meta.blackLevelSource)) {
      for (size_t i = 0; i < blackLevelPattern.size(); ++i) {
        blackLevelCfa[i] =
            std::max(0.0f, static_cast<float>(blackLevelPattern[i]));
      }
      hasBlackLevel = true;
    }
  }
#endif
  if (hasBlackLevel) {
    frame->meta.blackLevel =
        remapCfaQuadToChannelOrder(blackLevelCfa, frame->meta.bayerPattern);
  }

  if (traceMeta) {
    const int appCount = appMeta ? static_cast<int>(appMeta->count()) : -1;
    const int halCount = halMeta ? static_cast<int>(halMeta->count()) : -1;
    const int dynamicCount = dynamicMeta ? static_cast<int>(dynamicMeta->count()) : -1;

    int tsApp = -1, tsHal = -1, tsDyn = -1;
    int isoApp = -1, isoHal = -1, isoDyn = -1;
    int expApp = -1, expHal = -1, expDyn = -1;
    int sensorModeApp = -1, sensorModeHal = -1, sensorModeDyn = -1;
    int cfaApp = -1, cfaHal = -1, cfaDyn = -1;
    int ccgApp = -1, ccgHal = -1, ccgDyn = -1;
    int blackDynApp = -1, blackDynHal = -1, blackDynDyn = -1;
    int blackPatternApp = -1, blackPatternHal = -1, blackPatternDyn = -1;
    int awbGainR = -1, awbGainG = -1, awbGainB = -1;
    int aePf = -1, awbPf = -1;
    size_t aePfCount = 0, awbPfCount = 0;

#ifdef MTK_SENSOR_TIMESTAMP
    tsApp = hasMetadataTag(appMeta, MTK_SENSOR_TIMESTAMP) ? 1 : 0;
    tsHal = hasMetadataTag(halMeta, MTK_SENSOR_TIMESTAMP) ? 1 : 0;
    tsDyn = hasMetadataTag(dynamicMeta, MTK_SENSOR_TIMESTAMP) ? 1 : 0;
#endif
    if (tsApp < 0 && tsHal < 0 && tsDyn < 0) {
      tsApp = hasMetadataTag(appMeta, kAndroidTagSensorTimestamp) ? 1 : 0;
      tsHal = hasMetadataTag(halMeta, kAndroidTagSensorTimestamp) ? 1 : 0;
      tsDyn = hasMetadataTag(dynamicMeta, kAndroidTagSensorTimestamp) ? 1 : 0;
    }
#ifdef MTK_SENSOR_SENSITIVITY
    isoApp = hasMetadataTag(appMeta, MTK_SENSOR_SENSITIVITY) ? 1 : 0;
    isoHal = hasMetadataTag(halMeta, MTK_SENSOR_SENSITIVITY) ? 1 : 0;
    isoDyn = hasMetadataTag(dynamicMeta, MTK_SENSOR_SENSITIVITY) ? 1 : 0;
#endif
#ifdef MTK_SENSOR_EXPOSURE_TIME
    expApp = hasMetadataTag(appMeta, MTK_SENSOR_EXPOSURE_TIME) ? 1 : 0;
    expHal = hasMetadataTag(halMeta, MTK_SENSOR_EXPOSURE_TIME) ? 1 : 0;
    expDyn = hasMetadataTag(dynamicMeta, MTK_SENSOR_EXPOSURE_TIME) ? 1 : 0;
#endif
#ifdef MTK_P1NODE_SENSOR_MODE
    sensorModeApp = hasMetadataTag(appMeta, MTK_P1NODE_SENSOR_MODE) ? 1 : 0;
    sensorModeHal = hasMetadataTag(halMeta, MTK_P1NODE_SENSOR_MODE) ? 1 : 0;
    sensorModeDyn = hasMetadataTag(dynamicMeta, MTK_P1NODE_SENSOR_MODE) ? 1 : 0;
#endif
#ifdef MTK_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT
    cfaApp = hasMetadataTag(appMeta, MTK_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT) ? 1 : 0;
    cfaHal = hasMetadataTag(halMeta, MTK_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT) ? 1 : 0;
    cfaDyn = hasMetadataTag(dynamicMeta, MTK_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT) ? 1 : 0;
#endif
#ifdef MTK_COLOR_CORRECTION_GAINS
    ccgApp = hasMetadataTag(appMeta, MTK_COLOR_CORRECTION_GAINS) ? 1 : 0;
    ccgHal = hasMetadataTag(halMeta, MTK_COLOR_CORRECTION_GAINS) ? 1 : 0;
    ccgDyn = hasMetadataTag(dynamicMeta, MTK_COLOR_CORRECTION_GAINS) ? 1 : 0;
#endif
    if (ccgApp < 0 && ccgHal < 0 && ccgDyn < 0) {
      ccgApp = hasMetadataTag(appMeta, kAndroidTagColorCorrectionGains) ? 1 : 0;
      ccgHal = hasMetadataTag(halMeta, kAndroidTagColorCorrectionGains) ? 1 : 0;
      ccgDyn = hasMetadataTag(dynamicMeta, kAndroidTagColorCorrectionGains) ? 1 : 0;
    }
#ifdef MTK_SENSOR_DYNAMIC_BLACK_LEVEL
    blackDynApp = hasMetadataTag(appMeta, MTK_SENSOR_DYNAMIC_BLACK_LEVEL) ? 1 : 0;
    blackDynHal = hasMetadataTag(halMeta, MTK_SENSOR_DYNAMIC_BLACK_LEVEL) ? 1 : 0;
    blackDynDyn = hasMetadataTag(dynamicMeta, MTK_SENSOR_DYNAMIC_BLACK_LEVEL) ? 1 : 0;
#endif
    if (blackDynApp < 0 && blackDynHal < 0 && blackDynDyn < 0) {
      blackDynApp = hasMetadataTag(appMeta, kAndroidTagSensorDynamicBlackLevel) ? 1 : 0;
      blackDynHal = hasMetadataTag(halMeta, kAndroidTagSensorDynamicBlackLevel) ? 1 : 0;
      blackDynDyn = hasMetadataTag(dynamicMeta, kAndroidTagSensorDynamicBlackLevel) ? 1 : 0;
    }
#ifdef MTK_SENSOR_BLACK_LEVEL_PATTERN
    blackPatternApp = hasMetadataTag(appMeta, MTK_SENSOR_BLACK_LEVEL_PATTERN) ? 1 : 0;
    blackPatternHal = hasMetadataTag(halMeta, MTK_SENSOR_BLACK_LEVEL_PATTERN) ? 1 : 0;
    blackPatternDyn = hasMetadataTag(dynamicMeta, MTK_SENSOR_BLACK_LEVEL_PATTERN) ? 1 : 0;
#endif
#ifdef MTK_3A_AE_PERFRAME_RESULT
    aePf = hasMetadataTag(halMeta, MTK_3A_AE_PERFRAME_RESULT, &aePfCount) ? 1 : 0;
#endif
#ifdef MTK_3A_AWB_PERFRAME_RESULT
    awbPf = hasMetadataTag(halMeta, MTK_3A_AWB_PERFRAME_RESULT, &awbPfCount) ? 1 : 0;
#endif
#if defined(MTK_AWB_RGAIN) && defined(MTK_AWB_GGAIN) && defined(MTK_AWB_BGAIN)
    awbGainR = hasMetadataTag(halMeta, MTK_AWB_RGAIN) ? 1 : 0;
    awbGainG = hasMetadataTag(halMeta, MTK_AWB_GGAIN) ? 1 : 0;
    awbGainB = hasMetadataTag(halMeta, MTK_AWB_BGAIN) ? 1 : 0;
#endif

    selectorLogI(
        "[SelectorMeta] sensor=%d metaCount(a/h/d)=%d/%d/%d staticInfo=%d "
        "sensorFormatOrder=%u\n",
        request->mSensorId, appCount, halCount, dynamicCount,
        hasStaticSensorInfo ? 1 : 0,
        hasStaticSensorInfo ? static_cast<unsigned int>(staticSensorInfo.sensorFormatOrder) : 0U);
    selectorLogI(
        "[SelectorMeta] tags ts(a/h/d)=%d/%d/%d iso(a/h/d)=%d/%d/%d "
        "exp(a/h/d)=%d/%d/%d sensorMode(a/h/d)=%d/%d/%d cfa(a/h/d)=%d/%d/%d\n",
        tsApp, tsHal, tsDyn, isoApp, isoHal, isoDyn, expApp, expHal, expDyn,
        sensorModeApp, sensorModeHal, sensorModeDyn, cfaApp, cfaHal, cfaDyn);
    selectorLogI(
        "[SelectorMeta] tags ccg(a/d/h)=%d/%d/%d aePf(h,count)=%d/%zu "
        "awbPf(h,count)=%d/%zu awbGain(h-r/g/b)=%d/%d/%d "
        "blackDyn(a/d/h)=%d/%d/%d blackPattern(a/d/h)=%d/%d/%d\n",
        ccgApp, ccgDyn, ccgHal, aePf, aePfCount, awbPf, awbPfCount,
        awbGainR, awbGainG, awbGainB, blackDynApp, blackDynDyn, blackDynHal,
        blackPatternApp, blackPatternDyn, blackPatternHal);
    dumpMetadataTagList("app", appMeta);
    dumpMetadataTagList("hal", halMeta);
    dumpMetadataTagList("dynamic", dynamicMeta);
    selectorLogI(
        "[SelectorMeta] resolved sensorMode=%d(%s) bayer=%d(%s) wb=%s "
        "black=%s iso=%d(%s) expNs=%d(%s)\n",
        frame->meta.sensorMode,
        metadataSourceToString(frame->meta.sensorModeSource),
        frame->meta.bayerPattern,
        metadataSourceToString(frame->meta.bayerPatternSource),
        metadataSourceToString(frame->meta.whiteBalanceGainSource),
        metadataSourceToString(frame->meta.blackLevelSource),
        frame->meta.iso, metadataSourceToString(frame->meta.isoSource),
        frame->meta.exposureNs, metadataSourceToString(frame->meta.exposureSource));
  }

  MUINT8 afState = 0;
#ifdef MTK_CONTROL_AF_STATE
  if (dynamicMeta &&
      IMetadata::getEntry<MUINT8>(dynamicMeta, MTK_CONTROL_AF_STATE, afState)) {
#ifdef MTK_CONTROL_AF_STATE_PASSIVE_SCAN
#ifdef MTK_CONTROL_AF_STATE_ACTIVE_SCAN
    frame->meta.afStable = !(afState == MTK_CONTROL_AF_STATE_PASSIVE_SCAN ||
                             afState == MTK_CONTROL_AF_STATE_ACTIVE_SCAN);
#endif
#endif
  }
#endif

  MUINT8 aeState = 0;
#ifdef MTK_CONTROL_AE_STATE
  if (dynamicMeta &&
      IMetadata::getEntry<MUINT8>(dynamicMeta, MTK_CONTROL_AE_STATE, aeState)) {
#ifdef MTK_CONTROL_AE_STATE_CONVERGED
    frame->meta.aeStable = (aeState == MTK_CONTROL_AE_STATE_CONVERGED);
#endif
#ifdef MTK_CONTROL_AE_STATE_LOCKED
    frame->meta.aeStable =
        frame->meta.aeStable || (aeState == MTK_CONTROL_AE_STATE_LOCKED);
#endif
  }
#endif

  MUINT8 flashMode = 0;
#ifdef MTK_FLASH_MODE
  if (appMeta && IMetadata::getEntry<MUINT8>(appMeta, MTK_FLASH_MODE, flashMode)) {
    frame->meta.flashOn = (flashMode != 0);
  }
#endif

  if (frame->meta.timestampNs <= 0 || frame->meta.iso <= 0 ||
      frame->meta.exposureNs <= 0) {
    selectorLogI(
        "[Selector] incomplete frame meta: ts=%lld iso=%d expNs=%d sensorMode=%d "
        "(dynamic=%d hal=%d app=%d)\n",
        static_cast<long long>(frame->meta.timestampNs), frame->meta.iso,
        frame->meta.exposureNs, frame->meta.sensorMode, dynamicMeta != nullptr ? 1 : 0,
        halMeta != nullptr ? 1 : 0, appMeta != nullptr ? 1 : 0);
  }

  if (!hasWhiteBalanceGain || !hasBlackLevel) {
    selectorLogI(
        "[Selector] incomplete raw color meta: wb=%d black=%d bayerPattern=%d "
        "(dynamic=%d hal=%d app=%d)\n",
        hasWhiteBalanceGain ? 1 : 0, hasBlackLevel ? 1 : 0,
        frame->meta.bayerPattern, dynamicMeta != nullptr ? 1 : 0,
        halMeta != nullptr ? 1 : 0, appMeta != nullptr ? 1 : 0);
  }
}

bool convertRequestToFrame(const RequestPtr& request,
                           int fallbackSensorMode,
                           FrameInput* frameOut) {
  if (request == nullptr || frameOut == nullptr || request->mIBufferFull == nullptr) {
    return false;
  }

  mcam::IImageBuffer* imageBuffer = request->mIBufferFull->acquire();
  if (imageBuffer == nullptr) {
    return false;
  }

  if (!decodeRawToFrame(imageBuffer, &frameOut->raw)) {
    return false;
  }

  fillMetadata(request, fallbackSensorMode, frameOut);
  return frameOut->raw.isValid();
}

}  // namespace

std::vector<size_t> MFNRCoupledSelector::selectFrameOrder(
    const std::vector<RequestPtr>& requests,
    int requestCount,
    int fallbackSensorMode) const {
  if (requests.empty()) {
    return {};
  }

  const MINT32 thirdAlgoFlags = readThirdAlgoFlagsFromRequests(requests);
  const bool mfnrLiteFlagEnabled =
      mfnr::addalgo::isThirdAlgoFlagEnabled(
          thirdAlgoFlags, mfnr::addalgo::kThirdAlgoFlagMfnrLite);
  const bool rawConditionerFlagEnabled =
      mfnr::addalgo::isThirdAlgoFlagEnabled(
          thirdAlgoFlags, mfnr::addalgo::kThirdAlgoFlagRawConditioner);
  if (!mfnrLiteFlagEnabled && !rawConditionerFlagEnabled) {
    selectorLogI("[Selector] coupled selector skipped: thirdAlgoFlags=%d\n",
                 thirdAlgoFlags);
    return fallbackOrder(requests);
  }

  mfnr::coupled::RunInput input;
  input.baseFrameIndex = 0;
  input.frames.reserve(requests.size());
  std::vector<size_t> requestIndexMap;
  requestIndexMap.reserve(requests.size());

  for (size_t i = 0; i < requests.size(); ++i) {
    FrameInput frame;
    if (!convertRequestToFrame(requests[i], fallbackSensorMode, &frame)) {
      continue;
    }
    input.frames.push_back(std::move(frame));
    requestIndexMap.push_back(i);
  }

  if (input.frames.empty()) {
    return fallbackOrder(requests);
  }

  selectorLogI(
      "[Selector] selectFrameOrder start: requests=%zu validFrames=%zu requestCount=%d\n",
      requests.size(), input.frames.size(), requestCount);

  if (rawConditionerFlagEnabled) {
    selectorLogI("[Selector] RawConditioner stage start: frames=%zu\n",
                 input.frames.size());
    mfnr::precondition::ConditionerConfig rawCondConfig;
    const bool rawCondTuningEnable =
        getPropertyInt("vendor.debug.rawcond.tuning_enable", 1) > 0;
    const bool rawCondTuningLog =
        getPropertyInt("vendor.debug.rawcond.tuning_log", 1) > 0;
    bool rawCondVendorDefaultTuningLoaded = false;
    bool rawCondPushedTuningLoaded = false;
    if (rawCondTuningEnable) {
      rawCondVendorDefaultTuningLoaded = loadRawConditionerTuning(
          kRawConditionerDefaultTuningPath, &rawCondConfig, rawCondTuningLog);
      rawCondPushedTuningLoaded = loadRawConditionerTuning(
          kRawConditionerPushedTuningPath, &rawCondConfig, rawCondTuningLog);
    } else if (rawCondTuningLog) {
      selectorLogI("[Selector] RawConditioner tuning disabled by property\n");
    }
    const bool rawCondTuningLoaded =
        rawCondVendorDefaultTuningLoaded ||
        rawCondPushedTuningLoaded;
    if (!rawCondTuningLoaded) {
      selectorLogI(
          "[Selector] RawConditioner tuning unavailable, using built-in capture-safe fallback\n");
    }
    applyRawConditionerCaptureSafetyProfile(&rawCondConfig);

    const bool rawCondRawPassEnabled =
        rawCondConfig.enableFastBayerDenoise ||
        rawCondConfig.enableDarkFlatDenoise ||
        rawCondConfig.enableHotPixelRepair ||
        rawCondConfig.enableBlackLevelResidualCorrection ||
        rawCondConfig.enableRowColumnCorrection;
    const bool rawCondSlowPostEnabled =
        rawCondConfig.enableGainAwareNormalization ||
        rawCondConfig.enableHighFrequencySuppression ||
        rawCondConfig.enableDarkChromaStabilization ||
        rawCondConfig.enableResidualShrink ||
        rawCondConfig.enableQualityGuard ||
        rawCondConfig.enableCrossFrameSignalNormalize;
    selectorLogI(
        "[Selector] RawConditioner config ready: vendorDefault=%d pushedTuning=%d activeSource=%s dump=%d rawPass=%d slowPost=%d safe=%d maxRunMs=%d maxFull=%d maxLightRef=%d fastBayer=%d fastBayerMaxMs=%d fastDarkFlat=%d\n",
        rawCondVendorDefaultTuningLoaded ? 1 : 0,
        rawCondPushedTuningLoaded ? 1 : 0,
        rawCondPushedTuningLoaded ? "pushed" :
            (rawCondVendorDefaultTuningLoaded ? "vendor-default" :
                "built-in-fallback"),
        rawCondConfig.enableDebugDump ? 1 : 0,
        rawCondRawPassEnabled ? 1 : 0,
        rawCondSlowPostEnabled ? 1 : 0,
        rawCondConfig.captureSafeMode ? 1 : 0,
        rawCondConfig.captureMaxRunMs,
        rawCondConfig.captureMaxFullFrames,
        rawCondConfig.captureMaxLightRefFrames,
        rawCondConfig.enableFastBayerDenoise ? 1 : 0,
        rawCondConfig.fastBayerDenoiseMaxFrameMs,
        rawCondConfig.enableFastDarkFlatDenoise ? 1 : 0);

    mfnr::precondition::RunInput condInput;
    condInput.frames = input.frames;
    mfnr::precondition::RawConditioner conditioner(rawCondConfig);
    const auto rawCondStart = std::chrono::steady_clock::now();
    const mfnr::precondition::RunOutput condOutput =
        conditioner.run(condInput);
    const auto rawCondElapsedMs =
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - rawCondStart)
            .count();
    if (condOutput.conditionedFrames.size() == input.frames.size()) {
      int writeBackOk = 0;
      int writeBackFail = 0;
      for (size_t i = 0; i < input.frames.size(); ++i) {
        if (condOutput.conditionedFrames[i].isValid()) {
          input.frames[i].raw = condOutput.conditionedFrames[i];
          const size_t requestIndex = requestIndexMap[i];
          if (requestIndex < requests.size() &&
              writeRawFrameToRequest(requests[requestIndex],
                                     condOutput.conditionedFrames[i])) {
            ++writeBackOk;
          } else {
            ++writeBackFail;
          }
        }
      }
      selectorLogI(
          "[Selector] RawConditioner writeback done: success=%d fail=%d\n",
          writeBackOk, writeBackFail);
    } else {
      selectorLogI(
          "[Selector] RawConditioner output size mismatch: conditioned=%zu expected=%zu, keep original frames\n",
          condOutput.conditionedFrames.size(), input.frames.size());
    }
    selectorLogI(
        "[Selector] RawConditioner stage done: conditionedFrames=%zu costMs=%lld\n",
        condOutput.conditionedFrames.size(),
        static_cast<long long>(rawCondElapsedMs));
  } else {
    selectorLogI("[Selector] RawConditioner stage skipped by flag\n");
  }

  if (!mfnrLiteFlagEnabled) {
    selectorLogI(
        "[Selector] MFNRAlgo-lite flag disabled, keep original burst order after RawConditioner\n");
    return fallbackOrder(requests);
  }

  mfnr::coupled::EngineConfig config;
  SelectorTuningConfig selectorConfig;
  const bool mfnrLiteTuningEnable =
      getPropertyInt("vendor.debug.mfnralgo.tuning_enable", 1) > 0;
  const bool mfnrLiteTuningLog =
      getPropertyInt("vendor.debug.mfnralgo.tuning_log", 1) > 0;
  selectorLogI("[Selector] MFNRAlgo-lite config stage start\n");
  bool mfnrLiteDefaultTuningLoaded = false;
  bool mfnrLitePushedTuningLoaded = false;
  if (mfnrLiteTuningEnable) {
    mfnrLiteDefaultTuningLoaded = loadMfnrLiteTuning(
        kMfnrLiteDefaultTuningPath, &config, &selectorConfig,
        mfnrLiteTuningLog);
    mfnrLitePushedTuningLoaded = loadMfnrLiteTuning(
        kMfnrLitePushedTuningPath, &config, &selectorConfig,
        mfnrLiteTuningLog);
  } else if (mfnrLiteTuningLog) {
    selectorLogI("[Selector] MFNRAlgo-lite tuning disabled by property\n");
  }
  selectorLogI(
      "[Selector] MFNRAlgo-lite config ready: vendorDefault=%d pushedTuning=%d activeSource=%s dump=%d\n",
      mfnrLiteDefaultTuningLoaded ? 1 : 0,
      mfnrLitePushedTuningLoaded ? 1 : 0,
      mfnrLitePushedTuningLoaded ? "pushed" :
          (mfnrLiteDefaultTuningLoaded ? "vendor-default" : "built-in"),
      config.platform.enableDebugDump ? 1 : 0);

  if (!config.platform.enableMFNRAlgo) {
    selectorLogI(
        "[Selector] MFNRAlgo-lite disabled by tuning, keep original burst order after RawConditioner\n");
    return fallbackOrder(requests);
  }

  const int defaultTarget = clampInt(
      config.platform.targetFrameCount > 0 ? config.platform.targetFrameCount
                                           : std::max(1, requestCount),
      1, static_cast<int>(input.frames.size()));
  const int targetCount = clampInt(
      getPropertyInt("vendor.debug.mfnralgo.target_count", defaultTarget), 1,
      static_cast<int>(input.frames.size()));
  const int defaultMinSelectedCount = (selectorConfig.minSelectedCount > 0)
                                          ? selectorConfig.minSelectedCount
                                          : std::min(2, targetCount);
  const int minSelectedCount = clampInt(
      getPropertyInt(
          "vendor.debug.mfnralgo.min_selected_count",
          defaultMinSelectedCount),
      1, targetCount);
  const int reserveMinScoreDefaultX1000 = static_cast<int>(
      selectorConfig.reserveMinScore * 1000.0f +
      (selectorConfig.reserveMinScore >= 0.0f ? 0.5f : -0.5f));
  const float reserveMinScore = static_cast<float>(getPropertyInt(
      "vendor.debug.mfnralgo.reserve_min_score_x1000",
      reserveMinScoreDefaultX1000)) /
                                1000.0f;
  const int emergencyReserveMinScoreDefaultX1000 = static_cast<int>(
      selectorConfig.emergencyReserveMinScore * 1000.0f +
      (selectorConfig.emergencyReserveMinScore >= 0.0f ? 0.5f : -0.5f));
  const float emergencyReserveMinScore = static_cast<float>(getPropertyInt(
      "vendor.debug.mfnralgo.emergency_reserve_min_score_x1000",
      emergencyReserveMinScoreDefaultX1000)) /
                                         1000.0f;
  config.platform.targetFrameCount = targetCount;
  const int motionThresholdX1000Default = static_cast<int>(
      config.motion.motionThreshold * 1000.0f +
      (config.motion.motionThreshold >= 0.0f ? 0.5f : -0.5f));
  config.motion.motionThreshold = static_cast<float>(
      getPropertyInt("vendor.debug.mfnralgo.motion_th_x1000",
                     motionThresholdX1000Default)) /
                                  1000.0f;
  const int diffThresholdDefault = static_cast<int>(
      config.motion.diffThreshold +
      (config.motion.diffThreshold >= 0.0f ? 0.5f : -0.5f));
  config.motion.diffThreshold = static_cast<float>(
      getPropertyInt("vendor.debug.mfnralgo.diff_th", diffThresholdDefault));
  config.motion.enableAggressiveRescue =
      getPropertyInt("vendor.debug.mfnralgo.aggressive_rescue",
                     config.motion.enableAggressiveRescue ? 1 : 0) > 0;
  config.platform.enableDebugDump =
      getPropertyInt("vendor.debug.mfnralgo.dump",
                     config.platform.enableDebugDump ? 1 : 0) > 0;

  selectorLogI(
      "[Selector] MFNRAlgo-lite stage start: target=%d minSelected=%d dump=%d\n",
      targetCount, minSelectedCount, config.platform.enableDebugDump ? 1 : 0);
  mfnr::coupled::MFNRAlgo algo(config);
  const auto mfnrLiteStart = std::chrono::steady_clock::now();
  const mfnr::coupled::RunOutput output = algo.run(input);
  const auto mfnrLiteElapsedMs =
      std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now() - mfnrLiteStart)
          .count();
  selectorLogI(
      "[Selector] MFNRAlgo-lite stage done: baseIndex=%d decisions=%zu costMs=%lld\n",
      output.platform.baseFrameIndex, output.platform.frameDecisions.size(),
      static_cast<long long>(mfnrLiteElapsedMs));
  if (output.platform.frameDecisions.size() != requestIndexMap.size()) {
    selectorLogI(
        "[Selector] MFNRAlgo-lite decision size mismatch: decisions=%zu expected=%zu, fallback\n",
        output.platform.frameDecisions.size(), requestIndexMap.size());
    return fallbackOrder(requests);
  }

  std::vector<size_t> selectedOrder;
  selectedOrder.reserve(static_cast<size_t>(targetCount));

  const int baseIndex = clampInt(output.platform.baseFrameIndex, 0,
                                 static_cast<int>(requestIndexMap.size() - 1));
  selectedOrder.push_back(requestIndexMap[static_cast<size_t>(baseIndex)]);

  struct RankItem {
    int blendOrder = 0;
    float score = 0.0f;
    size_t requestIndex = 0;
    size_t decisionIndex = 0;
  };
  std::vector<RankItem> selectedRefs;
  std::vector<RankItem> reserveRefs;
  const bool traceDecision = isDecisionTraceEnabled();

  for (size_t i = 0; i < output.platform.frameDecisions.size(); ++i) {
    if (static_cast<int>(i) == baseIndex) {
      continue;
    }
    const auto& decision = output.platform.frameDecisions[i];
    if (traceDecision) {
      selectorLogI(
          "[SelectorDecision] decisionIdx=%zu reqIdx=%zu selected=%d hardRejected=%d "
          "blendOrder=%d score=%.4f confidence=%.4f motion=%.4f blur=%.4f "
          "expDiff=%.4f noise=%.4f reject=%s\n",
          i, requestIndexMap[i], decision.selected ? 1 : 0,
          decision.hardRejected ? 1 : 0, decision.blendOrder, decision.score,
          decision.confidence, decision.motionRatio, decision.blurPenalty,
          decision.exposureDiff, decision.darkNoise,
          decision.rejectReason.empty() ? "-" : decision.rejectReason.c_str());
    }
    RankItem item;
    item.blendOrder = decision.blendOrder >= 0 ? decision.blendOrder
                                                : static_cast<int>(i + 1000);
    item.score = decision.score;
    item.requestIndex = requestIndexMap[i];
    item.decisionIndex = i;
    if (decision.selected && !decision.hardRejected) {
      selectedRefs.push_back(item);
    } else if (!decision.hardRejected) {
      reserveRefs.push_back(item);
    }
  }

  std::sort(selectedRefs.begin(), selectedRefs.end(),
            [](const RankItem& lhs, const RankItem& rhs) {
              if (lhs.blendOrder != rhs.blendOrder) {
                return lhs.blendOrder < rhs.blendOrder;
              }
              return lhs.decisionIndex < rhs.decisionIndex;
            });
  for (const auto& item : selectedRefs) {
    if (static_cast<int>(selectedOrder.size()) >= targetCount) {
      break;
    }
    selectedOrder.push_back(item.requestIndex);
  }

  if (!reserveRefs.empty()) {
    std::sort(reserveRefs.begin(), reserveRefs.end(),
              [](const RankItem& lhs, const RankItem& rhs) {
                if (lhs.score != rhs.score) {
                  return lhs.score > rhs.score;
                }
                return lhs.decisionIndex < rhs.decisionIndex;
              });
  }

  if (static_cast<int>(selectedOrder.size()) < minSelectedCount &&
      !reserveRefs.empty()) {
    for (const auto& item : reserveRefs) {
      if (static_cast<int>(selectedOrder.size()) >= minSelectedCount ||
          static_cast<int>(selectedOrder.size()) >= targetCount) {
        break;
      }
      if (item.score < reserveMinScore) {
        continue;
      }
      if (std::find(selectedOrder.begin(), selectedOrder.end(), item.requestIndex) ==
          selectedOrder.end()) {
        selectedOrder.push_back(item.requestIndex);
      }
    }
  }

  if (selectedOrder.size() == 1 && !reserveRefs.empty() && targetCount > 1) {
    const auto& bestReserve = reserveRefs.front();
    if (bestReserve.score >= emergencyReserveMinScore &&
        std::find(selectedOrder.begin(), selectedOrder.end(),
                  bestReserve.requestIndex) == selectedOrder.end()) {
      selectedOrder.push_back(bestReserve.requestIndex);
    }
  }

  if (traceDecision) {
    selectorLogI(
        "[SelectorDecision] baseIdx=%d baseReqIdx=%zu selectedRefs=%zu reserveRefs=%zu "
        "target=%d minSelected=%d reserveMin=%.4f emergencyReserveMin=%.4f finalOrder=%s\n",
        baseIndex, requestIndexMap[static_cast<size_t>(baseIndex)],
        selectedRefs.size(), reserveRefs.size(), targetCount, minSelectedCount,
        reserveMinScore, emergencyReserveMinScore,
        joinIndexList(selectedOrder).c_str());
  }

  if (selectedOrder.size() <= 1 && requests.size() > 1) {
    selectorLogI(
        "[Selector] MFNRAlgo-lite selected base only, fallback to original burst order\n");
    return fallbackOrder(requests);
  }

  if (selectedOrder.empty()) {
    return fallbackOrder(requests);
  }
  return selectedOrder;
}

bool MFNRCoupledSelector::queueRequestToMfnrCore(
    const RequestPtr& request,
    const std::shared_ptr<NSCam::plugin::MFNRShotInfo>& pShotInfo,
    int queueIndex,
    int yuvAlignW,
    int yuvAlignH,
    int qYuvAlignW,
    int qYuvAlignH) const {
  if (request == nullptr || pShotInfo == nullptr) {
    return false;
  }

  std::shared_ptr<IMfllImageBuffer> mfllImgBuf_yuv_full =
      IMfllImageBuffer::createInstance("MFNRP-FullYuv-CoupledQueue");
  std::shared_ptr<IMfllImageBuffer> mfllImgBuf_yuv_quarter =
      IMfllImageBuffer::createInstance("MFNRP-QuarterYuv-CoupledQueue");
  std::shared_ptr<IMfllImageBuffer> mfllImgBuf_tncso =
      IMfllImageBuffer::createInstance("MFNRP-Tncso-CoupledQueue");
  if (!mfllImgBuf_yuv_full || !mfllImgBuf_yuv_quarter || !mfllImgBuf_tncso) {
    return false;
  }

  if (request->mIBufferFull != nullptr) {
    mcam::IImageBuffer* pImgBuffer = request->mIBufferFull->acquire();
    if (pImgBuffer != nullptr) {
      mfllImgBuf_yuv_full->setImageBuffer(pImgBuffer);
      mfllImgBuf_yuv_full->setAligned(yuvAlignW, yuvAlignH);
    }
  }
  if (request->mIBufferSpecified != nullptr) {
    mcam::IImageBuffer* pImgBuffer = request->mIBufferSpecified->acquire();
    if (pImgBuffer != nullptr) {
      mfllImgBuf_yuv_quarter->setImageBuffer(pImgBuffer);
      mfllImgBuf_yuv_quarter->setAligned(qYuvAlignW, qYuvAlignH);
    }
  }
  if (request->mIBufferTNCS != nullptr) {
    mcam::IImageBuffer* pImgBuffer = request->mIBufferTNCS->acquire();
    if (pImgBuffer != nullptr) {
      mfllImgBuf_tncso->setImageBuffer(pImgBuffer);
    }
  }

  IMetadata* pAppMeta =
      request->mIMetadataApp ? request->mIMetadataApp->acquire() : nullptr;
  IMetadata* pHalMeta =
      request->mIMetadataHal ? request->mIMetadataHal->acquire() : nullptr;
  IMetadata* pHalMetaDynamic =
      request->mIMetadataDynamic ? request->mIMetadataDynamic->acquire() : nullptr;

  MfllMotionVector mv;
  pShotInfo->addDataToMfnrCore(mfllImgBuf_yuv_full, mfllImgBuf_yuv_quarter,
                               mfllImgBuf_tncso, mv, pAppMeta, pHalMeta,
                               pHalMetaDynamic, queueIndex);
  return true;
}

bool MFNRCoupledSelector::selectAndQueueToMfnrCore(
    const std::vector<RequestPtr>& requests,
    const std::shared_ptr<NSCam::plugin::MFNRShotInfo>& pShotInfo,
    int requestCount,
    int yuvAlignW,
    int yuvAlignH,
    int qYuvAlignW,
    int qYuvAlignH,
    int* queuedCount) const {
  if (queuedCount == nullptr) {
    return false;
  }
  *queuedCount = 0;

  if (requests.empty() || pShotInfo == nullptr) {
    return false;
  }

  const int fallbackSensorMode = pShotInfo->getSensorMode();
  std::vector<size_t> selectedOrder =
      selectFrameOrder(requests, requestCount, fallbackSensorMode);
  if (selectedOrder.empty()) {
    selectedOrder.reserve(requests.size());
    for (size_t i = 0; i < requests.size(); ++i) {
      if (requests[i] != nullptr) {
        selectedOrder.push_back(i);
      }
    }
  }
  if (selectedOrder.empty()) {
    return false;
  }

  for (size_t i = 0; i < selectedOrder.size(); ++i) {
    const size_t requestIndex = selectedOrder[i];
    if (requestIndex >= requests.size() || requests[requestIndex] == nullptr) {
      continue;
    }
    if (queueRequestToMfnrCore(requests[requestIndex], pShotInfo, *queuedCount,
                               yuvAlignW, yuvAlignH, qYuvAlignW, qYuvAlignH)) {
      *queuedCount += 1;
    }
  }
  return *queuedCount > 0;
}

bool MFNRCoupledSelector::prepareCoupledExecution(
    const std::vector<RequestPtr>& requests,
    const std::shared_ptr<NSCam::plugin::MFNRShotInfo>& pShotInfo,
    const std::shared_ptr<NSCam::plugin::MFNRMonitor>& pMonitor,
    int requestCount,
    int yuvAlignW,
    int yuvAlignH,
    int qYuvAlignW,
    int qYuvAlignH) const {
  int queueIndex = 0;
  if (!selectAndQueueToMfnrCore(requests, pShotInfo, requestCount, yuvAlignW,
                                yuvAlignH, qYuvAlignW, qYuvAlignH,
                                &queueIndex)) {
    return false;
  }

  pShotInfo->setRealBlendNum(queueIndex);
  if (pMonitor) {
    pMonitor->start();
  }
  pShotInfo->execute();
  return true;
}
