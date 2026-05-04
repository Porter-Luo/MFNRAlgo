#pragma once

#include <cstddef>

#include <mtkcam-interfaces/utils/metadata/IMetadata.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>

namespace mfnr {
namespace addalgo {

constexpr MINT32 kThirdAlgoFlagCoupledMode = 1 << 0;
constexpr MINT32 kThirdAlgoFlagMfnrLite = 1 << 1;
constexpr MINT32 kThirdAlgoFlagRawConditioner = 1 << 2;
constexpr MINT32 kThirdAlgoFlagYuvPost = 1 << 3;
constexpr size_t kThirdAlgoFlagIndexInCustomTuning = 2;

inline MINT32 readThirdAlgoFlags(NSCam::IMetadata* appMeta) {
  if (appMeta == nullptr) {
    return 0;
  }
  const NSCam::IMetadata::IEntry entry =
      appMeta->entryFor(MTK_CONTROL_CAPTURE_HINT_FOR_CUSTOM_TUNING);
  if (entry.isEmpty() ||
      entry.count() <= static_cast<MUINT>(kThirdAlgoFlagIndexInCustomTuning)) {
    return 0;
  }
  return entry.itemAt(kThirdAlgoFlagIndexInCustomTuning,
                      NSCam::Type2Type<MINT32>());
}

inline bool isThirdAlgoFlagEnabled(MINT32 flags, MINT32 flag) {
  return (flags & flag) != 0;
}

}  // namespace addalgo
}  // namespace mfnr
