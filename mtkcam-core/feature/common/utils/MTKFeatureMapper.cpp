/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2019. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")

 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 receiver's
 * applicable license agreements with MediaTek Inc.
 */

/**
 * @file MTKFeatureMapper.cpp
 * @brief Manage the MTK feature mapping from feature/sensor combination
 */

#define LOG_TAG "MTKFeatureMapping"
#include "mtkcam-interfaces/feature/utils/MTKFeatureMapper.h"

// Standard C header file
#include <map>
#include <tuple>

// mtkcam global header file
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MTK_FEATURE_MAPPER);

#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGM_ASSERT("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

using NSCam::METADATA_OK;
using NSCam::Type2Type;
using std::map;
using std::tuple;

MTKFeatureMapper* MTKFeatureMapper::getInstance() {
  static MTKFeatureMapper instance;
  return &instance;
}

MTKFeatureMapper::MTKFeatureMapper() {
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.featuremapper.log", 0);
  _init();
}

MVOID
MTKFeatureMapper::_init() {
  {
    // construct feature filter for streaming
    map<MappingKey, MappingValue>::const_iterator it =
        gMtkStreamingFeatureTuningIndexMap.begin();

    while (it != gMtkStreamingFeatureTuningIndexMap.end()) {
      const MappingKey& key = it->first;
      miStreamingFeatureFilter = miStreamingFeatureFilter | std::get<2>(key);
      ++it;
    }
  }

  {
    // construct feature filter for capture
    map<MappingKey, MappingValue>::const_iterator it =
        gMtkCaptureFeatureTuningIndexMap.begin();

    while (it != gMtkCaptureFeatureTuningIndexMap.end()) {
      const MappingKey& key = it->first;
      miCaptureFeatureFilter = miCaptureFeatureFilter | std::get<2>(key);
      ++it;
    }
  }

  MY_LOGD("miStreamingFeatureFilter=0x%" PRIx64
          ", "
          "miCaptureFeatureFilter=0x%" PRIx64 "",
          miStreamingFeatureFilter, miCaptureFeatureFilter);
}

MBOOL
MTKFeatureMapper::updateMtkTuningFeatureIndex(
    IMetadata* pHalMeta,
    const MBOOL& isPhysical,
    const EMappingScenario& mappingScenario,
    const ESensorCombination& sensorCombination,
    const char* userName) {
  // decide tags, filter and map for querying
  MBOOL isCapture = ((mappingScenario != eMappingScenario_Preview) &&
                     (mappingScenario != eMappingScenario_Video))
                        ? MTRUE
                        : MFALSE;
  MUINT32 featureTag = MTK_FEATURE_STREAMING;
  MUINT32 subFeatureTag = MTK_FEATURE_STREAMING_SUB;
  MUINT32 tuningFeatureTag = MTK_TUNING_FEATURE_STREAMING_HINT;
  MINT64 ifilter = miStreamingFeatureFilter;
  const map<MappingKey, MappingValue>* pMap =
      &gMtkStreamingFeatureTuningIndexMap;
  if (isCapture) {
    if (isPhysical) {
      featureTag = MTK_FEATURE_CAPTURE_PHYSICAL;
      subFeatureTag = MTK_FEATURE_CAPTURE_PHYSICAL_SUB;
    } else {
      featureTag = MTK_FEATURE_CAPTURE;
      subFeatureTag = MTK_FEATURE_CAPTURE_SUB;
    }
    tuningFeatureTag = MTK_TUNING_FEATURE_CAPTURE_HINT;
    ifilter = miCaptureFeatureFilter;
    pMap = &gMtkCaptureFeatureTuningIndexMap;
  }

  // query iFeatureID from metadata and remapped by filter
  MINT64 iFeatureID = 0;
  MINT64 remappedFID = 0;
  if (!IMetadata::getEntry<MINT64>(pHalMeta, featureTag, iFeatureID, 0)) {
    MY_LOGE("Failed to find feature from metadata");
    return MFALSE;
  }
  remappedFID = iFeatureID & ifilter;
  MY_LOGD_IF(mLogLevel || isCapture,
             "FID:0x%" PRIx64 " RemappedFID:0x%" PRIx64 " (User: %s)",
             iFeatureID, remappedFID, userName);

  // query iSubFeatureID from metadata
  MINT64 iSubFeatureID = 0;
  IMetadata::getEntry<MINT64>(pHalMeta, subFeatureTag, iSubFeatureID, 0);

  // generate key
  MappingKey key = std::make_tuple(
      mappingScenario, sensorCombination, remappedFID, iSubFeatureID);

  // query MtkFeatureTuningIndex from map
  MINT64 defaultIndex = 0;
  char* defaultIndexName = "EFeature_Preview";
  MappingValue value = std::make_tuple(defaultIndex, defaultIndexName);
  if (pMap->count(key) == 0) {
    MY_LOGE(
        "No matching MtkFeatureTuningIndex, "
        "FID=0x%" PRIx64 "SubFID=0x%" PRIx64
        "/Scenario=%d/SensorComb=%d (User: %s)",
        remappedFID, iSubFeatureID,
        mappingScenario, sensorCombination, userName);
    return MFALSE;
  } else {
    value = pMap->at(key);
    MY_LOGD_IF(mLogLevel || isCapture,
       "Found matching MtkFeatureTuningIndex=%s(%" PRId64
       "), FID=0x%" PRIx64 "SubFID=0x%" PRIx64
       "/Scenario=%d/SensorComb=%d (User: %s)",
       std::get<1>(value), std::get<0>(value), remappedFID, iSubFeatureID,
       mappingScenario, sensorCombination, userName);
  }

  // update MtkFeatureTuningIndex to pHalMeta
  if (IMetadata::setEntry<MINT64>(
      pHalMeta, tuningFeatureTag, std::get<0>(value)) !=METADATA_OK) {
    MY_LOGE("Failed to set tuning index to metadata");
    return MFALSE;
  }

  return MTRUE;
}

MBOOL
MTKFeatureMapper::updateMtkTuningFeatureIndex_Streaming(
    IMetadata* pHalMeta,
    MINT64 value,
    const char* userName) {
  // update MtkFeatureTuningIndex to pHalMeta
  if (IMetadata::setEntry<MINT64>(pHalMeta,
                                  MTK_TUNING_FEATURE_STREAMING_HINT,
                                  value) != METADATA_OK) {
    MY_LOGE("Failed to set tuning index to metadata");
    return MFALSE;
  }
  MY_LOGD_IF(mLogLevel,
              "update MtkFeatureTuningIndex=%" PRId64 ", (User: %s)",
              value, userName);
  return MTRUE;
}
