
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
/* MediaTek Inc. (C) 2021. All rights reserved.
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
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "mtkcam-ZoomOverrideMgr"

#include "ZoomOverrideMgr.h"

#include <pipeline/hwnode/MyUtils.h>
#include <mtkcam-interfaces/hw/camsys/P1_dma.h>
#include <mtkcam-interfaces/custom/feature/zoomoverride/ISensorCropMapper.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/hw/IGenericContainer.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/hw/HwTransform.h>
#include <mtkcam-interfaces/pipeline/hwnode/StreamId.h>

#include <algorithm>
#include <memory>
#include <string>
#include <vector>
#include <map>
#include <utility>
#include <unordered_map>


/******************************************************************************
 *
 ******************************************************************************/
CAM_ULOG_DECLARE_MODULE_ID(MOD_MTK_SENSOR_MODE_HELPER);

#define MY_DEBUG(level, fmt, arg...)                                       \
  do {                                                                     \
    CAM_ULOGM##level("[%s::%s] " fmt, mInstanceName.c_str(), __FUNCTION__, \
                     ##arg);                                               \
  } while (0)

#define MY_WARN(level, fmt, arg...)                                        \
  do {                                                                     \
    CAM_ULOGM##level("[%s::%s] " fmt, mInstanceName.c_str(), __FUNCTION__, \
                     ##arg);                                               \
  } while (0)

#define MY_ERROR_ULOG(level, fmt, arg...)                                  \
  do {                                                                     \
    CAM_ULOGM##level("[%s::%s] " fmt, mInstanceName.c_str(), __FUNCTION__, \
                     ##arg);                                               \
  } while (0)

#define MY_ERROR(level, fmt, arg...)                                     \
  do {                                                                   \
    CAM_LOG##level("[%s::%s] " fmt, mInstanceName.c_str(), __FUNCTION__, \
                   ##arg);                                               \
  } while (0)

#define MY_LOGV(...) MY_DEBUG(V, __VA_ARGS__)
#define MY_LOGD(...) MY_DEBUG(D, __VA_ARGS__)
#define MY_LOGI(...) MY_DEBUG(I, __VA_ARGS__)
#define MY_LOGW(...) MY_WARN(W, __VA_ARGS__)
#define MY_LOGE(...) MY_ERROR_ULOG(E, __VA_ARGS__)
#define MY_LOGA(...) MY_ERROR(A, __VA_ARGS__)
#define MY_LOGF(...) MY_ERROR(F, __VA_ARGS__)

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
/******************************************************************************
 *
 ******************************************************************************/
#ifdef __cplusplus
#define CC_LIKELY_SC(exp) (__builtin_expect(!!(exp), true))
#define CC_UNLIKELY_SC(exp) (__builtin_expect(!!(exp), false))
#else
#define CC_LIKELY_SC(exp) (__builtin_expect(!!(exp), 1))
#define CC_UNLIKELY_SC(exp) (__builtin_expect(!!(exp), 0))
#endif

#define CHECK_NOT_NULLPTR(_x_, _errmsg_)  \
  do {                                    \
    if (CC_UNLIKELY_SC(_x_ == nullptr)) { \
      MY_LOGE("%s", _errmsg_);            \
      return -1;                          \
    }                                     \
  } while (0);

#define CHECK_OK(_x_, _errmsg_)        \
  do {                                 \
    auto result = _x_;                 \
    if (CC_UNLIKELY_SC(result != 0)) { \
      MY_LOGE("%s", _errmsg_);         \
      return result;                   \
    }                                  \
  } while (0);


using NSCam::camsys::p1dma::YUV_R1;
using NSCam::camsys::p1dma::YUV_R2;
using NSCam::camsys::p1dma::YUV_R3;

namespace NSCam {
namespace Feature {
ZoomOverrideInstantRequest::ZoomOverrideInstantRequest(
    std::shared_ptr<IZoomOverrideMgr> &zoomOverrideMgr, int32_t logLevel) {
  pZoomOverrideMgr = zoomOverrideMgr;
  mLogLevel = logLevel;
  MY_LOGD("[Zoom Override] InstantRequest");
}
/******************************************************************************
 *
 *
 ******************************************************************************/
auto ZoomOverrideInstantRequest::storeOverrideSetting(
    IMetadata const *pAppMeta,
    const std::unordered_map<uint32_t, uint64_t> &streamIdMapping)
    ->bool {
  if (!IMetadata::getEntry<MFLOAT>(pAppMeta, MTK_CONTROL_ZOOM_RATIO,
                                   zoomOverrideRatio)) {
    MY_LOGF("[Zoom Override] MTK_CONTROL_ZOOM_RATIO not found!");
  }

  auto cropEntry = pAppMeta->entryFor(MTK_HALCORE_ZOOM_OVERRIDE_CROP_REGION);
  if (cropEntry.count() < 5 || cropEntry.itemAt(0, Type2Type<MINT32>()) < 0) {
    isOverride = false;
    return false;
  }

  // clear to avoid use last cache
  streamCropRegions.clear();
  isOverride = true;
  for (int i = 0; i < cropEntry.count() + 5; i += 5) {
    int32_t custStreamId = cropEntry.itemAt(i, Type2Type<MINT32>());
    if (!streamIdMapping.count(custStreamId)) {
      MY_LOGW("custom streamId not exist:%d", custStreamId);
      continue;
    }

    int64_t streamId = streamIdMapping.at(custStreamId);
    MRect rect;
    rect.p.x = cropEntry.itemAt(i + 1, Type2Type<MINT32>());
    rect.p.y = cropEntry.itemAt(i + 2, Type2Type<MINT32>());
    rect.s.w = cropEntry.itemAt(i + 3, Type2Type<MINT32>());
    rect.s.h = cropEntry.itemAt(i + 4, Type2Type<MINT32>());
    streamCropRegions[streamId] = std::move(rect);
    MY_LOGD("[Zoom Override] cusStreamId: %d  streamId: %#" PRIx64
            " rect(%d, %d, %d, %d)",
            custStreamId, streamId, rect.p.x, rect.p.y, rect.s.w, rect.s.h);
  }

  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ZoomOverrideInstantRequest::getP1CropSetting(
    ZoomOverrideRequest const &input, ZoomOverrideP1Need &output)
    ->bool {
  //  Fill OverrideSettings
  output.isZoomSettingOverride = isOverride;
  output.requestNo = -1;
  output.zoomOverrideMode = ZoomOverrideMode::INSTANT_REQUEST;
  output.zoomRatio = zoomOverrideRatio;

  bool canOverrideP1 = output.isZoomSettingOverride &&
                       output.zoomRatio < input.zoomRatio;

  MY_LOGD("canOverrideP1 %d!", canOverrideP1);

  // cannot override: early return
  if (!canOverrideP1)
    return false;

  auto pZoomOverrideTools = pZoomOverrideMgr.lock();
  // only override the specific stream

  //  find R3 & R1 for bundle port
  int32_t bundleport = -1;
  for (auto const &cropPair : streamCropRegions) {
    auto port = NSCam::StreamIdUtils::getP1DMAPort(cropPair.first);
    bool needBundlePort = (port == camsys::p1dma::YUV_R3) ||
                          (bundleport == -1 && port == camsys::p1dma::YUV_R1);
    if (needBundlePort) {
      bundleport = port;
    }
  }

  auto needBundlePort = [](int32_t port) {
    return (port == camsys::p1dma::ME || port == camsys::p1dma::FD ||
            port == camsys::p1dma::AI_TRACKING);
  };
  auto internalNeedBundlePort = [](int32_t port) {
    return (port != camsys::p1dma::YUV_R3) &&
           (port != camsys::p1dma::YUV_R1);
  };

  for (auto const &cropPair : streamCropRegions) {
    auto port = NSCam::StreamIdUtils::getP1DMAPort(cropPair.first);
    auto sensorId = NSCam::StreamIdUtils::getP1SensorId(cropPair.first);

    auto sensorMode = pZoomOverrideTools->getHistorySensorMode(input.requestNo,
                                                               sensorId);
    if (sensorMode == notStreaming) {
      continue;
    }
    NSCamHW::HwTransHelper trans(sensorId);
    NSCamHW::HwMatrix active2Sensor;
    bool getMatrixSuccess =
        trans.getMatrixFromActive(sensorMode, active2Sensor);

    auto &crop = cropPair.second;
    MY_LOGD_IF(mLogLevel,
               "[Zoom Override] user crop : (%d, %d), (%dx%d) port:%x "
               "streamId:%#" PRIx64 " ",
               crop.p.x, crop.p.y, crop.s.w, crop.s.h, port, cropPair.first);

    NSCam::MRect senCrop;
    if (getMatrixSuccess) {
      active2Sensor.transform(crop, senCrop);
    } else {
      MY_LOGD_IF(mLogLevel, "get matrix failed");
      senCrop = crop;
    }
    MY_LOGD_IF(mLogLevel, "[Zoom Override] sensor crop : (%d, %d), (%dx%d)",
               senCrop.p.x, senCrop.p.y, senCrop.s.w, senCrop.s.h);
    if (internalNeedBundlePort(port) && bundleport != -1) {
      port = bundleport;
    }
    MY_LOGD_IF(mLogLevel, "[Zoom Override] bundle port:%x", port);
    pZoomOverrideTools->correctTgCropRegion(sensorId, sensorMode,
                                            notCheckPortSize, senCrop);
    MY_LOGD_IF(mLogLevel,
               "[Zoom Override] sensor crop(corrected) : (%d, %d), (%dx%d)",
               senCrop.p.x, senCrop.p.y, senCrop.s.w, senCrop.s.h);
    output.vP1DmaBoundedCropRegions[sensorId][port] = senCrop;
  }

  // p1 streams
  // if need bundle port, use bundle port crop region
  // avoid limitation of p1 crop regions
  auto p1StreamsId = pZoomOverrideTools->getHistoryP1StreamIds(input.requestNo);
  for (const auto &streamId : p1StreamsId) {
    MY_LOGD_IF(mLogLevel,  "check streamId %lx", streamId);
    if (!streamCropRegions.count(streamId)) {
      auto port = NSCam::StreamIdUtils::getP1DMAPort(streamId);
      auto sensorId = NSCam::StreamIdUtils::getP1SensorId(streamId);
      if (internalNeedBundlePort(port) &&
      output.vP1DmaBoundedCropRegions.count(sensorId) &&
      output.vP1DmaBoundedCropRegions[sensorId].count(bundleport) &&
      bundleport != -1) {
        output.vP1DmaBoundedCropRegions[sensorId][port] =
            output.vP1DmaBoundedCropRegions[sensorId][bundleport];
        MY_LOGD_IF(
            mLogLevel,
            "internal stream must also override "
            "avoiding hit p1 limitation, sensorId:%d, bundleport:%x, p1port:%x",
            sensorId, bundleport, port);
      }
    }
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/

};  // namespace Feature
};  // namespace NSCam
