/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2018. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER
 * ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 * WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 * NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 * RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 * INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES
 * TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 * RECEIVER EXPRESSLY ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO
 * OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK
 * SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE
 * RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE
 * RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE
 * MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE
 * CHARGE PAID BY RECEIVER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "MtkCam/PhysicalMetaSyncDataUpdater"
//
#include "hw/camsys/cam_coordinator/SyncHelper/PhysicalMetaSyncDataUpdater.h"

#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <utility>

CAM_ULOG_DECLARE_MODULE_ID(MOD_P1_SYNCHELPER);

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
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

namespace NSCam {
namespace camsys {
namespace camcoordinator {
/******************************************************************************
 *
 ******************************************************************************/
PhysicalMetaSyncDataUpdater::PhysicalMetaSyncDataUpdater(
    uint64_t timestamp,
    CameraInfoMapT const& phyCameraInfos)
    : ISyncDataUpdater(timestamp, phyCameraInfos) {
  MRect logicalActiveArrayRegion;
  MFLOAT logicalFocalLength = 1;
  for (auto const& phyCamInfo : phyCameraInfos) {
    auto sensorId = phyCamInfo.first;
    MFLOAT focalLength = phyCamInfo.second.focalLength;
    MY_LOGD("Sensor %d LENS_INFO_AVAILABLE_FOCAL_LENGTHS: %.2f", sensorId,
            focalLength);
    __focalLengthMap[sensorId] = focalLength;
    {
      MRect activeArrayRegion(MPoint(phyCamInfo.second.activeArray[0],
                                     phyCamInfo.second.activeArray[1]),
                              MSize(phyCamInfo.second.activeArray[2],
                                    phyCamInfo.second.activeArray[3]));
      MY_LOGD("Sensor %d SENSOR_INFO_ACTIVE_ARRAY_REGION: (%d, %d) %dx%d",
              sensorId, activeArrayRegion.p.x, activeArrayRegion.p.y,
              activeArrayRegion.s.w, activeArrayRegion.s.h);
      __activeArrayRegionMap[sensorId] = std::move(activeArrayRegion);
    }
  }
}
/******************************************************************************
 *
 ******************************************************************************/
bool PhysicalMetaSyncDataUpdater::update(SyncData const* data) {
  for (auto&& item : data->mvOutputParams) {
    // Update FOCAL_LENGTH
    {
      auto iter = __focalLengthMap.find(item.first);
      if (iter != __focalLengthMap.end()) {
        IMetadata::IEntry focalLengthEntry(MTK_LENS_FOCAL_LENGTH);
        focalLengthEntry.push_back(iter->second, Type2Type<MFLOAT>());
        item.second->AppDynamic->update(MTK_LENS_FOCAL_LENGTH,
                                        focalLengthEntry);
      }
    }
    // Update POST_RAW_SENSITIVITY_BOOST
    {
      auto postRawSensitivityBoost = item.second->AppDynamic->entryFor(
          MTK_CONTROL_POST_RAW_SENSITIVITY_BOOST);
      if (postRawSensitivityBoost.isEmpty()) {
        int defaultValue = 100;
        IMetadata::IEntry entry(MTK_CONTROL_POST_RAW_SENSITIVITY_BOOST);
        entry.push_back(defaultValue, Type2Type<MINT32>());
        item.second->AppDynamic->update(entry.tag(), entry);
      }
    }
    // Update videoStabilizationMode
    {
      auto videoStabilizationMode = item.second->AppDynamic->entryFor(
          MTK_CONTROL_VIDEO_STABILIZATION_MODE);
      if (videoStabilizationMode.isEmpty()) {
        bool defaultValue = false;
        IMetadata::IEntry entry(MTK_CONTROL_VIDEO_STABILIZATION_MODE);
        entry.push_back(defaultValue, Type2Type<MUINT8>());
        item.second->AppDynamic->update(entry.tag(), entry);
      }
    }
  }
  return true;
}
};  // namespace camcoordinator
};  // namespace camsys
};  // namespace NSCam
