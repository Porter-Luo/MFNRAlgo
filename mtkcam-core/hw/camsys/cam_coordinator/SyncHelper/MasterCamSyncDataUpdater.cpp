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

#define LOG_TAG "MtkCam/MasterCamSyncDataUpdater"
//
#include "hw/camsys/cam_coordinator/SyncHelper/MasterCamSyncDataUpdater.h"

#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <memory>
#include <string>

//
#define INVALID_SENSOR_ID (MUINT32)(-1)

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
MasterCamSyncDataUpdater::MasterCamSyncDataUpdater(
    uint64_t timestamp,
    CameraInfoMapT const& phyCameraInfos)
    : ISyncDataUpdater(timestamp, phyCameraInfos) {
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.SyncDataUpdater.log", 0);
}
/******************************************************************************
 *
 ******************************************************************************/
bool MasterCamSyncDataUpdater::update(SyncData const* data) {
  MY_LOGD_IF(mLogLevel >= 2, "+");

  if (data->mSyncTarget.size() == 0) {
    // false trigger assert.
    CAM_ULOGM_ASSERT(false, "Invalid operation.");
  }

  auto setActivePhysicalId = [this](IMetadata* appDynamic,
                                    MINT32 const activePhysicalId) {
    if (mCacheEntryMap.count(activePhysicalId)) {
      appDynamic->update(mCacheEntryMap.at(activePhysicalId).tag(),
                         mCacheEntryMap.at(activePhysicalId));
    } else {
      IMetadata::IEntry entry(MTK_LOGICAL_MULTI_CAMERA_ACTIVE_PHYSICAL_ID);
      std::string idString = std::to_string(activePhysicalId);
      for (auto&& c : idString) {
        entry.push_back(c, Type2Type<MUINT8>());
      }
      entry.push_back('\0', Type2Type<MUINT8>());
      appDynamic->update(entry.tag(), entry);
      mCacheEntryMap.emplace(activePhysicalId, entry);
    }
  };

  auto updateMasterCamId = [&, this](MINT32 masterCamId) {
    for (auto&& item : data->mvOutputParams) {
      // for timestamp debug.
      // only master cam can set true.
      item.second->bMasterCam =
           (item.first == masterCamId) ? true : false;
      IMetadata::setEntry<MINT32>(item.second->HalDynamic,
                                  MTK_DUALZOOM_REAL_MASTER,
                                  masterCamId);
      // this should be disabled if pre-tpi sat plugin is enabled,
      // because the final master id for app preview is set there.
      IMetadata::setEntry<MINT32>(item.second->AppDynamic,
                                  MTK_MULTI_CAM_MASTER_ID,
                                  masterCamId);
      // set active id
      setActivePhysicalId(item.second->AppDynamic, masterCamId);
    }
    MY_LOGD_IF(mLogLevel, "master id(%d) f(%d)", masterCamId, data->mFrameNo);
  };

  auto getShutterTimestampByCamId =
          [&data, this](int targetId, MUINT64& shutterTs) -> bool {
    MUINT64 sofTs = 0;
    bool isFound = false;
    for (auto&& item : data->mvInputParams) {
      if (item.first == targetId) {
        isFound = true;
        sofTs = item.second->sofTimeStamp;
        if (sofTs == 0) {
          MY_LOGE("[cam%d::f%d] Fail to get sofTimeStamp",
                   targetId, data->mFrameNo);
          return false;
        }
        shutterTs = item.second->expTimeStamp;
        if (shutterTs == 0) {
          MY_LOGE("[cam%d::f%d] Fail to get expTimeStamp",
                   targetId, data->mFrameNo);
          return false;
        }
        MY_LOGD_IF(mLogLevel, "master(%d): sofTime(%lu), shutterTs(%lu)",
                   targetId, sofTs, shutterTs);
        break;
      }
    }
    if (!isFound) {
      return true;
    }
    if (shutterTs == 0 || sofTs == 0) {
      MY_LOGW("master(%d): invalid timestamp, shutterTs(%lu), sofTime(%lu)",
              targetId, shutterTs, sofTs);
      return false;
    }
    return true;
  };

  auto isCaptureFrame = [&data](int targetId){
    MUINT8 captureIntent = MTK_CONTROL_CAPTURE_INTENT_PREVIEW;
    bool isCapture = false;
    for (auto&& item : data->mvInputParams) {
      if (item.first == targetId) {
        if (!IMetadata::getEntry<MUINT8>(item.second->AppControl,
                                         MTK_CONTROL_CAPTURE_INTENT,
                                         captureIntent)) {
          MY_LOGE("Fail to get sensor(%d) f(%d) CAPTURE_INTENT from app meta.",
                   targetId, data->mFrameNo);
        }
        if (captureIntent == MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE) {
          isCapture = true;
        }
        MY_LOGD("Get master(%d) isCapture(%d)", targetId, isCapture);
        break;
      }
    }
    return isCapture;
  };

  // check timestamp inversion and set real master data
  auto updateMasterData = [&](MINT32 masterCamId){
    // update last master data
    std::lock_guard<std::mutex> l(mlock);
    MUINT64 shutterTimestamp = 0;
    if (!getShutterTimestampByCamId(masterCamId, shutterTimestamp)) {
      MY_LOGD("cant get TS, drop this frame(%d)", data->mFrameNo);
      return false;
    } else {
      if (shutterTimestamp <= 0) {
        MY_LOGD("slave meta doesn't have master TS,"
                " TS will update by master");
        for (auto&& item : data->mvOutputParams) {
          MY_LOGD("slave sensor(%d), set bMasterCam false", item.first);
          item.second->bMasterCam = false;
          setActivePhysicalId(item.second->AppDynamic, masterCamId);
        }
        return true;
      }
    }

    if (data->mFrameNo < mPrevMasterData.mFrameNo) {
      if (!isCaptureFrame(masterCamId)) {
        MY_LOGW("masterId(%d), f(%d) frame inversion:"
                "previous master(%d), f(%d)",
                masterCamId, data->mFrameNo,
                mPrevMasterData.mMasterId, mPrevMasterData.mFrameNo);
        return false;
      }
    }

    mPrevMasterData.mFrameNo = data->mFrameNo;

    if (shutterTimestamp < mPrevMasterData.mShutterTimestamp) {
      MY_LOGW("time inversion, drop directly, change masterId(%d), f(%d), "
              "shutterTs(%lu), previous shutterTs(%lu)",
              masterCamId, data->mFrameNo, shutterTimestamp,
              mPrevMasterData.mShutterTimestamp);
      return false;
    } else {
      updateMasterCamId(masterCamId);
      mPrevMasterData.mMasterId = masterCamId;
    }
    mPrevMasterData.mShutterTimestamp = shutterTimestamp;
    return true;
  };

  bool status = true;
  MINT32 masterId = INVALID_SENSOR_ID;
  //
  for (auto const& id : data->mSyncTarget) {
    if (data->mvInputParams.find(id) != data->mvInputParams.end() &&
        data->mvInputParams.at(id) != nullptr) {
      auto const& inputParams = data->mvInputParams.at(id);
      // preview master
      if (!IMetadata::getEntry<MINT32>(
            inputParams->HalControl, MTK_DUALZOOM_REAL_MASTER, masterId)) {
        masterId = id;
        MY_LOGW("[F%d]: MTK_DUALZOOM_REAL_MASTER not found, apply cam: %d",
                data->mFrameNo, masterId);
      }
      MY_LOGD_IF(mLogLevel, "master id: %d", masterId);
      status = updateMasterData(masterId);
      break;
    }
  }
  MY_LOGW_IF(masterId == INVALID_SENSOR_ID,
             "[F%d] Failed to get masterId, skip check", data->mFrameNo);
  //
  MY_LOGD_IF(mLogLevel >= 2, "-");
  return status;
}
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
