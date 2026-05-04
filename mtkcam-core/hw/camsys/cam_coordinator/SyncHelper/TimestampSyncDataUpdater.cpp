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

#define LOG_TAG "MtkCam/TimestampSyncDataUpdater"
//
#include "hw/camsys/cam_coordinator/SyncHelper/TimestampSyncDataUpdater.h"

#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

#include <string>
#include <vector>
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

#define isLOGDEnable                                                         \
      NSCam::Utils::ULog::ULogger::isNormalDetailsEnabled(                   \
      NSCam::Utils::ULog::getULogModuleId(__ULOG_MODULE_ID),                 \
      NSCam::Utils::ULog::DETAILS_DEBUG)

namespace NSCam {
namespace camsys {
namespace camcoordinator {
/******************************************************************************
 *
 ******************************************************************************/
TimestampSyncDataUpdater::TimestampSyncDataUpdater(
    uint64_t timestamp,
    CameraInfoMapT const& phyCameraInfos)
    : ISyncDataUpdater(timestamp, phyCameraInfos) {
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.SyncDataUpdater.log", 0);
  MY_LOGD("SyncDataUpdater mLogLevel(%d)", mLogLevel);
}
/******************************************************************************
 *
 ******************************************************************************/
bool TimestampSyncDataUpdater::update(SyncData const* data) {
  MY_LOGD_IF(mLogLevel >= 2, "+");
  if (data->mSyncTarget.size() == 0) {
    // trigger assert
    CAM_ULOGM_ASSERT(false, "Invalid operation.");
  }
  //
  if (data->mSyncTarget.size() == 1) {
    MY_LOGD_IF(mLogLevel >= 2, "single cam frame, ignore");
    return true;
  }
  //
  MINT64 syncTolerance;
  MINT32 syncFailBehavior = MTK_FRAMESYNC_FAILHANDLE_CONTINUE;
  bool checkResult = true;
  bool ret = true;
  // check if timestamp diff < tolerance
  auto timestamp_result_check = [&syncTolerance](MINT64 base, MINT64 target) {
    int timeStamp_ms_base = base / 1000000;
    int timeStamp_ms_target = target / 1000000;
    int tolerance_ms = syncTolerance / 1000;
    int64_t diff = abs(timeStamp_ms_base - timeStamp_ms_target);
    if (diff <= tolerance_ms)
      return true;
    else
      return false;
  };
  // update sync result
  auto updateCheckResult = [&data](MINT64 result) {
    for (auto&& item : data->mvOutputParams) {
      IMetadata::setEntry<MINT64>(item.second->HalDynamic, MTK_FRAMESYNC_RESULT,
                                  result);
    }
  };
  // parse sync_tolerance & sync_fail_handle
  {
    bool isParsed = false;
    for (auto const& camId : data->mSyncTarget) {
      auto iter = data->mvInputParams.find(camId);
      if (iter != data->mvInputParams.end() && iter->second != nullptr) {
        auto inputParam = iter->second;
        if (!IMetadata::getEntry<MINT64>(inputParam->HalControl,
              MTK_FRAMESYNC_TOLERANCE, syncTolerance)) {
          goto lbExit;
        }
        if (!IMetadata::getEntry<MINT32>(inputParam->HalControl,
              MTK_FRAMESYNC_FAILHANDLE, syncFailBehavior)) {
          goto lbExit;
        }
        isParsed = true;
        break;
      }
    }
    if (!isParsed) {
      MY_LOGW("[F%d] All InputParams are null, whole frame dropped, return!",
              data->mFrameNo);
      ret = false;
      goto lbExit;
    }
  }
  // check if timestamp sync (diff < tolerance)
  {
    std::vector<uint32_t> sensorIdList;
    std::vector<uint64_t> timeStampList;
    std::vector<std::pair<int32_t, int32_t>> failedPairs;
    // build timestamp record
    for (auto&& item : data->mvInputParams) {
      auto const& sensorId = item.first;
      auto const& timeStamp = item.second->sofTimeStamp;
      if (timeStamp == 0) {
        MY_LOGW("CamId(%d): Timestamp not exist! Check flow!", sensorId);
        ret = false;
        goto lbExit;
      }
      sensorIdList.push_back(sensorId);
      timeStampList.push_back(timeStamp);
    }
    // compare timestamp diff by different pairs
    for (int32_t i=0; i < sensorIdList.size()-1; i++) {
      for (int32_t j=i+1; j < sensorIdList.size(); j++) {
        auto syncOk = timestamp_result_check(timeStampList[i],
                                             timeStampList[j]);
        if (!syncOk) {
          failedPairs.push_back(std::make_pair(i, j));
        }
        checkResult &= syncOk;
      }
    }
    // show result
    if (isLOGDEnable) {
      std::string msg;
      msg = "[F" + std::to_string(data->mFrameNo) + "], " +
            "syncOK=" + std::to_string(checkResult) + ", " +
            "tolerance=" + std::to_string(syncTolerance) + "us";
      if (!failedPairs.empty()) {
        msg += ", FAILED pairs: ";
        for (auto const& [i, j] : failedPairs) {
          msg +=
            "CamId=(" + std::to_string(sensorIdList[i]) + ", " +
            std::to_string(sensorIdList[j]) + "), " +
            "Timestamp(ns)=(" + std::to_string(timeStampList[i]) + ", " +
            std::to_string(timeStampList[j]) + "); ";
        }
      }
      MY_LOGD("%s", msg.c_str());
    }
  }
  // add trace for framesync failed case
  CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED() && !checkResult,
    "[F:%d] Sync Failed", data->mFrameNo);
  CAM_ULOGM_DTAG_END();
  // update result
  if (checkResult) {
    updateCheckResult(MTK_FRAMESYNC_RESULT_PASS);
  } else {
    if (MTK_FRAMESYNC_FAILHANDLE_DROP == syncFailBehavior) {
      updateCheckResult(MTK_FRAMESYNC_RESULT_FAIL_DROP);
    } else {
      updateCheckResult(MTK_FRAMESYNC_RESULT_FAIL_CONTINUE);
    }
  }
lbExit:
  MY_LOGD_IF(mLogLevel >= 2, "-");
  return ret;
}
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
