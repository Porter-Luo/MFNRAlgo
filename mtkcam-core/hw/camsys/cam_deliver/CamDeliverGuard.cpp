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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#define LOG_TAG "MtkCam/CamDeliverGuard"
//
#include "hw/camsys/cam_deliver/CamDeliverGuard.h"
//
#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/ISync3AData.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <hw/camsys/cam_deliver/CamDeliver.h>
//
#include <algorithm>
#include <utility>
#include <unordered_map>
#include <mutex>
#include <memory>
#include <vector>
#include <string>
//
CAM_ULOG_DECLARE_MODULE_ID(MOD_P1_SYNCHELPER);
//
/******************************************************************************
 *
 ******************************************************************************/

#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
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
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {

/******************************************************************************
 *
 ******************************************************************************/
CamDeliverGuard::CamDeliverGuard(const int32_t logLevel) {
  mLogLevel = logLevel;
}

/******************************************************************************
 *
 ******************************************************************************/
auto CamDeliverGuard::wait(
    const SensorId_T sensorId,
    const uint32_t frameNo,
    bool isConfigJob)
-> void {
  std::unique_lock<std::mutex> lk(mLock);
  auto pFc = mpFCPool->tryGet(frameNo);

  if (frameNo != -1 && !pFc) {
    CAM_ULOGM_ASSERT(false, "[S:%d F:%d] FC not found !",
                     sensorId, frameNo);
  }

  if (frameNo != -1 && pFc->getNotEnqCount() == 0) {
    CAM_ULOGM_ASSERT(false, "[S:%d F:%d] unexpected not enq count(%d)",
                     sensorId, frameNo, pFc->getNotEnqCount());
  }

  auto dbgText = isConfigJob ? "ConfigJob" : "EnqJob";
  CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(), "CamDeliverGuard::wait");

  // check this sensor's previous sync frames done or not.
  if (frameNo != -1 && pFc->getIsRawSwitch()) {
    std::vector<SensorId_T> offSensorIdList;

    for (const auto& sensorId : pFc->getAllList()) {
      if (pFc->getActiveState(sensorId) == ACTIVE_STATE_OFF) {
        offSensorIdList.push_back(sensorId);
      }
    }

    for (const auto& offSensorId : offSensorIdList) {
      MY_LOGD("[S:%d F:%d][%s] wait offSensor(%d) enqed +",
              sensorId, frameNo, dbgText, offSensorId);
      mCV.wait(lk, [&]{
        if (waitOffSensorPreviousFrameEnqued(offSensorId, frameNo)) {
          return true;
        }
        return false;
      });
      MY_LOGD("[S:%d F:%d][%s] wait offSensor(%d) enqed -",
              sensorId, frameNo, dbgText, offSensorId);
      //
      mCV.wait(lk, [&]{
        if (isPreviousSyncFrameFinished(offSensorId, frameNo)) {
          MY_LOGD_IF(mLogLevel >= 0, "[S:%d F:%d][%s] "
                     "previous syncframe enque done",
                     sensorId, frameNo, dbgText);
          return true;
        }
        MY_LOGD("[S:%d F:%d][%s] wait previous syncframe enque ...",
                sensorId, frameNo, dbgText);
        return false;
      });
    }
  }

  // check this sensor's previous sync frames done or not.
  mCV.wait(lk, [&]{
    if (isPreviousSyncFrameFinished(sensorId, frameNo)) {
      MY_LOGD_IF(mLogLevel >= 1, "[S:%d F:%d][%s] "
                 "previous syncframe enque done", sensorId, frameNo, dbgText);
      return true;
    }
    MY_LOGD("[S:%d F:%d][%s] wait previous syncframe enque ...",
            sensorId, frameNo, dbgText);
    return false;
  });

  CAM_ULOGM_DTAG_END();
}

/******************************************************************************
 *
 ******************************************************************************/
auto CamDeliverGuard::enquing(
    const SensorId_T sensorId,
    const uint32_t frameNo)
-> void {
  std::lock_guard<std::mutex> lk(mLock);
  auto pFc = mpFCPool->tryGet(frameNo);

  if (frameNo == -1) {
    MY_LOGW("[S:%d] skip dummy frame", sensorId);
    return;
  }
  if (!pFc) {
    MY_LOGW("[S:%d F:%d] FC not found ! maybe is dropped", sensorId, frameNo);
    return;
  }

  CAM_ULOGM_ASSERT(pFc->getNotEnqCount() != 0,
      "[S:%d F:%d] FC already finished , please check it !", sensorId, frameNo);

  pFc->enquing(sensorId);
}

/******************************************************************************
 *
 ******************************************************************************/
auto CamDeliverGuard::finished(
    const SensorId_T sensorId,
    const uint32_t frameNo,
    bool isConfigJob)
-> void {
  std::lock_guard<std::mutex> lk(mLock);
  auto pFc = mpFCPool->tryGet(frameNo);

  if (frameNo == -1) {
    MY_LOGW("[S:%d] skip dummy frame", sensorId);
    return;
  }
  if (!pFc) {
    MY_LOGW("[S:%d F:%d] FC not found ! maybe is dropped", sensorId, frameNo);
    return;
  }

  if (pFc->getNotEnqCount() == 0) {
    CAM_ULOGM_ASSERT(false, "[S:%d F:%d] FC already finished"
                     ", please check it !", sensorId, frameNo);
    return;
  }

  std::stringstream ss;
  APPEND_LOGD(ss, (isConfigJob ? "ConfigJob" : "EnqJob"), " finished. ");

  if (isConfigJob) {
    pFc->configured(sensorId);
  } else {
    pFc->enqued(sensorId);
    mWaitEnquingEmptyCV.notify_all();

    if (pFc->getNotEnqCount() == 0) {
      APPEND_LOGD(ss, "Is last, erase it.");
      mpFCPool->erase(frameNo);
    }
  }

  MY_LOGD("[S:%d F:%d] %s", sensorId, frameNo, ss.str().c_str());
  mCV.notify_all();
}

/******************************************************************************
 *
 ******************************************************************************/
auto CamDeliverGuard::breakFrameSync(
    const uint32_t caller,
    const std::set<uint32_t> vFrameNo)
-> uint32_t {
  std::lock_guard<std::mutex> lk(mLock);
  uint32_t breakFdCount = 0;
  for (const auto &frameNo : vFrameNo) {
    auto pFc = mpFCPool->tryGet(frameNo);
    if (!pFc) {
      MY_LOGW("[S:%d F:%d] pFc nullptr !", caller, frameNo);
      continue;
    }

    MY_LOGD("[S:%d F:%d] come to break frameSync", caller, frameNo);
    pFc->setIsBreakFrameSync();
    breakFdCount++;
  }
  MY_LOGD("[S:%d] break all frameSync, notify_all!", caller);
  mCV.notify_all();
  return breakFdCount;
}

/******************************************************************************
 *
 ******************************************************************************/
auto CamDeliverGuard::drop(
    const SensorId_T sensorId,
    const uint32_t frameNo)
-> void {
  std::lock_guard<std::mutex> lk(mLock);
  auto pFc = mpFCPool->tryGet(frameNo);

  if (!pFc) {
    // maybe already flushed, just print warning
    MY_LOGW("[S:%d F:%d] FC not found", sensorId, frameNo);
    return;
  }

  if (pFc->getNotEnqCount() == 0) {
    // maybe call drop after enque, just print warning
    MY_LOGW("[S:%d F:%d] already finished",
            sensorId, frameNo);
    return;
  }

  MY_LOGD("[S:%d F:%d] drop", sensorId, frameNo);
  pFc->configured(sensorId);
  pFc->enqued(sensorId);

  if (pFc->getNotEnqCount() == 0) {
    MY_LOGD("[S:%d F:%d] is last, erase", sensorId, frameNo);
    mpFCPool->erase(frameNo);
  }

  mCV.notify_all();
  mWaitEnquingEmptyCV.notify_all();
}

/******************************************************************************
 *
 ******************************************************************************/
auto CamDeliverGuard::isPreviousSyncFrameFinished(
    const SensorId_T sensorId,
    const uint32_t frameNo)
-> bool {
  auto pFc = mpFCPool->getPreviousFC(sensorId, frameNo);

  if (pFc) {
    for (const auto& sensorId : pFc->getActualSyncList()) {
      if (!pFc->getIsEnqued(sensorId) && !pFc->getIsBreakFrameSync()) {
        return false;
      }
    }
  } else {
    MY_LOGD_IF(mLogLevel >= 1, "[S:%d F:%d] previous synced FC not found !",
               sensorId, frameNo);
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto CamDeliverGuard::waitOffSensorPreviousFrameEnqued(
    const SensorId_T offSensorId,
    const uint32_t frameNo)
-> bool {
  auto pFc = mpFCPool->getPreviousFC(offSensorId, frameNo);

  if (pFc) {
    return pFc->getIsEnqued(offSensorId);
  }

  MY_LOGD("[S:%d F:%d] off sensor previous FC not found !",
          offSensorId, frameNo);
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamDeliverGuard::waitUntilEnquingDone(
    const SensorId_T sensorId)
-> int32_t {
  std::unique_lock<std::mutex> lk(mLock);

  // It can't wait all frame empty, or it may cause buffer deadlock.
  // Get frames again every time immediately.
  mWaitEnquingEmptyCV.wait(lk, [&]{
    auto list = mpFCPool->getEnquingFrames(sensorId);
    if (list.size() == 0) {
      return true;
    }

    std::stringstream ss;
    APPEND_LOGD(ss, "wait until sensorId(", sensorId,
                ") enqueing empty, wait: ");
    for (const auto frameNo : list) {
      APPEND_LOGD(ss, frameNo, " ");
    }
    MY_LOGD("%s", ss.str().c_str());

    return false;
  });

  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamDeliverGuard::getEnquedSyncFrames(
    const SensorId_T sensorId)
-> std::set<uint32_t> {
  std::unique_lock<std::mutex> lk(mLock);
  auto list = mpFCPool->getEnquedSyncFrames(sensorId);

  if (isLOGDEnable) {
    if (list.size() > 0) {
      std::stringstream ss;
      ss << "[S:" << sensorId << "] frame list: ";
      for (const auto frameNo : list) {
        ss << frameNo << " ";
      }
      MY_LOGD("%s", ss.str().c_str());
    }
  }

  return list;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamDeliverGuard::getSyncFrames(
    const SensorId_T sensorId)
-> std::set<uint32_t> {
  std::unique_lock<std::mutex> lk(mLock);
  auto list = mpFCPool->getSyncFrames(sensorId);

  if (isLOGDEnable) {
    if (list.size() > 0) {
      std::stringstream ss;
      ss << "[S:" << sensorId << "] frame list: ";
      for (const auto frameNo : list) {
        ss << frameNo << " ";
      }
      MY_LOGD("%s", ss.str().c_str());
    }
  }

  return list;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamDeliverGuard::setConfigured(
    const SensorId_T sensorId,
    const uint32_t frameNo)
-> void {
  std::lock_guard<std::mutex> lk(mLock);
  auto pFc = mpFCPool->tryGet(frameNo);

  if (frameNo == -1) {
    MY_LOGW("[S:%d] skip dummy frame", sensorId);
    return;
  }
  if (!pFc) {
    MY_LOGW("[S:%d F:%d] FC not found ! maybe is dropped", sensorId, frameNo);
    return;
  }

  if (pFc->getNotEnqCount() == 0) {
    CAM_ULOGM_ASSERT(false, "[S:%d F:%d] FC already finished"
                     ", please check it !", sensorId, frameNo);
    return;
  }

  pFc->configured(sensorId);
  // for debug
  MY_LOGD("[S:%d F:%d] notCfgCount:%d",
      sensorId, frameNo, pFc->getNotCfgCount());
}

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
