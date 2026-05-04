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

#define LOG_TAG "MtkCam/FrameContextPool"
//
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <hw/camsys/cam_deliver/CamDeliver.h>
//
#include <utility>
#include <unordered_map>
#include <mutex>
#include <memory>
#include <vector>
//
#include "hw/camsys/cam_deliver/FrameContextPool.h"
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
FrameContextPool::FrameContextPool(const int32_t logLevel) {
  mLogLevel = logLevel;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextPool::
emplace(
    const uint32_t frameNo,
    std::shared_ptr<const FrameContext> pFc)
-> void {
  std::lock_guard<std::mutex> lk(mLock);
  uint32_t CACHED_FRAME_COUNT = 20;  // TODO(MTK): include it from types.h

  mFcQueue.push_back({frameNo, pFc});

  if (mFcQueue.size() >= CACHED_FRAME_COUNT) {
    std::stringstream ss;
    for (const auto& [__frameNo, __pFc] : mFcQueue) {
      ss << __frameNo << " ";
    }

    CAM_ULOGM_ASSERT(false,
        "FCPool size > %d : %s", CACHED_FRAME_COUNT, ss.str().c_str());
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextPool::
tryGet(
    const uint32_t frameNo)
-> std::shared_ptr<const FrameContext> {
  std::lock_guard<std::mutex> lk(mLock);

  for (const auto& it : mFcQueue) {
    auto it_frameNo = it.first;
    auto it_pFc = it.second;
    if (it_frameNo == frameNo) {
      return it_pFc;
    }
  }
  return nullptr;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextPool::
exist(
    const uint32_t frameNo)
-> bool {
  std::lock_guard<std::mutex> lk(mLock);
  for (const auto& it : mFcQueue) {
    auto it_frameNo = it.first;
    auto it_pFc = it.second;
    if (it_frameNo == frameNo) {
      return true;
    }
  }
  return false;
}

/******************************************************************************
 * @param[in] inputFrameNo: return latest frame context if -1
 ******************************************************************************/
auto
FrameContextPool::
getPreviousFC(
    const SensorId_T sensorId,
    const uint32_t frameNo)
-> std::shared_ptr<const FrameContext> {
  std::lock_guard<std::mutex> lk(mLock);

  if (frameNo == -1) {
    auto it = mFcQueue.rbegin();
    while (it != mFcQueue.rend()) {
      auto it_frameNo = it->first;
      auto it_pFc = it->second;
      // Dummy frame has no frameNo to compare. Choose the lastest enqued frame,
      // because it must be previous unfinished frame.
      if (it_pFc && it_pFc->getIsEnqued(sensorId)) {
        MY_LOGD("[S:%d F:-1] get previous frameNo(%d)",
                sensorId, frameNo, it_frameNo);
        return it_pFc;
      }
      it++;
    }
    return nullptr;
  }

  // find this frame first
  auto it = mFcQueue.rbegin();
  for (; it != mFcQueue.rend(); it++) {
    auto it_frameNo = it->first;
    if (it_frameNo == frameNo /* find this frameNo */) {
      break;
    }
  }

  CAM_ULOGM_ASSERT(it != mFcQueue.rend(),
      "Can't find (S:%d F:%d) itself !", sensorId, frameNo);

  it++;  // point to next FC

  for (; it != mFcQueue.rend(); it++) {
    const auto& pFc = it->second;
    const auto& list = pFc->getNeedEnqList();
    if (list.count(sensorId)) {
      return pFc;
    }
  }
  MY_LOGD_IF(mLogLevel >= 1, "[S:%d F:%d] This Frame is latest",
      sensorId, frameNo);
  return nullptr;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextPool::
erase(
    const uint32_t frameNo)
-> void {
  std::lock_guard<std::mutex> lk(mLock);

  auto it = mFcQueue.begin();
  while (it != mFcQueue.end()) {
    auto it_frameNo = it->first;
    if (it_frameNo == frameNo) {
      mFcQueue.erase(it);
      return;
    }
    it++;
  }
  MY_LOGW("[F:%d] FC not exist, skip", frameNo);
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextPool::
isEmpty(
    const SensorId_T sensorId)
-> bool {
  std::lock_guard<std::mutex> lk(mLock);
  for (const auto& [frameNo, pFc] : mFcQueue) {
    const auto& list = pFc->getNeedEnqList();
    if (list.count(sensorId)) {
      MY_LOGW("not empty, S:%d F:%d still there ...", sensorId, frameNo);
      return false;
    }
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextPool::
getEnquingFrames(
    const SensorId_T sensorId)
-> std::set<uint32_t>{
  std::lock_guard<std::mutex> lk(mLock);
  std::set<uint32_t> res;

  for (const auto& [frameNo, pFc] : mFcQueue) {
    const auto& list = pFc->getNeedEnqList();
    if (list.count(sensorId) == 0) {
      continue;
    }

    if (pFc->getIsEnquing(sensorId)) {  // this sensorId
      res.emplace(frameNo);
    } else {  // check other sensorId if sync
      const auto& syncList = pFc->getActualSyncList();
      for (const auto __sensorId : syncList) {
        if (pFc->getIsEnquing(__sensorId)) {
          res.emplace(frameNo);
        }
      }
    }
  }

  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextPool::
getEnquedSyncFrames(
    const SensorId_T sensorId)
-> std::set<uint32_t>{
  std::lock_guard<std::mutex> lk(mLock);
  std::set<uint32_t> res;
  for (const auto& [frameNo, pFc] : mFcQueue) {
    const auto& list = pFc->getNeedEnqList();
    const auto& syncList = pFc->getActualSyncList();
    if (list.count(sensorId) &&
        pFc->getIsEnqued(sensorId) &&
        !pFc->getIsBreakFrameSync() &&
        syncList.count(sensorId)) {
      res.emplace(frameNo);
    }
  }

  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextPool::
getSyncFrames(
    const SensorId_T sensorId)
-> std::set<uint32_t>{
  std::lock_guard<std::mutex> lk(mLock);
  std::set<uint32_t> res;
  for (const auto& [frameNo, pFc] : mFcQueue) {
    const auto& list = pFc->getNeedEnqList();
    const auto& syncList = pFc->getActualSyncList();
    if (list.count(sensorId) &&
        syncList.count(sensorId)) {
      res.emplace(frameNo);
    }
  }

  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextPool::
clear()
-> void {
  std::lock_guard<std::mutex> lk(mLock);
  mFcQueue.clear();
}

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
