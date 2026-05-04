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

#define LOG_TAG "MtkCam/LicenseQueue"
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
#include "hw/camsys/cam_deliver/LicenseQueue.h"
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

LicenseQueue::LicenseQueue(const int32_t logLevel) {
  mpPipeMgr = IPipeMgr::getInstance();
  mLogLevel = logLevel;
}

LicenseQueue::~LicenseQueue() {
  if (mQueue.size() != 0) {
    std::stringstream ss;
    ss << "(F:S) : ";
    for (const auto& [frameNo, sensorMap] : mQueue) {
      ss << "(" << frameNo << ":";
      for (const auto& [sensorId, pLicense] : sensorMap) {
        ss << sensorId << " ";
      }
      ss << ") ";
    }
    MY_LOGE("%s", ss.str().c_str());
    CAM_ULOGM_ASSERT(mQueue.size() == 0, "mQueue size should be 0!");
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto LicenseQueue::isLicenseExist(
    const SensorId_T sensorId,
    const uint32_t frameNo)
-> bool {
  if (mQueue.count(frameNo) == 0 ||
      mQueue[frameNo].count(sensorId) == 0) {
    return false;
  } else {
    return true;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto LicenseQueue::pushLicense(
    const uint32_t sensorId,
    const uint32_t frameNo,
    std::unique_ptr<IRequestLicense> pLicense)
-> void {
  std::lock_guard<std::mutex> lk(mLock);
  CAM_ULOGM_ASSERT(pLicense, "[S:%d F:%d] pLicense is null", sensorId, frameNo);

  CAM_ULOGM_ASSERT(!isLicenseExist(sensorId, frameNo),
                   "[S:%d F:%d] license should not exist !!"
                   ", please check the flow !!", sensorId, frameNo);

  MY_LOGD_IF(mLogLevel >= 1, "[S:%d F:%d] fd(%d)",
             sensorId, frameNo, pLicense->getFD());
  mQueue[frameNo][sensorId] = std::move(pLicense);
}

/******************************************************************************
 *
 ******************************************************************************/
auto LicenseQueue::popLicenseLocked(
    const uint32_t sensorId,
    const uint32_t frameNo)
-> std::unique_ptr<IRequestLicense> {
  std::lock_guard<std::mutex> lk(mLock);
  return popLicense(sensorId, frameNo);
}

/******************************************************************************
 *
 ******************************************************************************/
auto LicenseQueue::popLicense(
    const uint32_t sensorId,
    const uint32_t frameNo)
-> std::unique_ptr<IRequestLicense> {
  if (mQueue.count(frameNo) == 0 ||
      mQueue.at(frameNo).count(sensorId) == 0) {
    MY_LOGW("Cam %d NOT have F:%d in licenseQueue", sensorId, frameNo);
    return nullptr;
  }

  auto pLicense = std::move(mQueue.at(frameNo).at(sensorId));
  CAM_ULOGM_ASSERT(pLicense, "[S:%d F:%d] pLicense is null", sensorId, frameNo);

  mQueue.at(frameNo).erase(sensorId);
  MY_LOGD_IF(mLogLevel >= 1, "[S:%d F:%d] license(%p) fd(%d)",
             sensorId, frameNo, pLicense.get(), pLicense->getFD());

  // pruneEmptyLicense
  if (mQueue.count(frameNo) > 0 &&
      mQueue.at(frameNo).size() == 0) {
    mQueue.erase(frameNo);
    MY_LOGD_IF(mLogLevel >= 1, "[S:%d F:%d] erase.", sensorId, frameNo);
  }

  return pLicense;
}

/******************************************************************************
 * @param[in] inputFrameNo: if -1, breaks all licenses
 ******************************************************************************/
auto LicenseQueue::changeFramesFD(
    const std::set<uint32_t> vFrameNo)
-> int32_t {
  std::lock_guard<std::mutex> lk(mLock);
  uint32_t changeFdCount = 0;
  for (const auto frameNo : vFrameNo) {
    if (mQueue.count(frameNo) == 0) {
      MY_LOGW("frameNo(%d) not exist, check it has been poped or not", frameNo);
      continue;
    }

    CAM_ULOGM_ASSERT(mQueue.at(frameNo).size(),
                     "frameNo(%d) doesn't contain any FD, should not happen",
                     frameNo);

    for (const auto& [sensorId, pLicense] : mQueue.at(frameNo)) {
      CAM_ULOGM_ASSERT(sensorId < CamDeliver::CFG_ID_MASK,
          "[S:%d] configure frame(%d) must not in change-FD flow,"
          " please check CamDeliver::prepareLicense() !",
          sensorId, frameNo);
      int32_t oldFd = 0;
      int32_t newFd = 0;

      auto pOldLicense = std::move(mQueue.at(frameNo).at(sensorId));
      oldFd = pOldLicense->getFD();
      releaseLicense(std::move(pOldLicense));

      // TODO(MTK): new license should be acquired by CamDeliver
      auto pNewLicense = mpPipeMgr->acquire();
      newFd = pNewLicense->getFD();
      mQueue[frameNo][sensorId] = std::move(pNewLicense);

      MY_LOGD("[S:%d F:%d] change FD (%d) -> (%d)",
              sensorId, frameNo, oldFd, newFd);
    }
    changeFdCount++;
  }
  return changeFdCount;
}

/******************************************************************************
 *
 ******************************************************************************/
auto LicenseQueue::releaseLicense(
    const uint32_t sensorId,
    const uint32_t frameNo)
-> void {
  auto pLicense = popLicenseLocked(sensorId, frameNo);
  MY_LOGW("[S:%d F:%d] license already null !", sensorId, frameNo);

  if (pLicense.get()) {
    MY_LOGD("[S:%d F:%d] release license(%d) from pipeMgr", sensorId,
            frameNo, pLicense->getFD());
    mpPipeMgr->release(std::move(pLicense));
  } else {
    MY_LOGW("Cam %d NOT have F:%d in licenseQueue", sensorId, frameNo);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto LicenseQueue::releaseLicense(
    std::unique_ptr<IRequestLicense> pLicense)
-> void {
  if (pLicense == nullptr) {
    MY_LOGW("license is null, skip");
    return;
  }

  mpPipeMgr->release(std::move(pLicense));
}

/******************************************************************************
 *
 ******************************************************************************/
auto LicenseQueue::clear()
-> void {
  std::lock_guard<std::mutex> lk(mLock);
  for (auto& [frameNo, sensorLicenseMap] : mQueue) {
    for (auto& [sensorId, pLicense] : sensorLicenseMap) {
      MY_LOGD("[S:%d F:%d] release", sensorId, frameNo);
      releaseLicense(std::move(pLicense));
    }
  }
  mQueue.clear();
}

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
