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

#define LOG_TAG "MtkCam/CamDeliver"
//
#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/ISync3AData.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
//
#include <utility>
#include <unordered_map>
#include <mutex>
#include <memory>
#include <string>
#include <vector>
//
#include "hw/camsys/cam_deliver/CamDeliver.h"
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

#define SENSOR_ID_MASK 0xFF
#define DUMMY_FRAME_BIT 0x100
#define FRAME_NUM_SHIFT 9

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {

/******************************************************************************
 *
 ******************************************************************************/
static std::string eventToStr(const CamDeliver::EventType e) {
  switch (e) {
    case CamDeliver::InformInflight:
      return "InformInflight";
    case CamDeliver::ResumeDone:
      return "ResumeDone";
    case CamDeliver::Suspend:
      return "Suspend";
    case CamDeliver::Drop:
      return "Drop";
    case CamDeliver::Flush:
      return "Flush";
    case CamDeliver::LicenseRelease:
      return "LicenseRelease";
    case CamDeliver::RawSwitch:
      return "RawSwitch";
    case CamDeliver::BreakFrameSync:
      return "BreakFrameSync";
    default:
      return "UNKNOWN";
  }
}
/******************************************************************************
 *
 ******************************************************************************/
CamDeliver::CamDeliver(
    const std::shared_ptr<FrameContextPool> pFcp,
    const bool bExternalIsp,
    const std::set<uint32_t> nonLaggingSensorList,
    const int32_t logLevel)
    : mGuard(logLevel),
      mLicenseQueue(logLevel) {
  mpPipeMgr = IPipeMgr::getInstance();
  mLogLevel = logLevel;
  mGuard.setFrameContextPool(pFcp);
  mbExternalIspFlow = bExternalIsp;
  for (const auto& sensorId : nonLaggingSensorList) {
    mInflightStatusMap[sensorId] = true;
  }
  MY_LOGI("externalISP flow : %d", bExternalIsp);
}

/******************************************************************************
 *
 ******************************************************************************/
CamDeliver::~CamDeliver() {
  mLicenseQueue.clear();
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamDeliver::prepareConfigLicense(
    const uint32_t caller,
    const uint32_t frameNo,
    const std::shared_ptr<const FrameContext> pFc)
-> void {
  std::lock_guard<std::mutex> lk(mLicenseLock);
  MY_LOGD_IF(mLogLevel >= 1, "[S:%d F:%d] prepareCfgLicense", caller, frameNo);

  const auto& needCfglist = pFc->getNeedCfgList();
  if (needCfglist.size() == 0) {
    return;
  }

  const auto& needEnqlist = pFc->getNeedEnqList();
  // Config-frame not support use same FD for sync so far.
  for (const auto &sensorId : needEnqlist) {
    // if the sensor is enqed or dropped, no need to prepare license
    if (pFc->getIsEnqued(sensorId)) {
      MY_LOGD("[S:%d F:%d] S(%d) enqed or dropped, no need to prepare FD",
          caller, frameNo, sensorId);
      continue;
    }

    if (needCfglist.count(sensorId)) {
      auto pLicense = mpPipeMgr->acquire();
      int32_t const& fd = pLicense->getFD();
      mLicenseQueue.pushLicense(SensorIDToCfgID(sensorId), frameNo,
                                std::move(mpPipeMgr->duplicate(fd)));
      mLicenseQueue.pushLicense(sensorId, frameNo, std::move(pLicense));
    } else {
      auto pLicense = mpPipeMgr->acquire();
      mLicenseQueue.pushLicense(sensorId, frameNo, std::move(pLicense));
    }
    pFc->setLicensePrepared(sensorId);
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamDeliver::prepareEnqLicense(
    const uint32_t caller,
    const uint32_t frameNo,
    const std::shared_ptr<const FrameContext> pFc)
-> void {
  std::lock_guard<std::mutex> lk(mLicenseLock);
  MY_LOGD_IF(mLogLevel >= 1, "[S:%d F:%d] prepareEnqLicense", caller, frameNo);

  const auto& needEnqlist = pFc->getNeedEnqList();
  const auto& synclist = pFc->getActualSyncList();

  CAM_ULOGM_ASSERT(synclist.size() != 1,
    "[S:%u F:%u] weird synclist count(%zu)", caller, frameNo, synclist.size());

  if (synclist.count(caller)) {
    // first enq sensor prepares the license of all needed frameSync sensor
    auto pLicense = mpPipeMgr->acquire();
    CAM_ULOGM_ASSERT(pLicense != nullptr,
                    "[S:%d F:%d] No license to use, please check flow !!",
                    caller, frameNo);

    int32_t const& fd = pLicense->getFD();
    for (auto iter = synclist.begin(); iter != synclist.end(); iter++) {
      const uint32_t sensorId = *iter;
      if (pFc->getIsEnqued(sensorId)) {
        MY_LOGD("[S:%d F:%d] S(%d) enqed or dropped in synclist, "
            "no need to prepare FD", caller, frameNo, sensorId);
        continue;
      }
      mLicenseQueue.pushLicense(sensorId, frameNo,
          (std::next(iter) == synclist.end()) ? /*is this the last element?*/
          std::move(pLicense) : std::move(mpPipeMgr->duplicate(fd)));
      CAM_ULOGM_ASSERT(needEnqlist.count(sensorId),
          "[F:%d] sensorId(%d) in synclist but not in enqlist",
          sensorId, frameNo);
      pFc->setLicensePrepared(sensorId);
    }
    // To reduce prepareLicense mips of VSDOF, one of sensor assign license
    // directly and no release. However, if the sensor is drop, the extra
    // license must be released.
    if (pLicense != nullptr) {
      MY_LOGD("extra license(%d), release it", pLicense->getFD());
      mpPipeMgr->release(std::move(pLicense));
    }
  } else {  // this sensor no need frameSync, so it prepares license by itself
    CAM_ULOGM_ASSERT(needEnqlist.count(caller),
        "[F:%d] sensorId(%d) not in enqlist", caller, frameNo);
    if (pFc->getIsEnqued(caller)) {
      MY_LOGD("[S:%d F:%d] enqed or dropped in needEnqlist, "
          "no need to prepare FD", caller, frameNo);
    } else {
      auto pLicense = mpPipeMgr->acquire();
      mLicenseQueue.pushLicense(caller, frameNo, std::move(pLicense));
      pFc->setLicensePrepared(caller);
    }
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamDeliver::sendJobForConfigure(
    const uint32_t caller,
    const uint32_t frameNo,
    std::shared_ptr<IReqJob> const pJob)
-> void {
  CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
      "CamDeliver::sendJobForConfigure S:%d F:%d ", caller, frameNo);

  MY_LOGD("[S:%d F:%d]", caller, frameNo);
  mGuard.wait(caller, frameNo, true);

  auto pLicense = getLicense(SensorIDToCfgID(caller), frameNo);
  CAM_ULOGM_ASSERT(pLicense != nullptr,
                   "[S:%d F:%d] No license to config, please check flow !!",
                   caller, frameNo);
  pJob->assignLicense(std::move(pLicense));
  {
    auto pTB = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
        Utils::ULog::MOD_P1NODE_BASIC,
        "PipeMgr",
        1000, 20000, 20000,
        "pJob execute timeout");
    CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
                         "PipeMgr::execute config job");
    pJob->execute();
    CAM_ULOGM_DTAG_END();
  }

  mGuard.finished(caller, frameNo, true);

  CAM_ULOGM_DTAG_END();
}

/******************************************************************************
 *
 ******************************************************************************/
auto CamDeliver::sendJobForEnque(
    const SensorId_T sensorId,
    const uint32_t frameNo,
    std::shared_ptr<IReqJob> const pJob)
-> int32_t {
  if (pJob == nullptr) {
    CAM_ULOGM_ASSERT(false, "[S:%d F:%d] pJob is null", sensorId, frameNo);
    return -1;
  }

  MY_LOGD_IF(mLogLevel >= 1, "[S:%d F:%d]", sensorId, frameNo);
  { // Job can enq if this sensor is inflight
    std::lock_guard<std::mutex> lk(mInflightStatusLock);
    if (!mInflightStatusMap[sensorId]) {
      MY_LOGW("[S:%d F:%d] is inflight false, no enq", sensorId, frameNo);
      return -1;
    }
  }

  int32_t res = -1;
  {
    CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
        "CamDeliver::sendJobForEnque S:%d F:%d", sensorId, frameNo);
    mGuard.wait(sensorId, frameNo, false);

    {
      std::shared_lock<std::shared_mutex> rLock(mGetAndChangeLicenseLock);
      auto pLicense = getLicense(sensorId, frameNo);
      if (!pLicense) {
        MY_LOGW("[S:%d F:%d] null license, maybe flushed, skip execute",
                sensorId, frameNo);
        return -1;
      }

      if (mbExternalIspFlow) {
        uint64_t userData = 0;
        if (frameNo != -1) {
          userData =
              ((sensorId & SENSOR_ID_MASK) | (frameNo << FRAME_NUM_SHIFT));
          MY_LOGD_IF(mLogLevel >= 1, "[S:%d F:%d] userData(0x%lx)",
                     sensorId, frameNo, userData);
        } else {  // dummy frame
          std::lock_guard<std::mutex> lk(mDummyEnquingLock);
          userData = ((sensorId & SENSOR_ID_MASK) | DUMMY_FRAME_BIT);
          mDummyEnquingCount++;
          MY_LOGD_IF(mLogLevel >= 1, "[S:%d F:dummy]"
                     " userData(0x%lx) dummyCount(%d)",
                     sensorId, userData, mDummyEnquingCount);
        }
        pLicense->registerListener(weak_from_this(), userData);
      }

      pJob->assignLicense(std::move(pLicense));
      if (frameNo != -1) {
        mGuard.enquing(sensorId, frameNo);
      }

      {
        auto pTB = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
            Utils::ULog::MOD_P1NODE_BASIC,
            "PipeMgr",
            1000, 20000, 20000,
            "pJob execute timeout");
        CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
                             "PipeMgr::execute enq job");
        res = pJob->execute();
        CAM_ULOGM_DTAG_END();
      }

      if (!mbExternalIspFlow) {
        if (frameNo != -1)  // there is no FC can be marked finished
          mGuard.finished(sensorId, frameNo, false);
      }
    }

    CAM_ULOGM_DTAG_END();
  }
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
auto CamDeliver::notifyEvent(
    const EventType type,
    const SensorId_T sensorId,
    const uint32_t frameNo,
    const uint32_t value)
-> void {
  switch (type) {
    case EventType::InformInflight:
      {
        std::lock_guard<std::mutex> lk(mInflightStatusLock);
        mInflightStatusMap[sensorId] = value;
      }
      MY_LOGD("[S:%d] type(%s), value(%d)",
              sensorId, eventToStr(type).c_str(), value);
      break;
    case EventType::Drop:
      MY_LOGD("[S:%d F:%d] type(%s)",
              sensorId, frameNo, eventToStr(type).c_str());
      {
        std::unique_lock<std::shared_mutex> wLock(mGetAndChangeLicenseLock);
        mLicenseQueue.releaseLicense(sensorId, frameNo);
        mGuard.drop(sensorId, frameNo);
      }
      break;
    case EventType::Flush:
    case EventType::ResumeDone:
    case EventType::Suspend:
    case EventType::LicenseRelease:
    case EventType::RawSwitch:
      break;
    case EventType::BreakFrameSync:
      MY_LOGD("[S:%d F:%d] type(%s)",
              sensorId, frameNo, eventToStr(type).c_str());
      breakFrameSync(sensorId);
      break;
    default:
      break;
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamDeliver::getLicense(
    const SensorId_T sensorId,
    const uint32_t frameNo)
-> std::unique_ptr<IRequestLicense> {
  std::lock_guard<std::mutex> lk(mLicenseLock);

  if (frameNo == -1) {
    return mpPipeMgr->acquire();
  }

  auto pLicense = mLicenseQueue.popLicenseLocked(sensorId, frameNo);
  if (!pLicense) {
    MY_LOGW("[S:%d F:%d] FD(NULL)", sensorId, frameNo);
    return nullptr;
  }

  MY_LOGD("[S:%d F:%d] FD(%d)", sensorId, frameNo, pLicense->getFD());
  return pLicense;
}

/******************************************************************************
 *
 ******************************************************************************/
auto CamDeliver::setConfigured(
    const SensorId_T sensorId,
    const uint32_t frameNo)
-> void {
  mLicenseQueue.releaseLicense(SensorIDToCfgID(sensorId), frameNo);
  mGuard.setConfigured(sensorId, frameNo);
}

/******************************************************************************
 *
 ******************************************************************************/
auto CamDeliver::waitUntilEnquingDone(
    const SensorId_T sensorId)
-> void {
  std::unique_lock<std::mutex> lk(mDummyEnquingLock);

  // wait dummy frame empty
  MY_LOGD_IF(mLogLevel >= 1, "wait dummy ..., count(%d)", mDummyEnquingCount);
  mDummyEmptyCV.wait(lk, [&]{
    return (mDummyEnquingCount == 0);
  });

  // wait real frame empty
  MY_LOGD_IF(mLogLevel >= 1, "wait real ...");
  mGuard.waitUntilEnquingDone(sensorId);
  MY_LOGD_IF(mLogLevel >= 1, "-");
}

/******************************************************************************
 * Callback from PipeMgr
 ******************************************************************************/
auto CamDeliver::notifyRelease(
    const uint64_t userData)
-> void {
  const SensorId_T sensorId = userData & SENSOR_ID_MASK;
  if (userData & DUMMY_FRAME_BIT) {
    std::lock_guard<std::mutex> lk(mDummyEnquingLock);
    mDummyEnquingCount--;
    MY_LOGD_IF(mLogLevel >= 1, "[S:%d F:dummy] userData(0x%lx), dummyCount(%d)",
               sensorId, userData, mDummyEnquingCount);
    if (mDummyEnquingCount == 0) {
      mDummyEmptyCV.notify_all();
    }
  } else {
    const uint32_t frameNo = userData >> FRAME_NUM_SHIFT;
    MY_LOGD_IF(mLogLevel >= 1, "[S:%d F:%d] userData(0x%lx)",
               sensorId, frameNo, userData);
    mGuard.finished(sensorId, frameNo, false);
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamDeliver::breakFrameSync(
    const SensorId_T sensorId)
-> void {
  std::unique_lock<std::shared_mutex> wLock(mGetAndChangeLicenseLock);
  waitUntilEnquingDone(sensorId);

  // 1. Because low fps sensor must not do frameSync,
  //    breakFrameSync can exclude low fps sensor.
  // 2. 2 high fps + 1 low pfs case: Due to low fps delayed enq,
  //    the frame context isn't erase after 2 high fps are enqued.
  //    We only need to breakFrameSync for not enqued yet sensor.
  const auto frames = mGuard.getSyncFrames(sensorId);
  mLicenseQueue.changeFramesFD(frames);
  auto breakFdCount = mGuard.breakFrameSync(sensorId, frames);
  if (!mbExternalIspFlow) {
    CAM_ULOGM_ASSERT(breakFdCount == frames.size(),
        "breakFramesFD count is (%d) instead of (%zu), check it "
        "has been erased or not", breakFdCount, frames.size());
  }
}

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
