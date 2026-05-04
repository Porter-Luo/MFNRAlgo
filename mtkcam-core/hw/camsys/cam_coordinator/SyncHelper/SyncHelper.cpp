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

#define LOG_TAG "MtkCam/SyncHelper"
//
#include "hw/camsys/cam_coordinator/SyncHelper/SyncHelper.h"

#include <mtkcam-interfaces/hw/camsys/cam_coordinator/types.h>
#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/ISync3AData.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "ActiveSyncDataUpdater.h"
#include "MasterCamSyncDataUpdater.h"
#include "PhysicalMetaSyncDataUpdater.h"
#include "TimestampSyncDataUpdater.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P1_SYNCHELPER);

/******************************************************************************
 *
 ******************************************************************************/
#define CACHED_FRAME_COUNT 20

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

#define INVALID_SENSOR 999

namespace NSCam {
namespace camsys {
namespace camcoordinator {
/******************************************************************************
 *
 ******************************************************************************/
Timer::Timer() {
  pre_time = std::chrono::system_clock::now();
}
/******************************************************************************
 *
 ******************************************************************************/
Timer::~Timer() {}
/******************************************************************************
 *
 ******************************************************************************/
std::chrono::duration<double> Timer::getTimeDiff() {
  auto cur_Time = std::chrono::system_clock::now();
  std::chrono::duration<double> diff = cur_Time - pre_time;
  pre_time = cur_Time;
  return diff;
}
/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<ISyncHelper> ISyncHelper::createInstance(
    uint64_t timestamp,
    bool enableCropOverride,
    CameraInfoMapT const& phyCameraInfos) {
  auto ptr = std::make_shared<SyncHelper>(timestamp, enableCropOverride,
                                          phyCameraInfos);
  if (ptr == nullptr) {
    // false trigger assert
    CAM_ULOGM_ASSERT(false, "create Synchelper fail");
    return nullptr;
  }
  return std::dynamic_pointer_cast<ISyncHelper>(ptr);
}
/******************************************************************************
 *
 ******************************************************************************/
SyncHelper::SyncHelper(uint64_t timestamp,
                       bool enableCropOverride,
                       CameraInfoMapT const& phyCameraInfos)
    : mTimestamp(timestamp), mEnableCropOverride(enableCropOverride) {
  // log level
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
              "vendor.debug.camera.log.synchelper", 1);
  //
  mSyncQueue_ResultCheck = std::make_unique<SyncQueue>((
      SyncDataUpdaterType::E_Timestamp | SyncDataUpdaterType::E_MasterCam |
      SyncDataUpdaterType::E_Active | SyncDataUpdaterType::E_PhysicalMetadata));
  assert(!mSyncQueue_ResultCheck);
  mSyncQueueCb_ResultCheck = std::make_shared<SyncQueue_ResultCheck_Cb>(this);
  assert(!mSyncQueueCb_ResultCheck);
  mSyncQueue_ResultCheck->setCallback(mSyncQueueCb_ResultCheck);
  auto timestampSyncDataUpdater =
      std::make_unique<TimestampSyncDataUpdater>(mTimestamp, phyCameraInfos);
  assert(!timestampSyncDataUpdater);
  mvDataUpdater.emplace(SyncDataUpdaterType::E_Timestamp,
                        std::move(timestampSyncDataUpdater));
  auto masterCamSyncDataUpdater =
      std::make_unique<MasterCamSyncDataUpdater>(mTimestamp, phyCameraInfos);
  assert(!masterCamSyncDataUpdater);
  mvDataUpdater.emplace(SyncDataUpdaterType::E_MasterCam,
                        std::move(masterCamSyncDataUpdater));
  auto activeSyncDataUpdater =
      std::make_unique<ActiveSyncDataUpdater>(mTimestamp, phyCameraInfos);
  assert(!activeSyncDataUpdater);
  mvDataUpdater.emplace(SyncDataUpdaterType::E_Active,
                        std::move(activeSyncDataUpdater));
  auto physicalMetaSyncDataUpdater =
      std::make_unique<PhysicalMetaSyncDataUpdater>(mTimestamp, phyCameraInfos);
  assert(!physicalMetaSyncDataUpdater);
  mvDataUpdater.emplace(SyncDataUpdaterType::E_PhysicalMetadata,
                        std::move(physicalMetaSyncDataUpdater));
  // assertion for debugging AbortCount setting (SuspendKick flow)
  auto assertForDebugging = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camera.masterchangeassertion", 0);
  mbMasterChangeAssertion = (assertForDebugging == 1);
  // mpFrameInfoMap
  mpFrameInfoMap = std::make_unique<FrameInfoContainer>(mLogLevel);
  assert(!mpFrameInfoMap);
}
/******************************************************************************
 *
 ******************************************************************************/
SyncHelper::~SyncHelper() {
  MY_LOGD("release");
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncHelper::enrollUpcomingFrame(
    int32_t const sensorId,
    uint32_t const frameNo,
    IMetadata& appMetadata,
    IMetadata& halMetadata) -> int32_t {
  std::lock_guard<std::mutex> _lk(mLock);
  int32_t ret = 0;
  // bypass if frameNo already exists
  if (mpFrameInfoMap->checkFrameInfoExist(frameNo)) {
    MY_LOGD("CamInfo for frameNo(%u) is already built, bypass", frameNo);
    return ret;
  }
  // initial setting
  FrameInfoContainer::FrameInfoParam infoParam {
    .frameNo = frameNo,
    .masterId = INVALID_SENSOR,
  };
  {
    SensorMap<int32_t> streamingModeMap;
    auto modeEntry = halMetadata.entryFor(MTK_MULTICAM_SENSOR_STREAMING_MODE);
    if (!modeEntry.isEmpty() && !(modeEntry.count() % 2)) {
      for (int i = 0; i < modeEntry.count(); i+=2) {
        auto camId = modeEntry.itemAt(i, Type2Type<MINT32>());
        streamingModeMap[camId] = modeEntry.itemAt(i+1, Type2Type<MINT32>());
      }
    }
    SensorMap<int32_t> sensorStatusMap;
    auto statusEntry = halMetadata.entryFor(MTK_P1NODE_ALL_SENSOR_STATUS);
    if (!statusEntry.isEmpty() && !(statusEntry.count() % 2)) {
      for (int i = 0; i < statusEntry.count(); i+=2) {
        auto camId = statusEntry.itemAt(i, Type2Type<MINT32>());
        sensorStatusMap[camId] = statusEntry.itemAt(i+1, Type2Type<MINT32>());
      }
    }
    auto sensorEntry = halMetadata.entryFor(MTK_P1NODE_SUBMIT_SENSOR_LIST);
    if (!sensorEntry.isEmpty()) {
      for (MUINT32 i = 0; i < sensorEntry.count(); i++) {
        MINT32 camId = sensorEntry.itemAt(i, Type2Type<MINT32>());
        // stream off
        if (streamingModeMap.find(camId) != streamingModeMap.end()) {
          auto const& status = streamingModeMap.at(camId);
          if (status == MTK_MULTICAM_SENSOR_STREAMING_OFF ||
              status == MTK_MULTICAM_SENSOR_STREAMING_OFF_ABORT) {
            MY_LOGD("Frame(%u): CamId(%d) stream off, bypass", frameNo, camId);
            continue;
          }
        }
        // suspend
        if (sensorStatusMap.find(camId) != sensorStatusMap.end()) {
          auto const& status = sensorStatusMap.at(camId);
          if (status == MTK_P1_SENSOR_STATUS_HW_STANDBY ||
              status == MTK_P1_SENSOR_STATUS_HW_STANDBY_KICK) {
            MY_LOGD("Frame(%u): CamId(%d) suspend, bypass", frameNo, camId);
            continue;
          }
        }
        CAM_ULOGM_ASSERT(camId >= 0, "Invalid Id(%d), check!", camId);
        infoParam.camIdList.push_back(static_cast<uint32_t>(camId));
      }
    } else {
      MY_LOGE("Empty MTK_P1NODE_SUBMIT_SENSOR_LIST, check!");
    }
  }
  // master cam
  {
    MINT32 masterId = -1;
    if (!IMetadata::getEntry<MINT32>(&halMetadata,
                                     MTK_DUALZOOM_REAL_MASTER,
                                     masterId)) {
      MY_LOGW("MTK_DUALZOOM_REAL_MASTER not found");
    }
    CAM_ULOGM_ASSERT(masterId >= 0, "Invalid Id(%d), check!", masterId);
    infoParam.masterId = static_cast<uint32_t>(masterId);
  }
  // syncList
  {
    // for low fps: do NOT need syncResultCheck
    std::set<int32_t> lowFpsIds;
    auto lowFpsEntry = halMetadata.entryFor(MTK_MULTICAM_ALL_LOW_FPS);
    if (!lowFpsEntry.isEmpty() && !(lowFpsEntry.count() % 2)) {
      for (int i = 0; i < lowFpsEntry.count(); i+=2) {
        auto parsedSensorId = lowFpsEntry.itemAt(i, Type2Type<MINT32>());
        auto parsedMode = lowFpsEntry.itemAt(i+1, Type2Type<MINT32>());
        if (parsedMode == MTK_MULTICAM_LOW_FPS_ON ||
            parsedMode == MTK_MULTICAM_LOW_FPS_TRANSISTION_HIGH_TO_LOW) {
          lowFpsIds.insert(parsedSensorId);
        }
      }
    }
    std::vector<uint32_t> syncIds;
    auto syncEntry = halMetadata.entryFor(MTK_FRAMESYNC_ID_LIST);
    if (!syncEntry.isEmpty()) {
      for (MUINT32 i = 0; i < syncEntry.count(); i++) {
        MINT32 syncId = syncEntry.itemAt(i, Type2Type<MINT32>());
        CAM_ULOGM_ASSERT(syncId >= 0, "Invalid Id(%d), check!", syncId);
        if (lowFpsIds.find(syncId) != lowFpsIds.end()) {
          MY_LOGD("[F%u] CamId(%d) is lowFps, skip set sync", frameNo, syncId);
        } else {
          syncIds.push_back(static_cast<uint32_t>(syncId));
        }
      }
    }
    // with multiple syncIds, set syncList & create SyncElement
    if (syncIds.size() > 1) {
      infoParam.syncList = std::move(syncIds);
      if (!mSyncQueue_ResultCheck->createSyncElement(
            frameNo, infoParam.syncList, halMetadata)) {
        ret = -1;
        MY_LOGW("Frame(%u): Failed to create SyncElement, check!", frameNo);
      }
    }
  }
  // capture frame
  {
    MUINT8 captureIntent = MTK_CONTROL_CAPTURE_INTENT_PREVIEW;
    if (!IMetadata::getEntry<MUINT8>(&appMetadata,
                                     MTK_CONTROL_CAPTURE_INTENT,
                                     captureIntent)) {
      MY_LOGE("[F%u, S%d]: Failed to get CAPTURE_INTENT from AppMeta",
              frameNo, sensorId);
    }
    infoParam.isCapture =
      (captureIntent == MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE);
  }
  // add frameNo info to mpFrameInfoMap
  mpFrameInfoMap->initFrameInfo(infoParam);
  return ret;
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncHelper::notifySensorStatus(
    uint32_t const& sensorId,
    bool const& bIsSuspend) -> int32_t {
  std::lock_guard<std::mutex> _lk(mLock);
  mSuspendSensorMap[sensorId] = bIsSuspend;
  MY_LOGD_IF(mLogLevel, "Update status: sensorId(%u), bIsSuspend(%d)",
             sensorId, bIsSuspend);
  // To speed up release deque thread of suspend cam, drop in all sync frames
  if (bIsSuspend) {
    auto const& dropFrameList = mpFrameInfoMap->getOngoingSyncFrames(sensorId);
    for (auto const& frameNo : dropFrameList) {
      // drop & notify suspend cam (slave only)
      if (!mpFrameInfoMap->isMasterCam(frameNo, sensorId) &&
          !mpFrameInfoMap->isCapture(frameNo, sensorId)) {
        MY_LOGD("[F%u] Drop suspend slave cam(%u)", frameNo, sensorId);
        if (!mSyncQueue_ResultCheck->updateDropQueueLocked(frameNo, sensorId)) {
          MY_LOGD("[F%u,S%u] Drop failed, maybe already dropped or done",
                  frameNo, sensorId);
        }
      } else {
        MY_LOGD("[F%u] suspend master cam(%u), skip drop", frameNo, sensorId);
      }
    }
  }
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncHelper::updateAndCheckFrameDone(
    uint32_t const& frameNo,
    uint32_t const& camId,
    bool const& hintOnly) -> void {
  if (hintOnly) {
    MY_LOGD("(F%u,S%u): Hint for future drop, skip update", frameNo, camId);
    return;
  }
  // update: set as updated
  if (mpFrameInfoMap->checkCamInfoExist(frameNo, camId)) {
    mpFrameInfoMap->setUpdated(frameNo, camId);
    MY_LOGD_IF(mLogLevel, "(F%u,S%u) is done, update CamInfoMap",
               frameNo, camId);
  } else {
    MY_LOGW("(F%u,S%u) is not found in CamInfoMap!", frameNo, camId);
  }
  // notify frame done
  if (mpFrameInfoMap->isFrameDone(frameNo)) {
    mSyncQueue_ResultCheck->notifyFrameDone(frameNo);
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncHelper::flush(int32_t const& camId) -> void {
  std::lock_guard<std::mutex> _lk(mLock);
  return mSyncQueue_ResultCheck->flush(camId);
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncHelper::notifyDrop(SyncResultInputParams const& input) -> int32_t {
  auto const& frameNo = input.frameNum;
  auto const& camId = input.CamId;
  // hint for future drop, this frame will normally enq & deq + frameUpdated
  auto const& hintOnly = input.isBypass;
  // check if setting is correctly initialized
  if (!mpFrameInfoMap->checkCamInfoExist(frameNo, camId)) {
    MY_LOGW("Frame(%u), CamId(%u) not found, maybe dropped already, return!",
            frameNo, camId);
    return 0;
  }
  // handle flush case
  if (input.isFlush) {
    // for flush case => drop the whole frame
    MY_LOGD("Flush for frame(%u), drop whole frame", frameNo);
    if (!mSyncQueue_ResultCheck->dropItemLocked(
          frameNo, camId, true, hintOnly)) {
      MY_LOGE("Failed to drop F(%u), check!", frameNo);
    }
    updateAndCheckFrameDone(frameNo, camId, hintOnly);
    return 0;
  }
  // if do NOT need sync, return directly.
  if (!mpFrameInfoMap->isNeedSync(frameNo, camId)) {
    if (mSuspendSensorMap.find(camId) != mSuspendSensorMap.end()
        && mSuspendSensorMap[camId]) {
      // drop SUSPEND master cam without backup slave cam (single cam streaming)
      if (mbMasterChangeAssertion) {
        CAM_ULOGM_ASSERT(false,
          "[F%u:C%u] Suspend kick w/o backup slave cam, check!",
          frameNo, camId);
      } else {
        MY_LOGW("[F%u:C%u] Suspend kick w/o backup slave cam, check!",
                frameNo, camId);
      }
    }
    updateAndCheckFrameDone(frameNo, camId, hintOnly);
    MY_LOGD("Frame(%u), CamId(%u) do NOT need sync, return", frameNo, camId);
    return 0;
  }
  // update Drop Queue
  if (mpFrameInfoMap->isMasterCam(frameNo, camId)) {
    // drop SUSPEND master cam => switch master cam if possible
    if (mSuspendSensorMap.find(camId) != mSuspendSensorMap.end()
        && mSuspendSensorMap[camId]) {
      // Trigger change master
      // 1. slave arrived and waiting => change master
      // 2. slave not arrived yet => hint to change master when arrived
      // 3. slave already dropped => drop directly
      auto result =
        mSyncQueue_ResultCheck->hintChangeMasterProcess(frameNo, camId);
      MY_LOGD("Frame:%u Drop suspend master cam(%u), isLastItem(%d)",
              frameNo, camId, result);
      updateAndCheckFrameDone(frameNo, camId, hintOnly);
      return 0;
    }
    // for master cam => drop the whole frame
    MY_LOGD("FrameNo(%u) drop master(%u), drop whole frame", frameNo, camId);
    if (!mSyncQueue_ResultCheck->dropItemLocked(
          frameNo, camId, true, hintOnly)) {
      MY_LOGW("Failed to drop F(%u), maybe hintOnly(%d)", frameNo, hintOnly);
    }
  } else {
    MY_LOGD("FrameNo(%u) drop slave(%u) only", frameNo, camId);
    auto isLastItem =
      mSyncQueue_ResultCheck->dropItemLocked(frameNo, camId, false, hintOnly);
    MY_LOGD("Drop F(%u), C(%u), isLastItem(%d), hintOnly(%d)",
            frameNo, camId, isLastItem, hintOnly);
  }
  // mark as updated
  updateAndCheckFrameDone(frameNo, camId, hintOnly);
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
bool SyncHelper::syncResultCheck(SyncResultInputParams const& input,
                                 SyncResultOutputParams* output) {
  if (!mSyncQueue_ResultCheck) {
    MY_LOGE("mSyncQueue_ResultCheck is nullptr");
    return false;
  }
  if (!input.HalControl) {
    MY_LOGE("input.HalControl is nullptr");
    return false;
  }
  if (!output) {
    MY_LOGE("output is nullptr");
    return false;
  }
  // check if setting is correctly initialized
  CAM_ULOGM_ASSERT(
    mpFrameInfoMap->checkCamInfoExist(input.frameNum, input.CamId),
    "FrameNo(%u), CamId(%u) not found, check!", input.frameNum, input.CamId);
  // The result of checking: 1. FrameSync, 2. TimeStamp inversion
  bool errorCode = true;
  // check is single target
  if (!mpFrameInfoMap->isNeedSync(input.frameNum, input.CamId)) {
    MY_LOGD("(F%d,S%d) don't need sync, return", input.frameNum, input.CamId);
    // flush occurred, generate sync data and update data.
    SyncData syncData;
    mSyncQueue_ResultCheck->genSyncData(&syncData, input, output);
    auto syncQueueType = mSyncQueue_ResultCheck->getSyncDataUpdateType();
    updateAndCheckFrameDone(input.frameNum, input.CamId);
    return updateData(syncQueueType, &syncData);
  }
  // frame sync: need check
  MY_LOGD("[f%d] +", input.frameNum);
  if (!output->HalDynamic || !output->AppDynamic) {
    MY_LOGE("output->HalDynamic(%p) or output->AppDynamic(%p) is nullptr",
            output->HalDynamic, output->AppDynamic);
    return false;
  }
  // check sync type need enq hw sync
  MINT32 syncType = 0;
  if (IMetadata::getEntry<MINT32>(input.HalControl, MTK_FRAMESYNC_TYPE,
                                  syncType)) {
    if (!(syncType & HW_RESULT_CHECK)) {
      // MY_LOGD("[r%d] no need ignore", input.frameNum);
      updateAndCheckFrameDone(input.frameNum, input.CamId);
      return true;
    }
  }
  errorCode = mSyncQueue_ResultCheck->enque(
    "syncResultCheck", input.frameNum, input, output);
  if (output->bMasterCam)
    MY_LOGD("m_id(%d) [f%d] sync check diff = %lf", input.CamId,
            input.frameNum, mResultTimer.getTimeDiff().count());
  // check MTK_FRAMESYNC_RESULT value, if value is
  // MTK_FRAMESYNC_RESULT_FAIL_DROP return false. (return false, p1node will
  // drop this frame.)
  MINT64 framesync_result = MTK_FRAMESYNC_RESULT_FAIL_CONTINUE;
  IMetadata::getEntry<MINT64>(output->HalDynamic, MTK_FRAMESYNC_RESULT,
                              framesync_result);
  if (MTK_FRAMESYNC_RESULT_FAIL_DROP == framesync_result) {
    errorCode = false;
  }
  updateAndCheckFrameDone(input.frameNum, input.CamId);
  return errorCode;
}
/******************************************************************************
 *
 ******************************************************************************/
bool SyncHelper::updateData(SyncDataUpdaterType const& updater_type,
                            SyncData const* data) {
  bool errorCode = true;
  // timestamp
  if (updater_type & SyncDataUpdaterType::E_Timestamp) {
    auto iter = mvDataUpdater.find(SyncDataUpdaterType::E_Timestamp);
    if (iter != mvDataUpdater.end()) {
      errorCode &= iter->second->update(data);
    }
  }
  // master cam
  if (updater_type & SyncDataUpdaterType::E_MasterCam) {
    auto iter = mvDataUpdater.find(SyncDataUpdaterType::E_MasterCam);
    if (iter != mvDataUpdater.end()) {
      errorCode &= iter->second->update(data);
    }
  }
  // active check
  if (updater_type & SyncDataUpdaterType::E_Active) {
    auto iter = mvDataUpdater.find(SyncDataUpdaterType::E_Active);
    if (iter != mvDataUpdater.end()) {
      errorCode &= iter->second->update(data);
    }
  }
  // Update  physical metadata
  if (updater_type & SyncDataUpdaterType::E_PhysicalMetadata) {
    auto iter = mvDataUpdater.find(SyncDataUpdaterType::E_PhysicalMetadata);
    if (iter != mvDataUpdater.end()) {
      errorCode &= iter->second->update(data);
    }
  }
  return errorCode;
}
/******************************************************************************
 *
 ******************************************************************************/
bool SyncQueue_ResultCheck_Cb::onEvent(ISyncQueueCB::Type type,
                                       SyncDataUpdaterType const& updater_type,
                                       SyncData const* data) {
  MY_LOGD("[f%d] type(%d) process type(%d)",
          data->mFrameNo, type, updater_type);
  if (type == ISyncQueueCB::Type::ChangeMaster) {
    auto ret = changeMasterCam(data);
    if (!ret) {
      MY_LOGD("Failed to change master cam, apply original master");
    }
  }
  return mpSyncHelper->updateData(updater_type, data);
}
/******************************************************************************
 *
 ******************************************************************************/
bool SyncQueue_ResultCheck_Cb::changeMasterCam(SyncData const* data) {
  // hack metadata of syncdata->mvInputParams->HalControl
  int32_t currentMasterCamId = -1;
  int32_t newMasterCamId = -1;
  for (auto&& item : data->mvInputParams) {
    auto sensorId = item.first;
    if (currentMasterCamId == -1) {
      if (!IMetadata::getEntry<MINT32>(item.second->HalControl,
                                      MTK_DUALZOOM_REAL_MASTER,
                                      currentMasterCamId)) {
        MY_LOGE("MTK_DUALZOOM_REAL_MASTER not found");
      }
    }
    // take slave cam as new master
    if (currentMasterCamId != sensorId) {
      newMasterCamId = sensorId;
      break;
    }
  }
  // check if valid
  if (currentMasterCamId == -1 || newMasterCamId == -1) {
    MY_LOGW("Failed to change master cam: currentId(%d) -> newId(%d)",
            currentMasterCamId, newMasterCamId);
    return false;
  }
  MY_LOGD("Change master cam: currentId(%d) -> newId(%d)",
          currentMasterCamId, newMasterCamId);
  // modify inputParams' metadata
  for (auto&& item : data->mvInputParams) {
    // MTK_DUALZOOM_REAL_MASTER
    {
      IMetadata::IEntry entry =
        item.second->HalControl->entryFor(MTK_DUALZOOM_REAL_MASTER);
      entry.clear();
      entry.push_back(newMasterCamId, Type2Type<MINT32>());
      item.second->HalControl->update(MTK_DUALZOOM_REAL_MASTER, entry);
    }
    // MTK_MULTI_CAM_SYNC2A_MASTER_SLAVE
    {
      IMetadata::IEntry entry =
        item.second->HalControl->entryFor(MTK_MULTI_CAM_SYNC2A_MASTER_SLAVE);
      entry.clear();
      for (auto iter = data->mMWMasterSlaveList.rbegin();
           iter != data->mMWMasterSlaveList.rend(); iter++) {
        entry.push_back(*iter, Type2Type<MINT32>());
      }
      item.second->HalControl->update(MTK_MULTI_CAM_SYNC2A_MASTER_SLAVE, entry);
    }
  }
  return true;
}
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
