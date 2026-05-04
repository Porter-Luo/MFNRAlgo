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

#define LOG_TAG "MtkCam/RawSwitchController"
//
#include "hw/camsys/cam_coordinator/RawSwitchController.h"
//
#include <memory>
#include <vector>
#include <unordered_map>
#include <set>
#include <algorithm>

#include "mtkcam-core/hw/camsys/dma_map/dma_map.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "hw/camsys/cam_coordinator/CamCoordinatorImp.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"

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
#define MY_LOGV(fmt, arg...)  \
      CAM_ULOGMV("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...)  \
      CAM_ULOGMD("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...)  \
      CAM_ULOGMI("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...)  \
      CAM_ULOGMW("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...)  \
      CAM_ULOGME("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGV(__VA_ARGS__); } }while(0)
#define MY_LOGD_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGD(__VA_ARGS__); } }while(0)
#define MY_LOGI_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGI(__VA_ARGS__); } }while(0)
#define MY_LOGW_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGW(__VA_ARGS__); } }while(0)
#define MY_LOGE_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGE(__VA_ARGS__); } }while(0)
namespace NSCam {
namespace camsys {
namespace camcoordinator {
/******************************************************************************
 *
 ******************************************************************************/
RawSwitchController::RawSwitchController(
    const int32_t logLevel) {
  mLogLevel = logLevel;
}
/******************************************************************************
 *
 ******************************************************************************/
auto RawSwitchController::notifyFrameComing(
    const uint32_t frameNo,
    const std::shared_ptr<const FrameContext> pFc
) -> void {
  if (!pFc->getIsRawSwitch()) {
    MY_LOGD_IF(mLogLevel >= 1, "[F:%d] this frame is not raw switch", frameNo);
    return;
  }

  const auto& sensorList = pFc->getEnqP1NodeList();
  for (const auto& sensorId : sensorList) {
    const auto activeState = pFc->getActiveState(sensorId);
    if (activeState == ACTIVE_STATE_ON) {
      std::unique_lock<std::mutex> _lk(mRawSwitchLock);
      // raw switch on sensor need to record until deq
      if (mRawSwitchOnUnDeqMap.count(frameNo)) {
        mRawSwitchOnUnDeqMap.at(frameNo).emplace(sensorId);
      } else {
        mRawSwitchOnUnDeqMap.emplace(frameNo, std::set<uint32_t> {sensorId});
      }
    }
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto RawSwitchController::waitUntilRawSwitchOnDeqDone(
    const uint32_t offSensorId,
    const uint32_t frameNo
) -> void {
  std::unique_lock<std::mutex> _lk(mRawSwitchOnDeqLock);

  MY_LOGD("[S:%d F:%d] +", offSensorId, frameNo);
  mRawSwitchOnDeqCV.wait(_lk, [&, this]{
    std::unique_lock<std::mutex> _lk(mRawSwitchLock);
    if (mRawSwitchOnUnDeqMap.count(frameNo)) {
      return false;
    } else {
      MY_LOGD("[S:%d F:%d] On sensor deq, skip", offSensorId, frameNo);
      return true;
    }
  });
  MY_LOGD("[S:%d F:%d] -", offSensorId, frameNo);
}

/******************************************************************************
 *
 ******************************************************************************/
auto RawSwitchController::updateRawSwitchOnDeq(
    const uint32_t onSensorId,
    const uint32_t frameNo
) -> void {
  std::unique_lock<std::mutex> _lk(mRawSwitchLock);
  if (mRawSwitchOnUnDeqMap.count(frameNo) &&
      mRawSwitchOnUnDeqMap.at(frameNo).count(onSensorId)) {
    std::ostringstream oss;
    APPEND_LOGD(oss, "erase S(", onSensorId, ")")
    mRawSwitchOnUnDeqMap.at(frameNo).erase(onSensorId);

    if (mRawSwitchOnUnDeqMap.at(frameNo).size() == 0) {
      APPEND_LOGD(oss, " erase F(", frameNo, ")")
      mRawSwitchOnUnDeqMap.erase(frameNo);
    }

    MY_LOGD("sensor on deq, %s", oss.str().c_str());
    mRawSwitchOnDeqCV.notify_all();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto RawSwitchController::drop(
    const uint32_t sensorId,
    const uint32_t frameNo
) -> void {
  std::unique_lock<std::mutex> _lk(mRawSwitchLock);
  if (mRawSwitchOnUnDeqMap.count(frameNo) &&
      mRawSwitchOnUnDeqMap.at(frameNo).count(sensorId)) {
    std::ostringstream oss;
    APPEND_LOGD(oss, "erase S(", sensorId, ")")
    mRawSwitchOnUnDeqMap.at(frameNo).erase(sensorId);

    if (mRawSwitchOnUnDeqMap.at(frameNo).size() == 0) {
      APPEND_LOGD(oss, " erase F(", frameNo, ")")
      mRawSwitchOnUnDeqMap.erase(frameNo);
    }

    MY_LOGD("sensor on drop, %s", oss.str().c_str());
    mRawSwitchOnDeqCV.notify_all();
  }
}

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
