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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#define LOG_TAG "MtkCam/FrameContextBuilder"
//
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
//
#include <memory>
//
#include "hw/camsys/cam_coordinator/FrameContextBuilder.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P1_SYNCHELPER);

/******************************************************************************
 *
 ******************************************************************************/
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
FrameContextBuilder::FrameContextBuilder(const int32_t logLevel) {
  mLogLevel = logLevel;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextBuilder::
setCreator(
    const SensorId_T creator)
-> void { mCreator = creator; }

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextBuilder::
setMaster(
    const SensorId_T masterId)
-> void { mMasterId = masterId; }

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextBuilder::
setMwSyncList(
    const std::set<uint32_t> syncList)
-> void {
  for (const auto& sensorId : syncList) {
    if (mSensorStateMap.count(sensorId) == 0) {
      mSensorStateMap.emplace(sensorId, FrameContext::SensorState());
    }
  }
  mSyncList = syncList;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextBuilder::
setEnqP1Sensor(
    const SensorId_T sensorId)
-> void {
  mEnqP1NodeList.emplace(sensorId);
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextBuilder::
setSensorMode(
    const SensorId_T sensorId,
    const uint32_t sensorMode)
-> void {
  if (mSensorStateMap.count(sensorId) == 0) {
    mSensorStateMap.emplace(sensorId, FrameContext::SensorState());
  }
  mSensorStateMap.at(sensorId).sensorMode = sensorMode;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextBuilder::
setMwSensorMode(
    const SensorId_T sensorId,
    const uint32_t sensorMode)
-> void {
  if (mSensorStateMap.count(sensorId) == 0) {
    mSensorStateMap.emplace(sensorId, FrameContext::SensorState());
  }
  mSensorStateMap.at(sensorId).mwSensorMode = sensorMode;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextBuilder::
setNeedConfig(
    const SensorId_T sensorId)
-> void {
  if (mSensorStateMap.count(sensorId) == 0) {
    mSensorStateMap.emplace(sensorId, FrameContext::SensorState());
  }
  mSensorStateMap.at(sensorId).bNeedCfg = true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextBuilder::
setActiveState(
    const SensorId_T sensorId,
    const ActiveState s)
-> void {
  if (mSensorStateMap.count(sensorId) == 0) {
    mSensorStateMap.emplace(sensorId, FrameContext::SensorState());
  }
  mSensorStateMap.at(sensorId).activeState = s;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextBuilder::
setStreamingState(
    const SensorId_T sensorId,
    const StreamingOnState s)
-> void {
  if (mSensorStateMap.count(sensorId) == 0) {
    mSensorStateMap.emplace(sensorId, FrameContext::SensorState());
  }
  mSensorStateMap.at(sensorId).streamingState = s;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextBuilder::
setLowFpsSensorState(
    const SensorId_T sensorId,
    const bool isLowFps)
-> void {
  if (mSensorStateMap.count(sensorId) == 0) {
    mSensorStateMap.emplace(sensorId, FrameContext::SensorState());
  }
  mSensorStateMap.at(sensorId).bIsLowFps = isLowFps;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextBuilder::
setIsFlushed(
    const SensorId_T sensorId,
    const bool isFlushed)
-> void {
  if (mSensorStateMap.count(sensorId) == 0) {
    mSensorStateMap.emplace(sensorId, FrameContext::SensorState());
  }
  mSensorStateMap.at(sensorId).bIsFlushed = isFlushed;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextBuilder::
setSensorResource(
    const SensorId_T sensorId,
    const uint8_t raws,
    const Bin bin)
-> void {
  if (mSensorStateMap.count(sensorId) == 0) {
    mSensorStateMap.emplace(sensorId, FrameContext::SensorState());
  }
  mSensorStateMap.at(sensorId).raws = raws;
  mSensorStateMap.at(sensorId).bin = bin;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextBuilder::
setBindingRawList(
    const std::set<uint32_t> bindingRawList)
-> void {
  mBindingRawList = bindingRawList;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameContextBuilder::
build()
-> std::shared_ptr<FrameContext> {
  for (const auto& sensorId : mSyncList) {
    mEnqP1NodeList.emplace(sensorId);
  }

  for (const auto& sensorId : mEnqP1NodeList) {
    if (mSensorStateMap.count(sensorId) &&
        (mSensorStateMap.at(sensorId).activeState
          == ACTIVE_STATE_SUSPEND ||
         mSensorStateMap.at(sensorId).activeState
          == ACTIVE_STATE_OFF)) {
      mSensorStateMap[sensorId].bNeedEnq = false;
    } else {
      mSensorStateMap[sensorId].bNeedEnq = true;
    }
  }

  // 1. It will call configP1DrvAfterFlush after 4Cell capture done.
  //    Agent will check P1ConfigParams exist or not to decide bIsFlushed value.
  // 2. If this frame enq after flushing, bIsFlushed will be true.
  //    However, it doesn't need to config if the frame is raw switch and sensor
  //    need to be stream-off.
  // 3. MW will still set RECONFIG_LIST even this sensor want to gotoStandby,
  //    but gotoStandby sensor no need to configure.
  for (auto&& [sensorId, ss] : mSensorStateMap) {
    if ((ss.bIsFlushed &&
         ss.activeState != ACTIVE_STATE_OFF) ||
        (mEnqP1NodeList.count(sensorId) > 0) &&
         ss.sensorMode != SCENARIO_NONE &&
         ss.activeState != ACTIVE_STATE_SUSPEND &&
         ss.activeState != ACTIVE_STATE_OFF) {
      ss.bNeedCfg = true;
    }
  }

  // informInflight() can't be block beacuse deadlock happened if P1Node has no
  // more buffer can enque.
  // Solution is changing unenqued synced frame FD when informInflight false.
  // Consider some frames need reconfig and use the same config FD, we must not
  // make this frame synced by using the same FD.
  // FIXME(MTK): move this part to MW's policy in the future.
  {
    for (const auto& [sensorId, ss] : mSensorStateMap) {
      if (ss.bNeedCfg == true && mSyncList.size() != 0) {
        mSyncList = std::set<uint32_t>();
        MY_LOGW("frame sync exist but sensorId(%d) need reconfig, force unsync",
                sensorId);
        break;
      }
    }
  }

  auto pFc = std::make_shared<FrameContext>(
      mLogLevel, mCreator, mMasterId, mSyncList, mEnqP1NodeList,
      mSensorStateMap, mBindingRawList);

  return pFc;
}
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
