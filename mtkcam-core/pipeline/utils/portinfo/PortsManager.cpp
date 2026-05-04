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

#include <sched.h>
#include <sys/types.h>
#include <asm-generic/errno.h>
#include <cerrno>
#include <cstdio>
#include <fstream>
#include <memory>
#include <type_traits>
#define LOG_TAG "MtkCam/PortsManager"
//
#include "pipeline/utils/portinfo/MyUtils.h"
#include "mtkcam-core/pipeline/utils/portinfo/PortsManager.h"

#define ULOG_MOD NSCam::Utils::ULog::MOD_PIPELINE_UTILITY
CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPELINE_UTILITY);

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

namespace NSCam {
namespace v3 {
namespace Utils {

PortsManager::PortsManager() {}

auto PortsManager::setConfigInfo(const SensorId_T& sensorId,
                                 std::shared_ptr<IImageStreamInfo> pStreamInfo,
                                 eDeviceCategory devCategory) -> void {
  MY_LOGD("+");
  std::unique_lock<std::shared_mutex> lock(rwLock);
  auto port = NSCam::StreamIdUtils::getP1DMAPort(pStreamInfo->getStreamId());
  auto configSize = pStreamInfo->getImgSize();
  auto pPortInfo = std::make_shared<PortInfo>();
  MY_LOGD("set infor port: 0x%X, dev category: %d, sensorId: %d, "
    "configSize: %dx%d, streamId: %" PRId64 ", bundleId: %" PRId64 "",
    port, devCategory, sensorId, configSize.w, configSize.h,
    pStreamInfo->getStreamId(), pStreamInfo->getBundleId());
  pPortInfo->port = port;
  pPortInfo->devCategory = devCategory;
  pPortInfo->configSize = configSize;
  pPortInfo->streamId = pStreamInfo->getStreamId();
  pPortInfo->bundleId = pStreamInfo->getBundleId();
  switch (devCategory) {
#define CATEGORY_CASE(_category)                                           \
      case e##_category##Dev:                                          \
        if (m##_category##PortInfos.count(sensorId)) {                 \
          m##_category##PortInfos[sensorId]->yuvPortsInfos.emplace(       \
            port, pPortInfo);                                          \
        } else {                                                       \
          auto pSensorPortsInfo = std::make_shared<SensorPortsInfo>(); \
          pSensorPortsInfo->sensorId = sensorId;                       \
          pSensorPortsInfo->yuvPortsInfos.emplace(port, pPortInfo);       \
          m##_category##PortInfos.emplace(sensorId, pSensorPortsInfo); \
        }                                                              \
        break;
    CATEGORY_CASE(DataCollect);
    CATEGORY_CASE(PostProc);
#undef CATEGORY_CASE
    default:
      break;
  }

  MY_LOGD("-");
};

auto PortsManager::getConfigSize(const SensorId_T& sensorId,
                                 int32_t port,
                                 MSize& configSize) -> bool {
  MY_LOGD("+");
  std::shared_lock<std::shared_mutex> lock(rwLock);
  bool error = false;
  if (mPostProcPortInfos.count(sensorId) &&
      mPostProcPortInfos[sensorId]->yuvPortsInfos.count(port)) {
    configSize = mPostProcPortInfos[sensorId]->yuvPortsInfos[port]->configSize;
  } else if (mDataCollectPortInfos.count(sensorId) &&
             mDataCollectPortInfos[sensorId]->yuvPortsInfos.count(port)) {
    configSize = mDataCollectPortInfos[sensorId]->yuvPortsInfos[port]
      ->configSize;
  } else {
    error = true;
    MY_LOGE("Failed to get config size for port %d of sensor %d",
            port, sensorId);
  }
  MY_LOGD("-");
  return error;
};

auto PortsManager::getConfigStreamId(const SensorId_T& sensorId,
                                 int32_t port,
                                 StreamId_T& configStreamId) -> bool {
  MY_LOGD("+");
  std::shared_lock<std::shared_mutex> lock(rwLock);
  bool error = false;
  if (mPostProcPortInfos.count(sensorId) &&
      mPostProcPortInfos[sensorId]->yuvPortsInfos.count(port)) {
    configStreamId = mPostProcPortInfos[sensorId]->
      yuvPortsInfos[port]->streamId;
  } else if (mDataCollectPortInfos.count(sensorId) &&
             mDataCollectPortInfos[sensorId]->yuvPortsInfos.count(port)) {
    configStreamId = mDataCollectPortInfos[sensorId]->yuvPortsInfos[port]
      ->streamId;
  } else {
    error = true;
    MY_LOGE("Failed to get config Stream Id for port %d of sensor %d",
            port, sensorId);
  }
  MY_LOGD("-");
  return error;
};

auto PortsManager::clearConfigInfo(eDeviceCategory devCategory) -> void {
  MY_LOGD("+");
  std::unique_lock<std::shared_mutex> lock(rwLock);
  switch (devCategory) {
#define CATEGORY_CASE(_category)                                       \
      case e##_category##Dev:                                          \
        m##_category##PortInfos.clear();                               \
        break;
    CATEGORY_CASE(DataCollect);
    CATEGORY_CASE(PostProc);
#undef CATEGORY_CASE
  }
  MY_LOGD("-");
};

};  // namespace Utils
};  // namespace v3
};  // namespace NSCam
