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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_SENSORDATA_SENSORDATAMGR_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_SENSORDATA_SENSORDATAMGR_H_

#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "mtkcam-halif/def/UITypes.h"
#include "mtkcam-interfaces/utils/sys/SensorProvider.h"
#include "mtkcam-interfaces/utils/sys/GyroMVProvider.h"

#include "6.0/sensorData/SensorDataWrapper.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

class DepthMapPipeUsage;

enum eOisSyncStatus {
  STATUS_NONE,
  STATUS_GET_LATEST_SUCCESS,
  STATUS_GET_LATEST_FAIL,
  STATUS_GET_SYNC_SUCCESS,
  STATUS_GET_SYNC_FAIL,
  STATUS_DEFAULT = STATUS_NONE
};

static std::string toOisStatusStr(const eOisSyncStatus status) {
  switch (status) {
    case STATUS_GET_LATEST_SUCCESS: return "LATEST_SUCCESS";
    case STATUS_GET_LATEST_FAIL:    return "LATEST_FAIL";
    case STATUS_GET_SYNC_SUCCESS:   return "SYNC_SUCCESS";
    case STATUS_GET_SYNC_FAIL:      return "SYNC_FAIL";
    case STATUS_NONE:               return "NOT_AVAILABLE";
    default:                        return "NOT_AVAILABLE";
  }
}

class SensorDataMgr final {
 public:
  using CONTAINER_TYPE = std::vector<double>;

  explicit SensorDataMgr(const DepthMapPipeUsage& usage);
  virtual ~SensorDataMgr();

 public:
  bool getOisDisplacementStatus(const SENSOR_ID_T sensorID,
                                const uint64_t frameTS,
                                eOisSyncStatus& syncStatus);

  void getOisDisplacement(const SENSOR_ID_T sensorID,
                          const uint64_t frameTS,
                          mcam::IImageBuffer*& pOisDisplacement) const;

  void getOISGridLocked(const float groupKey,
                        OISGridQueryParam_T& param) const;

  void getSensorCropInfo(const SENSOR_ID_T sensorID,
                         const uint32_t sensorScenario,
                         SensorCropWinInfo& info) const;

 private:
  void __init();
  void __unInit();

  std::shared_ptr<CONTAINER_TYPE> __alloc(const MSize SIZE) const;

 private:
  const DepthMapPipeUsage& __PIPE_USAGE;
  const bool __IS_OIS_SYNC_MODE;
  const int32_t __OIS_WAITING_MS;
  const int32_t __OIS_RETRY_COUNT;
  const bool __ENABLE_DEBUG_LOG;

  std::mutex __ois_waiting_lock;
  std::condition_variable __ois_waiting_condition;

  MSize __fake_ois_mv_size;
  std::shared_ptr<Utils::SensorProvider> __sensorProvider;
  std::shared_ptr<Utils::GyroMVProvider> __gyroMvProvider;
  std::unordered_map<SENSOR_ID_T, Utils::eSensorType> __oisSensorTypeMap;
  std::unordered_map<SENSOR_ID_T,
                     std::unique_ptr<SensorDataWrapper> > __wrapperMap;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_SENSORDATA_SENSORDATAMGR_H_
