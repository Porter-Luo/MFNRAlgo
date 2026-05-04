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

#define LOG_TAG "DepthMapPipe/SensorDataMgr"

#include "6.0/sensorData/SensorDataMgr.h"

#include <memory>
#include <vector>

#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"

#include "6.0/DepthMapPipeUsage.h"
#include "6.0/utils/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

SensorDataMgr::SensorDataMgr(const DepthMapPipeUsage& usage)
    : __PIPE_USAGE(usage),
      __IS_OIS_SYNC_MODE(usage.isUseSyncOIS()),
      __OIS_WAITING_MS(usage.getOISWaitingTimeMS()),
      __OIS_RETRY_COUNT(usage.getOISRetryCount()),
      __ENABLE_DEBUG_LOG(LogSetting::logLevel()) {
  CAM_ULOGM_TAGLIFE("SensorDataMgr::ctor");
  __init();
  VSDOF_LOGI("ctor, this:%p sync mode:%d waiting:%d retry count:%d", this,
             __IS_OIS_SYNC_MODE, __OIS_WAITING_MS, __OIS_RETRY_COUNT);
}

void SensorDataMgr::__init() {
  CAM_ULOGM_TAGLIFE("SensorDataMgr::__init");
  __sensorProvider = Utils::SensorProvider::createInstance(LOG_TAG);
  if (!__sensorProvider) {
    VSDOF_LOGE("SensorProvider Create Failed, ptr:%p",
               static_cast<void*>(__sensorProvider.get()));
    return;
  }
  __gyroMvProvider = Utils::GyroMVProvider::createInstance(LOG_TAG);
  if (!__gyroMvProvider) {
    VSDOF_LOGE("GyroMVProvider Create Failed, ptr:%p",
               static_cast<void*>(__gyroMvProvider.get()));
    return;
  }
  auto CastTo = [&](int32_t value) -> Utils::eSensorType {
    return static_cast<Utils::eSensorType>(value);
  };
  const auto oisInfoMap = __PIPE_USAGE.getOisInfoMap();
  for (const auto& item : oisInfoMap) {
    const auto& obj = item.second;
    if (obj.sensorID != -1 && obj.oisEnabled && obj.oisType != -1) {
      __fake_ois_mv_size = obj.oisVectorSize;
      __oisSensorTypeMap.emplace(obj.sensorID, CastTo(obj.oisType));
      __wrapperMap.emplace(
        obj.sensorID,
        std::make_unique<SensorDataWrapper>(obj.sensorID, obj.oisVectorSize));
    }
    VSDOF_LOGD("sensorID: %d oisEnabled: %d, oisType: %d, oisMv size: %dx%d",
                obj.sensorID, obj.oisEnabled, obj.oisType,
                __fake_ois_mv_size.w, __fake_ois_mv_size.h);
  }
}

void SensorDataMgr::__unInit() {
  CAM_ULOGM_TAGLIFE("SensorDataMgr::__unInit");
  __wrapperMap.clear();
  __oisSensorTypeMap.clear();
  __gyroMvProvider = nullptr;
  __sensorProvider = nullptr;
}

std::shared_ptr<SensorDataMgr::CONTAINER_TYPE> SensorDataMgr::__alloc(
    const MSize SIZE) const {
  auto buffer = std::make_shared<CONTAINER_TYPE>(SIZE.w * SIZE.h);
  return buffer;
}

bool SensorDataMgr::getOisDisplacementStatus(const SENSOR_ID_T sensorID,
                                             const uint64_t frameTS,
                                             eOisSyncStatus& syncStatus) {
  Utils::OisMVResult result;
  bool success = true;
  auto search = __oisSensorTypeMap.find(sensorID);
  if (search != __oisSensorTypeMap.end()) {
    auto bufferX = __alloc(__fake_ois_mv_size);  // FAKE_SIZE
    auto bufferY = __alloc(__fake_ois_mv_size);
    if (bufferX && bufferY) {
      result.ois_positionX = bufferX->data();
      result.ois_positionY = bufferY->data();

      if (__sensorProvider->isEnabled(__oisSensorTypeMap.at(sensorID))) {
        if (__IS_OIS_SYNC_MODE) {
          std::unique_lock<std::mutex> _l(__ois_waiting_lock);
          int32_t retry = 0;
          do {
            if (__gyroMvProvider->getOisMV(sensorID, frameTS, result)) {
              success = true;
              break;
            } else if (retry < __OIS_RETRY_COUNT &&
                       __OIS_WAITING_MS > 0 &&
                       __ois_waiting_condition.wait_for(
                         _l, std::chrono::milliseconds(__OIS_WAITING_MS)) ==
                             std::cv_status::timeout) {
              retry++;
              VSDOF_LOGW("timeout(%d ms)={.sensor[%d] .retry[%d/%d]}",
                          __OIS_WAITING_MS, sensorID,
                          retry, __OIS_RETRY_COUNT);
            } else {
              success = false;
              break;
            }
          } while (true);
        } else {
          success &= __gyroMvProvider->getLatestOisMV(sensorID, result);
        }

        if (success &&
            result.ois_position_num_columns != 0 &&
            result.ois_position_num_rows != 0) {
          syncStatus = __IS_OIS_SYNC_MODE ?
                       STATUS_GET_SYNC_SUCCESS :
                       STATUS_GET_LATEST_SUCCESS;
        } else {
          syncStatus = __IS_OIS_SYNC_MODE ?
                       STATUS_GET_SYNC_FAIL :
                       STATUS_GET_LATEST_FAIL;
        }
      } else {
        VSDOF_LOGW("sensorID(%d) ois is not enabled ", sensorID);
      }
    }
  } else {
     VSDOF_LOGE("sensorID(%d) cannot find in __oisSensorTypeMap", sensorID);
  }
  VSDOF_DEBUG(".sensorID=%d .status=%s "
              ".success=%d .OisMVSize=%dx%d .timestamp=%ld",
              sensorID, toOisStatusStr(syncStatus).c_str(),
              success, result.ois_position_num_columns,
              result.ois_position_num_rows, frameTS);
  return success && result.ois_position_num_columns &&
                    result.ois_position_num_rows;
}

void SensorDataMgr::getOisDisplacement(const SENSOR_ID_T sensorID,
                                       const uint64_t frameTS,
                                       mcam::IImageBuffer*& pOis) const {
  Utils::OisMVResult result;
  eOisSyncStatus oisStatus = STATUS_NONE;
  bool success = true;
  auto search = __oisSensorTypeMap.find(sensorID);
  if (search != __oisSensorTypeMap.end()) {
    auto bufferX = __alloc(__fake_ois_mv_size);
    auto bufferY = __alloc(__fake_ois_mv_size);
    if (bufferX && bufferY) {
      auto CastToVoid = [&](MINTPTR ptr) -> void* {
        return reinterpret_cast<void*>(ptr);
      };

      auto CastToDouble = [&](MINTPTR ptr) -> double* {
        return reinterpret_cast<double*>(ptr);
      };

      auto LogBuffer = [&](double* ptr, const std::string source) {
        if (!__ENABLE_DEBUG_LOG) {
          return;
        }
        for (size_t i = 0; i < __fake_ois_mv_size.h; i++) {
          std::ostringstream oss;
          oss << source << "[" << i << "]= ";
          for (size_t j = 0; j < __fake_ois_mv_size.w; j++) {
            oss << static_cast<int>(ptr[i * __fake_ois_mv_size.w + j]);
            if (j + 1 < __fake_ois_mv_size.w) {
              oss << " ";
            }
          }
#ifdef __FUNCTION__
#undef __FUNCTION__
#endif
#define __FUNCTION__ "getOisDisplacement"
          VSDOF_DEBUG("%s", oss.str().c_str());
        }
#undef __FUNCTION__
      };

      result.ois_positionX = bufferX->data();
      result.ois_positionY = bufferY->data();

      if (__sensorProvider->isEnabled(__oisSensorTypeMap.at(sensorID))) {
        if (__IS_OIS_SYNC_MODE) {
          success = __gyroMvProvider->getOisMV(sensorID,
                                               frameTS,
                                               result);
        } else {
          success = __gyroMvProvider->getLatestOisMV(sensorID, result);
        }

        // set ROI
        if (success &&
            result.ois_position_num_columns != 0 &&
            result.ois_position_num_rows != 0) {
          // copy temp buffer to dst buffer
          const size_t CONTAINER_SIZE = __fake_ois_mv_size.w *
                                        __fake_ois_mv_size.h *
                                        sizeof(double);
          auto _va = pOis->getBufVA(0);
          // x plane
          {
            auto ret = std::memcpy(CastToVoid(_va),
                                   result.ois_positionX,
                                   CONTAINER_SIZE);
          }
          LogBuffer(CastToDouble(_va), "Internal_X");
          LogBuffer(result.ois_positionX, "External_X");
          // y plane
          _va += CONTAINER_SIZE;
          {
            auto ret = std::memcpy(CastToVoid(_va),
                                   result.ois_positionY,
                                   CONTAINER_SIZE);
          }
          LogBuffer(CastToDouble(_va), "Internal_Y");
          LogBuffer(result.ois_positionY, "External_Y");

          // total: 33*19*8=5016 bytes (1 dimension array)
          // valid: e.g., 1*19=19
          // valid: e.g., 33*19=627
          pOis->setExtParam(MSize(result.ois_position_num_columns *
                                  result.ois_position_num_rows,
                                  1));
          oisStatus = __IS_OIS_SYNC_MODE ?
                      STATUS_GET_SYNC_SUCCESS :
                      STATUS_GET_LATEST_SUCCESS;
        } else {
          oisStatus = __IS_OIS_SYNC_MODE ?
                      STATUS_GET_SYNC_FAIL :
                      STATUS_GET_LATEST_FAIL;
        }
      } else {
        // Error-Handling to prevent access out-of-boundary when
        //   a. getOisDisplacementStatus return success
        //   b. isEnabled return failed and result size is invalid
        pOis->setExtParam(MSize(__fake_ois_mv_size.w * __fake_ois_mv_size.h,
                                1));
        VSDOF_LOGW("sensorID(%d) ois is not enabled ", sensorID);
      }
    }
  } else {
    VSDOF_LOGE("sensorID(%d) cannot find in __oisSensorTypeMap", sensorID);
  }
  VSDOF_LOGD(".sensorID=%d .ptr=%p .status=%s "
             ".success=%d .OisMVSize=%dx%d .timestamp=%ld",
             sensorID, static_cast<void*>(pOis),
             toOisStatusStr(oisStatus).c_str(),
             success, result.ois_position_num_columns,
             result.ois_position_num_rows, frameTS);
}

void SensorDataMgr::getOISGridLocked(const float groupKey,
                                     OISGridQueryParam_T& query) const {
  auto search = __wrapperMap.find(query.sensorID);
  if (search != __wrapperMap.end()) {
    // get sensor scenario
    // automation mapping from main1/main2 to sensor id
    auto scenario = StereoSettingProvider::getCurrentSensorScenario(
                      query.isMain ? StereoHAL::eSTEREO_SENSOR_MAIN1
                                   : StereoHAL::eSTEREO_SENSOR_MAIN2,
                      groupKey);
    // get sensor crop info
    this->getSensorCropInfo(query.sensorID, scenario, query.sensorCrop);

    search->second->getOISGrid(query);
  } else {
    VSDOF_LOGE("INVALID!!! .groupKey=%f .params={%s}",
                groupKey, query.toStr().c_str());
  }
}

void SensorDataMgr::getSensorCropInfo(const SENSOR_ID_T sensorID,
                                      const uint32_t sensorScenario,
                                      SensorCropWinInfo& info) const {
  NSCam::IHalSensorList* pSensorList = NSCam::IHalSensorList::get();
  if (NULL == pSensorList) {
    VSDOF_LOGE("Cannot get sensor list");
    return;
  }
  NSCam::IHalSensor* pIHalSensor = pSensorList->createSensor(LOG_TAG, sensorID);
  if (NULL == pIHalSensor) {
    VSDOF_LOGE("Cannot get hal sensor of sensor %d", sensorID);
    return;
  }

  const int32_t sensorDevIndex = pSensorList->querySensorDevIdx(sensorID);
  // Get sensor crop win info
  int32_t err = pIHalSensor->sendCommand(
                  sensorDevIndex, SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO,
                  (MUINTPTR)&sensorScenario, (MUINTPTR)&info, 0);
  pIHalSensor->destroyInstance(LOG_TAG);

  if (err) {
    VSDOF_LOGE("Cannot get sensor crop info of sensor %d, sensor scenario %d",
                sensorID, sensorScenario);
    return;
  }
}

SensorDataMgr::~SensorDataMgr() {
  CAM_ULOGM_TAGLIFE("SensorDataMgr::dtor");
  __unInit();
  VSDOF_LOGI("dtor, this:%p", this);
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
