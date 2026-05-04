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


#define LOG_TAG "mtkcam-PowerOnOffController"
//
#include "utils/hw/poweronoffcontroller/PowerOnOffController.h"
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/utils/hw/IPowerOnOffController.h>
#include <mtkcam-interfaces/perfCtrl/ICam3PerfCtrl.h>
//
#include <sys/prctl.h>
//
#include "Hal3AListener.h"
#include "MyUtils.h"
#include <mtkcam-interfaces/utils/std/ULog.h>
//
#include <future>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
//

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPELINE_MODEL);


/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("[PowerOnOffController::%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("[PowerOnOffController::%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("[PowerOnOffController::%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("[PowerOnOffController::%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[PowerOnOffController::%s] " fmt, __FUNCTION__, ##arg)
#define AEE_ASSERT(fmt, arg...)                                           \
  do {                                                                    \
    NSCam::Utils::Aee::triggerAeeException(LOG_TAG, NULL, fmt, ##arg);    \
  } while (0)
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {

static std::mutex gSensorPowerOnLock;
/******************************************************************************
 *
 ******************************************************************************/
auto IPowerOnOffController::create(const CreationInfo& info)
      -> std::shared_ptr<IPowerOnOffController> {
  return std::make_shared<PowerOnOffController>(info);
}
/******************************************************************************
 *
 ******************************************************************************/
auto IPowerOnOffController::waitSensorsPowerOff() -> void {
  std::unique_lock _l(gSensorPowerOnLock);
}
/******************************************************************************
 *
 ******************************************************************************/
PowerOnOffController::PowerOnOffController() : mName(LOG_TAG) {}

/******************************************************************************
 *
 ******************************************************************************/
PowerOnOffController::PowerOnOffController(const CreationInfo& info)
    : mName(LOG_TAG), mStaticInfo(info) {
  for (auto const& sensorId : mStaticInfo.sensorIds) {
    mvPowerState.emplace(std::make_pair(static_cast<uint32_t>(sensorId),
                                        SensorPowerState::kPowerOff));
  }
}

/******************************************************************************
 *
 ******************************************************************************/
PowerOnOffController::~PowerOnOffController() {
  for (auto const& item : mvDataList) {
    if (item.second != nullptr) {
      // notify power off to listener.
      for (auto const& listener : item.second->mvListeners) {
        MY_LOGW("release but something(%d) still in list", item.first);
        if (listener != nullptr) {
          listener->notifyPowerOff();
        }
      }
      MUINT const sensorIndex = item.first;
      item.second->pHalSensor->powerOff(mName.c_str(), 1, &sensorIndex);
    }
  }
  mvPowerState.clear();
}
/******************************************************************************
 *
 ******************************************************************************/
auto PowerOnOffController::createData(int32_t sensorId)
    -> std::shared_ptr<PowerOnOffController::Data> {
  auto pHalSensorList = IHalSensorList::get();
  if (pHalSensorList == nullptr) {
    MY_LOGE("Bad HalSensorList");
    return nullptr;
  }
  auto pSensor = std::shared_ptr<NSCam::IHalSensor>(
      pHalSensorList->createSensor(mName.c_str(), sensorId), [this](auto* p) {
        if (p) {
          p->destroyInstance(mName.c_str());
          p = nullptr;
        }
      });
  if (pSensor == nullptr) {
    MY_LOGE("Bad HalSensor - sensorId=%d", sensorId);
    return nullptr;
  }
  auto pHal3a = std::make_shared<Hal3AListener>(sensorId, mName.c_str());
  if (pHal3a == nullptr) {
    MY_LOGE("Bad hal3a listener - sensorId=%d", sensorId);
    return nullptr;
  }
  auto pData = std::make_shared<PowerOnOffController::Data>();
  pData->pHalSensor = pSensor;
  pData->mvListeners.push_back(pHal3a);
  return pData;
}
/******************************************************************************
 *
 ******************************************************************************/
auto PowerOnOffController::powerOn(std::vector<int32_t> ids) -> bool {
  if (ids.empty()) {
    return true;
  }
  std::vector<int32_t> needPowerOnIds = ids;
  if (gSensorPowerOnLock.try_lock()) {
    MY_LOGD("get PowerOnLock, Sensor power on");
  } else {
    MY_LOGD(" failed to get PowerOnLock, exist power on sensor or "
            "waitSensorsPowerOff() operating");
  }
  std::lock_guard<std::mutex> _lk(mPowerOnOffLock);
  // precheck power-on list is valid
  // - skip already powered-on & power-on ongoing sensor
  {
    std::lock_guard<std::mutex> _lk(mSensorStateLock);
    needPowerOnIds.erase(
      std::remove_if(needPowerOnIds.begin(), needPowerOnIds.end(),
        [&](int sensorId) {
          auto state = mvPowerState.at(sensorId);
          if (state == SensorPowerState::kPowerOn ||
              state == SensorPowerState::kPowerOngoing) {
            MY_LOGD("sensorId(%d) state: %d, needs skipped", sensorId, state);
            return true;
          } else {
            mvPowerState.at(sensorId) = SensorPowerState::kPowerOngoing;
            MY_LOGD("sensorId(%d) state: PowerOngoing", sensorId);
            return false;
          }
      }),
      needPowerOnIds.end());
  }

  // real power-on flow
  bool ret = powerOnOps(needPowerOnIds);

  // update already power-on
  {
    std::lock_guard<std::mutex> _lk(mSensorStateLock);
    for (auto const& sensorId : needPowerOnIds) {
      mvPowerState.at(sensorId) = SensorPowerState::kPowerOn;
    }
  }

  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
auto PowerOnOffController::powerOnOps(
        std::vector<int32_t> const& powerOnIds) -> bool {
  if (powerOnIds.empty()) {
    return true;
  }
  MY_LOGI("powerOn +");
  CAM_TRACE_NAME("LogicalDev powerOn");
  NSCam::Utils::CamProfile profile(__FUNCTION__, mName.c_str());
  //
  for (auto& id : powerOnIds) {
    auto pData = createData(id);
    if (pData == nullptr) {
      MY_LOGE("create data fail");
      return false;
    }
    auto iter = mvDataList.find(id);
    if (iter != mvDataList.end()) {
      MY_LOGD("replace data");
      iter->second = pData;
    } else {
      MY_LOGD("add new data");
      mvDataList.emplace(id, std::move(pData));
    }
  }

  // create thread to power on sensors
  auto initSensor = [this, &powerOnIds, &profile](size_t sensorId) {
    std::string const name(std::string("powerOnSensor: ") +
                           std::to_string(sensorId));
    CAM_TRACE_NAME(name.c_str());
    ::prctl(PR_SET_NAME, (MUINT64)name.c_str(), 0, 0, 0);
    mtkcam_perfctrl_set_affinity();
    CAM_ULOGMD("[initSensor] %s", name.c_str());
    //
    {
      auto iter = mvDataList.find((int32_t)sensorId);
      if (iter == mvDataList.end()) {
        return false;
      }
      MUINT const sensorIndex = sensorId;
      if (!iter->second->pHalSensor->powerOn(mName.c_str(), 1, &sensorIndex)) {
        std::string val = std::string("sensorIndex:") +
                          std::to_string(sensorId) +
                          std::string(" powerOn failed");
        // false trigger assert.
        CAM_ULOGME("[initSensor] %s", val.c_str());
        AEE_ASSERT("\nCRDISPATCH_KEY:HalSensor PowerOn Failed");
        return false;
      }
      // init 3A and poweron 3A
      for (auto const& id : powerOnIds) {
        auto iter = mvDataList.find(id);
        if (iter != mvDataList.end()) {
          for (auto const& pListener : iter->second->mvListeners) {
            if (pListener != nullptr) {
              pListener->init();
              std::string val = pListener->getName() + std::string(" -");
              profile.print(val.c_str());
            }
          }
        }
      }
      // init setting
      iter->second->pHalSensor->initSetting(mName.c_str(), sensorIndex);
    }
    //
    return true;
  };
  std::vector<std::future<bool>> futures_initSensor;
  for (auto id : powerOnIds) {
    futures_initSensor.push_back(
        std::async(std::launch::async, initSensor, id));
  }
  // (3) Wait for Sensor
  bool success_sensorPowerOn = false;
  for (auto& future_initSensor : futures_initSensor) {
    success_sensorPowerOn = future_initSensor.get();
    if (!success_sensorPowerOn) {
      MY_LOGE("powerOn fail");
      return false;
    }
  }
  profile.print("Sensor powerOn -");

  // (4) Notify power on to each listener
  MY_LOGI("3A notifyPowerOn");
  bool success_init3A = true;
  for (auto const& id : powerOnIds) {
    auto iter = mvDataList.find(id);
    if (iter != mvDataList.end()) {
      for (auto const& pListener : iter->second->mvListeners) {
        if (pListener != nullptr) {
          if (!pListener->notifyPowerOn()) {
            success_init3A = false;
            break;
          }
        }
      }
    }
  }
  profile.print("3A notifyPowerOn -");
  MY_LOGI("powerOn -");
  return (success_init3A && success_sensorPowerOn);
}

/******************************************************************************
 *
 ******************************************************************************/
auto PowerOnOffController::powerOff(std::vector<int32_t> ids) -> void {
  if (ids.empty()) return;
  std::lock_guard<std::mutex> _lk(mPowerOnOffLock);
  MY_LOGI("powerOff +");
  CAM_TRACE_NAME("LogicalDev powerOff");
  auto uninit = [this](size_t sensorId, bool isAsync) {
    std::string const name(std::string("powerOff: ") +
                           std::to_string(sensorId));
    CAM_TRACE_NAME(name.c_str());
    if (isAsync) {
      ::prctl(PR_SET_NAME, (MUINT64)name.c_str(), 0, 0, 0);
    }
    auto iter = mvDataList.find((int32_t)sensorId);
    if (iter != mvDataList.end()) {
      // notify power off to listener.
      for (auto const& listener : iter->second->mvListeners) {
        if (listener != nullptr) {
          listener->notifyPowerOff();
        }
      }
      MUINT const sensorIndex = sensorId;
      iter->second->pHalSensor->powerOff(mName.c_str(), 1, &sensorIndex);
    }
  };
  //
  std::vector<std::future<void>> futures_uninit;
  for (auto& id : ids) {
    bool isAsync = (ids.size() > 1);
    futures_uninit.push_back(
        std::async((isAsync ? std::launch::async : std::launch::deferred),
                   uninit, id, isAsync));
  }
  for (auto& future_uninit : futures_uninit) {
    future_uninit.get();
  }
  // remove id in mvDataList.
  for (auto const& id : ids) {
    auto iter = mvDataList.find(id);
    if (iter != mvDataList.end()) {
      mvDataList.erase(iter);
    }
  }
  if (mvDataList.empty()) {
    MY_LOGD("gSensorPowerOnLock unlock");
    gSensorPowerOnLock.unlock();
  }
  MY_LOGI("powerOff -");

  // update power state
  {
    std::lock_guard<std::mutex> _l(mSensorStateLock);
    for (auto const& sensorId : ids) {
      auto it = mvPowerState.find(sensorId);
      if (it != mvPowerState.end()) {
        it->second = SensorPowerState::kPowerOff;
      }
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto PowerOnOffController::getStatus() -> SensorMap<bool> {
  SensorMap<bool> poweredOnResult;
  std::lock_guard<std::mutex> _l(mSensorStateLock);
  for (auto const& [sensorId, state] : mvPowerState) {
    poweredOnResult.emplace(
        std::make_pair(sensorId,
                       (state == SensorPowerState::kPowerOn ||
                        state == SensorPowerState::kPowerOngoing)));
  }
  return std::move(poweredOnResult);
}
};  // namespace NSCam
