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

#define LOG_TAG "mtkcam-CustomZoneSensorControlDecision"
//
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/std/common.h>
#include <mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h>
#include <mtkcam-interfaces/custom/policy/sensorcontrol/CustomerSensorControlDecision.h>
#include <mtkcam-core/thirdparty/customzone/sensorcontroldecision/CustomZoneSensorControlDecision.h>
#include <mtkcam-core/thirdparty/mtk/sensorcontroldecision/MtkSensorControlDecision.h>
//
#include <unordered_map>
#include <vector>
#include <memory>
#include <cmath>
#include <sstream>
#include <string>

CAM_ULOG_DECLARE_MODULE_ID(MOD_SENSOR_CONTROL);
//
#define PROPERTY_VALUE_MAX 92  // follow the number in cutils/properties.h
//
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(c, ...) do { if (c) { MY_LOGV(__VA_ARGS__); } } while (0)
#define MY_LOGD_IF(c, ...) do { if (c) { MY_LOGD(__VA_ARGS__); } } while (0)
#define MY_LOGI_IF(c, ...) do { if (c) { MY_LOGI(__VA_ARGS__); } } while (0)
#define MY_LOGW_IF(c, ...) do { if (c) { MY_LOGW(__VA_ARGS__); } } while (0)
#define MY_LOGE_IF(c, ...) do { if (c) { MY_LOGE(__VA_ARGS__); } } while (0)
//
namespace NSCam {
namespace sensorcontrol {
namespace decision {

/******************************************************************************
 *
 ******************************************************************************/
auto CustomZoneSensorControlDecision::create(const CreationInfo& creationInfo)
    -> std::shared_ptr<ISensorControlDecision> {
  return std::make_shared<CustomZoneSensorControlDecision>(creationInfo);
}

/******************************************************************************
 *
 ******************************************************************************/
CustomZoneSensorControlDecision::CustomZoneSensorControlDecision(
    const CreationInfo& creationInfo)
    : SensorControlDecisionBase(creationInfo) {
  auto customerDecision = CustomerSensorControlDecision::create(creationInfo);
  defaultDecision = (customerDecision != nullptr)
                  ? customerDecision
                  : MtkSensorControlDecision::create(creationInfo);
}

/******************************************************************************
 *
 ******************************************************************************/
CustomZoneSensorControlDecision::~CustomZoneSensorControlDecision() {}

/******************************************************************************
 *
 ******************************************************************************/
auto CustomZoneSensorControlDecision::init() -> bool {
  bool ret = prepareStaticInfo();
  ret &= defaultDecision->init();
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
auto CustomZoneSensorControlDecision::getLaggingConfigureResult(
      int32_t& masterId,
      SensorMap<bool>& result) -> bool {
  auto sessionParam = mpStaticInfo->configureSetting;
  std::vector<int32_t> vSensorId = getSensorIdList();
  bool isValidConfigure = true;

  // choose master
  auto masterEntry = sessionParam->entryFor(MTK_HALCORE_PHYSICAL_MASTER_ID);
  if (!masterEntry.isEmpty()) {
    masterId = masterEntry.itemAt(0, Type2Type<MINT32>());
  } else {
    isValidConfigure = false;
    MY_LOGE("custom zone: no master setting");
  }

  // set lagging map
  auto statusEntry = sessionParam->entryFor(MTK_HALCORE_PHYSICAL_SENSOR_STATUS);

  std::vector<uint32_t> vPowerOffSensorList;
  getPrePowerOffSensorList(vPowerOffSensorList);
  for (const auto &sensorId : vPowerOffSensorList) {
    MY_LOGD("force power off sensor %d", sensorId);
  }

  // all sensors and its status must be filled.
  if (!statusEntry.isEmpty() && (statusEntry.count() == vSensorId.size() * 2)) {
    for (int i = 0; i < statusEntry.count(); i += 2) {
      auto sensorId = statusEntry.itemAt(i, Type2Type<MINT32>());
      auto status = statusEntry.itemAt(i + 1, Type2Type<MINT32>());
      bool isMaster = (sensorId == masterId) ? true : false;
      if ((status == MTK_HALCORE_PHYSICAL_SENSOR_STATUS_STANDBY ||
           status == MTK_HALCORE_PHYSICAL_SENSOR_STATUS_STANDBY_ABORT) &&
          !isMaster) {
        result.emplace(sensorId, true);
      } else {
        result.emplace(sensorId, false);
      }
    }
  } else {
    isValidConfigure = false;
    MY_LOGE("custom zone: no sensor status config setting");
  }

  if (!isValidConfigure) {
    MY_LOGW("custom zone: use default decision setting");
    return defaultDecision->getLaggingConfigureResult(masterId, result);
  } else {
    return true;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto CustomZoneSensorControlDecision::getPrePowerOnSensorList(
      std::vector<uint32_t>& vPowerOnSensorList) -> bool {
  // use non-lagging sensor as pre-powered-on sensors as default
  MY_LOGD("not implement, currently not supported for CustomZone");
  // defaultDecision->getPrePowerOnSensorList(in);
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto CustomZoneSensorControlDecision::getPrePowerOffSensorList(
      std::vector<uint32_t>& vPowerOffSensorList) -> bool {
  auto sessionParam = mpStaticInfo->configureSetting;
  auto entry = sessionParam->entryFor(
      MTK_HALCORE_FORCE_POWEROFF_PHYSICALIDS_IN_CONFIGURE_STAGE);
  if (entry.count()) {
    for (int i = 0; i < entry.count(); i++) {
      int32_t val = entry.itemAt(i, Type2Type<MINT32>());
      vPowerOffSensorList.push_back(val);
    }
  } else {
    defaultDecision->getPrePowerOffSensorList(vPowerOffSensorList);
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto CustomZoneSensorControlDecision::initDecisionParams(
      SensorControlDecisionIn const& in) -> bool {
  // initial request time decision param from control metadata
  getDefaultSensorControlParameters(in, mDecisionParam);
  defaultDecision->initDecisionParams(in);
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto CustomZoneSensorControlDecision::parseCustomZoneCropRegion(
      SensorControlDecisionIn const& in,
      SensorControlDecisionOut& out) -> bool {
  MY_LOGD_IF(mLogLevel, "not implement");
  return false;
}


/******************************************************************************
 *
 ******************************************************************************/
auto CustomZoneSensorControlDecision::parseCustomZone3ARegion(
      SensorControlDecisionIn const& in,
      SensorControlDecisionOut& out) -> bool {
  MY_LOGD_IF(mLogLevel, "not implement");
  return false;
}


/******************************************************************************
 *
 ******************************************************************************/
auto CustomZoneSensorControlDecision::parseCustomZoneSensorStatus(
      SensorControlDecisionIn const& in,
      SensorControlDecisionOut& out) -> bool {
  auto sensorCount = mDecisionParam.vSensorIdList.size();
  // parse zoom ratio, MTK_CONTROL_ZOOM_RATIO
  out.fZoomRatio = mDecisionParam.mZoomRatio;
  SensorMap<int32_t> lowFpsMap;
  auto updateSensorState = [&out, &lowFpsMap](int32_t sensorId,
                                  bool isMaster,
                                  SensorStatus status) {
    auto iter = out.vResult.find(sensorId);
    if (iter != out.vResult.end() && iter->second != nullptr) {
      iter->second->isMaster = isMaster;
      iter->second->iSensorControl = status;
      if (!isMaster && lowFpsMap.count(sensorId) > 0) {
        iter->second->isSlaveStreamingLowFps = true;
        iter->second->slaveStreamingFps = lowFpsMap[sensorId];
      }
      return true;
    } else {
      return false;
    }
  };

  std::string log;
  int32_t previewMaster = -1;
  bool forceSuspendAbort = false;
  if (mLogLevel >= 3) {
    // parse master
    previewMaster = NSCam::Utils::Properties::property_get_int32(
                      "vendor.debug.camera.custom.mastercam", -1);
    forceSuspendAbort = NSCam::Utils::Properties::property_get_int32(
                      "vendor.debug.camera.forceSuspendAbort", 0);
  }

  if (previewMaster != -1) {
    MY_LOGD("debug: preview master(%d)", previewMaster);
  } else {
    auto entry =
      mDecisionParam.pAppControl->entryFor(MTK_HALCORE_PHYSICAL_MASTER_ID);
    if (entry.count() == 1) {
      previewMaster = entry.itemAt(0, Type2Type<MINT32>());
      log = log + "previewMaster(" + std::to_string(previewMaster) + ") ";
    } else {
      previewMaster = mDecisionParam.vSensorIdList[0];
      MY_LOGE("custom zone: invalid master, use sensor(%d)", previewMaster);
    }
  }

  {  // parse low fps setting
    auto entry =
      mDecisionParam.pAppControl->entryFor(MTK_HALCORE_PHYSICAL_SENSOR_LOW_FPS);
    if (!entry.isEmpty()) {
      auto size = entry.count();
      for (auto i = 0; i + 2 <= size; i+=2) {
        auto sensorId = entry.itemAt(i, Type2Type<MINT32>());
        auto lowfps = entry.itemAt(i+1, Type2Type<MINT32>());
        lowFpsMap.emplace(sensorId, lowfps);
      }
    }
  }

  // for per-frame sensor debug:
  // 1. setprop vendor.debug.camera.sensorcontroldecision 3
  // 2. setprop vendor.debug.camera.forceStreamingIds 0,2
  if (mLogLevel >= 3) {
    char tempbuf[PROPERTY_VALUE_MAX] = "";
    NSCam::Utils::Properties::property_get(
      "vendor.debug.camera.custom.forceStreamingIds", tempbuf, "-1");
    bool forceSensorStreaming = (0 != strcmp(tempbuf, "-1"));
    if (forceSensorStreaming) {
      std::istringstream iss((std::string(tempbuf)));
      std::vector<uint32_t> parsedSensors;
      for (std::string token; std::getline(iss, token, ','); ) {
        parsedSensors.push_back(std::stoi(token));
      }
      for (auto const& sensorId : mDecisionParam.vSensorIdList) {
        bool isMaster = (sensorId == previewMaster) ? true : false;
        if (isContainSensor(sensorId, parsedSensors)) {
          MY_LOGD("debug: force streaming sensor(%d)", sensorId);
          updateSensorState(sensorId, isMaster, SensorStatus::E_STREAMING);
        } else {
          updateSensorState(sensorId, isMaster, SensorStatus::E_STANDBY);
        }
        // use default master as awb master
        if (isMaster) {
          out.awbMasterId = sensorId;
          out.aeMasterId = sensorId;
          MY_LOGD("default awbMaster(%d)", out.awbMasterId);
        }
        if (forceSuspendAbort) {
          out.isStandbyAbort = true;
          MY_LOGD("forceSuspendAbort=%d", forceSuspendAbort);
        }
      }
      return true;
    }
  }

  bool ret = false;

  {  // parse sensor status
    auto entry =
      mDecisionParam.pAppControl->entryFor(MTK_HALCORE_PHYSICAL_SENSOR_STATUS);
    // all sensors and its status must be filled.
    if (!entry.isEmpty() && (entry.count() == sensorCount * 2)) {
      log += "StreamingCtrl(";
      for (int i = 0; i < entry.count(); i+=2) {
        auto sensorId = entry.itemAt(i, Type2Type<MINT32>());
        auto status = entry.itemAt(i+1, Type2Type<MINT32>());
        bool isMaster = (sensorId == previewMaster) ? true : false;
        if (status == MTK_HALCORE_PHYSICAL_SENSOR_STATUS_STREAMING) {
          log = log + std::to_string(sensorId) + " ";
          updateSensorState(sensorId, isMaster, SensorStatus::E_STREAMING);
        } else if (status == MTK_HALCORE_PHYSICAL_SENSOR_STATUS_STANDBY) {
          updateSensorState(sensorId, isMaster, SensorStatus::E_STANDBY);
        } else if (status == MTK_HALCORE_PHYSICAL_SENSOR_STATUS_STANDBY_ABORT) {
          updateSensorState(sensorId, isMaster, SensorStatus::E_STANDBY);
          out.isStandbyAbort = true;
        } else {
          updateSensorState(sensorId, isMaster, SensorStatus::E_STANDBY);
        }
        // use default master as awb master
        if (isMaster) {
          out.awbMasterId = sensorId;
          out.aeMasterId = sensorId;
          MY_LOGD("default awbMaster(%d)", out.awbMasterId);
        }
        if (forceSuspendAbort) {
          out.isStandbyAbort = true;
          MY_LOGD("forceSuspendAbort=%d", forceSuspendAbort);
        }
      }
      log += ") ";
      ret = true;
    } else {
      MY_LOGE("custom zone: invalid sensor status control, meta count(%d)",
              entry.count());
      ret = false;
    }
  }

  {  // parse insensorzoom control
    auto entry = mDecisionParam.pAppControl->entryFor(
                  MTK_INSENSORZOOM_FEATURE_ENABLE_HINTS);
    log += "InSensorZoomEnableHint(";
    for (int i = 0; i < entry.count(); i+=2) {
      auto sensorId = entry.itemAt(i, Type2Type<MINT32>());
      auto hint = entry.itemAt(i+1, Type2Type<MINT32>());
      if (hint == MTK_INSENSORZOOM_FEATURE_PHYSICALID_STATUS_ON) {
        if (isSeamlessSupportedSensor(sensorId)) {
          out.vUseSeamlessModeSensorList.push_back(sensorId);
          log = log + std::to_string(sensorId) + " ";
        } else {
          MY_LOGE("cam%d not support insensorzoom, skip enable ctrl", sensorId);
        }
      }
    }
    log += ")";
  }

  MY_LOGD_IF(mLogLevel, "ParseCustomZone: %s", log.c_str());
  return ret;
}


/******************************************************************************
 *
 ******************************************************************************/
auto CustomZoneSensorControlDecision::decideSensorCropRegion(
        SensorControlDecisionIn const& in,
        SensorControlDecisionOut& out) -> bool {
  // currently custom zone can't control sensor scalar crop region
  // use default decision, if customer doesn't implement, then use mtk decision.
  if (parseCustomZoneCropRegion(in, out)) {
    MY_LOGD_IF(mLogLevel, "not implement");
  } else {
    MY_LOGD_IF(mLogLevel, "use default decision");
    defaultDecision->decideSensorCropRegion(in, out);
  }
  return true;
}


/******************************************************************************
 *
 ******************************************************************************/
auto CustomZoneSensorControlDecision::decideSensor3ARegion(
        SensorControlDecisionIn const& in,
        SensorControlDecisionOut& out) -> bool {
  // currently custom zone can't control sensor scalar crop region
  // use default decision, if customer doesn't implement, then use mtk decision.
  if (parseCustomZone3ARegion(in, out)) {
    MY_LOGD_IF(mLogLevel, "not implement");
  } else {
    MY_LOGD_IF(mLogLevel, "use default decision");
    defaultDecision->decideSensor3ARegion(in, out);
  }
  return true;
}


/******************************************************************************
 *
 ******************************************************************************/
auto CustomZoneSensorControlDecision::decideNeedPowerOnSensors(
      SensorControlDecisionIn const& in,
      SensorControlDecisionOut& out,
      bool forceAll) -> bool {
  // use mtk or customer implement
  defaultDecision->decideNeedPowerOnSensors(in, out, forceAll);
  return true;
}


/******************************************************************************
 *
 ******************************************************************************/
auto CustomZoneSensorControlDecision::decideSensorStatus(
        SensorControlDecisionIn const& in,
        SensorControlDecisionOut& out) -> bool {
  // use custom zone control first, or use mtk/customer implementation
  if (parseCustomZoneSensorStatus(in, out)) {
    MY_LOGD_IF(mLogLevel, "custom ctrl (ok)");
  } else {
    defaultDecision->decideSensorStatus(in, out);
    MY_LOGD_IF(mLogLevel, "custom ctrl (skip), use default decision");
  }

  decideNeedPowerOnSensors(in, out);

  //
  dumpDecision(in, out, mLogLevel);
  return true;
}


/******************************************************************************
 *
 ******************************************************************************/
auto CustomZoneSensorControlDecision::doDecision(
      SensorControlDecisionIn const& in,
      SensorControlDecisionOut& out) -> bool {
  // initial request time decision param from control metadata
  if (!initDecisionParams(in)) {
    MY_LOGE("SensorControlDecisionParams init failed.");
  }

  //
  auto sensorCount = mDecisionParam.vSensorIdList.size();
  if (sensorCount < 1) {
    MY_LOGE("Not support sensorCount(%zu)", sensorCount);
    return false;
  }

  // do decision
  if (!decideSensorCropRegion(in, out)) {
    MY_LOGE("decideSensorCropRegion failed.");
    return false;
  }
  if (!decideSensor3ARegion(in, out)) {
    MY_LOGE("decideSensor3ARegion failed.");
    return false;
  }
  if (!decideSensorStatus(in, out)) {
    MY_LOGE("decideSensorStatus failed.");
    return false;
  }

  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CustomZoneSensorControlDecision::uninit() -> bool {
  return true;
}
};  // namespace decision
};  // namespace sensorcontrol
};  // namespace NSCam
