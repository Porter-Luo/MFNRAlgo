/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

/*******************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 *SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 *BUYER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO
 *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ******************************************************************************/
#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "StereoSettingProvider"

#include <camera_custom_stereo.h>  // For CUST_STEREO_* definitions.
#include <isp_tuning.h>
#include <math.h>

#include <algorithm>
#include <ctime>
#include <sstream>  // For ostringstream
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "mtkcam-core/feature/vsdof/providers/tuning_provider/stereo_tuning_provider.h"

#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_common.h"
// #include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"
#include "mtkcam-interfaces/def/ImageFormat.h"
#include "mtkcam-interfaces/hw/mem/cam_cal_drv.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/utils/LogicalCam/ILogicalCamInfoProvider.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

#include "internal/stereo_size_provider_imp.h"
#include "internal/stereo_fefm_setting_provider_imp.h"
#include "internal/def/stereo_setting_def.h"
#include "internal/kernel/stereo_setting_provider_kernel.h"
#include "internal/kernel/stereo_tuning_provider_kernel.h"
#include "internal/DPE_Config.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MULTICAM_PROVIDER);

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s]" fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("[%s] WRN(%5d):" fmt, __FUNCTION__, __LINE__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s] %s ERROR(%5d):" fmt, __FUNCTION__, __FILE__, __LINE__, ##arg)

#define MY_LOGD_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGD(arg);                \
  }

int32_t StereoSettingProvider::__logicalDeviceID = 0;
StereoHAL::ENUM_STEREO_SCENARIO StereoSettingProvider::__stereoScenario =
    StereoHAL::eSTEREO_SCENARIO_UNKNOWN;
STEREO_IMAGE_RATIO_T StereoSettingProvider::__imageRatio =
    StereoHAL::eStereoRatio_16_9;
int32_t StereoSettingProvider::__stereoFeatureMode = 0;
float StereoSettingProvider::__previewCropRatio = 1.0f;
float StereoSettingProvider::__basePreviewCropRatio = 0.0f;
NSCam::MSize StereoSettingProvider::__previewSize = NSCam::MSize(0, 0);
ENUM_PREVIEW_FPS StereoSettingProvider::__previewFPS = E_PREVIEW_FPS_NORMAL;
int32_t StereoSettingProvider::__lastMasterCamId = -1;
std::vector<float> StereoSettingProvider::__sensorPixelScales = { 2.0f, 2.0f };
// key: sensor index
std::unordered_map<int32_t, MTK_OIS_INFO_T>
  StereoSettingProvider::__oisConfigStatus;

/******************************************************************************/
/* Get Valid StereoSettingProviderKernel Instance Safely
/******************************************************************************/
StereoSettingProviderKernel* GET_KERNEL() {
  return StereoSettingProviderKernel::getInstance();
}

/******************************************************************************/
/* Get Valid Current StereoSensorCombinationSetting Pointer Safely
/******************************************************************************/
StereoSensorConbinationSetting_T* g_pCurSenCom = nullptr;
StereoSensorConbinationSetting_T* GET_CUR_SEN_COM(
    const uint32_t deviceID = StereoSettingProvider::getLogicalDeviceID()) {
  g_pCurSenCom = GET_KERNEL()->getSensorCombinationSetting(deviceID);
  return g_pCurSenCom;
}

bool StereoSettingProvider::setLogicalDeviceParam(
    const MULTICAM_LOGICAL_DEVICE_PARAM& param) {
  bool ret = __setLogicalDeviceID(param.logicalDeviceID);
  if (ret) {
    // No lock here since this behavior guarantee to be happened in CONFIG time

    // stereo scenario
    __stereoScenario = param.isRecording ? eSTEREO_SCENARIO_RECORD
                                         : eSTEREO_SCENARIO_PREVIEW;

    // preview size (FHD and 4K)
    __previewSize = param.previewSize;

    // preview fps
    __previewFPS = param.previewFPS;

    // preview crop ratio
    setBasePreviewCropRatio(param.previewCropRatio);

    // stereo feature mode
    const auto preStereoFeatureMode = __stereoFeatureMode;
    __stereoFeatureMode = param.stereoMode;

    // reset ois status
    __oisConfigStatus.clear();

    // bind/unbind instances
    if (IS_STEREO_MODE(__stereoFeatureMode) ||
        IS_ZOOM_MODE(__stereoFeatureMode)) {
      __bind();
    } else {
      __unbind();
    }

    MY_LOGI("%s stereoMode(%s -> %s)", param.toStr().c_str(),
            StereoHAL::featureModeToStrings(preStereoFeatureMode).c_str(),
            StereoHAL::featureModeToStrings(__stereoFeatureMode).c_str());
  }
  return ret;
}

void StereoSettingProvider::setBasePreviewCropRatio(const float ratio) {
  if (ratio > 1.0f || ratio <= 0.0f) {
    return;
  }
  __basePreviewCropRatio = ratio;
  __previewCropRatio = ratio;
  MY_LOGD("Set preview base crop ratio to %f in config",
       __basePreviewCropRatio);
}

void StereoSettingProvider::setPreviewCropRatio(const float ratio) {
  if (__previewCropRatio == ratio || ratio > 1.0f || ratio <= 0.0f) {
    return;
  }
  if (__previewCropRatio < __basePreviewCropRatio) {
    MY_LOGW("preview crop ratio %f less than base %f. No set",
     __previewCropRatio, __basePreviewCropRatio);
    return;
  }
  __previewCropRatio = ratio;
  MY_LOGD("Set preview crop ratio to %f", __previewCropRatio);
}

int32_t StereoSettingProvider::getStereoFeatureMode(const uint32_t openID) {
  int featureMode = 0;

  auto __isSensorOfTheLogicalDevice = [&](MUINT32 openId,
                                          MUINT32 logicalDeviceID) -> bool {
    auto sensorIDs =
        NSCam::ILogicalCamInfoProvider::getInstance()->getSensorIds(
            logicalDeviceID);
    if (std::find(sensorIDs.begin(), sensorIDs.end(), openId) !=
        sensorIDs.end()) {
      return true;
    }

    return false;
  };

  if (openID == getLogicalDeviceID() ||
      __isSensorOfTheLogicalDevice(openID, getLogicalDeviceID())) {
    featureMode = __stereoFeatureMode;
  }

  // MY_LOGD("Feature mode for openID %d: %d", openID, featureMode);
  return featureMode;
}

void StereoSettingProvider::finalizeP1YuvSize(const NSCam::MSize _p1YuvSize,
                                              const float _pvCropRatio) {
  if (_p1YuvSize.w == 0 || _p1YuvSize.h == 0 ||
      _pvCropRatio > 1.0f || _pvCropRatio <= 0.0f) {
    MY_LOGE("InValid. Please Check -> P1Yuv(%dx%d) Ratio(%.2f)",
            _p1YuvSize.w, _p1YuvSize.h, _pvCropRatio);
    return;
  }
  __imageRatio = STEREO_IMAGE_RATIO_T(_p1YuvSize);

  const auto pSize = IStereoSizeProvider::getInstance();
  const auto pKernel = GET_KERNEL();
  const auto pSenCom = GET_CUR_SEN_COM();
  const float basePvCropRatio = _pvCropRatio;

  // override customized base size
  {
    if (pSenCom != nullptr && pSenCom->hasSizeConfig) {
      for (auto& m1 : pSenCom->baseSize) {
        pSize->setCustomizedSize(m1.first, m1.second);
      }
    }
  }

  // Since setting_def.h cannot be included outside setting_provider folder,
  // and pKernel is guaranteed to be always valid after LAUNCH stage.
  // Users can direcly use current combination/group setting by pKernel
  // to GET any public static member e.g., moduleType, baseline, ...
  {
    StereoHAL::SENSOR_PHYSICAL_INFO_T o;
    pKernel->getSensorPhysicalInfo(__logicalDeviceID, basePvCropRatio, o);

    SensorSettingInternalList sensorSettingsInternal;
    sensorSettingsInternal.reserve(2);
    const auto& sensorSettings = pKernel->getSensorSettings(__logicalDeviceID,
                                                            basePvCropRatio);
    sensorSettingsInternal.emplace_back(sensorSettings[0]->index,
                                        sensorSettings[0]->devIndex,
                                        sensorSettings[0]->fovHorizontal,
                                        sensorSettings[0]->fovVertical,
                                        __sensorPixelScales[0]);
    sensorSettingsInternal.emplace_back(sensorSettings[1]->index,
                                        sensorSettings[1]->devIndex,
                                        sensorSettings[1]->fovHorizontal,
                                        sensorSettings[1]->fovVertical,
                                        __sensorPixelScales[1]);

    static_cast<StereoSizeProviderImp*>(pSize)->_initSizeQueryTemplate({
        __stereoScenario,
        _p1YuvSize,  // from FeatureSettingPolicy
        basePvCropRatio,
        o.focalLength, o.physicalWidth,
        // from sensor combination or sensor group
        pKernel->getModuleType(__logicalDeviceID, basePvCropRatio),
        pKernel->getModuleRotation(__logicalDeviceID, basePvCropRatio),
        pKernel->getBaseline(__logicalDeviceID, basePvCropRatio),
        pKernel->getWorkingRange(__logicalDeviceID, basePvCropRatio),
        pKernel->getModuleVariation(__logicalDeviceID, basePvCropRatio),
        pKernel->getDisableCrop(__logicalDeviceID, basePvCropRatio),
        sensorSettingsInternal,
        (__stereoScenario == eSTEREO_SCENARIO_PREVIEW)
          ? pKernel->getSensorScenariosZSD(__stereoFeatureMode,
                                           __logicalDeviceID,
                                           basePvCropRatio)
          : pKernel->getSensorScenariosRecord(__stereoFeatureMode,
                                              __logicalDeviceID,
                                              basePvCropRatio,
                                              __previewFPS)});
  }

  // Highly coupled:
  //   a. StereoTuningProvider must init after finalizeP1YuvSize
  //   b. StereoFeFmSettingProvider must activate after sensors are powered on
  {
    if (IS_TK_VSDOF_MODE(__stereoFeatureMode) ||
        IS_ZOOM_MODE(__stereoFeatureMode)) {
      // Activate FeFm
      auto pFeFm = StereoHAL::IStereoFeFmSettingProvider::getInstance();
      auto p3aInfo = StereoHAL::IStereo3AInfoProvider::getInstance();
      int32_t master = -1, slave = -1;
      getStereoSensorIndex(master, slave, basePvCropRatio);

      auto pCast = static_cast<StereoHAL::StereoFeFmSettingProviderImp*>(pFeFm);
      StereoHAL::FeFmActivateParam param;
      {
        param.p3aInfoExt           = p3aInfo;
        param.basePreviewCropRatio = basePvCropRatio;
        param.mainSensorId         = master;
        param.auxiSensorId         = slave;
      }
      pCast->_activate(param);
    }
  }

  MY_LOGI("pCombination(%p) pKernel(%p) pSize(%p) p1YuvSize(%dx%d) "
          "pvCropRatio(%.2f) basePvCropRatio(%.2f) "
          "imageRatio(%s) featureMode(%s)",
           static_cast<void*>(pSenCom),
           static_cast<void*>(pKernel),
           static_cast<void*>(pSize), _p1YuvSize.w, _p1YuvSize.h,
           _pvCropRatio, basePvCropRatio,
           (const char*)__imageRatio,
           StereoHAL::featureModeToStrings(__stereoFeatureMode).c_str());
}

bool StereoSettingProvider::isLogEnabled() {
  return (StereoHAL::GETPROP(PROPERTY_ENABLE_LOG) != 0);
}

bool StereoSettingProvider::isLogEnabled(const char* LOG_PROPERTY_NAME) {
  return isLogEnabled() && (StereoHAL::GETPROP(LOG_PROPERTY_NAME) != 0);
}

bool StereoSettingProvider::isDualFeatureNDDEnabled() {
  return (StereoHAL::GETPROP("vendor.dualfeature.dump.ndd") != 0);
}

bool StereoSettingProvider::getStereoSensorIndex(
    int32_t& main1Idx,
    int32_t& main2Idx,
    const float previewCropRatio,
    const uint32_t logicalDeviceID) {
  auto sensorIDs = NSCam::ILogicalCamInfoProvider::getInstance()->getSensorIds(
      logicalDeviceID);
  if (sensorIDs.size() > 1) {
    int32_t idx1, idx2;
    if (GET_KERNEL()->getStereoSensorIndex(logicalDeviceID, previewCropRatio,
                                           idx1, idx2)) {
      main1Idx = idx1;
      main2Idx = idx2;
      return true;
    }

    main1Idx = sensorIDs[0];
    main2Idx = sensorIDs[1];
  } else {
    auto pHalSensorList = NSCam::IHalSensorList::get();
    const int SENSOR_COUNT =
        (pHalSensorList) ? pHalSensorList->queryNumberOfSensors() : 3;
    if (2 == SENSOR_COUNT) {
      // MY_LOGW("Only two sensors were found on the device");
      main1Idx = 0;
      main2Idx = 1;
    } else {
      main1Idx = 0;
      main2Idx = 2;
    }

    MY_LOGW("Cannot get sensor index by logical device ID %d, return %d, %d",
            logicalDeviceID, main1Idx, main2Idx);

    return false;
  }

  return true;
}

bool StereoSettingProvider::getStereoSensorDevIndex(
    int32_t& main1DevIdx,
    int32_t& main2DevIdx,
    const float previewCropRatio,
    const uint32_t logicalDeviceID) {
  int32_t main1Idx = 0;
  int32_t main2Idx = 0;
  if (!getStereoSensorIndex(main1Idx, main2Idx, previewCropRatio,
                            logicalDeviceID)) {
    return false;
  }

  NSCam::IHalSensorList* sensorList = NSCam::IHalSensorList::get();
  if (NULL == sensorList) {
    return false;
  }

  main1DevIdx = sensorList->querySensorDevIdx(main1Idx);
  main2DevIdx = sensorList->querySensorDevIdx(main2Idx);

  return true;
}

int32_t StereoSettingProvider::sensorEnumToId(
    const StereoHAL::ENUM_STEREO_SENSOR sensor,
    const float previewCropRatio,
    const uint32_t logicalDeviceID) {
  if (IS_STEREO_MODE(__stereoFeatureMode) ||
      IS_ZOOM_MODE(__stereoFeatureMode)) {
    auto pGroup = GET_KERNEL()->getSensorGroup(logicalDeviceID,
                                               previewCropRatio);
    if (pGroup) {
      if (sensor <= pGroup->sensorSettings.size()) {
        return pGroup->sensorSettings[sensor-1]->index;
      } else {
        MY_LOGD("No main%d in the group, please check setting", sensor);
        return -1;
      }
    }
  }

  auto sensorIDs = NSCam::ILogicalCamInfoProvider::getInstance()->getSensorIds(
      logicalDeviceID);
  if (sensor <= sensorIDs.size()) {
    return sensorIDs[sensor - 1];
  } else {
    MY_LOGE(
        "Invalid stereo sensor index %d, sensor count of logical device %d: "
        "%zu",
        sensor, logicalDeviceID, sensorIDs.size());
    return -1;
  }
}

StereoHAL::ENUM_STEREO_SENSOR StereoSettingProvider::sensorIdToEnum(
    const int32_t SENSOR_INDEX,
    const float previewCropRatio,
    const uint32_t logicalDeviceID) {
  int index = 1;

  if (IS_STEREO_MODE(__stereoFeatureMode)) {
    auto pGroup = GET_KERNEL()->getSensorGroup(logicalDeviceID,
                                               previewCropRatio);
    if (pGroup) {
      for (auto &s : pGroup->sensorSettings) {
        if (SENSOR_INDEX == s->index) {
          return static_cast<StereoHAL::ENUM_STEREO_SENSOR>(index);
        }
        ++index;
      }

      MY_LOGD(
          "Cannot find sensor %d in the group for logical device %d, ratio %f",
          SENSOR_INDEX, logicalDeviceID, previewCropRatio);
      // return StereoHAL::eSTEREO_SENSOR_UNKNOWN;
    }
  }

  index = 1;
  auto sensorIDs = NSCam::ILogicalCamInfoProvider::getInstance()->getSensorIds(
      logicalDeviceID);
  for (auto& id : sensorIDs) {
    if (id == SENSOR_INDEX) {
      return static_cast<StereoHAL::ENUM_STEREO_SENSOR>(index);
    }
    ++index;
  }

  MY_LOGE("Sensor index %d is not found in logical device %d", SENSOR_INDEX,
          logicalDeviceID);
  return StereoHAL::eSTEREO_SENSOR_UNKNOWN;
}

int32_t StereoSettingProvider::getMtkDepthFlow(
    const uint32_t logicalDeviceID,
    const StereoHAL::ENUM_STEREO_SCENARIO scenario,
    const float pvCropRatio) {
  // return value
  int depthFlow = -1;

  const auto pKernel = GET_KERNEL();
  const auto pGroup = pKernel->getSensorGroup(logicalDeviceID, pvCropRatio);
  const auto pSensorCom = GET_CUR_SEN_COM(logicalDeviceID);
  // Priority:
  //   1. GroupSetting
  //   2. SensorCombination
  //   3. camera_custom_stereo.cpp
  if (pGroup && pGroup->depthFlowMap.size() > 0) {
    const auto it = pGroup->depthFlowMap.find(scenario);
    if (it != pGroup->depthFlowMap.end()) {
      depthFlow = it->second;
    }
  } else if (pSensorCom && pSensorCom->depthFlowMap.size() > 0) {
    const auto it = pSensorCom->depthFlowMap.find(scenario);
    if (it != pSensorCom->depthFlowMap.end()) {
      depthFlow = it->second;
    }
  } else {
    depthFlow = getStereoModeType();
  }
  // override with adb command
  depthFlow = StereoHAL::GETPROP("vendor.camera.stereo.mode", depthFlow);
  if (depthFlow != 1 && (getStereoModeType() == 1)) {
    MY_LOGW("Due to platform only support pure 3rd party force depthFlow to 1");
    depthFlow = 1;
  }

  MY_LOGD("Depth Flow: %d(logical device %d, preview crop ratio %f(%.2fX))",
          depthFlow, logicalDeviceID, pvCropRatio,
          1.0f / pvCropRatio);
  return depthFlow;
}

int32_t StereoSettingProvider::getDepthmapRefineLevel(
    const ENUM_STEREO_SCENARIO eScenario) {
  int32_t result = E_DEPTHMAP_REFINE_DEFAULT;
  if (StereoSettingProvider::isMTKDepthmapMode()) {
    const auto pKernel = GET_KERNEL();
    result = pKernel->getDepthRefineLevel(eScenario);
  }
  return StereoHAL::GETPROP("vendor.camera.stereo.refinelevel", result);
}

bool StereoSettingProvider::is3rdParty(
    const StereoHAL::ENUM_STEREO_SCENARIO scenario,
    const int32_t featureMode) {
  if (featureMode & NSCam::v1::Stereo::E_STEREO_FEATURE_THIRD_PARTY) {
    return true;
  }

  if (StereoHAL::eSTEREO_SCENARIO_CAPTURE == scenario) {
    return ((featureMode & NSCam::v1::Stereo::E_STEREO_FEATURE_THIRD_PARTY) ||
            (featureMode & NSCam::v1::Stereo::E_STEREO_FEATURE_MULTI_CAM));
  }

  return !IS_TK_VSDOF_MODE(featureMode) && !IS_ZOOM_MODE(featureMode);
}

size_t StereoSettingProvider::fefmBlockSize(const int32_t FE_MODE) {
  switch (FE_MODE) {
    case 0:
      return 32;
      break;
    case 1:
      return 16;
      break;
    case 2:
      return 8;
      break;
    default:
      break;
  }

  return 0;
}

bool StereoSettingProvider::getStereoCameraFOV(SensorFOV& mainFOV,
                                               SensorFOV& main2FOV,
                                               const float previewCropRatio,
                                               const uint32_t logicalDeviceID) {
  auto sensorSettings =
    GET_KERNEL()->getSensorSettings(logicalDeviceID, previewCropRatio);

  bool result = true;
  if (sensorSettings.size() > 1 && NULL != sensorSettings[0] &&
      NULL != sensorSettings[1]) {
    mainFOV.fov_horizontal =
      StereoHAL::radiansToDegree(sensorSettings[0]->fovHorizontal);
    mainFOV.fov_vertical =
      StereoHAL::radiansToDegree(sensorSettings[0]->fovVertical);
    main2FOV.fov_horizontal =
      StereoHAL::radiansToDegree(sensorSettings[1]->fovHorizontal);
    main2FOV.fov_vertical =
      StereoHAL::radiansToDegree(sensorSettings[1]->fovVertical);
  }

  return result;
}

int32_t StereoSettingProvider::getModuleRotation(
    const float previewCropRatio,
    const uint32_t logicalDeviceID) {
  return GET_KERNEL()->getModuleRotation(logicalDeviceID, previewCropRatio);
}

float StereoSettingProvider::getStereoBaseline(
    const float previewCropRatio,
    const uint32_t logicalDeviceID) {
  return GET_KERNEL()->getBaseline(logicalDeviceID, previewCropRatio);
}

ENUM_STEREO_SENSOR_RELATIVE_POSITION
StereoSettingProvider::getSensorRelativePosition(
    const float previewCropRatio,
    const uint32_t logicalDeviceID) {
  int sensorRalation = 0;
  int moduleType = GET_KERNEL()->getModuleType(logicalDeviceID,
                                               previewCropRatio);
  auto sensorSettings =
    GET_KERNEL()->getSensorSettings(logicalDeviceID, previewCropRatio);
  if (sensorSettings.size() > 0 && sensorSettings[0]) {
    if (1 == sensorSettings[0]->staticInfo.facingDirection) {
      if (3 == moduleType) {
        sensorRalation = 1;
      }
    } else {
      if (3 == moduleType ||
          4 == moduleType) {
        sensorRalation = 1;
      }
    }
  }

  return static_cast<ENUM_STEREO_SENSOR_RELATIVE_POSITION>(sensorRalation);
}

uint32_t StereoSettingProvider::getSensorScenarioMain1(
    const float previewCropRatio) {
  return getCurrentSensorScenario(StereoHAL::eSTEREO_SENSOR_MAIN1,
                                  previewCropRatio);
}

uint32_t StereoSettingProvider::getSensorScenarioMain2(
    const float previewCropRatio) {
  return getCurrentSensorScenario(StereoHAL::eSTEREO_SENSOR_MAIN2,
                                  previewCropRatio);
}

uint32_t StereoSettingProvider::getCurrentSensorScenario(
    const StereoHAL::ENUM_STEREO_SENSOR sensor,
    const float previewCropRatio) {
  const auto pKernel = GET_KERNEL();
  const auto pComb = GET_CUR_SEN_COM();
  if (pComb == nullptr || sensor > pComb->sensorSettings.size()) {
    MY_LOGE("Invalid sensor: %d, pCombo %p, return CAPTURE", sensor, pComb);
    return SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
  }

  auto sensorScenarios = [&] {
    if (__stereoScenario == eSTEREO_SCENARIO_PREVIEW) {
      return pKernel->getSensorScenariosZSD(__stereoFeatureMode,
                                            __logicalDeviceID,
                                            previewCropRatio);
    } else {
      return pKernel->getSensorScenariosRecord(__stereoFeatureMode,
                                               __logicalDeviceID,
                                               previewCropRatio,
                                               __previewFPS);
    }
  }();

  if ((sensor - 1) < sensorScenarios.size()) {
    return sensorScenarios[sensor - 1];
  }

  if (__stereoScenario == eSTEREO_SCENARIO_RECORD) {
    if (__previewFPS == E_PREVIEW_FPS_HIGH_SPEED) {
      MY_LOGE("Cannot get main%d, return CUSTOM2 as default", sensor);
      return SENSOR_SCENARIO_ID_CUSTOM2;
    } else {
      MY_LOGE("Cannot get main%d, return VIDEO as default", sensor);
      return SENSOR_SCENARIO_ID_NORMAL_VIDEO;
    }
  }

  MY_LOGE("Cannot get main%d, return CAPTURE as default", sensor);
  return SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
}

float StereoSettingProvider::getPreviewCropRatioByGroup(
    const size_t groupIndex, const uint32_t logicalDeviceID) {
  auto const pSenCom = GET_CUR_SEN_COM(logicalDeviceID);
  float groupCropRatio = 1.0f;
  if (pSenCom) {
    if (pSenCom->sensorGroups.size() <= groupIndex) {
      MY_LOGE("Invalid GroupIndex %zu for device %d, return 1.0",
              groupIndex, logicalDeviceID);
    } else {
      groupCropRatio = pSenCom->sensorGroups[groupIndex].previewCropRatio;
      MY_LOGD_IF(isLogEnabled(), "GroupIndex %zu for device %d, return %f",
                 groupIndex, logicalDeviceID, groupCropRatio);
    }
  }
  return groupCropRatio;
}

float StereoSettingProvider::getCurrentPreviewCropRatioByGroup(
    const size_t groupIndex) {
  float groupCropRatio = 1.0f;
  auto const pSenCom = GET_CUR_SEN_COM();
  if (pSenCom) {
    if (pSenCom->sensorGroups.size() <= groupIndex) {
      MY_LOGE("Invalid GroupIndex %zu for device %d, return 1.0",
              groupIndex, __logicalDeviceID);
    } else {
      groupCropRatio = pSenCom->sensorGroups[groupIndex].previewCropRatio;
      MY_LOGD_IF(isLogEnabled(), "GroupIndex %zu for device %d, return %f",
                 groupIndex, __logicalDeviceID, groupCropRatio);
    }
  }
  return groupCropRatio;
}

float StereoSettingProvider::getBasePreviewCropRatio(
    const float previewCropRatio) {
  return GET_KERNEL()->getBasePreviewCropRatio(__logicalDeviceID,
                                               previewCropRatio);
}

std::vector<float> StereoSettingProvider::getStereoGroupKeys() {
  auto const pSenCom = GET_CUR_SEN_COM();
  if (pSenCom) {
    if (pSenCom->sensorGroups.size() > 1) {
      std::vector<float> groupKeys;
      for (const auto& group : pSenCom->sensorGroups) {
        if (group.enableN3D) {
          groupKeys.push_back(group.previewCropRatio);
        }
      }

      // 0.33x, 0.5x, 1.0x ...
      if (groupKeys.size() > 1) {
        std::sort(groupKeys.begin(), groupKeys.end());
        return groupKeys;
      }
    }
  }
  return { 1.0f };
}

float StereoSettingProvider::getMain1FOVCropRatio(const float pvCropRatio) {
  if (!IS_TK_VSDOF_MODE(__stereoFeatureMode)) {
    return pvCropRatio;
  }

  const auto pSenCom = GET_CUR_SEN_COM();
  if (NULL == pSenCom ||
      (pSenCom->disableCrop && pvCropRatio == 1.0f)) {
    return 1.0f;
  }

  float basePvCropRatio = StereoSettingProvider::getBasePreviewCropRatio(
                            pvCropRatio);
  STEREO_KERNEL_GEN_SIZE_INIT_OUT_STRUCT* pSizeTemplate = nullptr;
  auto pSize = IStereoSizeProvider::getInstance();
  const auto pCastSize = static_cast<StereoSizeProviderImp*>(pSize);
  const auto status = pCastSize->_getSizeQueryTemplate(
      pSizeTemplate, basePvCropRatio);

  STEREO_KERNEL_GEN_SIZE_PROC_OUT_STRUCT vsdofSizeOut;
  STEREO_KERNEL_GEN_SIZE_PROC_IN_STRUCT vsdofSizeParam;
  auto _p = std::memset(&vsdofSizeOut, 0, sizeof(vsdofSizeOut));
  _p      = std::memset(&vsdofSizeParam, 0, sizeof(vsdofSizeParam));
  if (pvCropRatio != 0) {
    // Pass the ratio which is >= 1 to size lib
    vsdofSizeParam.zoom_ratio = basePvCropRatio / pvCropRatio;
  } else {
    vsdofSizeParam.zoom_ratio = 1.0f;
  }

  auto ret = GenSizeProc(vsdofSizeOut, vsdofSizeParam, *pSizeTemplate);
  if (ret != GEN_SIZE_PASS) {
    showErrorLog(ret, *pSizeTemplate);
    return 1.0f;
  }

  if (isLogEnabled()) {
    FastLogger logger(NSCam::Utils::ULog::MOD_MULTICAM_PROVIDER, LOG_TAG,
                      "vendor.STEREO.log.gensize");

    std::stringstream ss;
    ss << "Init:" << std::endl
       << (*pSizeTemplate).toString() << std::endl
       << "Param:" << std::endl
       << vsdofSizeParam.toString() << std::endl
       << "Proc:" << std::endl
       << vsdofSizeOut.toString();
    std::string line;
    while (std::getline(ss, line, '\n')) {
      if (line.length() > 0) {
        logger.FastLogD("%s", line.c_str());
      }
    }
    logger.print();
  }
  float wRatio = static_cast<float>(vsdofSizeOut.rrz_zoom_main.usage_w) /
                            vsdofSizeOut.rrz_zoom_main.in_w;
  return wRatio;
}

bool StereoSettingProvider::isVideoAIDepthMeEnabled() {
  return false;
}

bool StereoSettingProvider::isMePowerSavingEnabled() {
  return false;
}

bool StereoSettingProvider::isDpeP4Enabled() {
  bool result = false;
  DPE_Config config;
  StereoHAL::StereoTuningProvider::getDPETuningInfo(&config, __stereoScenario);
  REG_DVS_ME_CFG dvsMeConfig;
  {
    auto _p = std::memcpy(&dvsMeConfig, &config.Dpe_DVSSettings.TuningBuf_ME,
                          sizeof(REG_DVS_ME_CFG));
  }
  result = (dvsMeConfig.DVS_ME_28.Bits.c_p4_en == 1);
  return result;
}

bool StereoSettingProvider::isDpeWMFEnabled() {
  bool result = false;
  DPE_Config config;
  StereoHAL::StereoTuningProvider::getDPETuningInfo(&config, __stereoScenario);
  result = (config.Dpe_DVPSettings.SubModule_EN.wmf_hf_en ||
            config.Dpe_DVPSettings.SubModule_EN.wmf_filt_en);
  return result;
}

bool StereoSettingProvider::isDepthDelayEnabled(
    const uint32_t logicalDeviceID) {
  int flow = getMtkDepthFlow(logicalDeviceID);
  int delay = GET_KERNEL()->getDepthDelay(logicalDeviceID);
  bool result = StereoHAL::GETPROP("vendor.depthmap.pipe.enableDepthDelay",
                                  (flow == 0) && (delay > 0));
  MY_LOGD("Depth delay for cam %d: %s", logicalDeviceID,
          (result) ? "Enabled" : "Disabled");
  return result;
}

bool StereoSettingProvider::isSlantCameraModule(
    const float previewCropRatio,
    const uint32_t logicalDeviceID) {
  return StereoHAL::isSlant(getModuleRotation(previewCropRatio,
                                              logicalDeviceID));
}

bool StereoSettingProvider::isFDInfoNeeded(const int32_t depthFlow,
                                           const int32_t refineLevel) {
  bool ret = false;
  if (depthFlow == 0) {
    ret = true;
  } else if (depthFlow == 2 &&
            (refineLevel == E_DEPTHMAP_REFINE_SW_OPTIMIZED ||
             refineLevel == E_DEPTHMAP_REFINE_BLURMAP)) {
    ret = true;
  }
  return ret;
}

size_t StereoSettingProvider::getDepthFreq(const ENUM_STEREO_SCENARIO scenario,
                                           const uint32_t logicalDeviceID) {
  size_t freq = GET_KERNEL()->getDepthFreq(scenario, logicalDeviceID);
  freq = StereoHAL::GETPROP("vendor.STEREO.depth_freq", freq);
  MY_LOGD("Depth freq for cam %d for %s: %zu",
          logicalDeviceID, toStereoScenarioStr(scenario).c_str(), freq);
  return freq;
}

uint32_t StereoSettingProvider::getMain2OutputFrequency(
    const StereoHAL::ENUM_STEREO_SCENARIO scenario) {
  // TODO(MTK): Remove this API
  const uint32_t freq = 1;
  return freq;
}

uint32_t StereoSettingProvider::getSensorRawFormat(const int32_t SENSOR_INDEX) {
  // for dev
  if (SENSOR_INDEX != NSCam::SENSOR_DEV_MAIN &&
      SENSOR_INDEX != NSCam::SENSOR_DEV_SUB &&
      StereoHAL::GETPROP("vendor.STEREO.debug.main2Mono") == 1) {
    MY_LOGD("force main2 to be MONO sensor");
    return NSCam::SENSOR_RAW_MONO;
  }

  // Use cached result if ready
  auto sensorSetting = GET_KERNEL()->getSensorSetting(SENSOR_INDEX);
  if (sensorSetting) {
    return sensorSetting->staticInfo.rawFmtType;
  }

  NSCam::IHalSensorList* sensorList = NSCam::IHalSensorList::get();
  if (NULL == sensorList) {
    MY_LOGE("Cannot get sensor list");
    return NSCam::SENSOR_RAW_Bayer;
  }

  NSCam::SensorStaticInfo sensorStaticInfo;
  auto _p = std::memset(&sensorStaticInfo, 0, sizeof(sensorStaticInfo));
  int sensorDevIndex = sensorList->querySensorDevIdx(SENSOR_INDEX);
  sensorList->querySensorStaticInfo(sensorDevIndex, &sensorStaticInfo);

  return sensorStaticInfo.rawFmtType;
}

bool StereoSettingProvider::isBayerPlusMono() {
  int32_t main1Idx, main2Idx;
  getStereoSensorIndex(main1Idx, main2Idx, __previewCropRatio,
                       __logicalDeviceID);
  return (NSCam::SENSOR_RAW_MONO == getSensorRawFormat(main2Idx));
}

void StereoSettingProvider::loadAFStaticInfo(const int32_t sensorIndex) {
  // EEPROM may only be available when sensors are powered on,
  // so we can only load here.
  // This will actually run once only after boot up
  MY_LOGI("sensorIndex %d +", sensorIndex);
  GET_KERNEL()->loadAFStaticInfo(sensorIndex);
  MY_LOGI("sensorIndex %d -", sensorIndex);
}

void StereoSettingProvider::loadAFStaticInfo(
    const std::vector<int32_t>& sensors) {
  for (const auto& id : sensors) {
    loadAFStaticInfo(id);
  }
}

bool StereoSettingProvider::isSensorAF(const int32_t SENSOR_INDEX) {
  bool isAF = false;
  auto pAFStaticInfo =
      StereoHAL::IStereo3AInfoProvider::getInstance()->getAFStaticInfo(
          SENSOR_INDEX);
  if (pAFStaticInfo) {
    isAF = pAFStaticInfo->is_af;
    MY_LOGD_IF(isLogEnabled(), "Sensor: %d, AF: %d", SENSOR_INDEX, isAF);
  } else {
    MY_LOGW(
        "Cannot get af static info for sensor %d, need to power on sensor "
        "first",
        SENSOR_INDEX);
  }

  return isAF;
}

bool StereoSettingProvider::isVSDoFRecordEnabled(
    const uint32_t logicalDeviceID) {
  return GET_KERNEL()->isVSDoFRecordEnabled(logicalDeviceID);
}

bool StereoSettingProvider::setSensorPhysicalInfo(
    const uint32_t logicalDeviceID,
    const StereoHAL::SENSOR_PHYSICAL_INFO_T info) {
  return GET_KERNEL()->setSensorPhysicalInfo(logicalDeviceID, info);
}

std::vector<int> StereoSettingProvider::getSupportedVideoFPS(
    const int32_t featureMode, const uint32_t logicalDeviceID) {
  std::vector<int> fps =
    GET_KERNEL()->getSupportedVideoFPS(featureMode, logicalDeviceID);

  if (fps.size() == 0) {
    fps = {30, 60};
  }

  return fps;
}

ENUM_3A_SYNC_MODE StereoSettingProvider::get3ASyncMode(
    const uint32_t logicalDeviceID, const int32_t featureMode) {
  auto const pSenCom = GET_CUR_SEN_COM(logicalDeviceID);
  ENUM_3A_SYNC_MODE sync3AMode = E_3A_SYNC_MODE_DEFAULT;
  if (pSenCom) {
    auto it = pSenCom->sync3AModeMap.find(featureMode);
    if (it != pSenCom->sync3AModeMap.end()) {
      sync3AMode = it->second;
    } else {
      std::vector<int> featurePriorityList = {
        NSCam::v1::Stereo::E_DUALCAM_FEATURE_ZOOM,
        NSCam::v1::Stereo::E_STEREO_FEATURE_VSDOF,
        NSCam::v1::Stereo::E_STEREO_FEATURE_MTK_DEPTHMAP,
        NSCam::v1::Stereo::E_STEREO_FEATURE_MULTI_CAM
      };

      for (auto feature : featurePriorityList) {
        if (featureMode & feature) {
          it = pSenCom->sync3AModeMap.find(featureMode);
          if (it != pSenCom->sync3AModeMap.end()) {
            sync3AMode = it->second;
            break;
          }
        }
      }
    }
  }

  MY_LOGD_IF(isLogEnabled(),
             "3A Sync Mode for logical device %d, feature mode %s: %d",
             logicalDeviceID,
             StereoHAL::featureModeToStrings(featureMode).c_str(),
             sync3AMode);
  return sync3AMode;
}

void StereoSettingProvider::setSensorPixelScales(const float mainScale,
                                                 const float auxiScale) {
  __sensorPixelScales[0] = mainScale;
  __sensorPixelScales[1] = auxiScale;
}

std::vector<float> StereoSettingProvider::getMulticamZoomRange(
    const uint32_t logicalDeviceID) {
  auto const pSenCom = GET_CUR_SEN_COM(logicalDeviceID);
  if (pSenCom) {
    return pSenCom->multicamZoomRanges;
  }

  return {1.0f};
}

std::vector<float> StereoSettingProvider::getMulticamZoomSteps(
    const int32_t featureMode,
    const uint32_t logicalDeviceID) {
  auto const pSenCom = GET_CUR_SEN_COM(logicalDeviceID);
  if (pSenCom) {
    if (!IS_STEREO_MODE(featureMode)) {
      return pSenCom->multicamZoomSteps;
    } else {
      if (pSenCom->sensorGroups.size() > 1) {
        std::vector<float> zoomSteps;
        for (auto pGroup : pSenCom->sensorGroups) {
          zoomSteps.push_back(1.0f/pGroup.previewCropRatio);
        }

        if (zoomSteps.size() > 1) {
          std::sort(zoomSteps.begin(), zoomSteps.end());
          return zoomSteps;
        }
      }
    }
  }

  return {1.0f};
}

std::vector<int32_t> StereoSettingProvider::getMulticamHiddenSensors(
    const uint32_t logicalDeviceID) {
  auto const pSenCom = GET_CUR_SEN_COM(logicalDeviceID);
  if (pSenCom) {
    std::vector<int32_t> sensorIDs;
    for (const auto& sensor : pSenCom->multicamHiddenSensorSettings) {
      sensorIDs.emplace_back(sensor->index);
    }
    return sensorIDs;
  }

  return std::vector<int32_t>();
}

uint32_t StereoSettingProvider::getMulticamSensorScenario(
    const StereoHAL::ENUM_STEREO_SENSOR sensor) {
  const auto pComb = GET_CUR_SEN_COM();
  if (pComb == nullptr || sensor > pComb->sensorSettings.size()) {
    MY_LOGE("Invalid sensor: %d, pCombo %p, return CAPTURE", sensor, pComb);
    return SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
  }

  std::vector<int> sensorScenarios;
  sensorScenarios.reserve(pComb->sensorSettings.size());
  for (const auto &setting : pComb->sensorSettings) {
    if (__stereoScenario == eSTEREO_SCENARIO_PREVIEW) {
      sensorScenarios.push_back(setting->getSensorScenario(
                                  __stereoFeatureMode,
                                  PipelineMode_ZSD));
    } else {
      sensorScenarios.push_back(setting->getSensorScenario(
                                  __stereoFeatureMode,
                                  PipelineMode_RECORDING,
                                  __previewFPS));
    }
  }

  if ((sensor - 1) < sensorScenarios.size()) {
    return sensorScenarios[sensor - 1];
  }

  if (__stereoScenario == eSTEREO_SCENARIO_RECORD) {
    if (__previewFPS == E_PREVIEW_FPS_HIGH_SPEED) {
      MY_LOGE("Cannot get main%d, return CUSTOM2 as default", sensor);
      return SENSOR_SCENARIO_ID_CUSTOM2;
    } else {
      MY_LOGE("Cannot get main%d, return VIDEO as default", sensor);
      return SENSOR_SCENARIO_ID_NORMAL_VIDEO;
    }
  }

  MY_LOGE("Cannot get main%d, return CAPTURE as default", sensor);
  return SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
}

MTK_DEPTHMAP_INFO_T StereoSettingProvider::getDepthmapInfo(
    const STEREO_IMAGE_RATIO_T ratio,
    const StereoHAL::ENUM_STEREO_SCENARIO eScenario) {
  MTK_DEPTHMAP_INFO_T result;
  result.size = IStereoSizeProvider::getInstance()->thirdPartyDepthmapSize(
      ratio, eScenario);
  result.stride = result.size.w;
  auto pKernel = GET_KERNEL();
  if (pKernel) {
    result.format = pKernel->getDepthmapFormat();
  }

  StereoHAL::applyNAlign(2, result.size.w);
  StereoHAL::applyNAlign(2, result.size.h);
  StereoHAL::applyNAlign(16, result.stride);

  return result;
}

std::string StereoSettingProvider::getCallbackBufferList() {
  char value[256];
  std::string result = GET_KERNEL()->getCallbackBufferListString();
  size_t len = NSCam::Utils::Properties::property_get(
      "vendor.STEREO.callback_list", value, NULL);
  if (len > 0) {
    result.assign(value);
  }

  if (0 == result.size()) {
    // ci: Clean Image, bi:Bokeh Image, mbd: MTK Bokeh Depth, mdb: MTK Debug
    // Buffer, mbm: MTK Bokeh Metadata
    const char* DEFAULT_LIST = "bi";
    MY_LOGD_IF(__stereoFeatureMode != 0 && isLogEnabled(),
               "Callback list are not set, use default(%s)", DEFAULT_LIST);
    result.assign(DEFAULT_LIST);
  }

  std::transform(result.begin(), result.end(), result.begin(), ::tolower);
  MY_LOGD_IF((__stereoFeatureMode != 0 && isLogEnabled()) || (len > 0),
             "Callback list: %s", result.c_str());

  return result;
}

std::bitset<NSCam::v1::Stereo::CallbackBufferType::E_DUALCAM_JPEG_ENUM_SIZE>
StereoSettingProvider::getBokehJpegBufferList() {
  std::string value = getCallbackBufferList();
  std::bitset<NSCam::v1::Stereo::CallbackBufferType::E_DUALCAM_JPEG_ENUM_SIZE>
      result;
  result.reset();
  std::stringstream ss(value);
  std::string token;

  while (std::getline(ss, token, ',')) {
    if (token.compare("ci") == 0) {
      result.set(NSCam::v1::Stereo::E_DUALCAM_JPEG_CLEAN_IMAGE);
    } else if (token.compare("bi") == 0) {
      result.set(NSCam::v1::Stereo::E_DUALCAM_JPEG_BOKEH_IMAGE);
    } else if (token.compare("mbd") == 0) {
      result.set(NSCam::v1::Stereo::E_DUALCAM_JPEG_MTK_BOKEH_DEPTH);
    } else if (token.compare("mdb") == 0) {
      result.set(NSCam::v1::Stereo::E_DUALCAM_JPEG_MTK_DEBUG_BUFFER);
    } else if (token.compare("mdm") == 0) {
      result.set(NSCam::v1::Stereo::E_DUALCAM_JPEG_MTK_BOKEH_METADATA);
    } else if (token.compare("rbi") == 0) {
      result.set(NSCam::v1::Stereo::E_DUALCAM_JPEG_RELIGHTING_BOKEH_IMAGE);
    } else {
      MY_LOGE("\"%s\" is not supported", token.c_str());
    }
  }

  if (isLogEnabled()) {
    std::string s = result.to_string();
    MY_LOGD("Callback list: %s(%s)", s.c_str(), value.c_str());
  }

  return result;
}

void StereoSettingProvider::setOISConfigStatus(const int32_t key,
                                               const MTK_OIS_INFO_T& oisInfo) {
  // No lock here since this guarantee to be happended in config time
  __oisConfigStatus.emplace(key, oisInfo);
  MY_LOGD("key:%d value:%s", key, oisInfo.toStr().c_str());
}

bool StereoSettingProvider::__setLogicalDeviceID(
    const int32_t logicalDeviceID) {
  const auto pCamProvider = NSCam::ILogicalCamInfoProvider::getInstance();
  const auto deviceCount = pCamProvider->queryNumberOfDevices();
  const auto sensorIDs = pCamProvider->getSensorIds(logicalDeviceID);
  // Check if logicalDeviceID is valid
  if (logicalDeviceID < 0 || logicalDeviceID > deviceCount ||
      sensorIDs.size() < 2) {
    MY_LOGW("Invalid logicalDeviceID(%d) sensorIDs(%zu)",
             logicalDeviceID, sensorIDs.size());
    return false;
  }

  const auto pName = pCamProvider->queryDriverName(logicalDeviceID);
  std::string s((pName) ? pName : "");

  MY_LOGI("%d", logicalDeviceID);

  // setLogicalDeviceID can only be happended in two cases:
  //   1. Launch stage (w/o setLogicalDeviceParam)
  //   2. Open stage (w setLogicalDeviceParam)
  const auto pKernel = GET_KERNEL();
  const auto pSenCom = GET_CUR_SEN_COM(logicalDeviceID);
  if (pSenCom == nullptr) {
    MY_LOGW("Invalid Sensor Combination: logicalDeviceID(%d) sensorIDs(%zu)",
             logicalDeviceID, sensorIDs.size());
    return false;
  }
  pKernel->logSettings();
  __logicalDeviceID = logicalDeviceID;

  // TuningKernel should be initialized after SettingKernel
  {
    const auto pTuning = StereoTuningProviderKernel::getInstance();
    pTuning->logSettings();
  }

  const auto &sensorSettings = pSenCom->sensorSettings;
  const size_t SETTING_SIZE = sensorSettings.size();
  std::ostringstream oss;
  if (SETTING_SIZE > 0) {
    oss << "Sensor settings(" << SETTING_SIZE << "): ";
    std::copy(sensorSettings.begin(), sensorSettings.end() - 1,
              std::ostream_iterator<void*>(oss, " "));
    oss << sensorSettings.back()
        << ", combination " << pSenCom
        << ", kernel "      << pKernel;
  } else {
    MY_LOGE("Cannot find any sensor setting for logical device ID %d",
            logicalDeviceID);
  }

  MY_LOGI(" %d(%s) %s", __logicalDeviceID, s.c_str(), oss.str().c_str());

  return true;
}

bool StereoSettingProvider::__bind() {
  // ACTIVATE singleton

  auto pFeFm = StereoHAL::IStereoFeFmSettingProvider::getInstance();
  auto pSize = IStereoSizeProvider::getInstance();

  MY_LOGI("[GET] pFeFm(%p) pSize(%p)",
           static_cast<void*>(pFeFm),
           static_cast<void*>(pSize));

  return pFeFm && pSize;
}

void StereoSettingProvider::__unbind() {
  // DEACTIVATE singleton

  StereoHAL::IStereoFeFmSettingProvider::getInstance()->reset();
  IStereoSizeProvider::getInstance()->reset();

  MY_LOGI("[RESET]");

  return;
}
