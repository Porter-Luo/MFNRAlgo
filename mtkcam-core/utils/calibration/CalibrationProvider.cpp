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

#define LOG_TAG "MtkCam/CalibrationProvider"

#include "utils/calibration/CalibrationProvider.h"

#include <stdint.h>
#include <sys/stat.h>  // For stat
#include <cmath>

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_common.h"
#include "mtkcam-interfaces/utils/calibration/CustomCalibrationConvertor.h"
#include "mtkcam-interfaces/utils/LogicalCam/ILogicalCamInfoProvider.h"
#include "mtkcam-interfaces/utils/json/MtkcamJSONConvertor.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_UTILITY);

#define EXTERN_EEPROM_PATH "/data/vendor/camera_dump/EEPROM_STEREO"
#define PROPERTY_DUMP_CAL "vendor.STEREO.dump_cal"
typedef MtkcamJSONData _JSON_TYPE;

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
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

namespace NSCam {
/******************************************************************************
 *
 ******************************************************************************/
NSCam::ICalibrationProvider* ICalibrationProvider::getInstance(
    int32_t const i4OpenId) {
  CalibrationProvider* p = new CalibrationProvider(i4OpenId);
  if (!p) {
    MY_LOGE("No Memory");
    return NULL;
  }
  //
  return p;
}

/******************************************************************************
 *
 ******************************************************************************/
CalibrationProvider::~CalibrationProvider() {
  _3rdPartyConvertor = nullptr;
  MY_LOGI("dtor, this:%p OpenId:%d", this, _queryParam.openId);
}

/******************************************************************************
 *
 ******************************************************************************/
CalibrationProvider::CalibrationProvider(int32_t const i4OpenId) {
  __init(i4OpenId);
  MY_LOGI("ctor, this:%p OpenId:%d", this, _queryParam.openId);
}

/******************************************************************************
 *
 ******************************************************************************/
bool CalibrationProvider::getCalibration(ENUM_CALIBRATION_FORMAT format,
                                         const float preCropRatio,
                                         CalibrationResult* result) const {
  if (result == nullptr) {
    return false;
  }

  if (E_CALIBRATION_GOOGLE_FORMAT == format) {
    if (_3rdPartyConvertor->convertToGoogleFormat(
            reinterpret_cast<CalibrationResultInGoogleFormat*>(result))) {
      MY_LOGD("[#%d] Convert calibration to Google format from 3rd party",
              _queryParam.openId);
      return true;
    } else if (__loadMTKCalibrationInGoogleFormat(
                   reinterpret_cast<CalibrationResultInGoogleFormat*>(
                       result))) {
      MY_LOGD("[#%d] Convert calibration to Google format from MTK",
              _queryParam.openId);
      return true;
    }
  } else if (E_CALIBRATION_MTK_FORMAT == format) {
    return __loadMTKCalibration(
        reinterpret_cast<CalibrationResultInMTKFormat*>(result), preCropRatio);
  }

  return false;
}

void getSatFovAlignParam(mtk::hal3a::sat_fov_align_param* param) {
  get_sat_fov_align_param(param);
}

std::vector<float> CalibrationProvider::getLensIntrinsicCalibrationBySpec(
    float physicalWidth, float physicalHeight, float focalLength,
    MSize sensorSize) const {
  std::vector<float> result;
  if (_mainSensorId < 0) {
    return result;
  }

  if (physicalWidth > 0 && physicalHeight > 0 && focalLength > 0 &&
      sensorSize.w > 0 && sensorSize.h > 0) {
    float physicalDiagonal =
        sqrt(physicalWidth * physicalWidth + physicalHeight * physicalHeight);

    float w = sensorSize.w;
    float h = sensorSize.h;
    float fovDiagonal = 2.0f * StereoHAL::radiansToDegree(atan(
                                   physicalDiagonal / (2.0f * focalLength)));
    float fovVertical =
        2.0f * StereoHAL::radiansToDegree(atan(sqrt(
                   pow(tan(StereoHAL::degreeToRadians(fovDiagonal / 2.0f)), 2) /
                   (1 + pow(w / h, 2)))));
    float fovHorizontal =
        2.0f *
        StereoHAL::radiansToDegree(
            atan(w / h * tan(StereoHAL::degreeToRadians(fovVertical / 2.0f))));

    float fx = w / (2 * tan(StereoHAL::degreeToRadians(fovHorizontal / 2.0f)));
    float fy = h / (2 * tan(StereoHAL::degreeToRadians(fovVertical / 2.0f)));

    MY_LOGD("Get FOV H:%.2f/V:%.2f(D:%.2f) for sensor %d, sensor size %dx%d, "
            "physical size %.2fx%.2f mm, focalLength %f mm, fx %f, fy %f",
            fovHorizontal, fovVertical, fovDiagonal, _queryParam.openId,
            sensorSize.w, sensorSize.h, physicalWidth, physicalHeight,
            focalLength, fx, fy);

    result = {fx, fy, w / 2.0f, h / 2.0f, 0};
  }

  return result;
}

/******************************************************************************
 *
 ******************************************************************************/
void CalibrationProvider::__init(int32_t const i4OpenId) {
  // Init _queryParam
  _queryParam.openId = i4OpenId;
  _mainSensorId = i4OpenId;

  _queryParam.physicalSensorIDs =
      ILogicalCamInfoProvider::getInstance()->getSensorIds(i4OpenId);

  for (auto& id : _queryParam.physicalSensorIDs) {
    auto pName =
        ILogicalCamInfoProvider::getInstance()->queryDriverName((MUINT32)id);
    std::string str((pName) ? pName : "");

    _queryParam.physicalSensorNames.push_back(str);
  }

  // Get logical device ID if possible
  IHalSensorList* pSensorList = IHalSensorList::get();
  if (pSensorList == nullptr) {
    MY_LOGE("Cannot get HAL sensor List");
    return;
  }
  const int SENSOR_COUNT = pSensorList->queryNumberOfSensors();
  std::vector<int> physicalSensorIDs;
  if (!pSensorList->isPhysicalDevice(_queryParam.openId)) {
    _logicalDeviceId = _queryParam.openId;
    _mainSensorId = _queryParam.physicalSensorIDs[0];
  } else {
    // Find if sensor exist in logical multicam
    const int DEVICE_COUNT =
        ILogicalCamInfoProvider::getInstance()->queryNumberOfDevices();
    for (auto deviceId = 0; deviceId < DEVICE_COUNT; ++deviceId) {
      if (pSensorList->isPhysicalDevice(deviceId))
        continue;
      physicalSensorIDs =
          ILogicalCamInfoProvider::getInstance()->getSensorIds(deviceId);
      auto iter = std::find(physicalSensorIDs.begin(), physicalSensorIDs.end(),
                            _mainSensorId);
      if (iter != physicalSensorIDs.end()) {
        _logicalDeviceId = deviceId;
        break;
      }
    }
  }
  MY_LOGD("OpenId(%d), logicalDeviceId(%d), mainSensorId(%d)",
          i4OpenId, _logicalDeviceId, _mainSensorId);
  _3rdPartyConvertor =
      std::make_shared<NSCalibrationConvertor::CustomCalibrationConvertor>(
          _queryParam);
}

/******************************************************************************
 *
 ******************************************************************************/
bool CalibrationProvider::__loadMTKCalibrationInGoogleFormat(
    CalibrationResultInGoogleFormat* result) const {
  if (result == nullptr) {
    MY_LOGE("Invalid result: NULL");
    return false;
  }

  return __loadMTKCalibrationInGoogleFormatFromFile(result) ||
         __loadMTKCalibrationInGoogleFormatFromSpec(result);
}

bool CalibrationProvider::__loadMTKCalibrationInGoogleFormatFromFile(
    CalibrationResultInGoogleFormat* result) const {
  if (_logicalDeviceId < 0) {
    // MY_LOGI("No need calibation data for sensor %d", _queryParam.openId);
    return false;
  }

  // Load from /sdcard/calibration.json
  const char* KEY_LENS_POSE_ROTATION = "android.lens.poseRotation";
  const char* KEY_LENS_POSE_TRANSLATION = "android.lens.poseTranslation";
  const char* KEY_LENS_INTRINSIC_CALIBRATION =
      "android.lens.instrinsicCalibration";
  const char* KEY_LENS_DISTORTION = "android.lens.distortion";

  _JSON_TYPE readJson;
  size_t retCount = 0;
  auto pConvertor = MtkcamJSONConvertor::createInstance();
  if (pConvertor->getJSONData(E_STEREO_CALIBRATION, readJson)) {
    // 1. Get key
    auto pName = ILogicalCamInfoProvider::getInstance()->queryDriverName(
        (MUINT32)_queryParam.openId);
    std::string name((pName) ? pName : "");
    // Remove prefix
    size_t prefixPos = name.find(SENSOR_DRVNAME_PREFIX);
    if (prefixPos != std::string::npos) {
      name.erase(prefixPos, SENSOR_DRVNAME_PREFIX.length());
    }

    std::string nameWithID =
        name + DELIMITER + std::to_string(_queryParam.openId);

    // 1. Query content by key
    if (MtkcamJSONData::HasMember(readJson, nameWithID) ||
        MtkcamJSONData::HasMember(readJson, name)) {
      const _JSON_TYPE& calibrationJson =
          MtkcamJSONData::HasMember(readJson, nameWithID) ? readJson[nameWithID]
                                                          : readJson[name];

      if (MtkcamJSONData::HasMember(calibrationJson, KEY_LENS_POSE_ROTATION)) {
        std::vector<float> poseRotation =
            calibrationJson[KEY_LENS_POSE_ROTATION].get<std::vector<float>>();
        if (poseRotation.size() == 4) {
          result->lensPoseRotation = std::move(poseRotation);
          retCount++;
        } else {
          MY_LOGE("Invalid size for %s, expect 4, get %zu",
                  KEY_LENS_POSE_ROTATION, poseRotation.size());
        }
      } else {
        MY_LOGD("%s is not given", KEY_LENS_POSE_ROTATION);
      }

      if (MtkcamJSONData::HasMember(calibrationJson,
                                    KEY_LENS_POSE_TRANSLATION)) {
        std::vector<float> poseTranslation =
            calibrationJson[KEY_LENS_POSE_TRANSLATION]
                .get<std::vector<float>>();
        if (poseTranslation.size() == 3) {
          result->lensPoseTranslation = std::move(poseTranslation);
          retCount++;
        } else {
          MY_LOGE("Invalid size for %s, expect 3, get %zu",
                  KEY_LENS_POSE_TRANSLATION, poseTranslation.size());
        }
      } else {
        MY_LOGD("%s is not given", KEY_LENS_POSE_TRANSLATION);
      }

      if (MtkcamJSONData::HasMember(calibrationJson,
                                    KEY_LENS_INTRINSIC_CALIBRATION)) {
        std::vector<float> intrinsicCalibration =
            calibrationJson[KEY_LENS_INTRINSIC_CALIBRATION]
                .get<std::vector<float>>();
        if (intrinsicCalibration.size() == 5) {
          result->lensIntrinsicCalibration = std::move(intrinsicCalibration);
          retCount++;
        } else {
          MY_LOGE("Invalid size for %s, expect 5, get %zu",
                  KEY_LENS_INTRINSIC_CALIBRATION, intrinsicCalibration.size());
        }
      } else {
        MY_LOGD("%s is not given", KEY_LENS_INTRINSIC_CALIBRATION);
      }

      if (MtkcamJSONData::HasMember(calibrationJson, KEY_LENS_DISTORTION)) {
        std::vector<float> distorion =
            calibrationJson[KEY_LENS_DISTORTION].get<std::vector<float>>();
        std::pair<int, int> range = {5, 6};
        if (distorion.size() >= range.first &&
            distorion.size() <= range.second) {
          result->lensDistortion = std::move(distorion);
          retCount++;
        } else {
          MY_LOGE("Invalid size for %s, expect %d ~ %d, get %zu",
                  KEY_LENS_DISTORTION, range.first, range.second,
                  distorion.size());
        }
      } else {
        MY_LOGD("%s is not given", KEY_LENS_DISTORTION);
      }
    } else {
      MY_LOGD("%s not found in %s or %s", name.c_str(),
              STEREO_CALIBRATION_FILE_SDCARD_PATH,
              STEREO_CALIBRATION_FILE_VENDOR_PATH);
    }
  }

  return (retCount == 4);
}

bool CalibrationProvider::__loadMTKCalibrationInGoogleFormatFromSpec(
    CalibrationResultInGoogleFormat* result) const {
  // Fill calibration data by sensor & module spec
  if (_logicalDeviceId < 0) {
    MY_LOGI("No need calibation data for sensor %d", _queryParam.openId);
    return false;
  }

  if (result->lensPoseRotation.size() == 0) {
    NSCam::IHalSensorList* pSensorList = NSCam::IHalSensorList::get();
    if (NULL == pSensorList) {
      MY_LOGE("Cannot get sensor list");
      return false;
    }

    NSCam::SensorStaticInfo sensorStaticInfo;
    ::memset(&sensorStaticInfo, 0, sizeof(sensorStaticInfo));
    int sensorDevIndex =
        pSensorList->querySensorDevIdx(_queryParam.physicalSensorIDs[0]);
    pSensorList->querySensorStaticInfo(sensorDevIndex, &sensorStaticInfo);

    if (sensorStaticInfo.facingDirection == 0) {
      switch (sensorStaticInfo.orientationAngle) {
        case 0:
        default:
          result->lensPoseRotation = {1, 0, 0, 0};
          break;
        case 180:
          result->lensPoseRotation = {0, 1, 0, 0};
          break;
      }
    } else {
      float w = cos(M_PI / 4.0f);
      switch (sensorStaticInfo.orientationAngle) {
        case 90:
          result->lensPoseRotation = {0, 0, w, -w};
          break;
        case 270:
        default:
          result->lensPoseRotation = {0, 0, w, w};
          break;
      }
    }
  }

  if (result->lensPoseTranslation.size() == 0) {
    result->lensPoseTranslation.resize(3, 0.0f);
  }

  // lensIntrinsicCalibration will be deciced later by
  // getLensIntrinsicCalibrationBySpec

  if (result->lensDistortion.size() == 0) {
    result->lensDistortion = {1e-3, 0, 0, 0, 0};
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool CalibrationProvider::__loadMTKCalibration(
    CalibrationResultInMTKFormat* result,
    const float preCropRatio) const {
  bool isSucceed = (__loadMTKCalibrationFromFile(result) ||
                    __loadMTKCalibrationFrom3rdParty(result, preCropRatio));

  if (isSucceed &&
      NSCam::Utils::Properties::property_get_bool(PROPERTY_DUMP_CAL, false)) {
    FILE* eepromFile = fopen(EXTERN_EEPROM_PATH, "wb+");
    if (eepromFile) {
      size_t writeSize =
          fwrite(result->calibration, 1, CAM_CAL_Stereo_Data_SIZE, eepromFile);
      if (writeSize != CAM_CAL_Stereo_Data_SIZE) {
        MY_LOGE("Write %s failed, write size %zu", EXTERN_EEPROM_PATH,
                writeSize);
      }
      if (!fclose(eepromFile)) {
        MY_LOGE("Close %s failed", EXTERN_EEPROM_PATH);
      }
      eepromFile = NULL;
    } else {
      MY_LOGE("Cannot open %s", EXTERN_EEPROM_PATH);
    }
  }

  return isSucceed;
}
/******************************************************************************
 *
 ******************************************************************************/
bool CalibrationProvider::__loadMTKCalibrationFromFile(
    CalibrationResultInMTKFormat* result) const {
  struct stat st;
  bool ret = true;
  if (!stat(EXTERN_EEPROM_PATH, &st) && st.st_size > 0) {
    FILE* eepromFile = fopen(EXTERN_EEPROM_PATH, "r");
    if (eepromFile) {
      if (st.st_size == CAM_CAL_Stereo_Data_SIZE) {
        MY_LOGI("Read MTK calibration from %s", EXTERN_EEPROM_PATH);
        result->size =
            fread(result->calibration, 1, CAM_CAL_Stereo_Data_SIZE, eepromFile);
        if (result->size < CAM_CAL_Stereo_Data_SIZE) {
          MY_LOGE("Incorrect calibration size, read %zu, expect %d",
                  result->size, CAM_CAL_Stereo_Data_SIZE);
          result->size = 0;
          ret = false;
        } else {
          result->source = E_MTK_CALIBRATION_SOURCE_EXTERNAL;
        }
      } else if (st.st_size < CAM_CAL_Stereo_Data_SIZE) {
        result->size = fread(result->calibration, 1, st.st_size, eepromFile);
        if (result->size != st.st_size) {
          MY_LOGE("Read calibration data size %zu is differ to file size %llu",
                  result->size, static_cast<uint64_t>(st.st_size));
          result->size = 0;
          ret = false;
        } else {
          result->source = E_MTK_CALIBRATION_SOURCE_3RDPARTY;
          MY_LOGI("Read %zu bytes 3rd party calibration from %s", result->size,
                  EXTERN_EEPROM_PATH);
        }
      } else {
        MY_LOGE("Calibration file size %llu exceeds max size %d",
                static_cast<uint64_t>(st.st_size), CAM_CAL_Stereo_Data_SIZE);
        result->size = 0;
        ret = false;
      }

      MY_LOGE_IF(fclose(eepromFile), "Close failed");
      eepromFile = NULL;
    } else {
      MY_LOGE("Cannot open %s", EXTERN_EEPROM_PATH);
      ret = false;
    }
  } else {
    ret = false;
  }

  return ret;
}
/******************************************************************************
 *
 ******************************************************************************/
bool CalibrationProvider::__loadMTKCalibrationFrom3rdParty(
    CalibrationResultInMTKFormat* result,
    const float preCropRatio) const {
  if (_3rdPartyConvertor->convertToMTKFormat(result, preCropRatio)) {
    MY_LOGI("Read calibration from 3rd party");
    result->source = E_MTK_CALIBRATION_SOURCE_3RDPARTY;
    return true;
  }

  return false;
}

};  // namespace NSCam
