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
/* MediaTek Inc. (C) 2019. All rights reserved.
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
#define LOG_TAG "StereoSizeProvider"

#include "internal/stereo_size_provider_imp.h"

#include <MTKVideoAIDepth.h>

#include <math.h>
#include <algorithm>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "mtkcam-core/feature/vsdof/utils/ProfileUtil.h"
#include "mtkcam-core/feature/vsdof/utils/stereo_crop_util.h"
#include "mtkcam-core/feature/vsdof/providers/tuning_provider/stereo_tuning_provider.h"
#include "mtkcam-interfaces/feature/stereo/StereoPlatform.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/hw/camsys/P1_dma.h"
#include "mtkcam-interfaces/def/ImageDesc.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "internal/kernel/stereo_setting_provider_kernel.h"
#include "internal/def/base_size.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MULTICAM_PROVIDER);

using NSCam::v1::Stereo::STEREOPlatform;
using StereoHAL::CropUtil;
using StereoHAL::E_KEEP_HEIGHT;
using StereoHAL::E_KEEP_WIDTH;
using StereoHAL::ENUM_IMAGE_RATIO_ALIGNMENT;
using StereoHAL::ENUM_STEREO_SCENARIO;
using StereoHAL::ENUM_STEREO_SENSOR;
using StereoHAL::eSTEREO_SCENARIO_PREVIEW;
using StereoHAL::eSTEREO_SCENARIO_RECORD;
using StereoHAL::eSTEREO_SENSOR_MAIN1;
using StereoHAL::eSTEREO_SENSOR_MAIN2;
using StereoHAL::eSTEREO_SENSOR_UNKNOWN;
using StereoHAL::MPOINT_ZERO;
using StereoHAL::MSIZE_ZERO;
using StereoHAL::STEREO_IMAGE_RATIO_T;
using StereoHAL::StereoArea;

#undef __func__
#define __func__ __FUNCTION__

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s]" fmt, __func__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt, __func__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s] %s ERROR(%5d):" fmt, __func__, __FILE__, __LINE__, ##arg)
#define MY_LOGD_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGD(arg);                \
  }

bool __getSensorCropWinInfo(int sensorID,
                            int sensorScenario,
                            SensorCropWinInfo& rSensorCropInfo) {
  // Prepare sensor hal
  NSCam::IHalSensorList* pSensorList = NSCam::IHalSensorList::get();
  if (NULL == pSensorList) {
    MY_LOGE("Cannot get sensor list");
    return false;
  }

  int sensorDevIndex = pSensorList->querySensorDevIdx(sensorID);
  NSCam::IHalSensor* pIHalSensor = pSensorList->createSensor(LOG_TAG, sensorID);
  if (NULL == pIHalSensor) {
    MY_LOGE("Cannot get hal sensor of sensor %d", sensorID);
    return false;
  }

  // Get sensor crop win info
  int err = pIHalSensor->sendCommand(
      sensorDevIndex, NSCam::SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO,
      (MUINTPTR)&sensorScenario, (MUINTPTR)&rSensorCropInfo, 0);
  pIHalSensor->destroyInstance(LOG_TAG);

  if (err) {
    MY_LOGE("Cannot get sensor crop win info of sensor %d, sensor scenario %d",
            sensorID, sensorScenario);
    return false;
  }

  return true;
}

#define IS_CACHED (true)

IStereoSizeProvider* IStereoSizeProvider::getInstance() {
  static StereoSizeProviderImp size;
  return &size;
}

StereoSizeProviderImp::StereoSizeProviderImp()
    : __LOG_ENABLED(StereoSettingProvider::isLogEnabled()),
      __DUMP_ENABLED(StereoHAL::GETPROP("vendor.STEREO.dump.gensize") == 1),
      __4K_ENABLED((StereoHAL::GETPROP("vendor.camera.stereo.enable.4k") == 1)
                      || STEREOPlatform::getInstance()->hasVideoBokeh4K()),
      __fastLogger(NSCam::Utils::ULog::MOD_MULTICAM_PROVIDER,
                   LOG_TAG,
                   PROPERTY_ENABLE_LOG) {
  __fastLogger.setSingleLineMode(false);
  MY_LOGI("ctor, this:%p", this);
}

StereoSizeProviderImp::~StereoSizeProviderImp() {
  MY_LOGI("dtor, this:%p", this);
}

void StereoSizeProviderImp::reset() {
  __fastLogger.updateLogStatus();

  // TODO(MTK): consider race condition here
  __p1YuvSize = NSCam::MSize(0, 0);

  __baseSizeMap.clear();
  __customizedSize.clear();

  __genSizeMap.clear();

  __activeCropMap.clear();

  MY_LOGI("this:%p", this);
}

std::string IStereoSizeProvider::P1SizeQueryParam::toString() const {
  int senID = StereoSettingProvider::sensorEnumToId(sensor, previewCropRatio);

  std::ostringstream oss;
  oss << "Sensor "       << toStereoSensorStr(sensor) << "(" << senID << ") "
      << "Port("         << toStereoDmaPortStr(dmaPort)               << ") "
      << "Format(0x"     << std::hex << format << std::dec            << ") "
      << "Scenario("     << toStereoScenarioStr(scenario)             << ") "
      << "Ratio "        << std::setprecision(3)
                         << previewCropRatio
      << "("             << std::setprecision(3)
                         << 1.0f / previewCropRatio                   << "X) "
      << "main1RrzInfo(" << main1RrzInfo.toStr()                      << ") "
      << "main2RrzInfo(" << main2RrzInfo.toStr()                      << ")";

  return oss.str();
}

std::string IStereoSizeProvider::P1SizeResult::toString() const {
  std::ostringstream oss;
  oss << "Tg("      << tgCropRect.p.x << ", "
                    << tgCropRect.p.y << ", "
                    << tgCropRect.s.w << ", "
                    << tgCropRect.s.h << ") "
      << "OutSize(" << outSize.w      << ", "
                    << outSize.h      << ") "
      << "Stride("  << strideInBytes  << ")";
  return oss.str();
}

bool StereoSizeProviderImp::getPass1Size(P1SizeQueryParam param,
                                         NSCam::MRect& tgCropRect,
                                         NSCam::MSize& outSize,
                                         MUINT32& strideInBytes) {
  P1SizeResult result;
  bool isSuccess = getPass1Size(param, result);
  tgCropRect = result.tgCropRect;
  outSize = result.outSize;
  strideInBytes = result.strideInBytes;
  return isSuccess;
}

bool StereoSizeProviderImp::getPass1Size(P1SizeQueryParam param,
                                         P1SizeResult& output) {
  if (param.previewCropRatio <= 0 || param.previewCropRatio > 1) {
    param.previewCropRatio = 1.0f;
  }
  float basePreviewCropRatio = StereoSettingProvider::getBasePreviewCropRatio(
                                 param.previewCropRatio);
  STEREO_KERNEL_GEN_SIZE_INIT_OUT_STRUCT* pGenSize = nullptr;
  const auto status = _getSizeQueryTemplate(pGenSize, basePreviewCropRatio);
  // Error-Handling when exception happened
  if (status != ENUM_GENSIZE_STATUS::E_GET_GENSIZE_SUCCESS) {
    // Force full-fov crop to prevent crop error
    param.previewCropRatio = basePreviewCropRatio;
  }

  auto printSize = [&](const bool isCached) {
    std::ostringstream oss;
    if (isCached) {
      oss << "(Cached)";
    } else {
      oss << "(New)";
    }
    oss << " result of " << param.toString()           << ":"
        << " Status("    << toGenSizeStatusStr(status) << "), "
        << output.toString();

// For printing
#ifdef __func__
#undef __func__
#endif
#define __func__ "getPass1Size"
    MY_LOGD("%s", oss.str().c_str());
#undef __func__
  };

  /****************************************************************************/
  /* Pure-3rd Party Flow ALWAYS follow Full-Fov Crop                          */
  /****************************************************************************/
  /****************************************************************************/
  /* MTK DEPTH Flow must ALWAYS follow Fov-Crop and Aspect-Ratio Crop         */
  /****************************************************************************/
  STEREO_KERNEL_GEN_SIZE_PROC_OUT_STRUCT vsdofSizeOut;
  STEREO_KERNEL_GEN_SIZE_PROC_IN_STRUCT vsdofSizeParam;
  (void) std::memset(&vsdofSizeOut, 0, sizeof(vsdofSizeOut));
  (void) std::memset(&vsdofSizeParam, 0, sizeof(vsdofSizeParam));
  vsdofSizeParam.zoom_ratio = basePreviewCropRatio / param.previewCropRatio;

#define SET_IN_DMA(field, value)                      \
  vsdofSizeParam.field.offset_x = value.dmaCrop.p.x;  \
  vsdofSizeParam.field.offset_y = value.dmaCrop.p.y;  \
  vsdofSizeParam.field.usage_w  = value.dmaCrop.s.w;  \
  vsdofSizeParam.field.usage_h  = value.dmaCrop.s.h;  \
  vsdofSizeParam.field.out_w    = value.outSize.w;    \
  vsdofSizeParam.field.out_h    = value.outSize.h;    \

  SET_IN_DMA(p1_main, param.main1RrzInfo);
  SET_IN_DMA(p1_auxi, param.main2RrzInfo);
#undef SET_IN_DMA

  auto ret = GenSizeProc(vsdofSizeOut, vsdofSizeParam, *pGenSize);
  if (ret != GEN_SIZE_PASS) {
    showErrorLog(ret, *pGenSize);
    return false;
  }

#define FETCH_CROP_WIN(field)                           \
  output.tgCropRect.p.x = 0;                            \
  output.tgCropRect.p.y = 0;                            \
  output.tgCropRect.s.w = vsdofSizeOut.field.in_w;      \
  output.tgCropRect.s.h = vsdofSizeOut.field.in_h;      \
  output.outSize.w      = vsdofSizeOut.field.in_w;      \
  output.outSize.h      = vsdofSizeOut.field.in_h;

  if (param.sensor == eSTEREO_SENSOR_MAIN1) {
    FETCH_CROP_WIN(rrz_zoom_main);
  } else {
    FETCH_CROP_WIN(rrz_zoom_auxi);
  }
#undef FETCH_CROP_WIN
  if (StereoSettingProvider::is3rdParty(param.scenario) &&
      STEREO_DMA_PORT::FULL_RAW == param.dmaPort) {
    printSize(false);
    return true;
  }

#define FETCH_CROP(field)                               \
  output.tgCropRect.p.x = vsdofSizeOut.field.offset_x;  \
  output.tgCropRect.p.y = vsdofSizeOut.field.offset_y;  \
  output.tgCropRect.s.w = vsdofSizeOut.field.usage_w;   \
  output.tgCropRect.s.h = vsdofSizeOut.field.usage_h;   \

  if (STEREO_DMA_PORT::RZ_TRAW == param.dmaPort) {
    if (param.sensor == eSTEREO_SENSOR_MAIN1) {
      FETCH_CROP(traw_main);
    } else {
      FETCH_CROP(traw_auxi);
    }
  } else if (STEREO_DMA_PORT::RZ_WPE == param.dmaPort) {
    if (param.sensor == eSTEREO_SENSOR_MAIN1) {
      FETCH_CROP(wpe_main_fe_b);
    } else {
      FETCH_CROP(wpe_auxi_fe_b);
    }
  } else {
    if (param.sensor == eSTEREO_SENSOR_MAIN1) {
      FETCH_CROP(rrz_zoom_main);
    } else {
      FETCH_CROP(rrz_zoom_auxi);
    }
  }
#undef FETCH_CROP

  if (STEREO_DMA_PORT::YUV_R1 == param.dmaPort) {
    if (param.sensor == eSTEREO_SENSOR_MAIN1) {
      output.outSize.w = vsdofSizeOut.rrz_zoom_main.out_w;
      output.outSize.h = vsdofSizeOut.rrz_zoom_main.out_h;
    } else {
      output.outSize.w = vsdofSizeOut.rrz_zoom_auxi.out_w;
      output.outSize.h = vsdofSizeOut.rrz_zoom_auxi.out_h;
    }
  } else if (STEREO_DMA_PORT::FE == param.dmaPort) {
    if (param.sensor == eSTEREO_SENSOR_MAIN1) {
      output.outSize.w = pGenSize->main.p1.fe_w;
      output.outSize.h = pGenSize->main.p1.fe_h;
    } else {
      output.outSize.w = pGenSize->auxi.p1.fe_w;
      output.outSize.h = pGenSize->auxi.p1.fe_h;
    }
  } else if (STEREO_DMA_PORT::RZ_TRAW == param.dmaPort) {
    if (param.sensor == eSTEREO_SENSOR_MAIN1) {
      output.outSize.w = vsdofSizeOut.traw_main.out_w;
      output.outSize.h = vsdofSizeOut.traw_main.out_h;
    } else {
      output.outSize.w = vsdofSizeOut.traw_auxi.out_w;
      output.outSize.h = vsdofSizeOut.traw_auxi.out_h;
    }
  } else if (STEREO_DMA_PORT::RZ_WPE == param.dmaPort) {
    if (param.sensor == eSTEREO_SENSOR_MAIN1) {
      output.outSize.w = vsdofSizeOut.wpe_main_fe_b.rot_w;
      output.outSize.h = vsdofSizeOut.wpe_main_fe_b.rot_h;
    } else {
      output.outSize.w = vsdofSizeOut.wpe_auxi_fe_b.rot_w;
      output.outSize.h = vsdofSizeOut.wpe_auxi_fe_b.rot_h;
    }
  } else if (STEREO_DMA_PORT::DEPTH == param.dmaPort) {
    if (param.sensor == eSTEREO_SENSOR_MAIN1) {
      output.outSize.w = pGenSize->main.p1.depth_w;
      output.outSize.h = pGenSize->main.p1.depth_h;
    } else {
      output.outSize.w = pGenSize->auxi.p1.depth_w;
      output.outSize.h = pGenSize->auxi.p1.depth_h;
    }
  } else if (STEREO_DMA_PORT::FULL_RAW == param.dmaPort) {
    NSCam::MRect _outputRect(output.outSize.w, output.outSize.h);
    CropUtil::cropRectByImageRatio(_outputRect, param.imageRatio);
    //
    StereoHAL::applyNAlign(2, _outputRect.s.w);
    StereoHAL::applyNAlign(2, _outputRect.s.h);
    output.outSize = _outputRect.size();
  }

  // Error-Handling invalid crop and size
  if (output.tgCropRect.p.x < 0 || output.tgCropRect.p.y < 0 ||
      output.tgCropRect.s.w < 0 || output.tgCropRect.s.h < 0) {
    output.tgCropRect.p.x = 0;
    output.tgCropRect.p.y = 0;
    output.tgCropRect.s.w = MAGIC_SIZE.w;
    output.tgCropRect.s.h = MAGIC_SIZE.h;
  }
  if (output.outSize.w == 0 || output.outSize.h == 0) {
    output.outSize.w = MAGIC_SIZE.w;
    output.outSize.h = MAGIC_SIZE.h;
  }

  printSize(false);

  return true;
}

bool StereoSizeProviderImp::getPass1ActiveArrayCrop(const int32_t SENSOR_INDEX,
                                                    NSCam::MRect& cropRect,
                                                    bool isCropNeeded,
                                                    float previewCropRatio) {
  ENUM_STEREO_SENSOR sensor =
      StereoSettingProvider::sensorIdToEnum(SENSOR_INDEX, previewCropRatio);
  if (sensor == eSTEREO_SENSOR_UNKNOWN) {
    return false;
  }

  return getPass1ActiveArrayCrop(sensor, cropRect, isCropNeeded,
                                 previewCropRatio);
}

bool StereoSizeProviderImp::getPass1ActiveArrayCrop(ENUM_STEREO_SENSOR sensor,
                                                    NSCam::MRect& cropRect,
                                                    bool isCropNeeded,
                                                    float previewCropRatio) {
  enum {
    SENSOR_BITS = 4,  // Up to 16 sensors in a logical device
    NEED_CROP_BITS = 1,
    ZOOM_RATIO_BITS = 10,  // 0.xxx * 1000 ->XXX
  };

  // SENSOR_BITS
  SIZE_KEY_TYPE key = sensor;
  int shiftBits = SENSOR_BITS;

  // NEED_CROP_BIT
  key |= isCropNeeded << shiftBits;
  shiftBits += NEED_CROP_BITS;

  // Zoom Ratio
  int zoomRatio = static_cast<int>(previewCropRatio * 1000) & 0x3FF;
  key |= zoomRatio << shiftBits;
  shiftBits += ZOOM_RATIO_BITS;

  // Prepare sensor hal
  int32_t sensorId =
      StereoSettingProvider::sensorEnumToId(sensor, previewCropRatio);
  if (sensorId < 0) {
    return false;
  }

  STEREO_IMAGE_RATIO_T imageRatio = StereoSettingProvider::imageRatio();
  auto printSize = [&](const bool isCached) {
// For printing
#ifdef __func__
#undef __func__
#endif
#define __func__ "getPass1ActiveArrayCrop"
    MY_LOGD(
        "Active domain for main%d(%d): offset (%d, %d), size %dx%d, ratio %s, "
        "is crop %d, preview crop ratio %.2f(cache %d)",
        sensor, sensorId, cropRect.p.x, cropRect.p.y, cropRect.s.w,
        cropRect.s.h, (const char*)imageRatio, isCropNeeded, previewCropRatio,
        isCached);
#undef __func__
  };

  {
    std::lock_guard<std::mutex> lock(__activeCropLock);
    auto iter = __activeCropMap.find(key);
    if (iter != __activeCropMap.end()) {
      cropRect = iter->second;
      printSize(IS_CACHED);
      return true;
    }
  }

  if (cropRect.s == MSIZE_ZERO && cropRect.p == MPOINT_ZERO) {
    // Prepare sensor static info
    NSCam::IHalSensorList* pSensorList = NSCam::IHalSensorList::get();
    if (NULL == pSensorList) {
      return false;
    }
    NSCam::SensorStaticInfo sensorStaticInfo;
    auto _p = std::memset(&sensorStaticInfo, 0, sizeof(sensorStaticInfo));
    int sensorDevIndex = pSensorList->querySensorDevIdx(sensorId);
    pSensorList->querySensorStaticInfo(sensorDevIndex, &sensorStaticInfo);

    cropRect.p = MPOINT_ZERO;

    SensorCropWinInfo rSensorCropInfo;
    const auto k_sensor_scen =
      StereoSettingProvider::getCurrentSensorScenario(sensor, previewCropRatio);
    if (__getSensorCropWinInfo(sensorId, k_sensor_scen, rSensorCropInfo)) {
      // cropRect.s = MSize(rSensorCropInfo.full_w, rSensorCropInfo.full_h);
      cropRect.s =
          NSCam::MSize(rSensorCropInfo.w2_tg_size, rSensorCropInfo.h2_tg_size);
    }
  }

  if (isCropNeeded) {
    // Use preview to query since capture should align preview's setting
    if (StereoSettingProvider::is3rdParty(eSTEREO_SCENARIO_PREVIEW)) {
      CropUtil::cropRectByImageRatio(cropRect, imageRatio);
    } else {
      __cropRectByFOVCropAndImageRatio(sensor, imageRatio, previewCropRatio,
                                       cropRect);
    }
  }

  {
    std::lock_guard<std::mutex> lock(__activeCropLock);
    __activeCropMap[key] = cropRect;
  }

  printSize(!IS_CACHED);
  return true;
}

float StereoSizeProviderImp::getVSDoFMinPass1CropRatio(
    const float ratio) {
  STEREO_KERNEL_GEN_SIZE_INIT_OUT_STRUCT* pGenSize = nullptr;
  const auto status = _getSizeQueryTemplate(
      pGenSize, StereoSettingProvider::getBasePreviewCropRatio(ratio));
  if (pGenSize != nullptr && pGenSize->zoom_constraint != 0) {
    return 1.0f / pGenSize->zoom_constraint;
  }
  return 1.0f;
}

std::string IStereoSizeProvider::BufferSizeQueryParam::toString() const {
  std::ostringstream oss;
  oss << "Stage("       << STEREO_BUFFER_NAMES[static_cast<size_t>(eName)]
      << ") "
      << "Scenario("    << toStereoScenarioStr(eScenario) << ") "
      << "PvCropRatio(" << previewCropRatio << ") "
      << "Slant("       << withSlantRotation << ") "
      << "ImageRatio("  << (const char*)imageRatio << ") "
      << "Feature("     << StereoHAL::featureModeToStrings(featureMode).c_str()
      << ")";

  return oss.str();
}

StereoArea StereoSizeProviderImp::getBufferSize(
    const ENUM_BUFFER_NAME eName,
    const ENUM_STEREO_SCENARIO eScenario,
    const bool withSlantRotation,
    const float previewCropRatio) {
  return getBufferSize({eName, eScenario, withSlantRotation, previewCropRatio});
}

StereoArea StereoSizeProviderImp::getBufferSize(
    const BufferSizeQueryParam param) {
  StereoArea result = __getBufferSize(param);

  MY_LOGD("(New) %s: size %dx%d, padding %dx%d, startPt (%d, %d)",
          param.toString().c_str(),
          result.size.w, result.size.h,
          result.padding.w, result.padding.h,
          result.startPt.x, result.startPt.y);

  return result;
}

NSCam::MSize StereoSizeProviderImp::getVSDoFDepthSize() {
  StereoArea depthmapSize;

  BaseSizeQueryParam query(STEREO_AREA_WO_PADDING, STEREO_AREA_W_ROTATE);
  depthmapSize = __getBaseSize(query);

  // WPE width has 64 alignment
  depthmapSize.size.w &= ~0x3F;

  return depthmapSize;
}

NSCam::MSize StereoSizeProviderImp::thirdPartyDepthmapSize(
    const STEREO_IMAGE_RATIO_T ratio,
    const ENUM_STEREO_SCENARIO scenario) const {
  NSCam::MSize depthmapSize;
  // default
  int m, n;
  ratio.MToN(m, n);
  if (0 == depthmapSize.w || 0 == depthmapSize.h) {
    StereoArea area(480, 360);
    if (m * 3 / 4 >= n) {
      area.applyRatio(ratio, E_KEEP_WIDTH);
    } else {
      area.applyRatio(ratio, E_KEEP_HEIGHT);
    }
    depthmapSize = area.size;
  }

  MY_LOGD("Scenario(%s) Size for %s: %dx%d",
          toStereoScenarioStr(scenario).c_str(), (const char*)ratio,
          depthmapSize.w, depthmapSize.h);

  return depthmapSize;
}

// TODO(MTK): consider FHD and 4K (platform ability)
// e.g., 480*270 and 960*540
std::vector<NSCam::MSize> StereoSizeProviderImp::getMtkDepthmapSizes(
    const std::vector<NSCam::MSize>& previewSizes) {
  BaseSizeQueryParam query(STEREO_AREA_WO_PADDING, STEREO_AREA_W_ROTATE);

  std::unordered_map<STEREO_IMAGE_RATIO_T, NSCam::MSize> depthmapSizes;
  STEREO_IMAGE_RATIO_T ratio;
  NSCam::MSize size;

  for (const auto& pvSize : previewSizes) {
    if (pvSize.w < 480) {
      MY_LOGD("Ignore small YUV size %dx%d", pvSize.w, pvSize.h);
      continue;
    }

    ratio = StereoHAL::STEREO_IMAGE_RATIO_T(pvSize);
    if (depthmapSizes.find(ratio) == depthmapSizes.end()) {
      query.imageRatio = ratio;
      query.previewSize = pvSize;
      size = __getBaseSize(query);

      depthmapSizes.emplace(ratio, size);

      MY_LOGD("Add cam %d depthmap size %dx%d for %s(%dx%d)",
              StereoSettingProvider::getLogicalDeviceID(), size.w, size.h,
              (const char*)ratio, pvSize.w, pvSize.h);
    }
  }

  std::vector<NSCam::MSize> result;
  for (auto& n : depthmapSizes) {
    result.push_back(n.second);
  }
  return result;
}

std::vector<NSCam::MSize> StereoSizeProviderImp::getBokehVideoSizes(
    const std::vector<NSCam::MSize>& videoSizes) {
  std::vector<NSCam::MSize> result;
  if (!videoSizes.empty()) {
    for (const auto& size : videoSizes) {
      if (__4K_ENABLED) {
        if (size.h >= 720 && size.h <= 2176) {
          result.push_back(size);
        }
      } else {
        if (size.h >= 720 && size.h <= 1088) {
          result.push_back(size);
        }
      }
    }
  } else {
    result.push_back({1280, 720});
  }

  return result;
}

StereoArea StereoSizeProviderImp::__getBaseSize(const BaseSizeQueryParam& c) {
  StereoArea area = getBaseSizeSafe(c.previewSize,
                                    c.scenario == eSTEREO_SCENARIO_RECORD,
                                    StereoHAL::isSlant(c.moduleRotation));

  STEREO_IMAGE_RATIO_T imageRatio = c.imageRatio;
  // override base size if customized size-config is set
  if (!getCustomziedSize(imageRatio, area)) {
    auto iter = __baseSizeMap.find(imageRatio);
    if (iter != __baseSizeMap.end()) {
      area = iter->second;
    } else {
      int m, n;
      imageRatio.MToN(m, n);

      ENUM_IMAGE_RATIO_ALIGNMENT alignment = E_KEEP_WIDTH;
      if (E_KEEP_WIDTH == alignment) {
        if (m * 3 / 4 < n) {
          alignment = E_KEEP_HEIGHT;
        }
      }
      area.applyRatio(imageRatio, alignment);

      const NSCam::MSize pvSize = c.previewSize;
      if (area.size.w > pvSize.w || area.size.h > pvSize.h) {
        MY_LOGD("Base size changes to preview size %dx%d", pvSize.w, pvSize.h);
        area.size = pvSize;
      }

      area.rotatedByModule(ROTATE_WO_SLANT);

      NSCam::MSize contentSize = area.contentSize();

      // width needs 64 aligned
      StereoHAL::applyNAlignRounding(64, contentSize.w);

      // height needs 32 aligned
      contentSize.h = contentSize.w * n / m;
      StereoHAL::applyNAlignRounding(32, contentSize.h);

      area.size = area.padding + contentSize;

      __baseSizeMap.emplace(imageRatio, area);

      area.print(NSCam::Utils::ULog::MOD_MULTICAM_PROVIDER, LOG_TAG,
                 "BaseSize(%s)", (const char*)imageRatio);
    }
  }

  if (!c.hasPadding) {
    area.removePadding();
  }

  return area;
}

float StereoSizeProviderImp::__getFOVCropRatio(ENUM_STEREO_SENSOR sensor,
                                               float previewCropRatio) {
  switch (sensor) {
    case eSTEREO_SENSOR_MAIN1:
    case eSTEREO_SENSOR_MAIN2:
      return StereoSettingProvider::getMain1FOVCropRatio(previewCropRatio);
    default:
      return 1.0f;
  }
}

void StereoSizeProviderImp::__cropRectByFOVCropAndImageRatio(
    ENUM_STEREO_SENSOR sensor,
    STEREO_IMAGE_RATIO_T imageRatio,
    float previewCropRatio,
    NSCam::MRect& rect) {
  NSCam::MSize oriSize = rect.s;
  float CROP_RATIO = __getFOVCropRatio(sensor, previewCropRatio);
  if (CROP_RATIO < 1.0f && CROP_RATIO > 0.0f) {
    CropUtil::cropRectByFOV(rect, CROP_RATIO);
    MY_LOGD_IF(__LOG_ENABLED,
               "Crop TG by FOV ratio %.2f, result: tg (%d, %d) %dx%d",
               CROP_RATIO, rect.p.x, rect.p.y, rect.s.w, rect.s.h);
  }

  CropUtil::cropRectByImageRatio(rect, imageRatio);
  // Apply 2 align to content and prevent to expand
  StereoHAL::applyNAlign(2, rect.s.w);
  StereoHAL::applyNAlign(2, rect.s.h);
  rect.s.w = std::min(rect.s.w, oriSize.w);
  rect.s.h = std::min(rect.s.h, oriSize.h);
  MY_LOGD_IF(__LOG_ENABLED,
             "Crop TG by image ratio %s, result: offset (%d, %d) size %dx%d",
             (const char*)imageRatio, rect.p.x, rect.p.y, rect.s.w, rect.s.h);
}

bool StereoSizeProviderImp::__useVAIDepthSize(ENUM_STEREO_SCENARIO eScenario) {
  if (StereoSettingProvider::isMTKDepthmapMode()) {
    auto refineLevel = StereoSettingProvider::getDepthmapRefineLevel(eScenario);
    if (E_DEPTHMAP_REFINE_AI_DEPTH == refineLevel) {
      return true;
    } else if (E_DEPTHMAP_REFINE_NONE == refineLevel ||
               E_DEPTHMAP_REFINE_HOLE_FILLED == refineLevel) {
      return false;
    }
  }

  return (eScenario == eSTEREO_SCENARIO_RECORD);
}
