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
/* MediaTek Inc. (C) 2010. All rights reserved.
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
#define LOG_TAG "StereoSizeProvider/GenSizeAdaptor"

#include <GenSize.h>

#include <memory>
#include <sstream>
#include <string>

#include "mtkcam-interfaces/feature/stereo/hal/FastLogger.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

#include "internal/stereo_size_provider_imp.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MULTICAM_PROVIDER);

bool StereoSizeProviderImp::_initSizeQueryTemplate(
    const SizeQueryTemplateParam& param) {
  __p1YuvSize = param.p1YuvSize;

  if (param.sensorSettings.size() < 2) {
    return false;
  }

  if (param.sensorScenarios.size() < 2) {
    return false;
  }

  STEREO_KERNEL_GEN_SIZE_INIT_IN_STRUCT inParam;
  STEREO_KERNEL_GEN_SIZE_INIT_OUT_STRUCT outParam;
  auto _p = std::memset(&inParam, 0, sizeof(inParam));
  _p = std::memset(&outParam, 0, sizeof(outParam));

  NSCam::IHalSensorList* pSensorList = nullptr;
  pSensorList = NSCam::IHalSensorList::get();
  if (NULL == pSensorList) {
    return false;
  }

  auto SetSensorCropInfo = [&](STEREO_KERNEL_GEN_SIZE_SENSOR_STRUCT& _sensor,
                               const size_t _idx) -> bool {
    using StereoHAL::radiansToDegree;
    NSCam::IHalSensor* pIHalSensor = pSensorList->createSensor(
      LOG_TAG, param.sensorSettings[_idx].index);
    if (NULL == pIHalSensor) {
      return false;
    }

    SensorCropWinInfo rSensorCropInfo;
    MINT32 err = pIHalSensor->sendCommand(
        param.sensorSettings[_idx].devIndex,
        NSCam::SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO,
        (MUINTPTR)&param.sensorScenarios[_idx], (MUINTPTR)&rSensorCropInfo, 0);
    if (err) {
      return false;
    }
    auto oisConfig =
      StereoSettingProvider::getOISConfig(param.sensorSettings[_idx].index);

    _sensor.fov_w = radiansToDegree(param.sensorSettings[_idx].fovHorizontal);
    _sensor.fov_h = radiansToDegree(param.sensorSettings[_idx].fovVertical);
    _sensor.pixel_array_width  = rSensorCropInfo.full_w;
    _sensor.pixel_array_height = rSensorCropInfo.full_h;
    _sensor.sensor_offset_x0   = rSensorCropInfo.x0_offset;
    _sensor.sensor_offset_y0   = rSensorCropInfo.y0_offset;
    _sensor.sensor_size_w0     = rSensorCropInfo.w0_size;
    _sensor.sensor_size_h0     = rSensorCropInfo.h0_size;
    _sensor.sensor_scale_w     = rSensorCropInfo.scale_w;
    _sensor.sensor_scale_h     = rSensorCropInfo.scale_h;
    _sensor.sensor_offset_x1   = rSensorCropInfo.x1_offset;
    _sensor.sensor_offset_y1   = rSensorCropInfo.y1_offset;
    _sensor.tg_offset_x        = rSensorCropInfo.x2_tg_offset;
    _sensor.tg_offset_y        = rSensorCropInfo.y2_tg_offset;
    _sensor.mode_2px_en        = param.sensorSettings[_idx].pixelScale == 2.0f;
    _sensor.isOISon            = oisConfig.oisEnabled;
    _sensor.oisWidth           = oisConfig.oisVectorSize.w;
    _sensor.oisHeight          = oisConfig.oisVectorSize.h;

    return true;
  };

  if (!SetSensorCropInfo(inParam.sensor_main, 0) ||
      !SetSensorCropInfo(inParam.sensor_auxi, 1)) {
    return false;
  }

  // AiDepth
  inParam.ai_depth_enable = this->__useVAIDepthSize(param.scenario);
  inParam.ai_depth_temporal_enable = inParam.ai_depth_enable;

  // Refined P1Yuv Size
  inParam.rrz_output_main_w = param.p1YuvSize.w;
  inParam.rrz_output_main_h = param.p1YuvSize.h;

  size_t dsLevel = 1;
  auto DecideDsLevel = [&]() {
    const int32_t flow = StereoSettingProvider::getMtkDepthFlow();
    // Assume EIS margin cannot greater than 100%
    if ((param.p1YuvSize.w >= 3840 && param.p1YuvSize.h >= 2160) || flow == 2) {
      dsLevel = 4;
    } else {
      dsLevel = 2;
    }
  };
  DecideDsLevel();

  // FEFM Input Size
  inParam.p1_fe_main_w      = param.p1YuvSize.w / dsLevel;
  inParam.p1_fe_main_h      = param.p1YuvSize.h / dsLevel;

  // SAT should not aware of depth size
  const auto depthSize = this->getVSDoFDepthSize();
  const auto featureMode = StereoSettingProvider::getStereoFeatureMode();
  if (!(featureMode & NSCam::v1::Stereo::E_DUALCAM_FEATURE_ZOOM)) {
    inParam.dpe_w           = depthSize.w;
    inParam.dpe_h           = depthSize.h;
  }
  inParam.dpe_w_rot         = 0;
  inParam.dpe_h_rot         = 0;

  // Set to 0 to ignore this size check
  inParam.ai_tracking_w     = 0;
  inParam.ai_tracking_h     = 0;

  // [0] L [1] R
  inParam.module_layout = (param.moduleType == 3 || param.moduleType == 4);

  // disable GPU by default
  inParam.enable_gpu = 0;

  inParam.only_crop_ratio = param.disableFOVCrop ||
                            StereoSettingProvider::is3rdParty(param.scenario);

  // degree
  inParam.module_angle     = param.moduleRotation;
  inParam.flow_rotate_type = (inParam.module_angle == 270);
  // degree
  inParam.module_variation = StereoHAL::radiansToDegree(param.moduleVariation);
  // mm
  inParam.focal_length     = param.focalLength;
  // cm
  inParam.baseline         = param.baseline;
  // um, cell size of sensor domain
  // inParam.cell_size        = 1.0f;
  inParam.cell_size =
      param.physicalWidth / inParam.sensor_main.pixel_array_width * 1000.0f;

  inParam.dpe_cand_num    = 16;
  inParam.dpe_dv_lsb_sft  = 1;

  inParam.align_wpe_in_w  = 64;
  inParam.align_wpe_out_w = 16;

  inParam.align_dpe_in_w  = 16;
  inParam.align_dpe_out_w = 64;

  inParam.align_ai_depth_in_w = 32;
  inParam.align_ai_depth_in_h = 32;

  inParam.align_gpu_in_w  = 32;
  inParam.align_gpu_in_h  = 32;

  inParam.align_fe_in_w   = 16;
  inParam.align_fe_in_h   = 16;

  auto result = GenSizeInit(outParam, inParam);

  FastLogger logger(NSCam::Utils::ULog::MOD_MULTICAM_PROVIDER, LOG_TAG,
                    "vendor.STEREO.log.gensize");
  logger.FastLogD("%s", "++++++++++ GenSizeInit ++++++++++\n").
         FastLogD("Scenario %d Preview Crop Ratio %.2f(%.2fX)",
                  param.scenario, param.basePreviewCropRatio,
                  1.0f / param.basePreviewCropRatio);
  std::stringstream ss;
  ss << "Input:" << std::endl
     << inParam.toString() << std::endl
     << "Output:" << std::endl
     << outParam.toString();
  std::string line;
  while (std::getline(ss, line, '\n')) {
    if (line.length() > 0) {
      logger.FastLogD("%s", line.c_str());
    }
  }
  logger.FastLogD("%s", "---------- GenSizeInit ----------").print();

  // Error-Handling
  if (GEN_SIZE_PASS != result) {
    showErrorLog(result, outParam);
    return false;
  }

  // Cache to GenSizeMap
  auto search = __genSizeMap.find(param.basePreviewCropRatio);
  if (search == __genSizeMap.end()) {
    __genSizeMap.emplace(param.basePreviewCropRatio, outParam);
    __dumpSizeQueryTemplate(featureMode,
                            param.scenario, param.basePreviewCropRatio,
                            inParam, outParam);
  }

  return true;
}

STEREO_KERNEL_GEN_SIZE_INIT_OUT_STRUCT gSizeTemplate;
ENUM_GENSIZE_STATUS StereoSizeProviderImp::_getSizeQueryTemplate(
      STEREO_KERNEL_GEN_SIZE_INIT_OUT_STRUCT*& genSize,
      const float basePreviewCropRatio) {
  auto search = __genSizeMap.find(basePreviewCropRatio);
  if (search != __genSizeMap.end()) {
    genSize = &search->second;
    return ENUM_GENSIZE_STATUS::E_GET_GENSIZE_SUCCESS;
  } else if (!__genSizeMap.empty()) {
    genSize = &__genSizeMap.begin()->second;
    return ENUM_GENSIZE_STATUS::E_GET_GENSIZE_FAILED;
  } else {
    genSize = &gSizeTemplate;
    return ENUM_GENSIZE_STATUS::E_GET_GENSIZE_ERROR;
  }
}
