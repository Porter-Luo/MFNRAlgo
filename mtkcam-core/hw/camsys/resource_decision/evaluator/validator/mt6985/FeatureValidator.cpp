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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#define LOG_TAG "MtkCam/FeatureValidator-MT6985"
//
#include "hw/camsys/resource_decision/evaluator/validator/FeatureValidator.h"
//
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/odt/IOnDeviceTuning.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P1_SYNCHELPER);

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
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
auto FeatureValidator::validateResource(
    uint8_t const& raws,
    SensorFeature const& feature) -> bool {
  uint8_t validRaws = raws;
  bool isValid = (validRaws > 0);
  // vhdr: raw C does NOT support -> raw A or B
  if (hasTargetFeature(feature, SensorFeature::HDR_MSTREAM_2EXP) ||
      hasTargetFeature(feature, SensorFeature::HDR_STAGGER_2EXP) ||
      hasTargetFeature(feature, SensorFeature::HDR_STAGGER_3EXP) ||
      hasTargetFeature(feature, SensorFeature::HDR_DCG_2EXP) ||
      hasTargetFeature(feature, SensorFeature::HDR_DCG_3EXP) ||
      hasTargetFeature(feature, SensorFeature::HDR_LBMF_2EXP) ||
      hasTargetFeature(feature, SensorFeature::HDR_LBMF_3EXP)) {
    isValid &= ((validRaws & (~RAW_C)) > 0);
    validRaws &= ~(RAW_C);
  }
  // rgbw: require two raws -> raw AB or BC
  if (hasTargetFeature(feature, SensorFeature::RGBW)) {
    isValid &= ((validRaws & (RAW_A|RAW_B)) > 0 ||
                (validRaws & (RAW_B|RAW_C)) > 0);
  }
  return isValid;
}
/******************************************************************************
 *
 ******************************************************************************/
auto FeatureValidator::queryHwModeLimitation(
    FeatureHint const& featureHint,
    int32_t const& deviceId) -> HardwareMode {
  // for odt case, apply OTF
  auto odt = NSCam::TuningUtils::IOdtUtils::getInstance(deviceId);
  if (odt && odt->is_enable() && odt->is_enable_rawi())
    return HARDWARE_MODE_ON_THE_FLY;
  // 1. consider SensorFeature
  HardwareMode sfHwMode = HARDWARE_MODE_DEFAULT;
  bool bRequireOTF = false;
  bool bRequireDC  = false;
  auto const& feature = featureHint.sensorFeature;
  if (hasTargetFeature(feature, SensorFeature::HDR_LBMF_2EXP) ||
      hasTargetFeature(feature, SensorFeature::RGBW)) {
    bRequireDC = true;
  }
  if (hasTargetFeature(feature, SensorFeature::HDR_MSTREAM_2EXP) ||
      hasTargetFeature(feature, SensorFeature::SMVR)) {
    bRequireOTF = true;
  }
  if (bRequireDC && bRequireOTF) {
    CAM_ULOGM_ASSERT(false,
      "contains features(%lu) that require OTF & DC simultaneously.",
      static_cast<uint64_t>(feature));
  } else if (bRequireDC) {
    sfHwMode = HARDWARE_MODE_DCIF;
  } else if (bRequireOTF) {
    sfHwMode = HARDWARE_MODE_ON_THE_FLY;
  }
  // 2. consider resolution + fps
  HardwareMode resHwMode = HARDWARE_MODE_DEFAULT;
  switch (featureHint.getResolution()) {
    case RESOLUTION_8K:
      resHwMode = HARDWARE_MODE_ON_THE_FLY;
      break;
    default:
      resHwMode = sfHwMode;
  }
  CAM_ULOGM_ASSERT((sfHwMode == resHwMode ||
    sfHwMode == HARDWARE_MODE_DEFAULT || resHwMode == HARDWARE_MODE_DEFAULT),
    "Incompatible hwMode limitation: sf(%d), res(%d)", sfHwMode, resHwMode);
  // 3. secure camera: always OTF
  if (featureHint.bIsSecureCamera) {
    CAM_ULOGM_ASSERT(resHwMode != HARDWARE_MODE_DCIF,
      "secure camera combine w/ DC feature(%s)", featureHint.toStr().c_str());
    resHwMode = HARDWARE_MODE_ON_THE_FLY;
  }
  return resHwMode;
}
/******************************************************************************
 *
 ******************************************************************************/
auto FeatureValidator::querySlbBufferSize(
    uint32_t const& sensorId,
    FeatureHint const& featureHint) -> uint32_t {
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto FeatureValidator::queryResourceRequirement(
    SensorFeature const& feature) -> uint32_t {
  uint32_t requiredRawNum = 1;
  if (hasTargetFeature(feature, SensorFeature::RGBW)) {
    requiredRawNum = 2;
  }
  return requiredRawNum;
}
/******************************************************************************
 *
 ******************************************************************************/
auto FeatureValidator::queryQualifiedRaws(
    uint8_t const& raws,
    SensorFeature const& feature) -> uint8_t {
  uint8_t qualifiedRaws = raws;
  // raw_c do NOT support 2exp & 3exp
  if (hasTargetFeature(feature, SensorFeature::HDR_MSTREAM_2EXP) ||
      hasTargetFeature(feature, SensorFeature::HDR_STAGGER_2EXP) ||
      hasTargetFeature(feature, SensorFeature::HDR_STAGGER_3EXP) ||
      hasTargetFeature(feature, SensorFeature::HDR_DCG_2EXP) ||
      hasTargetFeature(feature, SensorFeature::HDR_DCG_3EXP) ||
      hasTargetFeature(feature, SensorFeature::HDR_LBMF_2EXP) ||
      hasTargetFeature(feature, SensorFeature::HDR_LBMF_3EXP)) {
    qualifiedRaws &= (~RAW_C);
  }
  return qualifiedRaws;
}
/******************************************************************************
 *
 ******************************************************************************/
auto FeatureValidator::queryResourceOccupyOrder(
    SensorFeature const& feature) -> bool {
  bool bOccupyFromWeakestRaw = true;
  if (hasTargetFeature(feature, SensorFeature::HDR_MSTREAM_2EXP) ||
      hasTargetFeature(feature, SensorFeature::HDR_STAGGER_2EXP) ||
      hasTargetFeature(feature, SensorFeature::HDR_STAGGER_3EXP) ||
      hasTargetFeature(feature, SensorFeature::HDR_DCG_2EXP) ||
      hasTargetFeature(feature, SensorFeature::HDR_DCG_3EXP) ||
      hasTargetFeature(feature, SensorFeature::HDR_LBMF_2EXP) ||
      hasTargetFeature(feature, SensorFeature::HDR_LBMF_3EXP)) {
    // only A & B supports VHDR => apply stronger raws
    bOccupyFromWeakestRaw = false;
  }
  return bOccupyFromWeakestRaw;
}
/******************************************************************************
 *
 ******************************************************************************/
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
