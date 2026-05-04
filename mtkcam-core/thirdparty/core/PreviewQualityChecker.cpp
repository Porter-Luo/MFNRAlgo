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

#define LOG_TAG "mtkcam-PreviewQualityChecker"
//
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/std/common.h>
//
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
//
#include <mtkcam-core/thirdparty/core/PreviewQualityChecker.h>
//
#include <memory>

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_STR_PROC);
//
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGD_IF(c, ...) do { if (c) { MY_LOGD(__VA_ARGS__); } } while (0)
#define MY_LOGI_IF(c, ...) do { if (c) { MY_LOGI(__VA_ARGS__); } } while (0)
#define MY_LOGW_IF(c, ...) do { if (c) { MY_LOGW(__VA_ARGS__); } } while (0)
#define MY_LOGE_IF(c, ...) do { if (c) { MY_LOGE(__VA_ARGS__); } } while (0)
//
namespace NSCam {
namespace thirdparty {
/******************************************************************************
 *
 ******************************************************************************/
PreviewQualityChecker& PreviewQualityChecker::getInstance() {
  static PreviewQualityChecker recommender;
  return recommender;
}

/******************************************************************************
 *
 ******************************************************************************/
PreviewQualityChecker::PreviewQualityChecker() {
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
                  "vendor.debug.camera.sensorcontrol", 1);
  mSwitchAeMode = NSCam::Utils::Properties::property_get_int32(
                  "vendor.debug.camera.switchAeOption",
                  static_cast<int32_t>(SwitchAeOption::kQualityMode));
  MY_LOGI("SwitchAeOption(%d) loglevel(%d)", mSwitchAeMode, mLogLevel);
}

/******************************************************************************
 *
 ******************************************************************************/
auto PreviewQualityChecker::evaluateRequest(InputParam const& param) -> bool {
  bool isPass = true;
  if (mSwitchAeMode == SwitchAeOption::kQualityMode) {
    isPass = checkAeQuality(param);
  } else if (
    mSwitchAeMode == SwitchAeOption::kPerformanceMode) {
    // performace mode doesn't drop
    // P2S show as quickly as it can, invalid ae display is ignored.
    isPass = true;
  } else {
    MY_LOGW("default use kPerformanceMode");
    isPass = true;
  }
  return isPass;
}

/******************************************************************************
 *
 ******************************************************************************/
auto PreviewQualityChecker::isValidAE(
      uint32_t sensorId,
      IMetadata const* pHalMeta) -> bool {
  if (sensorId == -1) {
    return false;
  }
  if (!pHalMeta) {
    MY_LOGE("cam%d: null pHalMeta", sensorId);
    return false;
  }
  MBOOL isAeInvalid = false;
  // true: invalid, false: ok for preview
  if (!IMetadata::getEntry<MBOOL>(pHalMeta,
                                  MTK_MULTI_CAM_3AAE_DISPLAY_INVALID,
                                  isAeInvalid)) {
    MY_LOGE("get MTK_MULTI_CAM_3AAE_DISPLAY_INVALID fail.");
  }
  MY_LOGD_IF(isAeInvalid || mLogLevel,
            "cam%d: isAeInvalid(%d)", sensorId, isAeInvalid);
  return !isAeInvalid;
}

/******************************************************************************
 *
 ******************************************************************************/
auto PreviewQualityChecker::checkAeQuality(InputParam const& param) -> bool {
  auto requestNo = param.requestNo;
  auto masterId = param.masterId;
  auto& vHalMeta = *(param.pvHalMeta);

  bool isReqInvalid = true;
  // check ae quality for streaming sensors,
  // 1. if all sensors' ae quality is invalid => P2S drop
  // 2. if one of sensors is valid => send frame to TPI
  //    SAT PreTPI Plugin is in charge of selecting final preview master
  //    - master valid: show preview
  //    - master invalid: use slave to show preview
  for (auto const& [sensorId, pHalMeta] : vHalMeta) {
    if (!pHalMeta) {
      MY_LOGE("cam%d: null pHalMeta", sensorId);
      continue;
    }
    MBOOL isAeInvalid = false;
    // true: invalid, false: ok for preview
    if (!IMetadata::getEntry<MBOOL>(pHalMeta,
                                    MTK_MULTI_CAM_3AAE_DISPLAY_INVALID,
                                    isAeInvalid)) {
      MY_LOGE("get MTK_MULTI_CAM_3AAE_DISPLAY_INVALID fail.");
    }
    MY_LOGD_IF(isAeInvalid || mLogLevel,
            "[req%d::cam%d] isMaster(%d), isAeInvalid(%d)",
            requestNo, sensorId, (sensorId == masterId), isAeInvalid);
    isReqInvalid &= isAeInvalid;
  }

  MY_LOGD_IF(isReqInvalid || mLogLevel,
            "[req%d::m%d] isReqInvalid(%d)", requestNo, masterId, isReqInvalid);
  return !isReqInvalid;
}

/******************************************************************************
 *
 ******************************************************************************/
};  // namespace thirdparty
};  // namespace NSCam
