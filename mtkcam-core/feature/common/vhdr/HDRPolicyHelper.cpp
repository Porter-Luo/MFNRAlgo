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

/********************************************************************************************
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
 ************************************************************************************************/

//! \file HDRPolicyHelper.cpp

#define LOG_TAG "mtkcam-HDRPolicyHelper"

#include "mtkcam-interfaces/feature/vhdr/HDRPolicyHelper.h"
#include <BasicModule/auto/isp/isp_db_Type.h>

#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>

#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/odt/IOnDeviceTuning.h"
#include "mtkcam-interfaces/utils/std/Aee.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "tuning_mapping/cam_idx_struct_ext.h"
#include <ITuningDataProvider.h>

CAM_ULOG_DECLARE_MODULE_ID(_MOD_PIPELINE_INTEGRITY);

#define __likely(exp) (__builtin_expect((exp), true))
#define __unlikely(exp) (__builtin_expect((exp), false))

#define VHDR_LOG(lv, fmt, arg...) CAM_ULOGM##lv("[%s]" fmt, __func__, ##arg)
#define VHDR_S_LOG(lv, fmt, arg...) \
  CAM_ULOGM##lv("[%s][Cam::%d]" fmt, __func__, mSensorIdx, ##arg)

#define VHDR_DO(cmd) \
  do {               \
    cmd;             \
  } while (0)

#define MY_LOGD(fmt, arg...) VHDR_DO(VHDR_LOG(D, fmt, ##arg))
#define MY_LOGI(fmt, arg...) VHDR_DO(VHDR_LOG(I, fmt, ##arg))
#define MY_LOGW(fmt, arg...) VHDR_DO(VHDR_LOG(W, fmt, ##arg))
#define MY_LOGE(fmt, arg...) VHDR_DO(VHDR_LOG(E, fmt, ##arg))
#define MY_LOGE_IF(c, fmt, arg...) VHDR_DO(if (c) VHDR_LOG(E, fmt, ##arg))

#define MY_S_LOGD(fmt, arg...) VHDR_DO(VHDR_S_LOG(D, fmt, ##arg))
#define MY_S_LOGI(fmt, arg...) VHDR_DO(VHDR_S_LOG(I, fmt, ##arg))
#define MY_S_LOGW(fmt, arg...) VHDR_DO(VHDR_S_LOG(W, fmt, ##arg))
#define MY_S_LOGE(fmt, arg...) VHDR_DO(VHDR_S_LOG(E, fmt, ##arg))
#define MY_S_LOGD_IF(c, fmt, arg...) VHDR_DO(if (c) VHDR_S_LOG(D, fmt, ##arg))

#define MY_TRACE_API_LIFE(cond) \
  do {                        \
    if ((cond)) {             \
      CAM_ULOGM_APILIFE();    \
    }                         \
  } while (0)
#define MY_TRACE_FUNC_LIFE(cond) \
  do {                        \
    if ((cond)) {             \
      CAM_ULOGM_FUNCLIFE();   \
    }                         \
  } while (0)
#define MY_TRACE_TAG_LIFE(cond, name) \
  do {                         \
    if ((cond)) {              \
      CAM_ULOGM_TAGLIFE(name); \
    }                          \
  } while (0)

#define MY_LOGA(fmt, arg...)                                           \
  do {                                                                 \
    MY_LOGE("ASSERT(" fmt ")", ##arg);                                 \
    NSCam::Utils::Aee::triggerAeeException(LOG_TAG, NULL, fmt, ##arg); \
    int ret = raise(SIGKILL);                                          \
    MY_LOGE_IF((ret != 0), "Kill Process Fail");                       \
  } while (0)
#define IF_NULL_RETURN_VALUE(input, ret) \
        if (input == NULL) {                   \
          MY_LOGE("NULL value!");              \
          return ret;                          \
        }

#define AEE_ASSERT(str)                                                    \
  do {                                                                     \
    NSCam::Utils::Aee::triggerAeeException(                                \
        "HDRPolicyHelper ", NULL, str.c_str());                            \
  } while (0)

#define ENABLE_VHDR (1)
#define ENABLE_MSTREAM (1)
#define DEBUG_VHDR (0)
#define DEBUG_APP_HDR (-1)
#define ENABLE_BYPASS_FUS (1)

using NSCam::camsys::camcoordinator::CamsysConfigParams;
using NSCam::camsys::camcoordinator::SyncExpBase;
using mtk::isphal::v1::ITuningDataProvider;

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace policy {
namespace featuresetting {
uint32_t HDRPolicyHelper::mEnableTrace;

HDRPolicyHelper::HDRPolicyHelper(int32_t sensorIdx,
                                 const IMetadata& staticMeta,
                                 const HDRParams& hdrParam) {
  mSensorIdx = sensorIdx;
  mSupportList = getStaticHDRSupportList(staticMeta);
  mFirstExp = getStaticExpOrder(staticMeta);
  mCfgHdrHalMode = getCfgHdrHalMode(sensorIdx, hdrParam);
  mSensorType = getSensorType(sensorIdx);
  mDebugLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.hal3.vhdr", DEBUG_VHDR);
  auto odt = NSCam::TuningUtils::IOdtUtils::getInstance(sensorIdx);
  mOnDeviceTuning = (odt && odt->is_enable_rawi());
  mBypassReconfig = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.vhdr.bypass.reconfig", 0);
  mEnableTrace = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.vhdr.trace.en", 0);

  MY_TRACE_API_LIFE(mEnableTrace);

  if (mDebugLevel) {
    MY_S_LOGD(
        "(%p):HDRAppMode(%hhu),SupportList(0x%x),FirstExp(%d),"
        "CfgHdrHalMode(0x%x),SensorType(%d)",
        this, mHDRAppMode, mSupportList, mFirstExp, mCfgHdrHalMode,
        mSensorType);
  }
}

auto HDRPolicyHelper::getHDRSensorFeatureMode(
  std::optional<uint32_t> opHdrHalMode) -> uint64_t {
  if (isHDRConfig()) {
    int32_t hdrHalMode = (opHdrHalMode.has_value()) ?
      opHdrHalMode.value() : mHDRRcfgInfo.hdrMode;

    switch (hdrHalMode) {
      case MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW:
      {
        if (mFirstExp == MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NORMAL)
          return NSIspTuning::ESensorFeature_ms_2exp_ne_se;
        else
          return NSIspTuning::ESensorFeature_ms_2exp_se_ne;
      }
      case MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP:
        return NSIspTuning::ESensorFeature_stg_3exp_ne_me_se;
      case MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP:
        return NSIspTuning::ESensorFeature_stg_2exp_ne_se;
      case MTK_HDR_FEATURE_HDR_HAL_MODE_OFF:
        return NSIspTuning::ESensorFeature_rcfg_1exp_ne;
      case MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT:
        return NSIspTuning::ESensorFeature_dcg_2exp_dcg12;
      case MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT:
        return NSIspTuning::ESensorFeature_dcg_2exp_dcg14;
      case MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_3EXP:
        return NSIspTuning::ESensorFeature_lbmf_3exp_se_me_ne;
      case MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP:
      {
        if (mFirstExp == MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NORMAL)
          return NSIspTuning::ESensorFeature_lbmf_2exp_ne_se;
        else
          return NSIspTuning::ESensorFeature_lbmf_2exp_se_ne;
      }
      case MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP:
        return ESensorFeature_dcg_2exp_hcg_lcg;
    }
  }
  return NSIspTuning::ESensorFeature_OFF;
}

auto HDRPolicyHelper::getCfgHdrHalMode() -> uint32_t {
  return mCfgHdrHalMode;
}

uint32_t HDRPolicyHelper::getFusionBase(const uint64_t sensorFeatureMode) {
  MUINT32 base = SyncExpBase::SYNC_EXP_BASE_DEFAULT;
  auto sensorList = IHalSensorList::get();
  // get sensor device
  if (sensorList == NULL) {
    MY_LOGE("failed to get sensor list");
    return base;
  }
  MINT32 sensorDevice = sensorList->querySensorDevIdx(mSensorIdx);
  std::shared_ptr<isp_swvhdr_Param> mSysDbParam =
    std::make_shared<isp_swvhdr_Param>();
  std::shared_ptr<ITuningDataProvider> mTuningProvider =
    ITuningDataProvider::createInstance(mSensorIdx, sensorDevice, 888);
  CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO qry;
  qry.mapping_info.eSensorFeature =
    static_cast<NSIspTuning::ESensorFeature_T>(sensorFeatureMode);
  if (!mTuningProvider->readDataForFeature(mSysDbParam.get(),
                                      sizeof(isp_swvhdr_Param),
                                      EModuleDB_SW_VHDR,
                                      qry)) {
    MY_LOGE("failed to read isp_swvhdr_Param");
    return base;
  }

  if (mCfgHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW) {
    switch (mSysDbParam->SW_VHDR_EIS_BASE) {
      case 0:
        base = SyncExpBase::SYNC_EXP_BASE_LE;
        break;
      case 1:
        base = SyncExpBase::SYNC_EXP_BASE_SE;
        break;
      default:
        base = SyncExpBase::SYNC_EXP_BASE_SE;
        MY_S_LOGW("Invalid VHDR_EIS_BASE %d", mSysDbParam->SW_VHDR_EIS_BASE);
        break;
    }
  } else if (mCfgHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER) {
    // Currently only consider 2exp and 3exp
    switch (mSysDbParam->SW_VHDR_EIS_BASE) {
      case 0:
        base = SyncExpBase::SYNC_EXP_BASE_LE;
        break;
      case 1:
        base = (mCfgHdrHalMode == MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP) ?
               SyncExpBase::SYNC_EXP_BASE_SE : SyncExpBase::SYNC_EXP_BASE_ME;
        break;
      case 2:
        base = SyncExpBase::SYNC_EXP_BASE_SE;
        break;
      default:
        base = SyncExpBase::SYNC_EXP_BASE_SE;
        MY_S_LOGW("Invalid VHDR_EIS_BASE %d", mSysDbParam->SW_VHDR_EIS_BASE);
        break;
    }
  } else if (mCfgHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE) {
    base = SyncExpBase::SYNC_EXP_BASE_DEFAULT;
  } else if (mCfgHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE) {
    base = SyncExpBase::SYNC_EXP_BASE_DEFAULT;
  } else if (mCfgHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF) {
    switch (mSysDbParam->SW_VHDR_EIS_BASE) {
      case 0:
        base = SyncExpBase::SYNC_EXP_BASE_LE;
        break;
      case 1:
        base = (mCfgHdrHalMode == MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP) ?
               SyncExpBase::SYNC_EXP_BASE_SE : SyncExpBase::SYNC_EXP_BASE_ME;
        break;
      case 2:
        base = SyncExpBase::SYNC_EXP_BASE_SE;
        break;
      default:
        base = SyncExpBase::SYNC_EXP_BASE_SE;
        MY_S_LOGW("Invalid VHDR_EIS_BASE %d", mSysDbParam->SW_VHDR_EIS_BASE);
        break;
    }
  } else {
    base = SyncExpBase::SYNC_EXP_BASE_SE;
    MY_S_LOGE("Invalid HDRHalMode %d", mCfgHdrHalMode);
  }

  MY_S_LOGD_IF(getDebugLevel(),
    "Got syncExpBase(%d) for sensorFeatureMode(%" PRId64 ")", base,
    sensorFeatureMode);
  return base;
}

auto HDRPolicyHelper::getDebugLevel() -> uint32_t {
  return mDebugLevel;
}

auto HDRPolicyHelper::getDebugMessage() -> std::string {
  std::stringstream sstream;
  sstream << "HDRPolicyHelper(" << this << ")=SensorIdx(" << mSensorIdx
          << "),SensorType(" << mSensorType << "),HDRAppMode("
          << std::to_string(static_cast<uint8_t>(mHDRAppMode));
  sstream << std::hex << "),HDRHalMode(0x"
          << std::to_string(static_cast<uint8_t>(getHDRHalMode()))
          << std::dec;
  sstream << "),AETargetMode(" << getAETargetMode() << ")";
  return sstream.str();
}

std::string HDRPolicyHelper::dumpHDRSensorFeatureMode(
    const uint64_t sensorFeatureMode) {
  switch (sensorFeatureMode) {
    case NSIspTuning::ESensorFeature_ms_2exp_se_ne:
      return std::string("ESensorFeature_ms_2exp_se_ne");
    case NSIspTuning::ESensorFeature_ms_2exp_ne_se:
      return std::string("ESensorFeature_ms_2exp_ne_se");
    case NSIspTuning::ESensorFeature_stg_2exp_ne_se:
      return std::string("ESensorFeature_stg_2exp_ne_se");
    case NSIspTuning::ESensorFeature_stg_3exp_ne_me_se:
      return std::string("ESensorFeature_stg_3exp_ne_me_se");
    case NSIspTuning::ESensorFeature_rcfg_1exp_ne:
      return std::string("ESensorFeature_rcfg_1exp_ne");
    case NSIspTuning::ESensorFeature_dcg_2exp_dcg12:
      return std::string("ESensorFeature_dcg_2exp_dcg12");
    case NSIspTuning::ESensorFeature_dcg_2exp_dcg14:
      return std::string("ESensorFeature_dcg_2exp_dcg14");
    case NSIspTuning::ESensorFeature_lbmf_3exp_se_me_ne:
      return std::string("ESensorFeature_lbmf_3exp_se_me_ne");
    case NSIspTuning::ESensorFeature_lbmf_2exp_se_ne:
      return std::string("ESensorFeature_lbmf_2exp_se_ne");
    case NSIspTuning::ESensorFeature_lbmf_2exp_ne_se:
      return std::string("ESensorFeature_lbmf_2exp_ne_se");
    case NSIspTuning::ESensorFeature_dcg_2exp_hcg_lcg:
      return std::string("ESensorFeature_dcg_2exp_hcg_lcg");
    default:
      return std::string("unknown HDRSensorFeatureMode");
  }
}

bool HDRPolicyHelper::isHDRConfig() {
  return (mHDRAppMode == HDRMode::VIDEO_ON) && isHalHDR();
}

bool HDRPolicyHelper::isMStreamHDR() {
  return (mHDRRcfgInfo.hdrMode &
    MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW);
}

bool HDRPolicyHelper::isStaggerHDR() {
  return (mHDRRcfgInfo.hdrMode & MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER);
}

// [FIXME] query static meta for exposure order
auto HDRPolicyHelper::getHDRTagValue(int32_t hdrHalMode,
                                     HDRTagValue& hdrTagValue,
                                     bool odtDolFus,
                                     bool isSEFirst) -> bool {
  if (hdrHalMode == MTK_HDR_FEATURE_HDR_HAL_MODE_OFF) {
    hdrTagValue.aeTargetMode = MTK_3A_FEATURE_AE_TARGET_MODE_NORMAL;
    hdrTagValue.validExpNum = MTK_STAGGER_VALID_EXPOSURE_1;
    hdrTagValue.fusNum = MTK_3A_ISP_FUS_NUM_1;
    hdrTagValue.norExpOrder = CamsysConfigParams::Normal::None;
    hdrTagValue.sensorFeatureMode =
      NSIspTuning::ESensorFeature_rcfg_1exp_ne;
    hdrTagValue.staggerType =
      CamsysConfigParams::Normal::StaggerType::Stagger_None;
  } else if (hdrHalMode == MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP) {
    hdrTagValue.aeTargetMode = MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP;
    hdrTagValue.validExpNum = MTK_STAGGER_VALID_EXPOSURE_2;
    hdrTagValue.fusNum = MTK_3A_ISP_FUS_NUM_2;
    hdrTagValue.norExpOrder = CamsysConfigParams::Normal::LE_SE;
    if (odtDolFus) {
      hdrTagValue.sensorFeatureMode =
        NSIspTuning::ESensorFeature_stg_2exp_ne_se;
    } else {
      hdrTagValue.sensorFeatureMode =
        NSIspTuning::ESensorFeature_OFF;
    }
    hdrTagValue.staggerType =
      CamsysConfigParams::Normal::StaggerType::Stagger_Normal;
  } else if (hdrHalMode == MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP) {
    hdrTagValue.aeTargetMode = MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_3EXP;
    hdrTagValue.validExpNum = MTK_STAGGER_VALID_EXPOSURE_3;
    hdrTagValue.fusNum = MTK_3A_ISP_FUS_NUM_3;
    hdrTagValue.norExpOrder = CamsysConfigParams::Normal::LE_ME_SE;
    if (odtDolFus) {
      hdrTagValue.sensorFeatureMode =
        NSIspTuning::ESensorFeature_stg_3exp_ne_me_se;
    } else {
      hdrTagValue.sensorFeatureMode =
        NSIspTuning::ESensorFeature_OFF;
    }
    hdrTagValue.staggerType =
      CamsysConfigParams::Normal::StaggerType::Stagger_Normal;
  } else if (hdrHalMode ==
    MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW) {
    hdrTagValue.aeTargetMode = MTK_3A_FEATURE_AE_TARGET_MODE_MSTREAM_VHDR;
    hdrTagValue.validExpNum = MTK_STAGGER_VALID_EXPOSURE_2;
    hdrTagValue.fusNum = MTK_3A_ISP_FUS_NUM_2;
    if (isSEFirst) {
      hdrTagValue.msExpOrder = CamsysConfigParams::Mstream::SE_NE;
      hdrTagValue.sensorFeatureMode =
        NSIspTuning::ESensorFeature_ms_2exp_se_ne;
    } else {
      hdrTagValue.msExpOrder = CamsysConfigParams::Mstream::NE_SE;
      hdrTagValue.sensorFeatureMode =
        NSIspTuning::ESensorFeature_ms_2exp_ne_se;
    }
  } else if (hdrHalMode ==
    MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT) {
    hdrTagValue.aeTargetMode = MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP;
    hdrTagValue.validExpNum = MTK_STAGGER_VALID_EXPOSURE_2;
    hdrTagValue.fusNum = MTK_3A_ISP_FUS_NUM_NON;
    hdrTagValue.norExpOrder = CamsysConfigParams::Normal::SE_LE;
    hdrTagValue.sensorFeatureMode =
      NSIspTuning::ESensorFeature_dcg_2exp_dcg12;
    hdrTagValue.staggerType =
      CamsysConfigParams::Normal::StaggerType::Stagger_DcgSensorMerge;
  } else if (hdrHalMode ==
    MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT) {
    hdrTagValue.aeTargetMode = MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP;
    hdrTagValue.validExpNum = MTK_STAGGER_VALID_EXPOSURE_2;
    hdrTagValue.fusNum = MTK_3A_ISP_FUS_NUM_NON;
    hdrTagValue.norExpOrder = CamsysConfigParams::Normal::SE_LE;
    hdrTagValue.sensorFeatureMode =
      NSIspTuning::ESensorFeature_dcg_2exp_dcg14;
    hdrTagValue.staggerType =
      CamsysConfigParams::Normal::StaggerType::Stagger_DcgSensorMerge;
  } else if (hdrHalMode == MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP) {
    hdrTagValue.aeTargetMode = MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP;
    hdrTagValue.validExpNum = MTK_STAGGER_VALID_EXPOSURE_2;
    hdrTagValue.fusNum = MTK_3A_ISP_FUS_NUM_2;
    hdrTagValue.norExpOrder = CamsysConfigParams::Normal::LE_SE;
    hdrTagValue.sensorFeatureMode =
      NSIspTuning::ESensorFeature_dcg_2exp_hcg_lcg;
    hdrTagValue.staggerType =
      CamsysConfigParams::Normal::StaggerType::Stagger_DcgApMerge;
  } else if (hdrHalMode == MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP) {
    hdrTagValue.aeTargetMode = MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP;
    hdrTagValue.validExpNum = MTK_STAGGER_VALID_EXPOSURE_2;
    hdrTagValue.fusNum = MTK_3A_ISP_FUS_NUM_2;
    if (isSEFirst) {
      hdrTagValue.norExpOrder = CamsysConfigParams::Normal::SE_LE;
      hdrTagValue.sensorFeatureMode =
        NSIspTuning::ESensorFeature_lbmf_2exp_se_ne;
    } else {
      hdrTagValue.norExpOrder = CamsysConfigParams::Normal::LE_SE;
      hdrTagValue.sensorFeatureMode =
        NSIspTuning::ESensorFeature_lbmf_2exp_ne_se;
    }
    hdrTagValue.staggerType =
      CamsysConfigParams::Normal::StaggerType::Stagger_Lbmf;
  }
  return true;
}

auto HDRPolicyHelper::getPriorMode(int32_t sensorIdx, uint32_t hdrMode)
  -> uint32_t {
  uint32_t priorMode = MTK_HDR_FEATURE_HDR_HAL_MODE_OFF;
  if (hdrMode & MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_3EXP) {
    priorMode = MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_3EXP;
  } else if (hdrMode & MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP) {
    priorMode = MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP;
  } else if (hdrMode & MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT) {
    priorMode = MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT;
  } else if (hdrMode & MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT) {
    priorMode = MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT;
  } else if (hdrMode & MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP) {
    priorMode = MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP;
  } else if (hdrMode & MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP) {
    priorMode = MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP;
  } else if (hdrMode & MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP) {
    priorMode = MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP;
  } else if (hdrMode & MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW) {
    priorMode = MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW;
  }

  char key[256];
  if (snprintf(key, sizeof(key), "vendor.debug.camera.vhdr.mode.%d",
        sensorIdx) < 0) {
    MY_LOGW("snprintf failed");
  }
  int32_t manualHdrHalMode = NSCam::Utils::Properties::property_get_int32(
    key, MTK_HDR_FEATURE_HDR_HAL_MODE_OFF);

  if (manualHdrHalMode != MTK_HDR_FEATURE_HDR_HAL_MODE_OFF) {
    // TODO(MTK): Check range
    priorMode = manualHdrHalMode;
  }

  return priorMode;
}

auto HDRPolicyHelper::getStaticHDRSupportList(IMetadata const& staticMeta)
                                            -> uint32_t {
  uint32_t hdrAvailMode;
  uint32_t supportList = MTK_HDR_FEATURE_HDR_HAL_MODE_OFF;
  IMetadata::IEntry availVhdrEntry =
      staticMeta.entryFor(MTK_HDR_FEATURE_AVAILABLE_VHDR_MODES);
  for (size_t i = 0; i < availVhdrEntry.count(); i++) {
    hdrAvailMode = availVhdrEntry.itemAt(i, Type2Type<MINT32>());
    if (hdrAvailMode != MTK_HDR_FEATURE_HDR_HAL_MODE_OFF) {
      supportList |= hdrAvailMode;
    }
  }

  return supportList;
}

int32_t HDRPolicyHelper::getStaticExpOrder(IMetadata const& staticMeta) {
  IMetadata::IEntry vhdrExpOrderEntry =
      staticMeta.entryFor(MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER);
  int32_t firstExp = MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NONE;
  if (!vhdrExpOrderEntry.isEmpty()) {
    firstExp =
        vhdrExpOrderEntry.itemAt(0, Type2Type<MINT32>());
  }
  return firstExp;
}

int32_t HDRPolicyHelper::getFirstExpOrder(uint32_t hdrHalMode) {
  switch (hdrHalMode) {
    case MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW:
    case MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_3EXP:
    case MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP:
      return mFirstExp;
    case MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP:
    case MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP:
      return MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NORMAL;
    case MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT:
    case MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT:
    case MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP:
    case MTK_HDR_FEATURE_HDR_HAL_MODE_OFF:
    default:
      return MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NONE;
  }
}

uint32_t HDRPolicyHelper::getHDRSupportList() {
  return mSupportList;
}

auto HDRPolicyHelper::getCfgHdrHalMode(int32_t sensorIdx,
                                    const HDRParams& hdrParam) -> uint32_t {
  MY_TRACE_API_LIFE(mEnableTrace);

  if (hdrParam.hasVideo8K) {
    mSupportList = MTK_HDR_FEATURE_HDR_HAL_MODE_OFF;
    return MTK_HDR_FEATURE_HDR_HAL_MODE_OFF;
  }
  // get support list
  auto supportList = getHDRSupportList();

  char key[256];
  if (snprintf(key, sizeof(key), "vendor.debug.camera.vhdr.supportlist.%d",
        sensorIdx) < 0) {
    MY_LOGW("snprintf failed");
  }
  int32_t manualSupportlist = NSCam::Utils::Properties::property_get_int32(
    key, MTK_HDR_FEATURE_HDR_HAL_MODE_OFF);

  if (manualSupportlist != MTK_HDR_FEATURE_HDR_HAL_MODE_OFF) {
    supportList = manualSupportlist;
    mSupportList = manualSupportlist;
  }

  return getPriorMode(sensorIdx, supportList);
}

auto HDRPolicyHelper::getSensorType(int32_t sensorIdx) -> SENSOR_TYPE {
  MY_TRACE_API_LIFE(mEnableTrace);

  const uint32_t STATIC_SENSOR_TYPE_4CELL = 4;
  auto pHalSensorList = IHalSensorList::get();
  if (__unlikely(pHalSensorList == NULL)) {
    MY_LOGE("pHalSensorList::get fail");
  } else {
    MY_TRACE_TAG_LIFE(mEnableTrace, "SensorStaticInfo::querySensorStaticInfo");
    NSCam::SensorStaticInfo sensorStaticInfo;
    pHalSensorList->querySensorStaticInfo(
        pHalSensorList->querySensorDevIdx(sensorIdx), &sensorStaticInfo);
    if (sensorStaticInfo.HDR_Support == STATIC_SENSOR_TYPE_4CELL) {
      return SENSOR_TYPE_4CELL;
    }
  }
  return SENSOR_TYPE_NORMAL;
}

uint32_t HDRPolicyHelper::getHDRHalMode() {
  return mHDRRcfgInfo.hdrMode;
}

auto HDRPolicyHelper::getAETargetMode(
  std::optional<uint32_t> opHdrHalMode) -> uint32_t {
  int32_t hdrHalMode = (opHdrHalMode.has_value()) ?
    opHdrHalMode.value() : mHDRRcfgInfo.hdrMode;

  if (mCfgHdrHalMode == MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW) {
    switch (hdrHalMode) {
      case MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW:
        return MTK_3A_FEATURE_AE_TARGET_MODE_MSTREAM_VHDR;
      case MTK_HDR_FEATURE_HDR_HAL_MODE_OFF:
      default:
        return MTK_3A_FEATURE_AE_TARGET_MODE_MSTREAM_VHDR_RTO1X;
    }
  } else {
    switch (hdrHalMode) {
      case MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP:
      case MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_3EXP:
        return MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_3EXP;
      case MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP:
      case MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP:
      case MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT:
      case MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT:
      case MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP:
        return MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP;
      case MTK_HDR_FEATURE_HDR_HAL_MODE_OFF:
      default:
        return MTK_3A_FEATURE_AE_TARGET_MODE_NORMAL;
    }
  }
}

auto HDRPolicyHelper::getFusionNum(
  std::optional<uint32_t> opHdrHalMode) -> uint32_t {
  int32_t hdrHalMode = (opHdrHalMode.has_value()) ?
    opHdrHalMode.value() : mHDRRcfgInfo.hdrMode;

  switch (hdrHalMode) {
    case MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP:
    case MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_3EXP:
      return MTK_3A_ISP_FUS_NUM_3;
    case MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP:
    case MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW:
    case MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP:
    case MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP:
      return MTK_3A_ISP_FUS_NUM_2;
    case MTK_HDR_FEATURE_HDR_HAL_MODE_OFF:
    case MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT:
    case MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT:
      return MTK_3A_ISP_FUS_NUM_1;
  }

  return MTK_3A_ISP_FUS_NUM_NON;
}

auto HDRPolicyHelper::getValidExposureNum(
    std::optional<uint32_t> opHdrHalMode) -> uint32_t {
  int32_t hdrHalMode = (opHdrHalMode.has_value()) ?
    opHdrHalMode.value() : mHDRRcfgInfo.hdrMode;

  switch (hdrHalMode) {
    case MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP:
    case MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_3EXP:
      return MTK_STAGGER_VALID_EXPOSURE_3;
    case MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP:
    case MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW:
    case MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP:
    case MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT:
    case MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT:
    case MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP:
      return MTK_STAGGER_VALID_EXPOSURE_2;
    case MTK_HDR_FEATURE_HDR_HAL_MODE_OFF:
      return MTK_STAGGER_VALID_EXPOSURE_1;
  }

  return MTK_STAGGER_VALID_EXPOSURE_NON;
}

auto HDRPolicyHelper::getSeamlessSmoothResult(
  uint32_t& requestAETargetMode,
  uint32_t& requestExpNum,
  uint32_t& requestHdrHalMode,
  uint64_t& requestSensorFeatureMode) -> bool {
  if ((mHDRRcfgInfo.hdrProcState == STATE_IDLE) ||
      (mHDRRcfgInfo.hdrProcState == STATE_DONE)) {
    requestAETargetMode = MTK_3A_FEATURE_AE_TARGET_MODE_NORMAL;
    requestExpNum = MTK_STAGGER_VALID_EXPOSURE_NON;
    requestHdrHalMode = mHDRRcfgInfo.reqHdrMode;
    requestSensorFeatureMode = NSIspTuning::ESensorFeature_OFF;
  } else if (mHDRRcfgInfo.hdrProcState == STATE_PROCESSING) {
    requestAETargetMode = getAETargetMode(mHDRRcfgInfo.reqHdrMode);
    requestExpNum = getValidExposureNum(mHDRRcfgInfo.reqHdrMode);
    requestHdrHalMode = mHDRRcfgInfo.reqHdrMode;
    requestSensorFeatureMode =
      getHDRSensorFeatureMode(mHDRRcfgInfo.reqHdrMode);
    MY_S_LOGD_IF(getDebugLevel(),
      "requestAETargetMode=%d requestExpNum=%d requestHdrHalMode=%d"
      "requestSensorFeatureMode=%s",
      requestAETargetMode, requestExpNum, requestHdrHalMode,
      dumpHDRSensorFeatureMode(requestSensorFeatureMode).c_str());
    return true;
  }
  return false;
}

bool HDRPolicyHelper::isConfigHdrOff() {
  bool cfgOff = false;
  MINT32 forcecfg = NSCam::Utils::Properties::property_get_int32(
                        "vendor.debug.vhdr.strategy.config.force", 0);

  if (forcecfg) {
    cfgOff = (forcecfg == 1) ? true : false;
  } else {
    if (mHDRStateEvaluator) {
        cfgOff = mHDRStateEvaluator->isConfigHdrOff();
    } else {
      MY_S_LOGE("mHDRStateEvaluator is NULL");
    }
  }
  if (cfgOff) {
    mHDRRcfgInfo.hdrProcState = STATE_IDLE;
    mHDRRcfgInfo.hdrMode = MTK_HDR_FEATURE_HDR_HAL_MODE_OFF;
    MY_S_LOGD("ConfigHdrOff, start with 1exp");
  }
  return cfgOff;
}
// (TODO)MTK: Need to consider the maximum buffer usage of supported VHDR modes
uint32_t HDRPolicyHelper::getBatchNum() {
  if ((mCfgHdrHalMode == MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP) ||
    (mCfgHdrHalMode == MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_3EXP)) {
    return 3;
  } else if ((mCfgHdrHalMode == MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP) ||
    (mCfgHdrHalMode == MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP) ||
    (mCfgHdrHalMode == MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW) ||
    (mCfgHdrHalMode == MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP)) {
    return 2;
  } else if (
    (mCfgHdrHalMode == MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT) ||
    (mCfgHdrHalMode == MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT)) {
    return 1;
  }
  return 0;
}

bool HDRPolicyHelper::isHalHDR() {
  return (mSupportList != MTK_HDR_FEATURE_HDR_HAL_MODE_OFF);
}

auto HDRPolicyHelper::updateAppConfigMode(HDRMode appHdrMode) -> bool {
  if (!mConfigured) {
    mHDRAppMode = appHdrMode;
    if (appHdrMode == HDRMode::VIDEO_ON) {
      mHDRRcfgInfo.hdrMode =
        static_cast<mtk_camera_metadata_enum_hdr_hal_mode>(mCfgHdrHalMode);
      mHDRStateEvaluator = std::make_shared<HDRStateEvaluator>(
          mSensorIdx, mHDRRcfgInfo.hdrMode, mSupportList);
    } else {
      mHDRRcfgInfo.hdrMode = MTK_HDR_FEATURE_HDR_HAL_MODE_OFF;
    }
    MY_S_LOGD_IF(
        getDebugLevel(),
        "[CONFIG]inAppHdrMode(%hhu):AppHdrMode(%hhu), "
        "HdrHalMode(%d)",
        appHdrMode, mHDRAppMode, mCfgHdrHalMode);
    mConfigured = true;
  }
  return true;
}

auto HDRPolicyHelper::evaluateHDRState(HDRCtrl& hdrCtrl) -> bool {
  MY_TRACE_API_LIFE(mEnableTrace);

  if (mOnDeviceTuning || mBypassReconfig) {
    MY_LOGD("Bypass reconfig check(%d,%d)", mOnDeviceTuning, mBypassReconfig);
    return false;
  }
  HDRReconfigInfo hdrRcfgInfo;
  //
  int32_t hdrHalMode = NSCam::Utils::Properties::property_get_int32(
                     "vendor.debug.vhdr.strategy.force", -1);
  if (hdrHalMode >= 0) {
    MY_LOGI("force hdrHalMode(%d), bypass HDRState evaluation", hdrHalMode);
    // TODO(MTK): Check range
    hdrRcfgInfo.hdrMode =
      static_cast<mtk_camera_metadata_enum_hdr_hal_mode>(hdrHalMode);
    hdrRcfgInfo.hdrProcState = STATE_DONE;
  }
  if (hdrHalMode < 0) {
    if (mHDRStateEvaluator) {
      hdrRcfgInfo = mHDRStateEvaluator->evaluateHDRState(mHDRRcfgInfo,
        hdrCtrl);
    } else {
      MY_S_LOGE("mHDRStateEvaluator is NULL");
    }
  }
  MY_S_LOGD_IF(getDebugLevel() ||
    mHDRRcfgInfo.hdrMode != hdrRcfgInfo.reqHdrMode,
    "HDR HAL MODE: %d=>%d(%d,%d)", mHDRRcfgInfo.hdrMode,
    hdrRcfgInfo.reqHdrMode, hdrRcfgInfo.hdrMode, hdrRcfgInfo.hdrProcState);
  //
  bool isStrategyChanged = false;
  if (hdrRcfgInfo.hdrProcState == STATE_PROCESSING) {
    mHDRRcfgInfo.hdrProcState = STATE_PROCESSING;
    mHDRRcfgInfo.reqHdrMode = hdrRcfgInfo.reqHdrMode;
  } else if ((hdrRcfgInfo.hdrProcState == STATE_DONE) &&
             (hdrRcfgInfo.hdrMode != mHDRRcfgInfo.hdrMode)) {
    mHDRRcfgInfo = hdrRcfgInfo;
    isStrategyChanged = true;
    if ((hdrRcfgInfo.hdrMode != MTK_HDR_FEATURE_HDR_HAL_MODE_OFF) &&
      !(hdrRcfgInfo.hdrMode & mSupportList)) {
      MY_LOGE("Incorrect HDR HAL Mode(0x%x) from HDR Evaluator,"
        "support list is (0x%x), please find AE algo owner",
        hdrRcfgInfo.hdrMode, mSupportList);
      std::string aeeStr = "CRDISPATCH_KEY:AE Algo";
      AEE_ASSERT(aeeStr);
    }
  }

  MY_S_LOGD_IF((getDebugLevel() || isStrategyChanged),
               "reqHdrMode(%d),isStrategyChanged(%d)",
               hdrRcfgInfo.reqHdrMode, isStrategyChanged);

  return true;
}

void HDRPolicyHelper::setHDRMode(const uint32_t hdrHalMode) {
  // keep hdrProcState/reqHdrMode for setting metadata after SMH
  mHDRRcfgInfo.hdrMode =
    static_cast<mtk_camera_metadata_enum_hdr_hal_mode>(hdrHalMode);
}

void HDRPolicyHelper::setEvaluateForbidden(bool isForbidden) {
  mEvaluateForbidden = isForbidden;
}

bool HDRPolicyHelper::isEvaluateForbidden() {
  return mEvaluateForbidden;
}

uint32_t HDRPolicyHelper::getMaxExpNum() {
  if ((mSupportList & MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP) ||
      (mSupportList & MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_3EXP)) {
    return 3;
  } else if ((mSupportList & MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP) ||
      (mSupportList & MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP) ||
      (mSupportList & MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW) ||
      (mSupportList & MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE)) {
    return 2;
  } else {
    return 1;
  }
}

void HDRPolicyHelper::updateAvailableHdrHalMode(uint32_t availableHdrHalMode) {
  mSupportList = availableHdrHalMode;
  mCfgHdrHalMode = getPriorMode(mSensorIdx, availableHdrHalMode);
}

void HDRPolicyHelper::updateCfgHdrHalMode(uint32_t hdrHalMode) {
  mCfgHdrHalMode = hdrHalMode;
}

std::unordered_map<uint32_t, uint32_t>& HDRPolicyHelper::getCropModeMap() {
  return mCropModeMap;
}

void HDRPolicyHelper::updateCropModeMap(
  uint32_t hdrHalMode, uint32_t sensorMode) {
  auto it = mCropModeMap.find(hdrHalMode);
  if (it != mCropModeMap.end()) {
    it->second = sensorMode;
  } else {
    mCropModeMap.emplace(hdrHalMode, sensorMode);
  }
}

std::optional<mtk_camera_metadata_enum_hdr_hal_mode>
  HDRPolicyHelper::sensorScenario2HdrHalMode(
    uint32_t sensorScenario) {
  switch (sensorScenario) {
    case MTK_HALCORE_SENSOR_SCENARIO_UNDEFINED:
    case MTK_HALCORE_SENSOR_SCENARIO_BIN:
    case MTK_HALCORE_SENSOR_SCENARIO_FULL_4CELL:
    case MTK_HALCORE_SENSOR_SCENARIO_FULL_BAYER:
    case MTK_HALCORE_SENSOR_SCENARIO_CROP_4CELL:
    case MTK_HALCORE_SENSOR_SCENARIO_CROP_BAYER:
      return MTK_HDR_FEATURE_HDR_HAL_MODE_OFF;
    case MTK_HALCORE_SENSOR_SCENARIO_STAGGER_2EXP_BAYER:
      return MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP;
    case MTK_HALCORE_SENSOR_SCENARIO_LBMF_2EXP_BAYER:
    case MTK_HALCORE_SENSOR_SCENARIO_LBMF_2EXP_CROP_BAYER:
    case MTK_HALCORE_SENSOR_SCENARIO_LBMF_2EXP_CROP_4CELL:
      return MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP;
    case MTK_HALCORE_SENSOR_SCENARIO_DCG_SENSOR_MERGE_12BIT_BAYER:
      return MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT;
    case MTK_HALCORE_SENSOR_SCENARIO_DCG_SENSOR_MERGE_14BIT_BAYER:
      return MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT;
    case MTK_HALCORE_SENSOR_SCENARIO_DCG_AP_MERGE_2EXP_BAYER:
      return MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP;
    default:
      MY_LOGE("cannot convert (%d) to HDR HAL MODE",
        sensorScenario);
      return std::nullopt;
  }
}

void HDRPolicyHelper::setForce1EXPinISZ(bool isForce1EXP) {
  mForce1EXPinISZ = isForce1EXP;
}

bool HDRPolicyHelper::isForce1EXPinISZ() {
  return mForce1EXPinISZ;
}

}  // namespace featuresetting
}  // namespace policy
}  // namespace pipeline
}  // namespace v3
}  // namespace NSCam
