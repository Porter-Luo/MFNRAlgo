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

#define LOG_TAG "ZSDHDRPlugin"

#include <stdlib.h>
#include <sys/prctl.h>
#include <map>
#include <memory>
#include <utility>
#include <vector>

#include "include/ZSDHDRImpl.h"

#include "mtkcam-core/utils/SImager/ISImager.h"

#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h"
#include "mtkcam-interfaces/utils/std/Format.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h"

using mcam::IImageBuffer;
using NSCam::IMetadata;
using NSCam::NSSImager::ISImager;
using NSCam::TuningUtils::FILE_DUMP_NAMING_HINT;
using NSCam::TuningUtils::RAW_PORT_NULL;
using NSCam::TuningUtils::YUV_PORT_NULL;
using NSCam::TuningUtils::scenariorecorder::DecisionInput;
using NSCam::TuningUtils::scenariorecorder::DECISION_FEATURE;

/******************************************************************************
 *
 ******************************************************************************/
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_LIB_ZSDHDR);

#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) \
  CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)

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
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

#define ASSERT(cond, msg)          \
  do {                             \
    if (!(cond)) {                 \
      printf("Failed: %s\n", msg); \
      return;                      \
    }                              \
  } while (0)

#define LIKELY(exp) (__builtin_expect(!!(exp), true))
#define UNLIKELY(exp) (__builtin_expect(!!(exp), false))

#define USER_STRING_LEN 50

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSPipelinePlugin {
/******************************************************************************
 *
 ******************************************************************************/
REGISTER_PLUGIN_PROVIDER(MultiFrame, ZSDHDRPluginProviderImp);

/******************************************************************************
 *
 ******************************************************************************/
static MINT32 exp2expLevel(const Exposure& exp) {
  MINT32 expLevel = MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL;
  switch (exp) {
    case Exposure::eNE:
      expLevel = MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL;
      break;
    case Exposure::eME:
      expLevel = MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_MEDIUM;
      break;
    case Exposure::eSE:
      expLevel = MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT;
      break;
    default:
      break;
  }
  return expLevel;
}

/******************************************************************************
 *
 ******************************************************************************/
ZSDHDRPluginProviderImp::
ZSDHDRPluginProviderImp()
  : mbIsTrigger(MFALSE)
  , mCfgCHDRHalMode(MTK_HDR_FEATURE_HDR_HAL_MODE_OFF)
  , mCHDRHalMode(MTK_HDR_FEATURE_HDR_HAL_MODE_OFF)
  , mCfgCHDRHalModeSub(MTK_HDR_FEATURE_HDR_HAL_MODE_OFF)
  , mCHDRHalModeSub(MTK_HDR_FEATURE_HDR_HAL_MODE_OFF)
  , mPrevSensorScenario(NSCam::SMH::Scenario::kNoN)
  , mCapSensorScenario(NSCam::SMH::Scenario::kNoN)
  , mPreCollectCount(0)
  , mSelector(nullptr) {
  CAM_ULOGM_APILIFE();

  mEnable = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.zsdhdr.enable", -1);

  mZSLMode = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.zsdhdr.mode", 0);
  mCHDRMode = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.zsdhdr.chdrmode", 0);

  mCamsvQBin = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.zsdhdr.camsvqbin", 0);

  mType = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.zsdhdr.type", 1);  // 0: YuvHDR, 1: RawHDR

  mClone = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.zsdhdr.clone", 0);

  mDumpBuffer = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.zsdhdr.dump", 0);

  initReqTable();

  initZsdBufferMaxNum();
}

/******************************************************************************
 *
 ******************************************************************************/
ZSDHDRPluginProviderImp::
~ZSDHDRPluginProviderImp() {
  CAM_ULOGM_APILIFE();
}

/******************************************************************************
 *
 ******************************************************************************/
const ZSDHDRPluginProviderImp::Property&
ZSDHDRPluginProviderImp::
property() {
  CAM_ULOGM_APILIFE();
  static Property prop;
  static bool inited;

  if (!inited) {
    prop.mName = "THIRD PARTY ZSDHDR";
    prop.mFeatures = TP_FEATURE_ZSDHDR;
    prop.mZsdBufferMaxNum = mZsdBufferMaxNum;
    prop.mThumbnailTiming = eTiming_P2;
    prop.mPriority = ePriority_Highest;
    inited = true;
  }

  return prop;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ZSDHDRPluginProviderImp::
negotiateSensorScenario(SensorSelection& sel) {
  // check app meta
  IMetadata* pAppInMeta = nullptr;
  bool isAppMeta = sel.mIMetadataApp.getControl() != NULL;
  if (isAppMeta) {
    pAppInMeta = sel.mIMetadataApp.getControl().get();
  }

  // check hal meta
  IMetadata* pHalInMeta = nullptr;
  bool isHalMeta = sel.mIMetadataHal.getControl() != NULL;
  if (isHalMeta) {
    pHalInMeta = sel.mIMetadataHal.getControl().get();
  }

  // ZSDHDR is force off
  if (mEnable == 0) {
    MY_LOGD("force ZSDHDR off");
    if (isHalMeta) {
      writeFeatureDecisionLog(sel.mSensorId, pHalInMeta, "force ZSDHDR off");
    }
    return false;
  }

  // ZSDHDR is off on low RAM devices
  bool isLowRamDevice = NSCam::Utils::Properties::property_get_bool(
      "ro.config.low_ram", false);
  if (isLowRamDevice) {
    MY_LOGI("low RAM device, force ZSDHDR off");
    if (isHalMeta) {
      writeFeatureDecisionLog(
          sel.mSensorId, pHalInMeta, "low RAM device, force ZSDHDR off");
    }
    return false;
  }

  // ZSDHDR is on/off by HDR scenario && Anti-Shake icon
  if (isAppMeta) {
    MUINT8 sceneMode = 0;

    bool ret = true;
    ret &= IMetadata::getEntry<MUINT8>(
        pAppInMeta, MTK_CONTROL_SCENE_MODE, sceneMode);

    if (UNLIKELY(!ret)) {
      MY_LOGE(
          "cannot get MTK_CONTROL_SCENE_MODE, force ZSDHDR off");
      if (isHalMeta) {
        writeFeatureDecisionLog(
            sel.mSensorId, pHalInMeta,
            "cannot get MTK_CONTROL_SCENE_MODE, force ZSDHDR off");
      }
      return false;
    }

    if (sceneMode != MTK_CONTROL_SCENE_MODE_HDR) {
      if (mEnable == 1) {
        MY_LOGD("force ZSDHDR on");
        if (isHalMeta) {
          writeFeatureDecisionLog(
              sel.mSensorId, pHalInMeta, "force ZSDHDR on");
        }
      } else {
        MY_LOGD(
            "not MTK_CONTROL_SCENE_MODE_HDR "
            "or MTK_MFNR_FEATURE_MFB_AIS, force ZSDHDR off");
        if (isHalMeta) {
          writeFeatureDecisionLog(
              sel.mSensorId, pHalInMeta,
              "not MTK_CONTROL_SCENE_MODE_HDR "
              "or MTK_MFNR_FEATURE_MFB_AIS, force ZSDHDR off");
        }
        return false;
      }
    }
  } else {
    MY_LOGE("cannot get App Meta, force ZSDHDR off");
    if (isHalMeta) {
      writeFeatureDecisionLog(
          sel.mSensorId, pHalInMeta,
          "cannot get App Meta, force ZSDHDR off");
    }
    return false;
  }

  // ZSDHDR is on/off by mCfgCHDRHalMode
  auto const& cfgHdrHalMode = sel.mState.mCfgCHDRHalMode;
  if (!(cfgHdrHalMode &
          (MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW |
          MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER |
          MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE |
          MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE |
          MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF))) {
    MY_LOGD("no supported CHDR mode (cfgHdrHalMode:%d), "
        "force ZSDHDR off", cfgHdrHalMode);
    if (isHalMeta) {
      writeFeatureDecisionLog(
          sel.mSensorId, pHalInMeta,
          "no supported CHDR mode, force ZSDHDR off");
    }
    return false;
  }

  // ZSDHDR is on/off by ZSL
  if (!sel.mState.mZslPoolReady || !sel.mState.mZslRequest) {
    MY_LOGD(
        "no supported ZSL (mZslPoolReady:%d mZslRequest:%d), "
        "force ZSDHDR off",
        sel.mState.mZslPoolReady, sel.mState.mZslRequest);
    if (isHalMeta) {
      writeFeatureDecisionLog(
          sel.mSensorId, pHalInMeta,
          "no supported ZSL, force ZSDHDR off");
    }
    return false;
  }

  // update decision
  if (!mCHDRMode) {
    sel.mDecision.mSensorScenario = sel.mState.mSensorScenario;
    mCHDRHalMode = sel.mState.mHDRHalMode;
  } else {
    switch (mCHDRMode) {
      case 1:
        sel.mDecision.mSensorScenario = NSCam::SMH::Scenario::kRcfg1Exp;
        mCHDRHalMode = MTK_HDR_FEATURE_HDR_HAL_MODE_OFF;
        break;
      case 2:
        sel.mDecision.mSensorScenario = NSCam::SMH::Scenario::kStagger2DOL;
        mCHDRHalMode = MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP;
        break;
      case 3:
        sel.mDecision.mSensorScenario = NSCam::SMH::Scenario::kStagger3DOL;
        mCHDRHalMode = MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP;
        break;
      case 4:
        sel.mDecision.mSensorScenario = NSCam::SMH::Scenario::kMStream30FPS;
        mCHDRHalMode = MTK_HDR_FEATURE_HDR_HAL_MODE_OFF;
        break;
      case 5:
        sel.mDecision.mSensorScenario = NSCam::SMH::Scenario::kMStream60FPS;
        mCHDRHalMode = MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW;
        break;
      case 6:
        sel.mDecision.mSensorScenario = NSCam::SMH::Scenario::kLBMF2EXP;
        mCHDRHalMode = MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP;
        break;
      case 7:
        sel.mDecision.mSensorScenario = NSCam::SMH::Scenario::kDCG12bit;
        mCHDRHalMode = MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT;
        break;
      case 8:
        sel.mDecision.mSensorScenario = NSCam::SMH::Scenario::kDCG14bit;
        mCHDRHalMode = MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT;
        break;
      case 9:
        sel.mDecision.mSensorScenario = NSCam::SMH::Scenario::kDcgAp2EXP;
        mCHDRHalMode = MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP;
        break;
      default:
        break;
    }
  }

  mbIsTrigger = true;
  mCfgCHDRHalMode = sel.mState.mCfgCHDRHalMode;
  mCfgCHDRHalModeSub = sel.mState.mCfgCHDRHalModeSub;
  mCHDRHalModeSub = sel.mState.mHDRHalModeSub;
  mPrevSensorScenario = (
      static_cast<uint32_t>(sel.mState.mSensorScenario) &
      (NSCam::SMH::kStaggerMask|NSCam::SMH::kMStreamMask|
      NSCam::SMH::kLBMFMask|NSCam::SMH::kDCGMask|NSCam::SMH::kDcgApMask));
  mCapSensorScenario = (
      static_cast<uint32_t>(sel.mDecision.mSensorScenario) &
      (NSCam::SMH::kStaggerMask|NSCam::SMH::kMStreamMask|
      NSCam::SMH::kLBMFMask|NSCam::SMH::kDCGMask|NSCam::SMH::kDcgApMask));
  MY_LOGD("mCfgCHDRHalMode:0x%X mCHDRHalMode:0x%X "
      "mCfgCHDRHalModeSub:0x%X mCHDRHalModeSub:0x%X "
      "mPrevSensorScenario:%s mCapSensorScenario:%s",
      mCfgCHDRHalMode, mCHDRHalMode, mCfgCHDRHalModeSub, mCHDRHalModeSub,
      NSCam::SMH::toString(
          static_cast<NSCam::SMH::Scenario>(mPrevSensorScenario)).c_str(),
      NSCam::SMH::toString(
          static_cast<NSCam::SMH::Scenario>(mCapSensorScenario)).c_str());
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ZSDHDRPluginProviderImp::
negotiate(Selection& sel) {
  CAM_ULOGM_APILIFE();

  if (sel.mPreCollectIndex != UINT8_MAX) {
    return negotiatePreCollectFrame(sel);
  } else {
    return negotiateNormalFrame(sel);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
ZSDHDRPluginProviderImp::
init() {
  CAM_ULOGM_APILIFE();
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ZSDHDRPluginProviderImp::
process(RequestPtr pRequest,
        RequestCallbackPtr pCallback) {
  CAM_ULOGM_APILIFE();

  // set thread's name
  ::prctl(PR_SET_NAME, "ZSDHDR Plugin", 0, 0, 0);

  // restore callback function for abort API
  if (pCallback != nullptr) {
    mpCallback = pCallback;
  }

  // check image and meta
  bool isIBufferFull = pRequest->mIBufferFull != nullptr;
  bool isIBufferFullME = pRequest->mIBufferFullME != nullptr;
  bool isIBufferFullSE = pRequest->mIBufferFullSE != nullptr;
  bool isOBufferFull = pRequest->mOBufferFull != nullptr;
  bool isIMetaHal = pRequest->mIMetadataHal != nullptr;
  bool isIMetaDynamic = pRequest->mIMetadataDynamic != nullptr;

  // decide bufferIndex
  int32_t bufferIndex = 0;
  if (isIMetaHal) {
    IMetadata* pIMetaHal = pRequest->mIMetadataHal->acquire();
    bufferIndex = getBufferIndex(pIMetaHal);
  }

  // TODO(MTK): for debug, remove it later
  // dump request info
  if (isIMetaHal) {
    IMetadata* pIMetaHal = pRequest->mIMetadataHal->acquire();
    dumpDebugInfo(pIMetaHal);
  }

  // lambda function
  auto dumpBufferInfo = [&](
      IImageBuffer* pIImgBuffer, const char* pIOString) {
    MY_LOGD(
        "[%s] Full image VA:%p FD:%d "
        "size:(%d,%d) fmt:0x%x planecount:%zu colorOrder:%d",
        pIOString,
        (void*)pIImgBuffer->getBufVA(0),
        pIImgBuffer->getFD(),
        pIImgBuffer->getImgSize().w, pIImgBuffer->getImgSize().h,
        pIImgBuffer->getImgFormat(),
        pIImgBuffer->getPlaneCount(),
        pIImgBuffer->getColorArrangement());

    if (mDumpBuffer) {
      // dump input buffer
      char userString[USER_STRING_LEN];
      auto cx = snprintf(userString, USER_STRING_LEN,
          "zsdhdr-%s-%d", pIOString, pRequest->mRequestIndex);
      IMetadata* pHalMeta = pRequest->mIMetadataHal->acquire();
      dumpBuffer(pHalMeta, pRequest->mSensorId, pIImgBuffer, userString);
    }
  };

  // get input buffer & query colorOrder
  int colorOrder = -1;
  IImageBuffer* pIImgBufferToCopy = nullptr;
  if (isIBufferFull) {
    if (mType == Domain::YuvHDR) {
      IImageBuffer* pIImgBuffer = pRequest->mIBufferFull->acquire();
      pIImgBufferToCopy = pIImgBuffer;
    } else {
      std::vector<IImageBuffer*> vpIImgBuffer =
          pRequest->mIBufferFull->acquireMulti();
      if (bufferIndex < vpIImgBuffer.size()) {
        pIImgBufferToCopy = vpIImgBuffer.at(bufferIndex);
      } else {
        MY_LOGW("cannot get mIBufferFull with bufferIndex(%d)", bufferIndex);
      }
    }

    if (pIImgBufferToCopy) {
      colorOrder = pIImgBufferToCopy->getColorArrangement();
      dumpBufferInfo(pIImgBufferToCopy, "IN-NE");
    }
  }

  if (isIBufferFullME) {
    IImageBuffer* pIImgBufferToDump = nullptr;
    if (mType == Domain::YuvHDR) {
      IImageBuffer* pIImgBuffer = pRequest->mIBufferFullME->acquire();
      pIImgBufferToDump = pIImgBuffer;
    } else {
      std::vector<IImageBuffer*> vpIImgBuffer =
          pRequest->mIBufferFullME->acquireMulti();
      if (bufferIndex < vpIImgBuffer.size()) {
        pIImgBufferToDump = vpIImgBuffer.at(bufferIndex);
      } else {
        MY_LOGW("cannot get mIBufferFullME with bufferIndex(%d)", bufferIndex);
      }
    }

    if (pIImgBufferToDump) {
      pIImgBufferToDump->getColorArrangement();
      dumpBufferInfo(pIImgBufferToDump, "IN-ME");
    }
  }

  if (isIBufferFullSE) {
    IImageBuffer* pIImgBufferToDump = nullptr;
    if (mType == Domain::YuvHDR) {
      IImageBuffer* pIImgBuffer = pRequest->mIBufferFullSE->acquire();
      pIImgBufferToDump = pIImgBuffer;
    } else {
      std::vector<IImageBuffer*> vpIImgBuffer =
          pRequest->mIBufferFullSE->acquireMulti();
      if (bufferIndex < vpIImgBuffer.size()) {
        pIImgBufferToDump = vpIImgBuffer.at(bufferIndex);
      } else {
        MY_LOGW("cannot get mIBufferFullSE with bufferIndex(%d)", bufferIndex);
      }
    }

    if (pIImgBufferToDump) {
      pIImgBufferToDump->getColorArrangement();
      dumpBufferInfo(pIImgBufferToDump, "IN-SE");
    }
  }

  if (mCamsvQBin) {
    bool isCamsvQBinRAW = pRequest->mIBufferCamsvQBinRAW != nullptr;
    if (isCamsvQBinRAW) {
      std::vector<IImageBuffer*> vpIImgBufferCamsvQBinRAW =
          pRequest->mIBufferCamsvQBinRAW->acquireMulti();
      if (bufferIndex < vpIImgBufferCamsvQBinRAW.size()) {
        IImageBuffer* pIImgBufferCamsvQBinRAW =
            vpIImgBufferCamsvQBinRAW.at(bufferIndex);
        dumpBufferInfo(pIImgBufferCamsvQBinRAW, "IN");
      } else {
        MY_LOGW("cannot get mIBufferCamsvQBinRAW "
            "with bufferIndex(%d)", bufferIndex);
      }
    }
  }

  // get output buffer & copy input buffer to output buffer
  if (isOBufferFull && pIImgBufferToCopy) {
    IImageBuffer* pOImgBuffer = pRequest->mOBufferFull->acquire();

    if (pOImgBuffer) {
      // copy input buffer to output buffer
      if (mType == Domain::YuvHDR) {
        ISImager *pISImager = ISImager::createInstance(pIImgBufferToCopy);
        if (LIKELY(pISImager)) {
          if (!pISImager->setTargetImgBuffer(pOImgBuffer)) {
            MY_LOGW("SImager::setTargetImgBuffer fail");
          }
          if (!pISImager->execute()) {
            MY_LOGW("SImager::execute fail");
          }
          pISImager->destroyInstance();
        } else {
          MY_LOGW("ISImager::createInstance fail");
        }
      } else {
        for (size_t i = 0; i < pOImgBuffer->getPlaneCount(); ++i) {
          size_t planeBufSize = pOImgBuffer->getBufSizeInBytes(i);
          MUINT8* srcPtr =
              reinterpret_cast<MUINT8*>(pIImgBufferToCopy->getBufVA(i));
          void* dstPtr =
              reinterpret_cast<void*>(pOImgBuffer->getBufVA(i));
          memcpy(dstPtr, srcPtr, planeBufSize);
        }

        // set color arrangement
        pOImgBuffer->setColorArrangement(colorOrder);
      }
      dumpBufferInfo(pOImgBuffer, "OUT");
    }
  }

  mvpRequest.push_back(pRequest);
  MY_LOGD("collect request(%d/%d)",
      pRequest->mRequestIndex+1, pRequest->mRequestCount);

  if (pRequest->mRequestIndex == pRequest->mRequestCount - 1) {
    MY_LOGD("have collected all requests");

    // perform callback
    for (auto& req : mvpRequest) {
      MY_LOGD("callback request(%d/%d) %p",
          req->mRequestIndex+1, req->mRequestCount, pCallback.get());
      if (pCallback != nullptr) {
          pCallback->onCompleted(req, 0);
      }
    }

    // clear data
    mvpRequest.clear();
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void
ZSDHDRPluginProviderImp::
abort(std::vector<RequestPtr>& pRequests) {
  CAM_ULOGM_APILIFE();

  bool isAbort = false;

  if (mpCallback == nullptr) {
    MY_LOGE("callbackptr is null");
  }

  for (auto& req : pRequests) {
    isAbort = false;

    for (std::vector<RequestPtr>::iterator it = mvpRequest.begin();
        it != mvpRequest.end(); ++it) {
      if ((*it) == req) {
        mvpRequest.erase(it);
        mpCallback->onAborted(req);
        isAbort = true;
        break;
      }
    }

    if (!isAbort) {
      MY_LOGW("desire abort request[%d] is not found", req->mRequestIndex);
    }
  }

  if (!mvpRequest.empty()) {
    MY_LOGW("abort() does not clean all the requests");
  } else {
    MY_LOGW("abort() cleans all the requests");
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
ZSDHDRPluginProviderImp::
uninit() {
  CAM_ULOGM_APILIFE();
}

/******************************************************************************
 *
 ******************************************************************************/
void
ZSDHDRPluginProviderImp::
initZsdBufferMaxNum() {
  mZsdBufferMaxNum = 0;
  for (auto const& [reqKey, reqValue] : mReqTable) {
    if (reqValue.size() > mZsdBufferMaxNum) {
      mZsdBufferMaxNum = reqValue.size();
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ZSDHDRPluginProviderImp::
negotiateNormalFrame(Selection& sel) {
  // check app meta
  IMetadata* pAppInMeta = nullptr;
  bool isAppMeta = sel.mIMetadataApp.getControl() != NULL;
  if (isAppMeta) {
    pAppInMeta = sel.mIMetadataApp.getControl().get();
  }

  // check hal meta
  IMetadata* pHalInMeta = nullptr;
  bool isHalMeta = sel.mIMetadataHal.getControl() != NULL;
  if (isHalMeta) {
    pHalInMeta = sel.mIMetadataHal.getControl().get();
  }

  if (sel.mRequestIndex == 0) {
    if (!mbIsTrigger)
      return false;

    if (!initReqSetting(sel)) {
      MY_LOGF("initReqSetting fail!!!");
    }

    if (sel.mRequestIndex == 0) {
      sel.mDecision.mZslEnabled = NSCam::ZslPolicy::eZslFlow_ON;
      sel.mDecision.mZslPolicy.pSelector = getSelector(sel);
    }
  }

  sel.mRequestCount = mvReqSetting.size();
  sel.mPreCollectCount = mPreCollectCount;

  configIO(sel);

  // set additional metadata
  if (isAppMeta && isHalMeta) {
    MetadataPtr pAppAdditional = std::make_shared<IMetadata>();
    MetadataPtr pHalAddtional = std::make_shared<IMetadata>();

    IMetadata* pAppMeta = pAppAdditional.get();
    IMetadata* pHalMeta = pHalAddtional.get();

    sel.mIMetadataApp.setAddtional(pAppAdditional);
    sel.mIMetadataHal.setAddtional(pHalAddtional);
  }

  // reset
  mbIsTrigger = false;

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ZSDHDRPluginProviderImp::
negotiatePreCollectFrame(Selection& sel) {
  // check app meta
  IMetadata* pAppInMeta = nullptr;
  bool isAppMeta = sel.mIMetadataApp.getControl() != NULL;
  if (isAppMeta) {
    pAppInMeta = sel.mIMetadataApp.getControl().get();
  }

  // check hal meta
  IMetadata* pHalInMeta = nullptr;
  bool isHalMeta = sel.mIMetadataHal.getControl() != NULL;
  if (isHalMeta) {
    pHalInMeta = sel.mIMetadataHal.getControl().get();
  }

  sel.mPreCollectCount = mPreCollectCount;

  // set additional metadata
  if (isAppMeta && isHalMeta) {
    MetadataPtr pAppAdditional = std::make_shared<IMetadata>();
    MetadataPtr pHalAddtional = std::make_shared<IMetadata>();

    IMetadata* pAppMeta = pAppAdditional.get();
    IMetadata* pHalMeta = pHalAddtional.get();

    updatePreCollectMeta(sel.mPreCollectIndex, pAppMeta, pHalMeta);

    sel.mIMetadataApp.setAddtional(pAppAdditional);
    sel.mIMetadataHal.setAddtional(pHalAddtional);
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ZSDHDRPluginProviderImp::
initReqSetting(const Selection& sel) {
  bool ret = true;

  auto const reqKey = std::make_tuple(
      (sel.mState.mMultiFDEn ? !mClone : false),
      mPrevSensorScenario,
      static_cast<ZSLMode>(mZSLMode),
      mCapSensorScenario);
  if (mReqTable.count(reqKey)) {
    mvReqSetting = mReqTable.at(reqKey);
    MY_LOGI("found reqKey(mMultiFDEn:%d mClone:%d mPrevSensorScenario:%s "
        "mZSLMode:%d mCapSensorScenario:%s) in reqTable",
        sel.mState.mMultiFDEn, mClone,
        NSCam::SMH::toString(
            static_cast<NSCam::SMH::Scenario>(mPrevSensorScenario)).c_str(),
        mZSLMode,
        NSCam::SMH::toString(
            static_cast<NSCam::SMH::Scenario>(mCapSensorScenario)).c_str());
  } else {
    ret = false;
    MY_LOGW("no matching reqKey(mMultiFDEn:%d mClone:%d mPrevSensorScenario:%s "
        "mZSLMode:%d mCapSensorScenario:%s) in reqTable",
        sel.mState.mMultiFDEn, mClone,
        NSCam::SMH::toString(
            static_cast<NSCam::SMH::Scenario>(mPrevSensorScenario)).c_str(),
        mZSLMode,
        NSCam::SMH::toString(
            static_cast<NSCam::SMH::Scenario>(mCapSensorScenario)).c_str());
  }

  if (ret) {
    mPreCollectExpLevel.clear();
    mPreCollectCount = 0;
    for (auto const& reqSetting : mvReqSetting) {
      auto const& idx = reqSetting.mIndex;
      if (reqSetting.mCategory == Category::ePreCollect) {
        if (mPreCollectExpLevel.count(idx)) {
          auto& vExpLevel = mPreCollectExpLevel.at(idx);
          for (auto const& vExp : reqSetting.mvExp) {
            vExpLevel.push_back(exp2expLevel(vExp));
          }
        } else {
          std::vector<MINT32> vExpLevel;
          for (auto const& vExp : reqSetting.mvExp) {
            vExpLevel.push_back(exp2expLevel(vExp));
          }
          mPreCollectExpLevel.emplace(
              idx, std::move(vExpLevel));
        }

        if ((idx + 1) > mPreCollectCount) {
          mPreCollectCount = idx + 1;
        }
      }
    }
  }

  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<ISelector>
ZSDHDRPluginProviderImp::
getSelector(const Selection& sel) {
  std::vector<ZSDHDRSelector::ReqSetting> vDstReqSetting;
  for (auto const& srcReqSetting : mvReqSetting) {
    vDstReqSetting.emplace_back(
        srcReqSetting.mCategory,
        srcReqSetting.mIndex,
        srcReqSetting.mvExp);
  }

  ZSDHDRSelector::InitParam param = {
    .mvReqSetting = vDstReqSetting,
    .mCfgCHDRHalMode = mCfgCHDRHalMode,
    .mCHDRHalMode = mCHDRHalMode,
    .mCfgCHDRHalModeSub = mCfgCHDRHalModeSub,
    .mCHDRHalModeSub = mCHDRHalModeSub,
    .mSensorId = sel.mSensorId,
    .mFeatures = property().mFeatures,
    .mbMultiFDEn = sel.mState.mMultiFDEn,
  };

  mSelector = std::make_shared<ZSDHDRSelector>(param);

  return mSelector;
}

/******************************************************************************
 *
 ******************************************************************************/
void
ZSDHDRPluginProviderImp::
configIO(Selection& sel) {
  int inputFormat = NSCam::eImgFmt_NV21;
  int outputFormat = NSCam::eImgFmt_NV21;
  if (mType == Domain::RawHDR) {
    if (mCHDRHalMode &
        (MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT)) {
      if (sel.mState.mUFBCBayerEn) {
        inputFormat = NSCam::eImgFmt_UFBC_BAYER12;
        outputFormat = NSCam::eImgFmt_UFBC_BAYER12;
      } else {
        inputFormat = NSCam::eImgFmt_BAYER12;
        outputFormat = NSCam::eImgFmt_BAYER12;
      }
    } else if (mCHDRHalMode &
        (MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT)) {
      if (sel.mState.mUFBCBayerEn) {
        inputFormat = NSCam::eImgFmt_UFBC_BAYER14;
        outputFormat = NSCam::eImgFmt_UFBC_BAYER14;
      } else {
        inputFormat = NSCam::eImgFmt_BAYER14;
        outputFormat = NSCam::eImgFmt_BAYER14;
      }
    } else {
      if (sel.mState.mUFBCBayerEn) {
        inputFormat = NSCam::eImgFmt_UFBC_BAYER10;
        outputFormat = NSCam::eImgFmt_UFBC_BAYER10;
      } else {
        inputFormat = NSCam::eImgFmt_BAYER10;
        outputFormat = NSCam::eImgFmt_BAYER10;
      }
    }

    if (mCamsvQBin) {
      sel.mIBufferCamsvQBinRAW
          .setRequired(MTRUE)
          .addAcceptedFormat(NSCam::eImgFmt_BAYER10)
          .addAcceptedSize(eImgSize_Resized);
    }
  }

  sel.mIBufferFull
      .setRequired(MTRUE)
      .addAcceptedFormat(inputFormat)
      .addAcceptedSize(eImgSize_Full);
  if (sel.mState.mMultiFDEn) {
    // ME
    if (mCHDRHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP) {
      sel.mIBufferFullME
          .setRequired(MTRUE)
          .addAcceptedFormat(inputFormat)
          .addAcceptedSize(eImgSize_Full);
    }

    // SE
    if (mCHDRHalMode &
        (MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP|
        MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP|
        MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW|
        MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP|
        MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP)) {
      sel.mIBufferFullSE
          .setRequired(MTRUE)
          .addAcceptedFormat(inputFormat)
          .addAcceptedSize(eImgSize_Full);
    }
  }

  sel.mIMetadataDynamic.setRequired(MTRUE);
  sel.mIMetadataApp.setRequired(MTRUE);
  sel.mIMetadataHal.setRequired(MTRUE);

  // Only main frame has output buffer
  if (sel.mRequestIndex == 0) {
    sel.mOBufferFull
        .setRequired(MTRUE)
        .addAcceptedFormat(outputFormat)
        .addAcceptedSize(eImgSize_Full);
    if (mType == Domain::RawHDR) {
      sel.mOBufferFull.setAlignment(64, 0);
    }
    sel.mOMetadataApp.setRequired(MTRUE);
    sel.mOMetadataHal.setRequired(MTRUE);
  } else {
    sel.mOBufferFull.setRequired(MFALSE);
    sel.mOMetadataApp.setRequired(MFALSE);
    sel.mOMetadataHal.setRequired(MFALSE);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t
ZSDHDRPluginProviderImp::
getBufferIndex(const IMetadata* pMeta) {
  int32_t bufferIndex = 0;

  if (IMetadata::getEntry<MINT32>(
      pMeta, MTK_FEATURE_VALID_IMAGE_INDEX, bufferIndex)) {
    MY_LOGD("get bufferIndex(%d) from MTK_FEATURE_VALID_IMAGE_INDEX",
        bufferIndex);
  } else {
    IMetadata::IEntry entry =
        pMeta->entryFor(MTK_HDR_BLOB_IMGO_ORDER);
    if (!entry.isEmpty()) {
      auto entrySize = entry.count();
      for (int idx = 0; idx < entrySize; ++idx) {
        auto tmp = entry.itemAt(idx, Type2Type<MUINT8>());
        if (tmp == MTK_HDR_IMGO_NE) {
          bufferIndex = idx;
          break;
        }
      }
      MY_LOGD("get bufferIndex(%d) from MTK_HDR_BLOB_IMGO_ORDER", bufferIndex);
    } else {
      MY_LOGW("cannot get bufferIndex from metadata");
    }
  }

  return bufferIndex;
}

/******************************************************************************
 *
 ******************************************************************************/
void
ZSDHDRPluginProviderImp::
updatePreCollectMeta(
    const MUINT8& idx,
    IMetadata* pAppMeta,
    IMetadata* pHalMeta) {
  if (mPreCollectExpLevel.count(idx)) {
    char aeExpCompKey[256];
    if (snprintf(aeExpCompKey, sizeof(aeExpCompKey),
        "vendor.debug.camera.zsdhdr.aeexpcomp.%d", idx) < 0) {
      MY_LOGW("snprintf failed");
    }
    int32_t manualAeExpComp =
        NSCam::Utils::Properties::property_get_int32(aeExpCompKey, 0);

    char aeHdrNe2SeRatioKey[256];
    if (snprintf(aeHdrNe2SeRatioKey, sizeof(aeHdrNe2SeRatioKey),
        "vendor.debug.camera.zsdhdr.aehdrratio.ne2se.%d", idx) < 0) {
      MY_LOGW("snprintf failed");
    }
    int32_t manualAeHdrNe2SeRatio =
        NSCam::Utils::Properties::property_get_int32(
            aeHdrNe2SeRatioKey, 1000);

    char aeHdrNe2MeRatioKey[256];
    if (snprintf(aeHdrNe2MeRatioKey, sizeof(aeHdrNe2MeRatioKey),
        "vendor.debug.camera.zsdhdr.aehdrratio.ne2me.%d", idx) < 0) {
      MY_LOGW("snprintf failed");
    }
    int32_t manualAeHdrNe2MeRatio =
        NSCam::Utils::Properties::property_get_int32(
            aeHdrNe2MeRatioKey, 1000);

    IMetadata::setEntry<MINT32>(pAppMeta,
        MTK_CONTROL_AE_EXPOSURE_COMPENSATION, manualAeExpComp);

    std::ostringstream oss;
    oss << "idx:" << static_cast<int32_t>(idx) << ' ';

    auto const& vExpLevel = mPreCollectExpLevel.at(idx);
    if (vExpLevel.size() == 3) {
      IMetadata::IEntry entry(MTK_3A_FEATURE_AE_HDR_RATIO);
      entry.push_back(manualAeHdrNe2SeRatio, NSCam::Type2Type<MINT32>());
      entry.push_back(manualAeHdrNe2MeRatio, NSCam::Type2Type<MINT32>());
      pAppMeta->update(entry.tag(), entry);

      oss << "manualAeExpComp:" << manualAeExpComp
          << " manualAeHdrNe2SeRatio:" << manualAeHdrNe2SeRatio
          << " manualAeHdrNe2MeRatio:" << manualAeHdrNe2MeRatio << ' ';
    } else if (vExpLevel.size() == 2) {
      IMetadata::setEntry<MINT32> (pAppMeta,
          MTK_3A_FEATURE_AE_HDR_RATIO, manualAeHdrNe2SeRatio);

      oss << "manualAeExpComp:" << manualAeExpComp
          << " manualAeHdrNe2SeRatio:" << manualAeHdrNe2SeRatio << ' ';
    }

    IMetadata::setEntry<MUINT8>(pAppMeta,
        MTK_CONTROL_AE_LOCK, MTK_CONTROL_AE_LOCK_ON);

    oss << "vExpLevel:";
    for (auto const& expLevel : vExpLevel) {
      oss << expLevel << ' ';
    }
    MY_LOGD("%s", oss.str().c_str());
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
ZSDHDRPluginProviderImp::
dumpDebugInfo(const IMetadata* pMeta) {
  MINT32 aeTargetMode = -1, validExpNum = -1, ispFusNum = -1;
  IMetadata::getEntry<MINT32>(
      pMeta, MTK_3A_FEATURE_AE_TARGET_MODE, aeTargetMode);
  IMetadata::getEntry<MINT32>(
      pMeta, MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM, validExpNum);
  IMetadata::getEntry<MINT32>(
      pMeta, MTK_3A_ISP_FUS_NUM, ispFusNum);

  MY_LOGD(
      "mType:%d mZSLMode:%d "
      "aeTargetMode:%d validExpNum:%d ispFusNum:%d",
      mType, mZSLMode,
      aeTargetMode, validExpNum, ispFusNum);
}

/******************************************************************************
 *
 ******************************************************************************/
void
ZSDHDRPluginProviderImp::
dumpBuffer(const IMetadata* pHalMeta,
           const MINT32 sensorId,
           IImageBuffer* pIImgBuffer,
           const char* pUserString) {
  char fileName[256] = "";

  FILE_DUMP_NAMING_HINT hint{};
  memset(&hint, 0, sizeof(FILE_DUMP_NAMING_HINT));

  // extract hint from metadata
  extract(&hint, pHalMeta);

  // extract hint from sensor
  extract_by_SensorOpenId(&hint, sensorId);

  // extract hint from buffer
  extract(&hint, pIImgBuffer);

  if (mType == Domain::RawHDR) {
    genFileName_RAW(
        fileName, sizeof(fileName), &hint, RAW_PORT_NULL, pUserString);
  } else {
    genFileName_YUV(
        fileName, sizeof(fileName), &hint, YUV_PORT_NULL, pUserString);
  }

  pIImgBuffer->saveToFile(fileName);
}

/******************************************************************************
 *
 ******************************************************************************/
void
ZSDHDRPluginProviderImp::
writeFeatureDecisionLog(int32_t sensorId,
                        IMetadata* pHalInMeta,
                        const char* log) {
  DecisionInput decisionParam;
  decisionParam.staticInfo.sensorId = sensorId;
  decisionParam.staticInfo.moduleId =
    NSCam::Utils::ULog::MOD_P2_CAPTURE_LIB_ZSDHDR;
  decisionParam.decisionType =
      NSCam::TuningUtils::scenariorecorder::DECISION_FEATURE;
  decisionParam.isCapture = true;
  WRITE_DECISION_LOG_INTO_FILE(pHalInMeta, decisionParam, "%s", log);
}

/******************************************************************************
 *
 ******************************************************************************/
};  // namespace NSPipelinePlugin
};  // namespace NSCam
