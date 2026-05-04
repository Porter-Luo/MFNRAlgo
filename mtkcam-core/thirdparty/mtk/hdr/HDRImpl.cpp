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

#define LOG_TAG "HDRPlugin"

#include "include/HDRImpl.h"

#include <stdlib.h>
#include <sys/prctl.h>

#include <memory>
#include <string>
#include <vector>
#include <cmath>

#include "mtkcam-core/utils/SImager/ISImager.h"
#include "mtkcam-interfaces/feature/hdr/BracketingHelper.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h"
#include "mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/std/Format.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

namespace MPlugin = NSCam::NSPipelinePlugin;
using MPlugin::HDRPluginProviderImp;
using mcam::IImageBuffer;
using NSCam::IMetadata;
using NSCam::NSPipelinePlugin::MultiFramePlugin;
using NSCam::NSSImager::ISImager;
using NSCam::TuningUtils::FILE_DUMP_NAMING_HINT;
using NSCam::TuningUtils::RAW_PORT_NULL;
using NSCam::TuningUtils::YUV_PORT_NULL;
using NSCam::TuningUtils::scenariorecorder::DecisionInput;
using NSCam::TuningUtils::scenariorecorder::DECISION_FEATURE;
using MPlugin::EvcInfo;

/******************************************************************************
 *
 ******************************************************************************/
CAM_ULOG_DECLARE_MODULE_ID(MOD_PHASED_OUT);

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
//
#define ASSERT(cond, msg)          \
  do {                             \
    if (!(cond)) {                 \
      printf("Failed: %s\n", msg); \
      return;                      \
    }                              \
  } while (0)
//
#define FUNCTION_IN MY_LOGD("%s +", __FUNCTION__)
#define FUNCTION_OUT MY_LOGD("%s -", __FUNCTION__)
//
#define LIKELY(exp) (__builtin_expect(!!(exp), true))
#define UNLIKELY(exp) (__builtin_expect(!!(exp), false))
// constant
#define DEFAULT_REQUEST_COUNT 3
#define DEFAULT_EVC_MAX 2.0
#define DEFAULT_EVC_MIN -2.0
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSPipelinePlugin {
REGISTER_PLUGIN_PROVIDER(MultiFrame, HDRPluginProviderImp);
};  // namespace NSPipelinePlugin
};  // namespace NSCam

/******************************************************************************
 *
 ******************************************************************************/
HDRPluginProviderImp::HDRPluginProviderImp()
    : mDumpBuffer(0), mvpRequest(), mpCallback() {
  CAM_ULOGM_APILIFE();
  mEnable = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.hdr.enable", -1);
  mAlgoType = NSCam::Utils::Properties::property_get_int32(
      "vendor.camera.hdr.type", 0);
  mDumpBuffer = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.hdr.dump", 0);
  mRunFormatBit = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.hdr.formatBit", 10);

  // for MTK bracketing debug
  mEnableBracketing = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.hdr.bracketing.enable", 0);
  // initialize evc list with default reqeust count and range
  if (DEFAULT_REQUEST_COUNT > 2) {
    mEvcList.resize(DEFAULT_REQUEST_COUNT);
    float rangeAvg = static_cast<float>(DEFAULT_EVC_MAX - DEFAULT_EVC_MIN) /
                                       (DEFAULT_REQUEST_COUNT - 2);
    for (int i = 0; i < mEvcList.size(); i++) {
      mEvcList.at(i) = (i == 0)? 0.0 : DEFAULT_EVC_MIN + rangeAvg * (i - 1);
    }
  } else if (DEFAULT_REQUEST_COUNT == 2) {
    mEvcList.push_back(0.0);
    mEvcList.push_back(DEFAULT_EVC_MIN);
  } else {
    mEvcList.push_back(0.0);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
HDRPluginProviderImp::~HDRPluginProviderImp() {
  CAM_ULOGM_APILIFE();
}

/******************************************************************************
 *
 ******************************************************************************/
const HDRPluginProviderImp::Property& HDRPluginProviderImp::property() {
  CAM_ULOGM_APILIFE();
  static Property prop;
  static bool inited;

  int frameCount = DEFAULT_REQUEST_COUNT;

  if (mEnableBracketing) {
    // for MTK bracketing debug
    frameCount = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.hdr.bracketing.count", DEFAULT_REQUEST_COUNT);
  }

  if (!inited) {
    prop.mName = "THIRD PARTY HDR";
    prop.mFeatures = MPlugin::TP_FEATURE_HDR;
    prop.mZsdBufferMaxNum = frameCount;
    prop.mThumbnailTiming = MPlugin::eTiming_P2;
    prop.mPriority = MPlugin::ePriority_Highest;
    inited = true;
  }

  return prop;
}

/******************************************************************************
 *
 ******************************************************************************/
bool HDRPluginProviderImp::negotiate(Selection& sel) {
  CAM_ULOGM_APILIFE();

  // check meta
  IMetadata* pAppInMeta = nullptr;
  IMetadata* pHalInMeta = nullptr;
  bool isAppMeta = sel.mIMetadataApp.getControl() != NULL;
  bool isHalMeta = sel.mIMetadataHal.getControl() != NULL;
  if (isAppMeta) {
    pAppInMeta = sel.mIMetadataApp.getControl().get();
  }
  if (isHalMeta) {
    pHalInMeta = sel.mIMetadataHal.getControl().get();
  }

  if (mEnable == 0) {
    MY_LOGD("force HDR off");
    if (isHalMeta) {
      writeFeatureDecisionLog(sel.mSensorId, pHalInMeta, "force HDR off");
    }
    return false;
  }

  // HDR is off on low RAM devices
  bool isLowRamDevice = NSCam::Utils::Properties::property_get_bool(
      "ro.config.low_ram", false);
  if (isLowRamDevice) {
    MY_LOGI("low RAM device, force HDR off");
    if (isHalMeta) {
      writeFeatureDecisionLog(
          sel.mSensorId, pHalInMeta, "low RAM device, force HDR off");
    }
    return false;
  }

  // HDR on/off based on HDR scenario
  if (isAppMeta) {
    MUINT8 sceneMode = 0;
    bool ret = IMetadata::getEntry<MUINT8>(
        pAppInMeta, MTK_CONTROL_SCENE_MODE, sceneMode);

    if (UNLIKELY(!ret)) {
      MY_LOGE("cannot get MTK_CONTROL_SCENE_MODE");
      if (isHalMeta) {
        writeFeatureDecisionLog(
            sel.mSensorId, pHalInMeta, "cannot get MTK_CONTROL_SCENE_MODE");
      }
      return false;
    }

    if (sceneMode != MTK_CONTROL_SCENE_MODE_HDR) {
      if (mEnable == 1) {
        MY_LOGD("force HDR on");
        if (isHalMeta) {
          writeFeatureDecisionLog(
              sel.mSensorId, pHalInMeta, "force HDR on");
        }
      } else {
        MY_LOGD("no need to execute HDR");
        if (isHalMeta) {
          writeFeatureDecisionLog(
              sel.mSensorId, pHalInMeta, "no need to execute HDR");
        }
        return false;
      }
    }
  } else {
    MY_LOGE("cannot get App Meta");
    if (isHalMeta) {
      writeFeatureDecisionLog(
          sel.mSensorId, pHalInMeta, "cannot get App Meta");
    }
    return false;
  }

  if (mEnableBracketing) {
    // for MTK bracketing debug
    sel.mRequestCount = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.hdr.bracketing.count", DEFAULT_REQUEST_COUNT);
  } else {
    sel.mRequestCount = DEFAULT_REQUEST_COUNT;
  }

  // decide input/outputt format
  NSCam::EImageFormat fmt =
    (mRunFormatBit == 10) ? NSCam::eImgFmt_MTK_YUV_P010 : NSCam::eImgFmt_NV21;
  int inputFormat = fmt;
  int outputFormat = fmt;
  if (mAlgoType == RawDomainHDR) {
    if (sel.mState.mUFBCBayerEn) {
      inputFormat = NSCam::eImgFmt_UFBC_BAYER10;   // default format
      outputFormat = NSCam::eImgFmt_UFBC_BAYER10;  // default format
    } else {
      inputFormat = NSCam::eImgFmt_BAYER10_UNPAK;   // default format
      outputFormat = NSCam::eImgFmt_BAYER10_UNPAK;  // default format
    }
    sel.mDecision.mNeedUnpackRaw = true;
  }

  sel.mIBufferFull.setRequired(MTRUE)
      .addAcceptedFormat(inputFormat)
      .addAcceptedSize(MPlugin::eImgSize_Full);
  sel.mIMetadataDynamic.setRequired(MTRUE);
  sel.mIMetadataApp.setRequired(MTRUE);
  sel.mIMetadataHal.setRequired(MTRUE);

  // Only main frame has output buffer
  if (sel.mRequestIndex == 0) {
    sel.mOBufferFull.setRequired(MTRUE)
        .addAcceptedFormat(outputFormat)
        .addAcceptedSize(MPlugin::eImgSize_Full);
    sel.mOMetadataApp.setRequired(MTRUE);
    sel.mOMetadataHal.setRequired(MTRUE);
  } else {
    sel.mOBufferFull.setRequired(MFALSE);
    sel.mOMetadataApp.setRequired(MFALSE);
    sel.mOMetadataHal.setRequired(MFALSE);
  }

  if (sel.mRequestIndex == 0) {
    mEvcInfo = sel.mState.mEvcInfo;
    MY_LOGD("get evcstep:%f (min,max):(%d,%d)", mEvcInfo.mEvcStep,
                                                mEvcInfo.mMinEvcSteps,
                                                mEvcInfo.mMaxEvcSteps);
  }

  if (isAppMeta && isHalMeta) {
    MPlugin::MetadataPtr pAppAdditional = std::make_shared<IMetadata>();
    MPlugin::MetadataPtr pHalAddtional = std::make_shared<IMetadata>();
    IMetadata* pAppMeta = pAppAdditional.get();
    IMetadata* pHalMeta = pHalAddtional.get();

    if (mEnableBracketing) {
      // for MTK bracketing debug
      BracketingHelper* pHelper = BracketingHelper::getInstance();
      if (pHelper != nullptr) {
        pHelper->updateBracektingParam(pAppMeta, pHalMeta, sel.mRequestIndex,
                                       sel.mSensorId);
      } else {
        MY_LOGE("BracketingHelper is not supported!");
      }
    } else {
      float evcValue = mEvcList.at(sel.mRequestIndex);
      IMetadata::setEntry<MINT32>(pHalMeta,
                                  MTK_3A_AE_HAL_EXPOSURE_COMPENSATION,
                                  getEvcSteps(mEvcInfo, evcValue));
    }

    // set AF
    // pause AF for N-1 frames and resume for the last frame
    bool isLastFrame = sel.mRequestIndex == (sel.mRequestCount - 1) ? 1 : 0;
    IMetadata::setEntry<MUINT8>(pHalMeta, MTK_FOCUS_PAUSE, isLastFrame ? 0 : 1);

    IMetadata::setEntry<MUINT8>(pHalMeta, MTK_HAL_REQUEST_REQUIRE_EXIF, 1);

    sel.mIMetadataApp.setAddtional(pAppAdditional);
    sel.mIMetadataHal.setAddtional(pHalAddtional);
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void HDRPluginProviderImp::init() {
  CAM_ULOGM_APILIFE();
}

/******************************************************************************
 *
 ******************************************************************************/
bool HDRPluginProviderImp::process(RequestPtr pRequest,
                                   RequestCallbackPtr pCallback) {
  CAM_ULOGM_APILIFE();

  // set thread's name
  ::prctl(PR_SET_NAME, "HDR Plugin", 0, 0, 0);

  // restore callback function for abort API
  if (pCallback != nullptr) {
    mpCallback = pCallback;
  }

  // check buffer and meta
  bool isIBufferFull = pRequest->mIBufferFull != nullptr;
  bool isOBufferFull = pRequest->mOBufferFull != nullptr;
  bool isIMetaHal = pRequest->mIMetadataHal != nullptr;

  // get input buffer
  if (isIBufferFull) {
    mcam::IImageBuffer* pIImgBuffer = pRequest->mIBufferFull->acquire();
    MY_LOGD("[IN] Full image VA: 0x%p size:(%d,%d) fmt: 0x%x planecount: %zu",
            (void*)pIImgBuffer->getBufVA(0), pIImgBuffer->getImgSize().w,
            pIImgBuffer->getImgSize().h, pIImgBuffer->getImgFormat(),
            pIImgBuffer->getPlaneCount());

    if (mDumpBuffer || mEnableBracketing) {
      // dump input buffer
      IMetadata* pHalMeta = pRequest->mIMetadataHal->acquire();
      dumpBuffer(pHalMeta, pRequest->mSensorId, pIImgBuffer, "hdr-in");
    }
  }

  // get output buffer
  if (isOBufferFull) {
    mcam::IImageBuffer* pOImgBuffer = pRequest->mOBufferFull->acquire();
    MY_LOGD("[OUT] Full image VA: 0x%p size:(%d,%d) fmt: 0x%x planecount: %zu",
            (void*)pOImgBuffer->getBufVA(0), pOImgBuffer->getImgSize().w,
            pOImgBuffer->getImgSize().h, pOImgBuffer->getImgFormat(),
            pOImgBuffer->getPlaneCount());

    // get input buffer
    mcam::IImageBuffer* pIImgBuffer = nullptr;
    int colorOrder = -1;
    if (isIBufferFull) {
      pIImgBuffer = pRequest->mIBufferFull->acquire();
      colorOrder = pIImgBuffer->getColorArrangement();
    } else {
      MY_LOGE("[IN] Full image is null");
      return false;
    }

    // copy input buffer to output buffer
    if (mAlgoType == YuvDomainHDR) {
      ISImager* pISImager = nullptr;
      pISImager = ISImager::createInstance(pIImgBuffer);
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
        MUINT8* srcPtr = reinterpret_cast<MUINT8*>(pIImgBuffer->getBufVA(i));
        void* dstPtr = reinterpret_cast<void*>(pOImgBuffer->getBufVA(i));
        memcpy(dstPtr, srcPtr, planeBufSize);
      }
    }

    // set color arrangement
    pOImgBuffer->setColorArrangement(colorOrder);

    if (mDumpBuffer || mEnableBracketing) {
      // dump otuput buffer
      IMetadata* pHalMeta = pRequest->mIMetadataHal->acquire();
      dumpBuffer(pHalMeta, pRequest->mSensorId, pOImgBuffer, "hdr-out");
    }
  }

  if (isIMetaHal) {
    IMetadata* pIMetaHal = pRequest->mIMetadataHal->acquire();
    if (pIMetaHal != NULL) {
      MY_LOGD("[IN] IMetadataHal count: %d", pIMetaHal->count());
    }
  }

  mvpRequest.push_back(pRequest);
  MY_LOGD("collect request(%d/%d)", pRequest->mRequestIndex + 1,
          pRequest->mRequestCount);

  if (pRequest->mRequestIndex == pRequest->mRequestCount - 1) {
    MY_LOGD("have collected all requests");

    // perform callback
    for (auto& req : mvpRequest) {
      MY_LOGD("callback request(%d/%d) %p", req->mRequestIndex + 1,
              req->mRequestCount, pCallback.get());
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
void HDRPluginProviderImp::abort(std::vector<RequestPtr>& pRequests) {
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
void HDRPluginProviderImp::uninit() {
  CAM_ULOGM_APILIFE();
}

/******************************************************************************
 *
 ******************************************************************************/
void HDRPluginProviderImp::writeFeatureDecisionLog(int32_t sensorId,
                                                   IMetadata* pHalMeta,
                                                   const char* log) {
  DecisionInput decisionParam;
  decisionParam.staticInfo.sensorId = sensorId;
  decisionParam.staticInfo.moduleId =
    NSCam::Utils::ULog::MOD_P2_CAPTURE_LIB_HDR;
  decisionParam.decisionType =
      NSCam::TuningUtils::scenariorecorder::DECISION_FEATURE;
  decisionParam.isCapture = true;
  WRITE_DECISION_LOG_INTO_FILE(pHalMeta, decisionParam, "%s", log);
}

/******************************************************************************
 *
 ******************************************************************************/
void HDRPluginProviderImp::dumpBuffer(const IMetadata* pHalMeta,
                                      const MINT32 sensorId,
                                      mcam::IImageBuffer* pIImgBuffer,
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

  if (mAlgoType == RawDomainHDR) {
    genFileName_RAW(fileName, sizeof(fileName), &hint, RAW_PORT_NULL,
                    pUserString);
  } else {
    genFileName_YUV(fileName, sizeof(fileName), &hint, YUV_PORT_NULL,
                    pUserString);
  }

  pIImgBuffer->saveToFile(fileName);
}
/******************************************************************************
 *
 ******************************************************************************/
MINT32 HDRPluginProviderImp::getEvcSteps(const EvcInfo &evcinfo,
                                         const float& evcvalue) {
  MINT32 stepcount =
                   static_cast<MINT32>(std::round(evcvalue / evcinfo.mEvcStep));
  stepcount = stepcount < evcinfo.mMinEvcSteps? evcinfo.mMinEvcSteps:
              stepcount > evcinfo.mMaxEvcSteps? evcinfo.mMaxEvcSteps:
                                                stepcount;
  MY_LOGD("evc value:%f evc step:%d", evcvalue, stepcount);
  return stepcount;
}
