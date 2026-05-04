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
 * MediaTek Inc. (C) 2019. All rights reserved.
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
#define LOG_TAG "CShotPlugin"

#include "include/CShotImpl.h"

#include <sys/prctl.h>  // prctl set name
#include <sys/stat.h>   // mkdir
#include <vector>
#include <memory>

#include "mtkcam-interfaces/utils/cat/CamAutoTestLogger.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/std/Format.h"
#include "mtkcam-interfaces/utils/std/Trace.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileReadRule.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_LIB_CSHOT);

namespace MPlugin = NSCam::NSPipelinePlugin;
using MPlugin::CShotPluginProviderImp;
using NSCam::TuningUtils::FILE_DUMP_NAMING_HINT;
using NSCam::TuningUtils::RAW_PORT_NULL;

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
#define MY_LOGA(fmt, arg...) \
  CAM_ULOGM_ASSERT(0, "[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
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
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

namespace NSCam {
namespace NSPipelinePlugin {
REGISTER_PLUGIN_PROVIDER(Raw, CShotPluginProviderImp);
};  // namespace NSPipelinePlugin
};  // namespace NSCam

CShotPluginProviderImp::CShotPluginProviderImp() {
  CAM_ULOGM_APILIFE();
  mEnable = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.cshot.enable", -1);
  mDumpBuffer = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.cshot.dump", 0);
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.cshot.log", 0);
  mDebug = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.cshot.debug", 0);
}

CShotPluginProviderImp::~CShotPluginProviderImp() {
  CAM_ULOGM_APILIFE();
}

const CShotPluginProviderImp::Property& CShotPluginProviderImp::property() {
  CAM_ULOGM_APILIFE();
  static Property prop;
  static bool inited;
  if (!inited) {
    prop.mName = "MTK CShot";
    prop.mFeatures = MPlugin::MTK_FEATURE_CSHOT;
    prop.mPriority = MPlugin::ePriority_Default;
    prop.mInitPhase = MPlugin::ePhase_OnRequest;
    prop.mThumbnailTiming = MPlugin::eTiming_P2;
    prop.mInPlace = MTRUE;
    inited = true;
  }
  return prop;
}

bool CShotPluginProviderImp::negotiate(Selection& sel) {
  CAM_ULOGM_APILIFE();

  if (mEnable == 0) {
    MY_LOGD_IF(mLogLevel, "Manually force CShot OFF");
    return false;
  }

  // get info from app control metadata
  MINT32 cshot = 0;
  MBOOL bFastCapture = false;
  if (sel.mIMetadataApp.getControl() != NULL) {
    IMetadata* pAppMeta = sel.mIMetadataApp.getControl().get();

    // get cshot intent
    IMetadata::getEntry<MINT32>(pAppMeta, MTK_CSHOT_FEATURE_CAPTURE, cshot);

    // decide bFastCapture through capture intent
    MUINT8 captureIntent = MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE;
    IMetadata::getEntry<MUINT8>(pAppMeta, MTK_CONTROL_CAPTURE_INTENT,
                                captureIntent);
    bFastCapture =
        !(captureIntent == MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE ||
          captureIntent == MTK_CONTROL_CAPTURE_INTENT_VIDEO_SNAPSHOT ||
          captureIntent == MTK_CONTROL_CAPTURE_INTENT_ZERO_SHUTTER_LAG);
  }

  if (!cshot) {
    if (mEnable > 0) {
      MY_LOGD_IF(mLogLevel, "Manually force CShot ON");
    } else if (bFastCapture) {
      MY_LOGA_IF(mLogLevel, "CShot is ON due to bFastCapture");
    } else {
      MY_LOGD_IF(mLogLevel, "CShot is OFF");
      return false;
    }
  } else {
    MY_LOGD_IF(mLogLevel, "CShot is ON");
  }

  if (sel.mState.vImage_Output_RAWs.size() > 0) {
    MY_LOGD_IF(mLogLevel, "CShot is OFF due to output RAW16");
    return false;
  }
  // update MTK_CONTROL_CAPTURE_SINGLE_YUV_NR for NR preference
  {
    NSCam::NSPipelinePlugin::MetadataPtr pAppAddtional =
      std::make_shared<NSCam::IMetadata>();
    NSCam::IMetadata* pAppMeta = pAppAddtional.get();
    NSCam::IMetadata::setEntry<MINT32>(pAppMeta,
                                       MTK_CONTROL_CAPTURE_SINGLE_YUV_NR, 2);
    sel.mIMetadataApp.setAddtional(pAppAddtional);
  }

  // update selection
  sel.mDecision.mZslEnabled = NSCam::ZslPolicy::eZslFlow_ON;
  sel.mDecision.mZslPolicy.mPolicy = ZslPolicy::None;

  sel.mIBufferFull.setRequired(MTRUE)
      .addAcceptedFormat(eImgFmt_BAYER8)
      .addAcceptedFormat(eImgFmt_BAYER10)
      .addAcceptedFormat(eImgFmt_BAYER12)
      .addAcceptedFormat(eImgFmt_BAYER14)
      .addAcceptedFormat(eImgFmt_UFBC_BAYER8)
      .addAcceptedFormat(eImgFmt_UFBC_BAYER10)
      .addAcceptedFormat(eImgFmt_UFBC_BAYER12)
      .addAcceptedFormat(eImgFmt_UFBC_BAYER14)
      .addAcceptedSize(eImgSize_Full);

  sel.mOBufferFull.setRequired(MTRUE)
      .addAcceptedFormat(eImgFmt_BAYER8)
      .addAcceptedFormat(eImgFmt_BAYER10)
      .addAcceptedFormat(eImgFmt_BAYER12)
      .addAcceptedFormat(eImgFmt_BAYER14)
      .addAcceptedFormat(eImgFmt_UFBC_BAYER8)
      .addAcceptedFormat(eImgFmt_UFBC_BAYER10)
      .addAcceptedFormat(eImgFmt_UFBC_BAYER12)
      .addAcceptedFormat(eImgFmt_UFBC_BAYER14)
      .addAcceptedSize(eImgSize_Full);

  sel.mIMetadataDynamic.setRequired(MTRUE);
  sel.mIMetadataApp.setRequired(MTRUE);
  sel.mIMetadataHal.setRequired(MTRUE);
  sel.mOMetadataApp.setRequired(MTRUE);
  sel.mOMetadataHal.setRequired(MTRUE);

  // Log for auto test tool
  CAT_LOGD("[CAT][Event] CShot:Stamp");
  return true;
}

void CShotPluginProviderImp::init() {
  CAM_ULOGM_APILIFE();
}

bool CShotPluginProviderImp::process(RequestPtr pRequest,
                                     RequestCallbackPtr pCallback) {
  CAM_ULOGM_APILIFE();

  if (mDebug) {
    // get input image
    mcam::IImageBuffer* pIImgBuffer = nullptr;
    if (pRequest->mIBufferFull != nullptr) {
      pIImgBuffer = pRequest->mIBufferFull->acquire();
      MY_LOGD(
          "[IN] Full image VA: 0x%p size: (%d,%d) fmt: 0x%x planecount: %zu",
          reinterpret_cast<void*>(pIImgBuffer->getBufVA(0)),
          pIImgBuffer->getImgSize().w, pIImgBuffer->getImgSize().h,
          pIImgBuffer->getImgFormat(), pIImgBuffer->getPlaneCount());

      // dump input image
      if (mDumpBuffer) {
        IMetadata* pHalMeta = pRequest->mIMetadataHal->acquire();
        dumpBuffer(pHalMeta, pRequest->mSensorId, pIImgBuffer);
      }
    }

    // get output image
    mcam::IImageBuffer* pOImgBuffer = nullptr;
    if (pRequest->mOBufferFull != nullptr) {
      pOImgBuffer = pRequest->mOBufferFull->acquire();
      MY_LOGD(
          "[OUT] Full image VA: 0x%p size: (%d,%d) fmt: 0x%x planecount: %zu",
          reinterpret_cast<void*>(pOImgBuffer->getBufVA(0)),
          pOImgBuffer->getImgSize().w, pOImgBuffer->getImgSize().h,
          pOImgBuffer->getImgFormat(), pOImgBuffer->getPlaneCount());

      // dump output image
      if (mDumpBuffer) {
        IMetadata* pHalMeta = pRequest->mIMetadataHal->acquire();
        dumpBuffer(pHalMeta, pRequest->mSensorId, pOImgBuffer);
      }
    }
  }

  if (pCallback.get() != nullptr) {
    pCallback->onCompleted(pRequest, true);
  }

  return true;
}

void CShotPluginProviderImp::abort(std::vector<RequestPtr>& pRequests) {
  CAM_ULOGM_APILIFE();
}

void CShotPluginProviderImp::uninit() {
  CAM_ULOGM_APILIFE();
}

void CShotPluginProviderImp::dumpBuffer(const IMetadata* pHalMeta,
                                        const MINT32 sensorId,
                                        mcam::IImageBuffer* pIImgBuffer) {
  char fileName[256] = "";

  FILE_DUMP_NAMING_HINT hint{};
  memset(&hint, 0, sizeof(FILE_DUMP_NAMING_HINT));

  // extract hint from metadata
  extract(&hint, pHalMeta);

  // extract hint from sensor
  extract_by_SensorOpenId(&hint, sensorId);

  // extract hint from buffer
  extract(&hint, pIImgBuffer);

  genFileName_RAW(fileName, sizeof(fileName), &hint, RAW_PORT_NULL, "CShot");
  pIImgBuffer->saveToFile(fileName);
}
