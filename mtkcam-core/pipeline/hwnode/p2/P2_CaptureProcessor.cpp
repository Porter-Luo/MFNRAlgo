/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * conNSCAP::FIDential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#include "pipeline/hwnode/p2/P2_CaptureProcessor.h"

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "P2_DebugControl.h"
#include "P2_Param.h"
//
#include "mtkcam-interfaces/utils/debug/Properties.h"  // NSCam::Utils::Properties::property_get_int32
#include "mtkcam-interfaces/feature/utils/P1PortSelector_custom.h"
#include "mtkcam-interfaces/hw/camsys/P1_dma.h"

#if (MTKCAM_HAVE_BSS_SUPPORT != 0)
#include "mtkcam-interfaces/feature/bsscore/IBssProvider.h"
#endif

using BufferHandle =
    NSCam::NSCamFeature::NSFeaturePipe::NSCapture::BufferHandle;
using MetadataHandle =
    NSCam::NSCamFeature::NSFeaturePipe::NSCapture::MetadataHandle;
using NSCam::v1::Stereo::E_DUALCAM_FEATURE_ZOOM;
using NSCam::v1::Stereo::E_STEREO_FEATURE_CAPTURE;
using NSCam::v1::Stereo::E_STEREO_FEATURE_MULTI_CAM;

using NSCam::Feature::P2Util::P1PortSelector_custom;
using NSCam::camsys::p1dma::YUV;
using NSCam::camsys::p1dma::YUV_R1;
using NSCam::camsys::p1dma::YUV_R2;
using NSCam::camsys::p1dma::YUV_R3;
using NSCam::camsys::p1dma::YUV_R4;

#define NSCAP NSCam::NSCamFeature::NSFeaturePipe::NSCapture
#define P2_CAPTURE_THREAD_NAME "p2_capture"
#define INVALID_SENSOR_ID -1

#ifndef EARLY_RELEASE_META
#define EARLY_RELEASE_META 0
#endif

#define AEE_ASSERT(str)                                                    \
  do {                                                                     \
    NSCam::Utils::Aee::triggerAeeException(                                \
        "P2_CaptureProcessor ", NULL, str.c_str());                        \
  } while (0)

namespace P2 {

namespace {
inline bool isMfnrMetaTraceEnabled() {
  return NSCam::Utils::Properties::property_get_int32(
             "vendor.debug.mfnralgo.trace_meta", 0) > 0;
}

const char* TraceRequestMetaIdName(ID_META id) {
  switch (id) {
    case IN_P1_APP:
      return "IN_P1_APP";
    case IN_P1_HAL:
      return "IN_P1_HAL";
    case IN_APP:
      return "IN_APP";
    case IN_APP_PHY:
      return "IN_APP_PHY";
    case OUT_APP:
      return "OUT_APP";
    case OUT_APP_PHY:
      return "OUT_APP_PHY";
    case OUT_HAL:
      return "OUT_HAL";
    case OUT_HAL_PHY:
      return "OUT_HAL_PHY";
    default:
      return "UNKNOWN";
  }
}

const char* TraceCaptureMetaIdName(NSCAP::CaptureMetadataID metaId) {
  switch (metaId) {
    case NSCAP::MID_MAN_IN_P1_DYNAMIC:
      return "MID_MAN_IN_P1_DYNAMIC";
    case NSCAP::MID_MAN_IN_HAL:
      return "MID_MAN_IN_HAL";
    case NSCAP::MID_MAN_IN_APP:
      return "MID_MAN_IN_APP";
    case NSCAP::MID_MAN_OUT_APP:
      return "MID_MAN_OUT_APP";
    case NSCAP::MID_MAN_OUT_HAL:
      return "MID_MAN_OUT_HAL";
    default:
      return "UNKNOWN";
  }
}
}  // namespace

#include "P2_DebugControl.h"
#define P2_CLASS_TAG ReleaseBundle
#define P2_TRACE TRACE_RELEASE_BUNDLE
#include "P2_LogHeader.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_FPIPE);

class ReleaseBundle {
 public:
  ReleaseBundle(const char* pName,
                MINT32 requestNo,
                MINT32 frameNo,
                CaptureProcessor* pProcessor,
                const ILog& log,
                MBOOL isOutput = MFALSE)
      : mName(pName ? pName : ""),
        mRequestNo(requestNo),
        mFrameNo(frameNo),
        mpProcessor(pProcessor),
        mLog(log),
        mIsOutput(isOutput) {
    TRACE_S_FUNC_ENTER(mLog, "name:%s, R/F Num:%d/%d", mName.c_str(),
                       mRequestNo, mFrameNo);
    TRACE_S_FUNC_EXIT(mLog, "name:%s, R/F Num:%d/%d", mName.c_str(), mRequestNo,
                      mFrameNo);
  }

  virtual ~ReleaseBundle() {
    MY_S_LOGI_IF(mLog.getLogLevel(), mLog,
                 "+, name:%s, R/F Num:%d/%d, isOutput:%d", mName.c_str(),
                 mRequestNo, mFrameNo, mIsOutput);
    if (mpProcessor != NULL) {
      mpProcessor->notifyRelease(mRequestNo, mFrameNo, mIsOutput);
    }
    MY_S_LOGI_IF(mLog.getLogLevel(), mLog, "-, name:%s, R/F Num:%d/%d",
                 mName.c_str(), mRequestNo, mFrameNo);
  }

 private:
  const std::string mName;
  const MINT32 mRequestNo;
  const MINT32 mFrameNo;
  const MBOOL mIsOutput;

  CaptureProcessor* mpProcessor;
  ILog mLog;
};

#include "P2_DebugControl.h"
#define P2_CLASS_TAG P2BufferHandle
#define P2_TRACE TRACE_P2_BUFFER_HANDLE
#include "P2_LogHeader.h"

class P2BufferHandle : public virtual NSCAP::BufferHandle {
 public:
  P2BufferHandle(const std::shared_ptr<P2Request>& pRequest,
                 ID_IMG id,
                 std::shared_ptr<ReleaseBundle> pBundle,
                 CaptureProcessor* pProcessor,
                 const ILog& log)
      : mpRequest(pRequest),
        mpP2Img(NULL),
        mImgId(id),
        mpImageBuffer(NULL),
        mpReleaseBundle(pBundle),
        mpProcessor(pProcessor),
        mLog(log) {
    TRACE_S_FUNC_ENTER(mLog, "imgId:0x%" PRIx32, mImgId);
    TRACE_S_FUNC_EXIT(mLog);
  }

  P2BufferHandle(const std::shared_ptr<P2Request> pRequest,
                 std::shared_ptr<P2Img> pP2Img,
                 CaptureProcessor* pProcessor)
      : mpRequest(pRequest),
        mpP2Img(pP2Img),
        mImgId(OUT_YUV),
        mpImageBuffer(NULL),
        mpProcessor(pProcessor) {
    TRACE_S_FUNC_ENTER(mLog, "imgId:0x%" PRIx32, mImgId);
    TRACE_S_FUNC_EXIT(mLog);
  }

  virtual NSCam::MERROR acquire(MINT usage) {
    (void)usage;
    TRACE_S_FUNC_ENTER(mLog, "imgId:0x%" PRIx32 "usage:0x%" PRIx32, mImgId,
                       usage);
    if (mImgId == OUT_YUV) {
      mpP2Img->updateResult(MTRUE);
      mpImageBuffer = mpP2Img->getIImageBufferPtr();
      mvpImageBuffer = mpP2Img->getIImageBufferPtrs();
    } else if (mpRequest->isValidImg(mImgId)) {
      mpP2Img = mpRequest->getImg(mImgId);
      mpP2Img->updateResult(MTRUE);
      mpImageBuffer = mpP2Img->getIImageBufferPtr();
      mvpImageBuffer = mpP2Img->getIImageBufferPtrs();
    } else {
      MY_S_LOGW(mLog, "failed to acquire, imgId:0x%" PRIx32, mImgId);
      return NSCAP::CAP_BAD_VALUE;
    }

    TRACE_S_FUNC_EXIT(mLog);
    return NSCAP::CAP_OK;
  }

  virtual mcam::IImageBuffer* native() { return mpImageBuffer; }

  virtual std::vector<mcam::IImageBuffer*> nativeMulti() {
    return mvpImageBuffer;
  }

  virtual MBOOL isMulti() {
    if (mvpImageBuffer.size() > 1) {
      return MTRUE;
    }
    return MFALSE;
  }

  virtual void release(MBOOL bStatus) {
    TRACE_S_FUNC_ENTER(mLog, "imgId:0x%" PRIx32, mImgId);
    if (mpP2Img && mpP2Img->getDir() == IO_DIR_OUT) {
      mpP2Img->updateResult(bStatus);
    }
    mpImageBuffer = NULL;
    mvpImageBuffer.clear();
    mpP2Img = NULL;

    if (mpRequest != NULL) {
      // For now, do not support OUT_YUV early release
      if (mImgId != OUT_YUV && mImgId != OUT_JPEG_YUV &&
          mImgId != OUT_RAW && mImgId != OUT_JPEG &&
          mImgId != OUT_AISEG_MAP_YUV) {
        mpProcessor->releaseImage(mpRequest, mImgId);
      }
      mpReleaseBundle = NULL;
      mpRequest = NULL;
    }

    TRACE_S_FUNC_EXIT(mLog);
  }

  virtual MUINT32 getTransform() {
    if (mpP2Img == NULL)
      return 0;
    return mpP2Img->getTransform();
  }

  virtual ~P2BufferHandle() {
    TRACE_S_FUNC_ENTER(mLog, "imgId:0x%" PRIx32 " ", mImgId);
    if (mpRequest != NULL) {
      MY_S_LOGD_IF(mLog.getLogLevel(), mLog,
                   "buffer(0x%" PRIx32 ") not released", mImgId);
      release(MTRUE);
    }
    TRACE_S_FUNC_EXIT(mLog);
  }

 private:
  std::shared_ptr<P2Request> mpRequest;
  std::shared_ptr<P2Img> mpP2Img;
  ID_IMG mImgId;
  mcam::IImageBuffer* mpImageBuffer;
  std::vector<mcam::IImageBuffer*> mvpImageBuffer;
  std::shared_ptr<ReleaseBundle> mpReleaseBundle;
  CaptureProcessor* mpProcessor;
  ILog mLog;
};

#include "P2_DebugControl.h"
#define P2_CLASS_TAG P2MetadataHandle
#define P2_TRACE TRACE_P2_METADATA_HANDLE
#include "P2_LogHeader.h"

class P2MetadataHandle : public virtual NSCAP::MetadataHandle {
 public:
  P2MetadataHandle(const std::shared_ptr<P2Request>& pRequest,
                   ID_META id,
                   CaptureProcessor* pProcessor,
                   const ILog& log,
                   MBOOL bCopyMetadata)
      : mpRequest(pRequest),
        mpP2Meta(NULL),
        mMetaId(id),
        mpMetadata(NULL),
        mpProcessor(pProcessor),
        mLog(log),
        mbCopyMetadata(bCopyMetadata),
        mpMetadataCopy(NULL) {
    TRACE_S_FUNC_ENTER(mLog, "metaId:0x%" PRIx32, mMetaId);
    TRACE_S_FUNC_EXIT(mLog);
  }

  virtual NSCam::MERROR acquire() {
    TRACE_S_FUNC_ENTER(mLog, "metaId:0x%" PRIx32, mMetaId);
    if (mpMetadata != NULL) {
      return NSCAP::CAP_OK;
    } else if (mpRequest->isValidMeta(mMetaId)) {
        mpP2Meta = mpRequest->getMeta(mMetaId);
        mpP2Meta->updateResult(MTRUE);
        mpMetadata = mpP2Meta->getIMetadataPtr();
        if (mbCopyMetadata && mpMetadata != NULL) {
          mpMetadataCopy = new IMetadata();
          *mpMetadataCopy = *mpMetadata;
          // early to release input P1 dynamic metadata for App Out
          release(MTRUE);
          mpMetadata = mpMetadataCopy;
        }
    } else {
      MY_S_LOGW(mLog, "falied to acquire, metaId:0x%" PRIx32, mMetaId);
      return NSCAP::CAP_BAD_VALUE;
    }
    TRACE_S_FUNC_EXIT(mLog);
    return NSCAP::CAP_OK;
  }

  virtual IMetadata* native() { return mpMetadata; }

  virtual void release(MBOOL bStatus) {
    MY_S_LOGI_IF(mLog.getLogLevel(), mLog, "release metaId:0x%" PRIx32,
                 mMetaId);
    TRACE_S_FUNC_ENTER(mLog, "metaId:0x%" PRIx32, mMetaId);
    if (mpP2Meta && mpP2Meta->getDir() == IO_DIR_OUT) {
      mpP2Meta->updateResult(bStatus);
    }
    mpMetadata = NULL;
    mpP2Meta = NULL;
    if (mpRequest != NULL) {
      if (EARLY_RELEASE_META) {
        mpRequest->releaseMetaWithLock(mMetaId);
      } else {
        // For now, do not support app output meta early release
        if (mMetaId != OUT_APP && mMetaId != OUT_APP_PHY &&
            mMetaId != OUT_APP_PHY_2) {
          mpProcessor->releaseMeta(mpRequest, mMetaId);
        }
      }
      mpRequest = NULL;
    }
    TRACE_S_FUNC_EXIT(mLog);
  }

  virtual ~P2MetadataHandle() {
    MY_S_LOGI_IF(mLog.getLogLevel(), mLog, "dtor metaId:0x%" PRIx32 " ",
                 mMetaId);
    TRACE_S_FUNC_ENTER(mLog, "metaId:0x%" PRIx32 " ", mMetaId);
    if (mpRequest != NULL) {
      MY_S_LOGW(mLog, "metadata(%d) not released", mMetaId);
      release(MTRUE);
    }
    if (mpMetadataCopy != NULL) {
      delete mpMetadataCopy;
      mpMetadataCopy = NULL;
    }
    TRACE_S_FUNC_EXIT(mLog);
  }

 private:
  std::shared_ptr<P2Request> mpRequest;
  std::shared_ptr<P2Meta> mpP2Meta;
  ID_META mMetaId;
  IMetadata* mpMetadata;
  CaptureProcessor* mpProcessor;
  ILog mLog;
  MBOOL mbCopyMetadata;
  IMetadata* mpMetadataCopy;
};

#include "P2_DebugControl.h"
#define P2_CLASS_TAG CaptureProcessor
#define P2_TRACE TRACE_CAPTURE_PROCESSOR
#include "P2_LogHeader.h"

CaptureProcessor::CaptureProcessor()
    : Processor(P2_CAPTURE_THREAD_NAME) {
  MY_LOG_FUNC_ENTER();
  mDebugDrop = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.p2c.drop", 0xFF);
  MY_LOGI("(%p) ctor", this);
  MY_LOG_FUNC_EXIT();
}

CaptureProcessor::~CaptureProcessor() {
  TRACE_S_FUNC_ENTER(mLog);
  MY_LOGI("(%p) dtor", this);
  this->uninit();
  TRACE_S_FUNC_EXIT(mLog);
}

MBOOL CaptureProcessor::onInit(const P2InitParam& param) {
  ILog log = param.mP2Info.mLog;
  TRACE_S_FUNC_ENTER(log);
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "P2_Capture:init()");

  MBOOL ret = MTRUE;
  mP2Info = param.mP2Info;
  mLog = mP2Info.mLog;
  MY_S_LOGI(mLog, "(%p) uniqueKey:%d", this,
            mP2Info.getConfigInfo().mUsageHint.mPluginUniqueKey);

  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "P2_Capture:FeaturePipe create & init");
  const MBOOL isDualCam = (mP2Info.getConfigInfo().mAllSensorID.size() > 1);
  const std::vector<MUINT32> sensorList = mP2Info.getConfigInfo().mAllSensorID;
  MY_S_LOGI(mLog, "create captureFeaturePipe, isDualCam:%d, sensor count:%zu",
            isDualCam, sensorList.size());
  ICaptureFeaturePipe::UsageHint usage = ICaptureFeaturePipe::UsageHint();
  usage.mSupportedScenarioFeatures =
      param.mP2Info.getConfigInfo().mUsageHint.mTP;
  usage.mDualMode = param.mP2Info.getConfigInfo().mUsageHint.mDualMode;
  usage.mPluginUniqueKey = mP2Info.getConfigInfo().mUsageHint.mPluginUniqueKey;
  usage.mIsHidlIsp = mP2Info.getConfigInfo().mUsageHint.mIsHidlIsp;
  usage.mIsCustomNode = mP2Info.getConfigInfo().mUsageHint.mIsCustomNode;
  usage.mAppSessionMeta = mP2Info.getConfigInfo().mUsageHint.mAppSessionMeta;
  MY_S_LOGI(mLog, "supportSceneroiFeatures:0x%" PRIx64 " dualMode:%d",
            usage.mSupportedScenarioFeatures, usage.mDualMode);

  mpFeaturePipe = ICaptureFeaturePipe::createInstance(usage, sensorList,
                                                      mP2Info.getCameraInfo());

  if (mpFeaturePipe == NULL) {
    MY_S_LOGE(mLog, "OOM: cannot create FeaturePipe");
  } else {
    mpFeaturePipe->init();
  }

  mpCallback = std::make_shared<CaptureRequestCallback>(this);
  mpFeaturePipe->setCallback(mpCallback);

  P2_CAM_TRACE_END(TRACE_DEFAULT);
  TRACE_S_FUNC_EXIT(log);
  return ret;
}

MVOID CaptureProcessor::onUninit() {
  TRACE_S_FUNC_ENTER(mLog);
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "P2_Capture:uninit()");
  MY_S_LOGI(mLog, "addr:%p, uniqueKey:%d", this,
            mP2Info.getConfigInfo().mUsageHint.mPluginUniqueKey);

  mpFeaturePipe->uninit();
  mpFeaturePipe = NULL;

  TRACE_S_FUNC_EXIT(mLog);
}

MVOID CaptureProcessor::onThreadStart() {
  TRACE_S_FUNC_ENTER(mLog);
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "P2_Capture:threadStart()");
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID CaptureProcessor::onThreadStop() {
  TRACE_S_FUNC_ENTER(mLog);
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "P2_Capture:threadStop()");
  TRACE_S_FUNC_EXIT(mLog);
}

MBOOL CaptureProcessor::onConfig(const P2ConfigParam& param) {
  TRACE_S_FUNC_ENTER(mLog);
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "P2_Capture:config()");
  mP2Info = param.mP2Info;
  TRACE_S_FUNC_EXIT(mLog);
  return MTRUE;
}

MBOOL CaptureProcessor::onEnque(
    const std::shared_ptr<P2FrameRequest>& pP2FrameRequest) {
  const ILog log = spToILog(pP2FrameRequest);
  TRACE_S_FUNC_ENTER(log);
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "P2_Capture:enque()");
  MBOOL ret = MTRUE;

  const MUINT32 dualMode = mP2Info.getConfigInfo().mUsageHint.mDualMode;
  const MBOOL isHidlIsp = mP2Info.getConfigInfo().mUsageHint.mIsHidlIsp;

  std::vector<std::shared_ptr<P2Request>> pP2Requests =
      pP2FrameRequest->extractP2Requests();
  std::vector<std::shared_ptr<P2Request>> pReorderRequests;
  MUINT32 masterId = INVALID_SENSOR_ID;
  if ((pP2Requests.size() > 0) && (pP2Requests.front() != NULL)) {
    masterId = pP2Requests.front()->mP2Pack.getFrameData().mMasterSensorID;
    reorderRequest(pP2Requests, pReorderRequests);
  }

  std::shared_ptr<P2Request> pTmpRequest;
  size_t reqCount = pReorderRequests.size();
  bool hasDroppedReq = false;
  for (auto& p : pReorderRequests) {
    pTmpRequest = p;
    if (pTmpRequest == NULL) {
      MY_S_LOGE(log, "P2Request is NULL!");
      continue;
    }
    // pRequest(had be detached) hold the all resources, except that doesn't
    // hold a MWFrame object
    const std::shared_ptr<P2Request> pRequest =
        pTmpRequest->makeDetachP2Request();
    // pP2Frame only hold the MWFrame object
    pTmpRequest->releaseResourceWithLock(P2Request::RES_ALL);
    const std::shared_ptr<IP2Frame> pP2Frame = pTmpRequest;

    const P2FrameData& rFrameData = pRequest->mP2Pack.getFrameData();
    const MINT32 frameNo = rFrameData.mMWFrameNo;
    MINT32 requestNo = rFrameData.mMWFrameRequestNo;
    MINT32 frameCount = 0, frameIndex = -1, testFrameCount = 0;
    MINT32 sensorId = pRequest->getSensorID();
    MINT32 subSensorId = pRequest->getSlaveSensorID();
    const MBOOL isPhysicalStream = pRequest->isPhysic();
    const MBOOL isNeedPhysicalControl =
        (isPhysicalStream && pRequest->isValidMeta(IN_APP_PHY, sensorId));
    MBOOL isTestFrame = MFALSE;
    const MBOOL isYuvReprocess = (pRequest->isValidImg(IN_REPROCESS) ||
                                  pRequest->isValidImg(IN_REPROCESS_HAL));
    const MBOOL isDualCam = !isYuvReprocess &&
                            (mP2Info.getConfigInfo().mAllSensorID.size() > 1);
    const MBOOL isZoom = (isDualCam && (dualMode & E_DUALCAM_FEATURE_ZOOM));
    const MBOOL isVsdof = (isDualCam && (dualMode & E_STEREO_FEATURE_CAPTURE));
    const MBOOL isMulticam =
        (isDualCam && (dualMode & E_STEREO_FEATURE_MULTI_CAM));
    const bool traceMeta = isMfnrMetaTraceEnabled();
    MY_S_LOGD(mLog, "isZoom %d, isVsdof %d, isMultiCam %d, isYuvReprocess %d, "
        "isHidlIsp %d", isZoom, isVsdof, isMulticam, isYuvReprocess, isHidlIsp);

    std::shared_ptr<ICaptureFeatureRequest> pCapRequest =
        mpFeaturePipe->acquireRequest();
    pCapRequest->addParameter(NSCAP::PID_REQUEST_NUM, requestNo);
    pCapRequest->addParameter(NSCAP::PID_FRAME_NUM, rFrameData.mMWFrameNo);
    pCapRequest->setIsPhysicalStream(isPhysicalStream);
    pCapRequest->setSensorIndex(masterId, sensorId, subSensorId);

    MY_S_LOGD(log, "masterId(%d) main sensorId(%d) sub sensor(%d) "
                    "isPhy(%d) isPhyControl(%d)", masterId,
      sensorId, subSensorId, isPhysicalStream, isNeedPhysicalControl);

    MINT64 feature = 0;
    /// when capture yuv, fill orientation back to app
    MUINT8 yuvCapture = 0;
    MINT32 orientation = 0, isCshot = 0, colorSpace = mcam::Dataspace::UNKNOWN;
    bool needInResized = false, needInCamsvQBin = false;
    if (pRequest->isValidMeta(IN_P1_HAL, sensorId)) {
      std::shared_ptr<P2Meta> meta = pRequest->getMeta(IN_P1_HAL, sensorId);

      if (meta.get()) {
        // request doesn't go through P1 in ispHidl flow, set
        // request number for MSNR key generation in negotiation stage
        if (isHidlIsp)
          meta->trySet(MTK_PIPELINE_REQUEST_NUMBER, requestNo);
        meta->trySet(MTK_PIPELINE_FRAME_NUMBER, frameNo);
      }
      MBOOL ret = MFALSE;
      ret = tryGet<MUINT8>(meta, MTK_HAL_REQUEST_CAPTURE_YUV_MODE, yuvCapture);

      if (tryGet<MINT32>(meta, MTK_HAL_REQUEST_COUNT, frameCount) &&
          tryGet<MINT32>(meta, MTK_HAL_REQUEST_INDEX, frameIndex)) {
        pCapRequest->addParameter(NSCAP::PID_FRAME_COUNT, frameCount);
        pCapRequest->addParameter(NSCAP::PID_FRAME_INDEX, frameIndex);
      }

      if (!tryGet<MINT32>(meta, MTK_FEATURE_CAPTURE_COLORSPACE, colorSpace)) {
        MY_LOGW("Cannot get request color space!!");
      }
      pCapRequest->setColorSpace(static_cast<mcam::Dataspace>(colorSpace));

      if (tryGet<MINT32>(meta, MTK_HAL_REQUEST_ADDITIONAL_TEST_FRAME_COUNT,
        testFrameCount) && testFrameCount > 0) {
        isTestFrame = MTRUE;
      }

      if (isPhysicalStream)
        ret = tryGet<MINT64>(meta, MTK_FEATURE_CAPTURE_PHYSICAL, feature);
      else
        ret = tryGet<MINT64>(meta, MTK_FEATURE_CAPTURE, feature);

      if (ret) {
        MY_S_LOGI(log, "Index/Count:%d/%d Feature:0x%" PRIx64, frameIndex,
                  frameCount, feature);

        if (feature & NSCam::NSPipelinePlugin::MTK_FEATURE_REMOSAIC)
          pCapRequest->addFeature(NSCAP::FID_REMOSAIC);
        if (feature & NSCam::NSPipelinePlugin::MTK_FEATURE_NR)
          pCapRequest->addFeature(NSCAP::FID_NR);
        if (feature & NSCam::NSPipelinePlugin::MTK_FEATURE_FB)
          pCapRequest->addFeature(NSCAP::FID_FB);
        if (feature & NSCam::NSPipelinePlugin::MTK_FEATURE_ABF)
          pCapRequest->addFeature(NSCAP::FID_ABF);
        if (feature & NSCam::NSPipelinePlugin::MTK_FEATURE_AINR) {
          pCapRequest->addFeature(NSCAP::FID_AINR);
          needInResized = true;
        }
        if (feature & NSCam::NSPipelinePlugin::MTK_FEATURE_MFNR) {
          pCapRequest->addFeature(NSCAP::FID_MFNR);
          needInResized = true;
        }
        if (feature & NSCam::NSPipelinePlugin::MTK_FEATURE_HDR)
          pCapRequest->addFeature(NSCAP::FID_HDR);
        if (feature & NSCam::NSPipelinePlugin::TP_FEATURE_FB)
          pCapRequest->addFeature(NSCAP::FID_FB_3RD_PARTY);
        if (feature & NSCam::NSPipelinePlugin::TP_FEATURE_MFNR)
          pCapRequest->addFeature(NSCAP::FID_MFNR_3RD_PARTY);
        if (feature & NSCam::NSPipelinePlugin::TP_FEATURE_HDR)
          pCapRequest->addFeature(NSCAP::FID_HDR_3RD_PARTY);
        if (feature & NSCam::NSPipelinePlugin::MTK_FEATURE_DRE)
          pCapRequest->addFeature(NSCAP::FID_DRE);
        if (feature & NSCam::NSPipelinePlugin::MTK_FEATURE_CZ)
          pCapRequest->addFeature(NSCAP::FID_CZ);
        if (feature & NSCam::NSPipelinePlugin::MTK_FEATURE_HFG)
          pCapRequest->addFeature(NSCAP::FID_HFG);
        if (feature & NSCam::NSPipelinePlugin::MTK_FEATURE_DCE)
          pCapRequest->addFeature(NSCAP::FID_DCE);
        if (feature & NSCam::NSPipelinePlugin::MTK_FEATURE_AIHDR) {
          pCapRequest->addFeature(NSCAP::FID_AIHDR);
          needInResized = true;
        }
        if (feature & NSCam::NSPipelinePlugin::MTK_FEATURE_CSHOT) {
          pCapRequest->addFeature(NSCAP::FID_CSHOT);
          isCshot = MTK_CSHOT_FEATURE_CAPTURE_ON;
        }
        if (feature & NSCam::NSPipelinePlugin::TP_FEATURE_ZSDHDR) {
          pCapRequest->addFeature(NSCAP::FID_ZSDHDR_3RD_PARTY);

          const int32_t enableCamsvQBin =
              NSCam::Utils::Properties::property_get_int32(
                  "vendor.debug.camera.zsdhdr.camsvqbin", 0);
          if (enableCamsvQBin) { needInCamsvQBin = true; }
        }
        if (feature & NSCam::NSPipelinePlugin::MTK_FEATURE_AISHUTTER2) {
          pCapRequest->addFeature(NSCAP::FID_AISHUTTER2);

          MINT32 fusNum = MTK_3A_ISP_FUS_NUM_NON;
          if (tryGet<MINT32>(meta, MTK_3A_ISP_FUS_NUM, fusNum)
              && ((fusNum != MTK_3A_ISP_FUS_NUM_NON)
                  && (fusNum != MTK_3A_ISP_FUS_NUM_1))) {
            needInCamsvQBin = true;
          }
        }
      } else {
        MY_LOGW("cannot get feature combination %s",
                 isPhysicalStream ? "MTK_FEATURE_CAPTURE_PHYSICAL"
                                  : "MTK_FEATURE_CAPTURE");
      }
    }

    ID_IMG prvYuvID = NO_IMG, capYuvID = NO_IMG;
    decideResizedYuvID(isHidlIsp, sensorId, prvYuvID, capYuvID);
    ID_IMG subPrvYuvID = NO_IMG, subCapYuvID = NO_IMG;
    decideResizedYuvID(isHidlIsp, subSensorId, subPrvYuvID, subCapYuvID);

    MBOOL bDropRequest = validMultiframeChecking(
        pRequest, needInResized, needInCamsvQBin, log, prvYuvID);

    MINT32 isEarlyNotificationTrigger = -1;
    MINT32 isIspHidlEarlyBss = 0;
    MBOOL isEarlyBssNoOutput = MFALSE;
    if (pRequest->isValidMeta(IN_APP) || isNeedPhysicalControl) {
      std::shared_ptr<P2Meta> meta = isNeedPhysicalControl
                                   ? pRequest->getMeta(IN_APP_PHY, sensorId)
                                   : pRequest->getMeta(IN_APP);
      if (tryGet<MINT32>(meta, MTK_CONTROL_CAPTURE_EARLY_NOTIFICATION_TRIGGER,
                         isEarlyNotificationTrigger)) {
        isEarlyNotificationTrigger = isEarlyNotificationTrigger > 0 ? 1 : 0;
        if ((feature & NSCam::NSPipelinePlugin::MTK_FEATURE_REMOSAIC) &&
            (frameCount > 1)) {
          // remosaic with multi-frame needs a large deal of memory, so force to
          // disable next capture
          isEarlyNotificationTrigger = 0;
        }
        pCapRequest->addParameter(NSCAP::PID_ENABLE_NEXT_CAPTURE,
                                  isEarlyNotificationTrigger);
      }
      if (isCshot) {
        pCapRequest->addParameter(NSCAP::PID_CSHOT_REQUEST, isCshot);
      }
#if (MTKCAM_HAVE_BSS_SUPPORT != 0)
      auto bssProvider = BSSCore::IBssProvider::createInstance();
      auto bssFlow = BSSCore::BssFlow_Normal;
      if (bssProvider != nullptr) {
        bssFlow = bssProvider->queryBssFlow(meta->getIMetadataPtr());
      } else {
        MY_LOGE("Creating bssProvider failed.");
      }
      if (bssFlow == BSSCore::BssFlow_Isp_Hidl_Left) {
        isIspHidlEarlyBss = 1;
        isEarlyBssNoOutput = isIspHidlEarlyBss && !pRequest->hasOutput();
      }
#endif
      // update requestNo, frameCount, frameIndex for earlyBss
      if (isIspHidlEarlyBss) {
        if (tryGet<MINT32>(
            meta, MTK_CONTROL_CAPTURE_HINT_FOR_ISP_FRAME_INDEX, frameIndex)
            && tryGet<MINT32>(
            meta, MTK_CONTROL_CAPTURE_HINT_FOR_ISP_FRAME_COUNT, frameCount)) {
          LastReqestInfo& info =
              mLastRequestInfos.find(Key(sensorId, isPhysicalStream))->second;
          requestNo = info.mLastEarlyBssRequestNo;
        } else {
          MY_LOGE("early bss without isp frame count and index!");
        }
      }

      if (yuvCapture == 1
              && tryGet<MINT32>(meta, MTK_JPEG_ORIENTATION, orientation)) {
        MY_LOGD("Yuv capture with orientation %d", orientation);
        if (pRequest->isValidMeta(OUT_APP)) {
          std::shared_ptr<P2Meta> outMeta = pRequest->getMeta(OUT_APP);
          if (outMeta->trySet<MINT32>(MTK_JPEG_ORIENTATION, orientation)) {
            MY_LOGD("feedback orientation to app during capture yuv!");
          }
        }
      }
    }
    MY_S_LOGI(log,
              "Index/Count:%d/%d isEarlyNotificationTrigger:%d, isCshot:%d, "
              "isEarlyBss:%d, isEarlyBssNoOutput:%d, feature:%s, colorspace:%s",
              frameIndex, frameCount, isEarlyNotificationTrigger, isCshot,
              isIspHidlEarlyBss, isEarlyBssNoOutput,
              pCapRequest->getFeatureString().c_str(),
              mcam::queryDataspaceName(colorSpace).c_str());

    // Check: Mandatory Stream Buffer
    {
      MBOOL bInvalidStream = MFALSE;
      // check if input streams are valid except VSDOF's main2
      if ((!(pRequest->isValidImg(IN_FULL, sensorId) ||
             pRequest->isValidImg(IN_FULL_ME, sensorId) ||
             pRequest->isValidImg(IN_FULL_SE, sensorId) ||
             pRequest->isValidImg(IN_OPAQUE, sensorId) ||
             pRequest->isValidImg(IN_REPROCESS) ||
             pRequest->isValidImg(IN_REPROCESS_HAL) ||
             pRequest->isValidImg(IN_SEAMLESS_FULL, sensorId) ||
             pRequest->isValidImg(IN_FULL_APP)) &&
           !isEarlyBssNoOutput) ||
          !(pRequest->isValidMeta(IN_P1_APP, sensorId) &&
            pRequest->isValidMeta(IN_P1_HAL, sensorId))) {
        MY_S_LOGW(log, "Request has no master "
            "IN_FULL(%d), IN_FULL_ME(%d), IN_FULL_SE(%d), "
            "OPAQUE(%d) ,REPROCESS(%d), "
            "REPROCESS_HAL(%d), IN_SEAMLESS(%d), IN_FULL_APP(%d), "
            "P1APPMETA(%d), or P1HALMETA(%d). Skip frame.",
            pRequest->isValidImg(IN_FULL, sensorId),
            pRequest->isValidImg(IN_FULL_ME, sensorId),
            pRequest->isValidImg(IN_FULL_SE, sensorId),
            pRequest->isValidImg(IN_OPAQUE, sensorId),
            pRequest->isValidImg(IN_REPROCESS),
            pRequest->isValidImg(IN_REPROCESS_HAL),
            pRequest->isValidImg(IN_SEAMLESS_FULL, sensorId),
            pRequest->isValidImg(IN_FULL_APP),
            pRequest->isValidMeta(IN_P1_APP, sensorId),
            pRequest->isValidMeta(IN_P1_HAL, sensorId));
        bInvalidStream = MTRUE;
      }
      if (!pRequest->isValidImg(prvYuvID, sensorId) && isIspHidlEarlyBss) {
        MY_S_LOGW(log, "IspHidl early bss has no PrevYUV(%d). Can't do bss.",
                  pRequest->isValidImg(prvYuvID, sensorId));
        bInvalidStream = MTRUE;
      }

      // check if VSDOF's or ZoomFusion's main2 input streams are valid
      if (!isPhysicalStream && (isVsdof || (isZoom && subSensorId >= 0)) &&
          ((!pRequest->isValidImg(IN_FULL, subSensorId) && !isEarlyBssNoOutput)
           || !pRequest->isValidMeta(IN_P1_APP, subSensorId)
           || !pRequest->isValidMeta(IN_P1_HAL, subSensorId))) {
        MY_S_LOGW(log,
                  "Request has no slave IN_FULL(%d), P1APPMETA(%d), or "
                  "P1HALMETA(%d). Skip frame.",
                  pRequest->isValidImg(IN_FULL, subSensorId),
                  pRequest->isValidMeta(IN_P1_APP, subSensorId),
                  pRequest->isValidMeta(IN_P1_HAL, subSensorId));
        bInvalidStream = MTRUE;
      }

      if (bInvalidStream) {
        abortRequest(requestNo, Key(sensorId, isPhysicalStream));
        LastReqestInfo& info =
            mLastRequestInfos.find(Key(sensorId, isPhysicalStream))->second;
        info.mAbortingRequestNo = requestNo;
        bDropRequest = MTRUE;
      }

      if (frameIndex < 1 && !pRequest->hasOutput() && !isTestFrame &&
          !isEarlyBssNoOutput) {
        MY_S_LOGW(log, "Non-blending request has no output(%d)",
                  pRequest->hasOutput());
        bDropRequest = MTRUE;
      }
    }

    if (bDropRequest) {
      pRequest->updateResult(MFALSE);
      pRequest->releaseResourceWithLock(P2Request::RES_ALL);
      hasDroppedReq = true;
      const int32_t isAeeOn = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.capture.dropframe.aee", 1);
      if (isAeeOn && pRequest->isErrFrame()) {
        std::string crkey =
          "CRDISPATCH_KEY:PipelineNode=P1Node, lost some buffer from P1Node"
          ", Request:" + std::to_string(requestNo) +
          ", Frame:" + std::to_string(frameNo) +
          ", SensorId:" + std::to_string(sensorId);
        MY_S_LOGE(log, "%s", crkey.c_str());
        std::string aeeStr = "CRDISPATCH_KEY:PipelineNode=P1Node";
        AEE_ASSERT(aeeStr);
      }
      continue;
    }

    // Metadata
    auto MapMetadata = [&](ID_META id, NSCAP::CaptureMetadataID metaId,
                           MUINT32 sensorId, MBOOL bCopyMetadata) -> void {
      ID_META realId = id;
      if (!(id == IN_APP || id == OUT_APP || id == OUT_HAL))
        realId = pRequest->getMetaID(id, sensorId);
      const bool isValid = pRequest->isValidMeta(realId);
      if (traceMeta) {
        MY_S_LOGI(log,
                  "[MFNRMetaMap] R/F Num:%d/%d sensor:%d %s->%s realId:0x%x "
                  "valid:%d copy:%d",
                  requestNo, frameNo, sensorId, TraceRequestMetaIdName(id),
                  TraceCaptureMetaIdName(metaId),
                  static_cast<unsigned int>(realId), isValid ? 1 : 0,
                  bCopyMetadata ? 1 : 0);
      }
      if (isValid) {
        auto pMetaHandle = std::make_shared<P2MetadataHandle>(
            pRequest, realId, this, log, bCopyMetadata);
        pCapRequest->addMetadata(metaId, pMetaHandle);
        if (traceMeta) {
          MY_S_LOGI(log,
                    "[MFNRMetaMap] R/F Num:%d/%d sensor:%d dst:%s handle:%p",
                    requestNo, frameNo, sensorId,
                    TraceCaptureMetaIdName(metaId), pMetaHandle.get());
        }
      }
    };

    MapMetadata(IN_P1_APP, NSCAP::MID_MAN_IN_P1_DYNAMIC, sensorId, MFALSE);
    MapMetadata(IN_P1_HAL, NSCAP::MID_MAN_IN_HAL, sensorId, MFALSE);
    // add physical input app meta when there is physical control
    if (isNeedPhysicalControl)
      MapMetadata(IN_APP_PHY, NSCAP::MID_MAN_IN_APP, sensorId, MFALSE);
    else
      MapMetadata(IN_APP, NSCAP::MID_MAN_IN_APP, sensorId, MFALSE);
    // add physical output app meta when there is physical output
    if (isPhysicalStream)
      MapMetadata(OUT_APP_PHY, NSCAP::MID_MAN_OUT_APP, sensorId, MFALSE);
    else
      MapMetadata(OUT_APP, NSCAP::MID_MAN_OUT_APP, sensorId, MFALSE);
    if (isPhysicalStream)
      MapMetadata(OUT_HAL_PHY, NSCAP::MID_MAN_OUT_HAL, sensorId, MFALSE);
    else
      MapMetadata(OUT_HAL, NSCAP::MID_MAN_OUT_HAL, sensorId, MFALSE);

    // Image
    auto MapBuffer =
        [&](ID_IMG id, NSCAP::CaptureBufferID bufId, MUINT32 sensorId,
            const std::shared_ptr<ReleaseBundle>& pBundle) -> MBOOL {
      ID_IMG realId = id;
      if ((id < OUT_IMG_START) && (id > IN_MAIN_IMG_START))
        realId = pRequest->getImgID(id, sensorId);
      if (pRequest->isValidImg(realId)) {
        pCapRequest->addBuffer(bufId, std::make_shared<P2BufferHandle>(
                                         pRequest, realId, pBundle, this, log));
        return MTRUE;
      }
      return MFALSE;
    };

    std::shared_ptr<ReleaseBundle> pReleaseRaw =
        std::make_shared<ReleaseBundle>("releaseRaw", requestNo, frameNo, this,
                                        log);
    MBOOL hasOpaque =
        MapBuffer(IN_OPAQUE, NSCAP::BID_MAN_IN_FULL, sensorId, pReleaseRaw);
    MBOOL hasRaw =
        MapBuffer(IN_FULL, NSCAP::BID_MAN_IN_FULL, sensorId, pReleaseRaw) ||
        MapBuffer(
            IN_SEAMLESS_FULL, NSCAP::BID_MAN_IN_FULL, sensorId, pReleaseRaw) ||
        MapBuffer(IN_FULL_APP, NSCAP::BID_MAN_IN_FULL, sensorId, pReleaseRaw);

    hasRaw |= MapBuffer(
        IN_FULL_ME, NSCAP::BID_MAN_IN_FULL_ME, sensorId, pReleaseRaw);
    hasRaw |= MapBuffer(
        IN_FULL_SE, NSCAP::BID_MAN_IN_FULL_SE, sensorId, pReleaseRaw);

    if (hasRaw && hasOpaque)
      MY_S_LOGW(log, "have opaque and raw input, using raw as input");

    MBOOL hasHalReprocessYuv =
        MapBuffer(IN_REPROCESS_HAL, NSCAP::BID_MAN_IN_YUV, sensorId, NULL);
    MBOOL hasAppReprocessYuv =
        MapBuffer(IN_REPROCESS, NSCAP::BID_MAN_IN_YUV, sensorId, NULL);

    if (hasHalReprocessYuv && hasAppReprocessYuv)
      MY_S_LOGW(log, "have app and hal yuv input, using app yuv as input");

    // IN_RESIZED could be raw or yuv, so as NSCAP::BID_MAN_IN_RSZ
    MapBuffer(prvYuvID, NSCAP::BID_MAN_IN_RSZ, sensorId, pReleaseRaw);
    MapBuffer(IN_CAMSV_QBIN_RESIZED, NSCAP::BID_MAN_IN_CAMSV_QBIN_RAW,
        sensorId, pReleaseRaw);
    MapBuffer(capYuvID, NSCAP::BID_MAN_IN_CAP_YUV, sensorId, pReleaseRaw);
    MapBuffer(IN_REPROCESS2, NSCAP::BID_SUB_IN_YUV, sensorId, NULL);
    MapBuffer(OUT_JPEG_YUV, NSCAP::BID_MAN_OUT_JPEG, sensorId, NULL);
    MapBuffer(OUT_JPEG, NSCAP::BID_MAN_OUT_ENC_JPEG, sensorId, NULL);
    MapBuffer(OUT_THN_YUV, NSCAP::BID_MAN_OUT_THUMBNAIL, sensorId, NULL);
    MapBuffer(OUT_AISEG_MAP_YUV, NSCAP::BID_MAN_OUT_AISEG_MAP_YUV,
        sensorId, NULL);
    MapBuffer(OUT_RAW, NSCAP::BID_MAN_OUT_RAW, sensorId, NULL);
    MapBuffer(OUT_RAW_ME, NSCAP::BID_MAN_OUT_RAW_ME, sensorId, NULL);
    MapBuffer(OUT_RAW_SE, NSCAP::BID_MAN_OUT_RAW_SE, sensorId, NULL);

    std::shared_ptr<ReleaseBundle> pReleasePostview =
        std::make_shared<ReleaseBundle>("releasePostview", requestNo, frameNo,
                                        this, log, MTRUE);
    MapBuffer(OUT_POSTVIEW, NSCAP::BID_MAN_OUT_POSTVIEW, sensorId,
              pReleasePostview);

    size_t n = pRequest->mImgOutArray.size();
    if (n > 3) {
      MY_S_LOGE(log, "can NOT support more than 3 yuv streams: %zu", n);
      n = 3;
    }
    for (size_t i = 0; i < n; i++) {
      pCapRequest->addBuffer(NSCAP::BID_MAN_OUT_YUV00 + i,
                             std::make_shared<P2BufferHandle>(
                                 pRequest, pRequest->mImgOutArray[i], this));
    }
    // Trigger Batch Release
    pP2Frame->beginBatchRelease();

    if (!isPhysicalStream) {
      if (isVsdof) {
        // Feature
        if (feature & NSCam::NSPipelinePlugin::MTK_FEATURE_DEPTH)
          pCapRequest->addFeature(NSCAP::FID_DEPTH);
        if (feature & NSCam::NSPipelinePlugin::MTK_FEATURE_BOKEH)
          pCapRequest->addFeature(NSCAP::FID_BOKEH);
        if (feature & NSCam::NSPipelinePlugin::TP_FEATURE_DEPTH)
          pCapRequest->addFeature(NSCAP::FID_DEPTH_3RD_PARTY);
        if (feature & NSCam::NSPipelinePlugin::TP_FEATURE_BOKEH)
          pCapRequest->addFeature(NSCAP::FID_BOKEH_3RD_PARTY);
        if (feature & NSCam::NSPipelinePlugin::TP_FEATURE_FUSION)
          pCapRequest->addFeature(NSCAP::FID_FUSION_3RD_PARTY);
        if (feature & NSCam::NSPipelinePlugin::TP_FEATURE_HDR_DC)
          pCapRequest->addFeature(NSCAP::FID_HDR2_3RD_PARTY);
        if (feature & NSCam::NSPipelinePlugin::TP_FEATURE_PUREBOKEH)
          pCapRequest->addFeature(NSCAP::FID_PUREBOKEH_3RD_PARTY);
        if (feature & NSCam::NSPipelinePlugin::TP_FEATURE_RELIGHTING)
          pCapRequest->addFeature(NSCAP::FID_RELIGHTING_3RD_PARTY);
        MY_S_LOGD(log, "ducam vsdof feature support, features: %s",
                  pCapRequest->getFeatureString().c_str());
        // Meta
        MapMetadata(IN_P1_APP, NSCAP::MID_SUB_IN_P1_DYNAMIC,
                    subSensorId, MFALSE);
        MapMetadata(IN_P1_HAL, NSCAP::MID_SUB_IN_HAL, subSensorId, MFALSE);
        // Image
        std::shared_ptr<ReleaseBundle> pReleaseSubRaw =
            std::make_shared<ReleaseBundle>("releaseSubRaw", requestNo,
                                            frameNo, this, log);
        MapBuffer(IN_FULL, NSCAP::BID_SUB_IN_FULL, subSensorId,
                  pReleaseSubRaw);
        MapBuffer(IN_FULL_ME, NSCAP::BID_SUB_IN_FULL_ME, subSensorId,
                  pReleaseSubRaw);
        MapBuffer(IN_FULL_SE, NSCAP::BID_SUB_IN_FULL_SE, subSensorId,
                  pReleaseSubRaw);
        MapBuffer(subPrvYuvID, NSCAP::BID_SUB_IN_RSZ, subSensorId,
                  pReleaseSubRaw);
        MapBuffer(subCapYuvID, NSCAP::BID_SUB_IN_CAP_YUV, subSensorId,
                  pReleaseSubRaw);
        MapBuffer(OUT_CLEAN, NSCAP::BID_MAN_OUT_CLEAN, subSensorId, NULL);
        MapBuffer(OUT_DEPTH, NSCAP::BID_MAN_OUT_DEPTH, subSensorId, NULL);
        MapBuffer(OUT_BOKEH, NSCAP::BID_MAN_OUT_BOKEH, subSensorId, NULL);
      } else if (isZoom && (subSensorId != INVALID_SENSOR_ID)) {
        // Feature
        if (feature & NSCam::NSPipelinePlugin::TP_FEATURE_ZOOM_FUSION) {
          pCapRequest->addFeature(NSCAP::FID_FUSION_ZOOM_3RD_PARTY);
          MY_S_LOGD(log, "ducam zoom feature support, features: %s",
                    pCapRequest->getFeatureString().c_str());
        } else {
          subSensorId = INVALID_SENSOR_ID;
          pCapRequest->setSensorIndex(masterId, sensorId, subSensorId);
          MY_S_LOGW(log,
              "zoom without fusion plugin, not deal with slave sensor data");
        }
        if (subSensorId != INVALID_SENSOR_ID) {
          // set frame number to sub meta for MSNR key coherence
          if (pRequest->isValidMeta(IN_P1_HAL, subSensorId)) {
            std::shared_ptr<P2Meta> meta =
                pRequest->getMeta(IN_P1_HAL, subSensorId);
            if (meta.get()) {
              meta->trySet(MTK_PIPELINE_FRAME_NUMBER, frameNo);
            }
          }
          // Meta
          MapMetadata(IN_P1_APP, NSCAP::MID_SUB_IN_P1_DYNAMIC,
                      subSensorId, MFALSE);
          MapMetadata(IN_P1_HAL, NSCAP::MID_SUB_IN_HAL, subSensorId, MFALSE);
          // Image
          std::shared_ptr<ReleaseBundle> pReleaseSubRaw =
              std::make_shared<ReleaseBundle>("releaseSubRaw", requestNo,
                                              frameNo, this, log);
          MapBuffer(IN_FULL, NSCAP::BID_SUB_IN_FULL, subSensorId,
                    pReleaseSubRaw);
          MapBuffer(IN_FULL_ME, NSCAP::BID_SUB_IN_FULL_ME, subSensorId,
                    pReleaseSubRaw);
          MapBuffer(IN_FULL_SE, NSCAP::BID_SUB_IN_FULL_SE, subSensorId,
                    pReleaseSubRaw);
          MapBuffer(subPrvYuvID, NSCAP::BID_SUB_IN_RSZ, subSensorId,
                    pReleaseSubRaw);
          MapBuffer(subCapYuvID, NSCAP::BID_SUB_IN_CAP_YUV, subSensorId,
                    pReleaseSubRaw);
        }
      }
    }

    // Request Pair
    {
      std::lock_guard<std::mutex> _l(mPairLock);
      RequestPair pair;
      pair.mpP2Frame = pP2Frame;
      pair.mpDetachP2Request = pRequest;
      pair.mpCapRequest = pCapRequest;
      pair.mIsEarlyBss = (isIspHidlEarlyBss != 0) ? MTRUE : MFALSE;
      pair.mEarlyBssMainReq = (isIspHidlEarlyBss != 0) ? requestNo : -1;
      pair.mInfoPair = Key(sensorId, isPhysicalStream);
      mRequestPairs.emplace_back(std::move(pair));
    }

    // return additional test frame
    if (isTestFrame) {
      mpCallback->onCompleted(pCapRequest, NSCAP::CAP_OK);
      continue;
    }

    MY_S_LOGI(log,
              "enqued request to captureFeaturePipe, R/F/S/P Num:%d/%d/%d/%d",
              pCapRequest->getRequestNo(), pCapRequest->getFrameNo(),
              sensorId, isPhysicalStream);
    CAM_ULOG_SUBREQS(
        NSCam::Utils::ULog::MOD_P2_CAPTURE_FPIPE,
        NSCam::Utils::ULog::REQ_P2_CAP_REQUEST, pCapRequest->getFrameNo(),
        NSCam::Utils::ULog::REQ_CAP_FPIPE_REQUEST, pCapRequest->getFrameNo());

    mpFeaturePipe->enque(pCapRequest);
  }
  if (hasDroppedReq) {
    pReorderRequests.back()->beginBatchRelease();
    pReorderRequests.back()->endBatchRelease();
  }
  TRACE_S_FUNC_EXIT(log);
  return ret;
}

MBOOL CaptureProcessor::validMultiframeChecking(
  const std::shared_ptr<P2Request>& pRequest,
  const bool needInResized,
  const bool needInCamsvQBin,
  const ILog log,
  const ID_IMG& prvYuvID) {
  MBOOL bDropRequest = MFALSE;
  const MINT32 sensorId = pRequest->getSensorID();
  const MINT32 subSensorId = pRequest->getSlaveSensorID();
  const P2FrameData& rFrameData = pRequest->mP2Pack.getFrameData();
  const MINT32 frameNo = rFrameData.mMWFrameNo;
  const MBOOL isPhysical = pRequest->isPhysic();
  const MBOOL isNeedPhysicalControl =
      (isPhysical && pRequest->isValidMeta(IN_APP_PHY, sensorId));

  const MBOOL isYuvReprocess = (pRequest->isValidImg(IN_REPROCESS) ||
                                pRequest->isValidImg(IN_REPROCESS_HAL));
  const MBOOL isHidlIsp = mP2Info.getConfigInfo().mUsageHint.mIsHidlIsp;
  const MBOOL isDualCam = !isYuvReprocess &&
                          (mP2Info.getConfigInfo().mAllSensorID.size() > 1);
  const MUINT32 dualMode = mP2Info.getConfigInfo().mUsageHint.mDualMode;
  const MBOOL isZoom =
    (isDualCam && (dualMode & NSCam::v1::Stereo::E_DUALCAM_FEATURE_ZOOM));

  MINT32 requestNo = rFrameData.mMWFrameRequestNo;
  MINT32 frameCount = 0, frameIndex = -1;
  MBOOL ret1 = MFALSE;
  MBOOL ret2 = MFALSE;
  if (pRequest->isValidMeta(IN_P1_HAL, sensorId)) {
    std::shared_ptr<P2Meta> meta = pRequest->getMeta(IN_P1_HAL, sensorId);
    ret1 = tryGet<MINT32>(meta, MTK_HAL_REQUEST_COUNT, frameCount);
    ret2 = tryGet<MINT32>(meta, MTK_HAL_REQUEST_INDEX, frameIndex);
  }

  Key key = Key(sensorId, isPhysical);
  if (mLastRequestInfos.find(key) == mLastRequestInfos.end()) {
    mLastRequestInfos.emplace(key, LastReqestInfo());
    MY_LOGD("init last request info for sensor %d, isPhysical %d",
             sensorId, isPhysical);
  }
  LastReqestInfo& info = mLastRequestInfos.find(key)->second;
  // update requestNo, frameCount, frameIndex for earlyBss
  MINT32 isIspHidlEarlyBss = 0;
  MBOOL isEarlyBssNoOutput = MFALSE;
  if (pRequest->isValidMeta(IN_APP) || isNeedPhysicalControl) {
      std::shared_ptr<P2Meta> meta = isNeedPhysicalControl
                                   ? pRequest->getMeta(IN_APP_PHY, sensorId)
                                   : pRequest->getMeta(IN_APP);
#if (MTKCAM_HAVE_BSS_SUPPORT != 0)
    auto bssProvider = BSSCore::IBssProvider::createInstance();
    auto bssFlow = BSSCore::BssFlow_Normal;
    if (bssProvider != nullptr) {
      bssFlow = bssProvider->queryBssFlow(meta->getIMetadataPtr());
    } else {
      MY_LOGE("Creating bssProvider failed.");
    }
    if (bssFlow == BSSCore::BssFlow_Isp_Hidl_Left) {
      isIspHidlEarlyBss = 1;
      isEarlyBssNoOutput = isIspHidlEarlyBss && !pRequest->hasOutput();
    }
#endif
    // update requestNo, frameCount, frameIndex for earlyBss
    if (isIspHidlEarlyBss) {
      if (tryGet<MINT32>(
          meta, MTK_CONTROL_CAPTURE_HINT_FOR_ISP_FRAME_INDEX, frameIndex)
          && tryGet<MINT32>(
          meta, MTK_CONTROL_CAPTURE_HINT_FOR_ISP_FRAME_COUNT, frameCount)) {
        if (frameIndex != 0) {
          if (info.mLastEarlyBssRequestNo != -1) {
            requestNo = info.mLastEarlyBssRequestNo;
          } else {
            requestNo = rFrameData.mMWFrameRequestNo - frameIndex;
            MY_LOGW("early bss frame out-of-order! set reqno(%d) for %d/%d",
                      requestNo, frameIndex, frameCount);
          }
        } else {
          info.mLastEarlyBssRequestNo = requestNo;
        }
      } else {
        MY_LOGE("early bss without isp frame count and index!");
      }
    }
  }

  // Error handling of multiple frames
  // Debug
  if (frameIndex == mDebugDrop) {
    MY_S_LOGW(log, "Force to abort, Index/Count:%d/%d", frameIndex,
              frameCount);
    abortRequest(requestNo, key);
    info.mAbortingRequestNo = requestNo;
    bDropRequest = MTRUE;
    // All frames should have full-size input
  } else if (frameCount > 1 && !isEarlyBssNoOutput &&
            ((!pRequest->isValidImg(IN_FULL, sensorId) &&
              !pRequest->isValidImg(IN_SEAMLESS_FULL, sensorId) &&
              !pRequest->isValidImg(IN_FULL_APP)) ||
             (!pRequest->isValidImg(prvYuvID, sensorId) &&
              !isHidlIsp && needInResized)) &&
             (!pRequest->isValidImg(IN_CAMSV_QBIN_RESIZED, sensorId) &&
             needInCamsvQBin)) {
    MY_S_LOGW(log,
              "Multi-frame request has no IN_FULL(%d), IN_SEAMLESS(%d), "
              "IN_FULL_APP(%d) or PrevYUV(%d) or "
              "IN_CAMSV_QBIN_RESIZED(%d). Abort request.",
              pRequest->isValidImg(IN_FULL, sensorId),
              pRequest->isValidImg(IN_SEAMLESS_FULL, sensorId),
              pRequest->isValidImg(IN_FULL_APP),
              pRequest->isValidImg(prvYuvID, sensorId),
              pRequest->isValidImg(IN_CAMSV_QBIN_RESIZED, sensorId));
    abortRequest(requestNo, key);
    info.mAbortingRequestNo = requestNo;
    bDropRequest = MTRUE;
    // Abort the rest frames
  } else if (info.mAbortingRequestNo == requestNo) {
    MY_S_LOGW(log, "Request is aborting, Index/Count:%d/%d", frameIndex,
              frameCount);
    bDropRequest = MTRUE;
  } else {
    if ((frameCount > 1) && info.mLastRequestNo == requestNo) {
      if (info.mLastFrameIndex + 1 != frameIndex) {
        // out-of-order frame or previous frame dropped
        MY_S_LOGW(log, "Out-of-order Frame Index/Count:%d/%d", frameIndex,
                  frameCount);
        abortRequest(requestNo, key);
        info.mAbortingRequestNo = requestNo;
        bDropRequest = MTRUE;
      } else if (isZoom && (info.mLastMasterIndex != sensorId)) {
        // Different master sensor ID in ZOOM mode
        MY_S_LOGW(log,
                  "Multi-frame request with different master sensor ID "
                  "Request Num/Index/Count:%d/%d/%d",
                  requestNo, frameIndex, frameCount);
        abortRequest(requestNo, key);
        info.mAbortingRequestNo = requestNo;
        bDropRequest = MTRUE;
      } else if (!isPhysical && isZoom &&
                 (info.mLastSlaveIndex != subSensorId)) {
        // Different slave sensor ID in ZOOM mode
        MY_S_LOGW(log,
                  "Multi-frame request with different slave sensor ID "
                  "Request Num/Index/Count:%d/%d/%d",
                  requestNo, frameIndex, frameCount);
        abortRequest(requestNo, key);
        info.mAbortingRequestNo = requestNo;
        bDropRequest = MTRUE;
      }
    } else {
      if (info.mLastFrameCount != 0 &&
          info.mLastFrameCount != info.mLastFrameIndex + 1) {
        // Previous blending request is not completed
        MY_S_LOGW(log, "Abort Previous Request Num/Index/Count:%d/%d/%d",
            info.mLastRequestNo, info.mLastFrameIndex, info.mLastFrameCount);
        abortRequest(info.mLastRequestNo, key);
        info.mAbortingRequestNo = info.mLastRequestNo;
      }
      if (frameCount > 1 && frameIndex != 0) {
        // The first of multi-frame request is not to start with index = 0
        MY_S_LOGW(log,
                  "The first(index:0) of multi-frame Index/Count:%d/%d",
                  frameIndex, frameCount);
        abortRequest(requestNo, key);
        info.mAbortingRequestNo = requestNo;
        bDropRequest = MTRUE;
      }
    }
  }

  if (!bDropRequest) {
    // Reset mLastRequestNo. RequestNo is brought to HAL by APP in hidlIsp flow.
    // Might have consecutive requests with same requestNo
    const bool shouldReset = (isHidlIsp && frameIndex == frameCount -1);
    info.mLastRequestNo = shouldReset ? (-1) : requestNo;
    info.mLastFrameCount = shouldReset ? 0 : frameCount;
    info.mLastFrameIndex = shouldReset ? 0 : frameIndex;
    info.mLastMasterIndex = shouldReset ? INVALID_SENSOR_ID : sensorId;
    info.mLastSlaveIndex = shouldReset ? INVALID_SENSOR_ID : subSensorId;
  }
  return bDropRequest;
}

MVOID CaptureProcessor::abortRequest(const MINT32 requestNo,
                                     const Key requestKey) {
  TRACE_S_FUNC_ENTER(mLog);
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "P2_Capture:abort()");

  if (mLastRequestInfos.find(requestKey) == mLastRequestInfos.end()) {
    MY_LOGE("sensor(%d), isPhysical(%d) doesn't have need info!",
             requestKey.first, requestKey.second);
  }
  LastReqestInfo& info = mLastRequestInfos.find(requestKey)->second;

  std:vector<std::shared_ptr<ICaptureFeatureRequest>> vpCapRequests;
  {
    std::lock_guard<std::mutex> _l(mPairLock);
    auto it = mRequestPairs.begin();
    for (; it != mRequestPairs.end(); it++) {
      std::shared_ptr<P2Request>& pP2Request = (*it).mpDetachP2Request;
      const P2FrameData& rFrameData = pP2Request->mP2Pack.getFrameData();
      std::shared_ptr<ICaptureFeatureRequest>& pCapRequest = (*it).mpCapRequest;

      if (((rFrameData.mMWFrameRequestNo == requestNo) ||
           ((*it).mIsEarlyBss && ((*it).mEarlyBssMainReq == requestNo))) &&
          !(*it).mAborting && ((*it).mInfoPair == requestKey)) {
        (*it).mAborting = MTRUE;
        vpCapRequests.push_back(pCapRequest);
        // mark error
        pP2Request->updateResult(MFALSE);
      }
    }
  }

  info.mLastRequestNo = -1;
  info.mLastFrameCount = 0;
  info.mLastFrameIndex = 0;
  info.mLastMasterIndex = INVALID_SENSOR_ID;
  info.mLastSlaveIndex = INVALID_SENSOR_ID;

  for (auto& pCapRequest : vpCapRequests) {
    MY_S_LOGW(mLog, "abort request, R/F/S/P Num:%d/%d/%d/%d",
              pCapRequest->getRequestNo(), pCapRequest->getFrameNo(),
              requestKey.first, requestKey.second);
    mpFeaturePipe->abort(pCapRequest);
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID CaptureProcessor::notifyRelease(MINT32 requestNo,
                                      MINT32 frameNo,
                                      MBOOL isOutput) {
  TRACE_S_FUNC_ENTER(mLog);
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "P2_Capture:notifyRelease()");

  std::lock_guard<std::mutex> _l(mPairLock);
  auto it = mRequestPairs.begin();
  for (; it != mRequestPairs.end(); it++) {
    const std::shared_ptr<ICaptureFeatureRequest>& pCapRequest =
        (*it).mpCapRequest;
    MBOOL isGetCross = !isOutput;
    if ((pCapRequest->getRequestNo() == requestNo) &&
        (pCapRequest->getFrameNo(isGetCross) == frameNo)) {
      const std::shared_ptr<IP2Frame>& pP2Frame = (*it).mpP2Frame;
      pP2Frame->endBatchRelease();
      pP2Frame->beginBatchRelease();

      MY_S_LOGI(mLog, "notify release, R/F/S/P Num:%d/%d/%d/%d", requestNo,
                      frameNo, (*it).mInfoPair.first, (*it).mInfoPair.second);
      break;
    }
  }

  TRACE_S_FUNC_EXIT(mLog);
}

MVOID CaptureProcessor::releaseImage(std::shared_ptr<P2Request> pRequest,
                                     ID_IMG imgId) {
  TRACE_S_FUNC_ENTER(mLog);
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "P2_Capture:releaseImage()");
  std::lock_guard<std::mutex> _l(mPairLock);
  pRequest->releaseImageWithLock(imgId);
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID CaptureProcessor::releaseMeta(std::shared_ptr<P2Request> pRequest,
                                    ID_META metaId) {
  TRACE_S_FUNC_ENTER(mLog);
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "P2_Capture:releaseMeta()");
  std::lock_guard<std::mutex> _l(mPairLock);
  pRequest->releaseMetaWithLock(metaId);
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID CaptureProcessor::onNotifyFlush() {
  TRACE_S_FUNC_ENTER(mLog);
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "P2_Capture:notifyFlush()");
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID CaptureProcessor::waitRequestDone() {
  TRACE_S_FUNC_ENTER(mLog);
  std::unique_lock<std::mutex> _l(mPairLock);
  while (mRequestPairs.size()) {
    MY_S_LOGI(mLog, "wait +, size: %zu", mRequestPairs.size());
    mPairCondition.wait(_l);
    MY_S_LOGI(mLog, "wait -, size: %zu", mRequestPairs.size());
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID CaptureProcessor::waitRequestAborted() {
  TRACE_S_FUNC_ENTER(mLog);
  std::unique_lock<std::mutex> _l(mPairLock);

  auto CountAboringRequest = [&]() -> MUINT32 {
    MUINT32 count = 0;
    auto it = mRequestPairs.begin();
    for (; it != mRequestPairs.end(); it++) {
      if ((*it).mAborting && !(*it).mRestored) {
        count++;
      }
    }
    return count;
  };

  size_t aborting;
  while ((aborting = CountAboringRequest())) {
    MY_S_LOGI(mLog, "wait +, size:%zu aborting: %zu", mRequestPairs.size(),
              aborting);
    mPairCondition.wait(_l);
    MY_S_LOGI(mLog, "wait -, size:%zu", mRequestPairs.size());
  }

  TRACE_S_FUNC_EXIT(mLog);
}

MVOID CaptureProcessor::reorderRequest(
    const vector<std::shared_ptr<P2Request>>& requests,
    vector<std::shared_ptr<P2Request>>& reorderRequests) {
  MUINT32 masterId = requests.front()->mP2Pack.getFrameData().mMasterSensorID;
  vector<std::shared_ptr<P2Request>> pLogical;
  vector<std::shared_ptr<P2Request>> pPhyMaster;
  vector<std::shared_ptr<P2Request>> pPhySlave;
  for (auto& req : requests) {
    if (req->isPhysic()) {
      MINT32 sensorId = req->getSensorID();
      if (masterId == sensorId) {
        pPhyMaster.push_back(req);
      } else {
        pPhySlave.push_back(req);
      }
    } else {
      pLogical.push_back(req);
    }
  }

  // reorder the request with order logical -> physicalMaster -> physicalSlave
  if (pLogical.size() > 0)
    reorderRequests.insert(reorderRequests.end(), pLogical.begin(),
                           pLogical.end());
  if (pPhyMaster.size() > 0)
    reorderRequests.insert(reorderRequests.end(), pPhyMaster.begin(),
                           pPhyMaster.end());
  if (pPhySlave.size() > 0)
    reorderRequests.insert(reorderRequests.end(), pPhySlave.begin(),
                           pPhySlave.end());
}

MVOID CaptureProcessor::onWaitFlush() {
  TRACE_S_FUNC_ENTER(mLog);
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "P2_Capture:waitFlush()");
  // That could happened. The multi-frame request could be flushed before all
  // frames are received.
  for (auto itr = mLastRequestInfos.begin(); itr != mLastRequestInfos.end();
       itr++) {
    const Key& key = itr->first;
    LastReqestInfo& info = itr->second;

    if (info.mLastFrameCount > 0 &&
        info.mLastFrameCount != info.mLastFrameIndex + 1) {
      MY_S_LOGI(mLog, "abort a sensorId(%d) isPhysical(%d) request[%d] "
                      "whose all frames are not queued.",
                key.first, key.second, info.mLastRequestNo);
      info.mAbortingRequestNo = info.mLastRequestNo;
      abortRequest(info.mLastRequestNo, key);
    }
  }

  const MBOOL bgPreRelease = mP2Info.getConfigInfo().mUsageHint.mBGPreRelease;
  MY_S_LOGI(mLog, "(%p) flush +, bgPreRelease:%d", this, bgPreRelease);
  if (bgPreRelease) {
    waitRequestAborted();

    std::lock_guard<std::mutex> _l(mPairLock);
    const size_t requestPairsSize = mRequestPairs.size();

    // MUST wait all requests inference done before dispatching frame
    // because mfll's request is delay inference and
    // request will alloc input pipeline buffer in cross request's inference
    for (size_t i = 0; i < mRequestPairs.size(); ++i) {
      if (!mRequestPairs[i].mDetached) {
        mRequestPairs[i].mpCapRequest->waitInference();
      }
    }

    for (size_t i = 0; i < mRequestPairs.size(); ++i) {
      const std::shared_ptr<IP2Frame>& pP2Frame = mRequestPairs[i].mpP2Frame;
      const std::shared_ptr<P2Request>& pDetachRequest =
          mRequestPairs[i].mpDetachP2Request;
      const MBOOL hadDetached = mRequestPairs[i].mDetached;
      const std::shared_ptr<ICaptureFeatureRequest>& pCapRequest =
          mRequestPairs[i].mpCapRequest;
      const ILog log = spToILog(pDetachRequest);
      if (!hadDetached) {
        pDetachRequest->dump();
        pDetachRequest->detachResourceWithLock(P2Request::RES_ALL);
        pP2Frame->endBatchRelease();
        auto& rPair = mRequestPairs[i];
        std::shared_ptr<IP2Frame> p2FrameTmp = rPair.mpP2Frame;
        rPair.mpP2Frame = std::make_shared<P2FrameHolder>(nullptr);
        rPair.mDetached = MTRUE;
        MY_S_LOGI(log, "detach request all resource, index:%zu/%zu, "
                       "capReq-R/F/S/P Num:%d/%d/%d/%d",
                        i, requestPairsSize, pCapRequest->getRequestNo(),
                        pCapRequest->getFrameNo(), rPair.mInfoPair.first,
                        rPair.mInfoPair.second);
      } else {
        auto& rPair = mRequestPairs[i];
        MY_S_LOGI(log, "request had be detached, index:%zu/%zu, "
                       "capReq-R/F/S/P Num:%d/%d/%d/%d",
                       i, requestPairsSize, pCapRequest->getRequestNo(),
                       pCapRequest->getFrameNo(), rPair.mInfoPair.first,
                       rPair.mInfoPair.second);
      }
    }

    // REMOVE ME!! Temporarily to avoid timing issue, onDispatchFrame is called
    // in another thread so that
    // JpegNode has little probability to be called by flush(frame) after node's
    // flush()
    if (mRequestPairs.size() > 0) {
      usleep(1000);  // 1ms
    }
  } else {
    if (mpFeaturePipe != NULL) {
      mpFeaturePipe->flush();
    }
  }
  if (!bgPreRelease) {
    waitRequestDone();
  }

  MY_S_LOGI(mLog, "flush -");
  TRACE_S_FUNC_EXIT(mLog);
}

std::string CaptureProcessor::onGetStatus() {
  return mpFeaturePipe ? mpFeaturePipe->getStatus() : std::string();
}

MVOID CaptureProcessor::decideResizedYuvID(const MBOOL& isIspHidl,
    const MINT32& sensorId, ID_IMG& prvYuvID, ID_IMG& capYuvID) {
  if (isIspHidl) {
    // under postprocess, set the certain yuv port info
    prvYuvID = IN_RESIZED;
    capYuvID = IN_RESIZED_R4;
    return;
  }

  auto getIdImgByP1Port = [](uint16_t port) -> ID_IMG {
    ID_IMG idImg = NO_IMG;
    switch (port) {
      case YUV_R1:
        idImg = IN_RESIZED;
        break;
      case YUV_R2:
        idImg = IN_RESIZED_R2;
        break;
      case YUV_R3:
        idImg = IN_RESIZED_R3;
        break;
      case YUV_R4:
        idImg = IN_RESIZED_R4;
        break;
      default:
        idImg = NO_IMG;
        break;
    }
    return idImg;
  };

  uint16_t previewF0Port = YUV_R1;
  if (!P1PortSelector_custom::getPortBySensorUserFromTable(sensorId,
      P1PortSelector_custom::P1_PORT_USER_PREVIEW_F0, previewF0Port)) {
    MY_LOGD("sensorId: %d. Cannot get preview yuv F0 port", sensorId);
  } else {
    MY_LOGD("sensorId: %d. Preview yuv F0 use port %s", sensorId,
        P1PortSelector_custom::portToString(previewF0Port).c_str());
    prvYuvID = getIdImgByP1Port(previewF0Port);
  }

  uint16_t capYuvPort = YUV_R4;
  if (!P1PortSelector_custom::getPortBySensorUserFromTable(sensorId,
      P1PortSelector_custom::P1_PORT_USER_CAPTURE_YUV, capYuvPort)) {
    MY_LOGD("sensorId: %d. Cannot get capture yuv port", sensorId);
  } else {
    MY_LOGD("sensorId: %d. capture yuv use port %s", sensorId,
        P1PortSelector_custom::portToString(capYuvPort).c_str());
    capYuvID = getIdImgByP1Port(capYuvPort);
  }
}

CaptureRequestCallback::CaptureRequestCallback(CaptureProcessor* pProcessor)
    : mpProcessor(pProcessor) {}

void CaptureRequestCallback::onMetaResultAvailable(
    std::shared_ptr<ICaptureFeatureRequest> pCapRequest,
    IMetadata* partialMeta) {
  TRACE_S_FUNC_ENTER(mpProcessor->mLog);
  std::lock_guard<std::mutex> _l(mpProcessor->mPairLock);
  auto it = mpProcessor->mRequestPairs.begin();
  for (; it != mpProcessor->mRequestPairs.end(); it++) {
    if ((*it).mpCapRequest == pCapRequest) {
      const std::shared_ptr<IP2Frame>& pP2Frame = (*it).mpP2Frame;
      const std::shared_ptr<P2Request>& pDetachRequest =
          (*it).mpDetachP2Request;
      const ILog log = spToILog(pDetachRequest);

      if (pP2Frame != nullptr) {
        pP2Frame->metaResultAvailable(partialMeta);
        MY_S_LOGI(
            log,
            "(%p) partial metadata callback, request count:%zu, R/F Num:%d/%d",
            this, mpProcessor->mRequestPairs.size(), pCapRequest->getRequestNo()
            , pCapRequest->getFrameNo());
        break;
      } else {
        MY_LOGW("No need to callback partial meta, "
                "P2Frame is already detached!!");
      }
    }
  }
  TRACE_S_FUNC_EXIT(mpProcessor->mLog);
}

void CaptureRequestCallback::onContinue(
    std::shared_ptr<ICaptureFeatureRequest> pCapRequest) {
  TRACE_S_FUNC_ENTER(mpProcessor->mLog);
  std::lock_guard<std::mutex> _l(mpProcessor->mPairLock);
  auto it = mpProcessor->mRequestPairs.begin();
  for (; it != mpProcessor->mRequestPairs.end(); it++) {
    if ((*it).mpCapRequest == pCapRequest) {
      const std::shared_ptr<IP2Frame>& pP2Frame = (*it).mpP2Frame;
      const std::shared_ptr<P2Request>& pDetachRequest =
          (*it).mpDetachP2Request;
      const ILog log = spToILog(pDetachRequest);
      pP2Frame->notifyNextCapture(
          static_cast<MUINT32>(mpProcessor->mRequestPairs.size()),
          pCapRequest->getParameter(NSCAP::PID_CSHOT_REQUEST) >= 0);
      MY_S_LOGI(log,
                "(%p) notify next capture, request count:%zu, R/F Num:%d/%d",
                this, mpProcessor->mRequestPairs.size(),
                pCapRequest->getRequestNo(), pCapRequest->getFrameNo());
      break;
    }
  }
  TRACE_S_FUNC_EXIT(mpProcessor->mLog);
}

void CaptureRequestCallback::onRestored(
    std::shared_ptr<ICaptureFeatureRequest> pCapRequest) {
  TRACE_S_FUNC_ENTER(mpProcessor->mLog);
  std::lock_guard<std::mutex> _l(mpProcessor->mPairLock);
  auto it = mpProcessor->mRequestPairs.begin();
  for (; it != mpProcessor->mRequestPairs.end(); it++) {
    if ((*it).mpCapRequest == pCapRequest) {
      const std::shared_ptr<P2Request>& pDetachRequest =
          (*it).mpDetachP2Request;
      const ILog log = spToILog(pDetachRequest);
      MY_S_LOGI(log,
                "(%p) restore an aborting(%d) request, request count:%zu, "
                "R/F/S/P Num:%d/%d/%d/%d",
                this, (*it).mAborting, mpProcessor->mRequestPairs.size(),
                pCapRequest->getRequestNo(), pCapRequest->getFrameNo(),
                (*it).mInfoPair.first, (*it).mInfoPair.first);

      (*it).mRestored = MTRUE;
      // restore
      pDetachRequest->updateResult(MTRUE);
      mpProcessor->mPairCondition.notify_one();

      break;
    }
  }
  TRACE_S_FUNC_EXIT(mpProcessor->mLog);
}

void CaptureRequestCallback::onAborted(
    std::shared_ptr<ICaptureFeatureRequest> pCapRequest) {
  TRACE_S_FUNC_ENTER(mpProcessor->mLog);
  std::lock_guard<std::mutex> _l(mpProcessor->mPairLock);
  auto it = mpProcessor->mRequestPairs.begin();
  for (; it != mpProcessor->mRequestPairs.end(); it++) {
    if ((*it).mpCapRequest == pCapRequest) {
      CAM_ULOG_DISCARD(NSCam::Utils::ULog::MOD_P2_CAPTURE_FPIPE,
                       NSCam::Utils::ULog::REQ_P2_CAP_REQUEST,
                       pCapRequest->getFrameNo());
      const std::shared_ptr<IP2Frame>& pP2Frame = (*it).mpP2Frame;
      const std::shared_ptr<P2Request>& pDetachRequest =
          (*it).mpDetachP2Request;
      const ILog log = spToILog(pDetachRequest);
      pDetachRequest->updateResult(MFALSE);
      pDetachRequest->updateMetaResult(MFALSE);
      pDetachRequest->releaseResourceWithLock(P2Request::RES_ALL);
      pP2Frame->endBatchRelease();
      mpProcessor->mRequestPairs.erase(it);
      mpProcessor->mPairCondition.notify_one();
      MY_S_LOGI(
          log,
          "(%p) erased an aborted request, request count:%zu, "
          "R/F/S/P Num:%d/%d/%d/%d", this, mpProcessor->mRequestPairs.size(),
          pCapRequest->getRequestNo(), pCapRequest->getFrameNo(),
          (*it).mInfoPair.first, (*it).mInfoPair.second);
      break;
    }
  }
  TRACE_S_FUNC_EXIT(mpProcessor->mLog);
}

void CaptureRequestCallback::onCompleted(
    std::shared_ptr<ICaptureFeatureRequest> pCapRequest,
    NSCam::MERROR ret) {
  TRACE_S_FUNC_ENTER(mpProcessor->mLog);
  std::lock_guard<std::mutex> _l(mpProcessor->mPairLock);
  auto it = mpProcessor->mRequestPairs.begin();
  for (; it != mpProcessor->mRequestPairs.end(); it++) {
    if ((*it).mpCapRequest == pCapRequest) {
      const std::shared_ptr<IP2Frame>& pP2Frame = (*it).mpP2Frame;
      const std::shared_ptr<P2Request>& pDetachRequest =
          (*it).mpDetachP2Request;
      CAM_ULOG_EXIT(NSCam::Utils::ULog::MOD_P2_CAPTURE_FPIPE,
                    NSCam::Utils::ULog::REQ_P2_CAP_REQUEST,
                    pCapRequest->getFrameNo());
      const ILog log = spToILog(pDetachRequest);
      pDetachRequest->updateResult(ret == NSCAP::CAP_OK);
      pDetachRequest->updateMetaResult(ret == NSCAP::CAP_OK);
      pDetachRequest->releaseResourceWithLock(P2Request::RES_ALL);
      pP2Frame->endBatchRelease();
      mpProcessor->mRequestPairs.erase(it);
      mpProcessor->mPairCondition.notify_one();
      MY_S_LOGI(
          log,
          "(%p) erased a completed request, request count:%zu, "
          "R/F/S/P Num:%d/%d/%d/%d", this, mpProcessor->mRequestPairs.size(),
          pCapRequest->getRequestNo(), pCapRequest->getFrameNo(),
          (*it).mInfoPair.first, (*it).mInfoPair.second);
      break;
    }
  }
  TRACE_S_FUNC_EXIT(mpProcessor->mLog);
}

void CaptureRequestCallback::onNotifyRelease(
    std::shared_ptr<ICaptureFeatureRequest> pCapRequest) {
      mpProcessor->notifyRelease(pCapRequest->getRequestNo(),
                                 pCapRequest->getFrameNo());
}

}  // namespace P2
