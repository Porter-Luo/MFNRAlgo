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
#include "featurePipe/capture/nodes/isp7sp/EnqueISPWorker.h"
//
#include <camera_custom_nvram.h>
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <list>
#include <unordered_map>
//
#include "debug_exif/cam/dbg_cam_param.h"
#include "MTKDngOp.h"
#include "mtkcam-core/feature/lpnr/isp7sp/ILpnr.h"
#include "mtkcam-core/feature/aicapture/75/ICore.h"
#include "mtkcam-core/utils/SImager/IImageTransform.h"
#include "mtkcam-core/feature/featurePipe/CapturePerfCtrler.h"
#include "mtkcam-core/feature/featurePipe/CaptureTuningProvider.h"
#include "mtkcam-core/aaa/isphal/include/v4/isphal/IspControls.h"
#include "mtkcam-core/aaa/lsc_mgr/include/LscMgrApiStruct.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/feature/faceresult/IFaceResultHandler.h"
#include "mtkcam-interfaces/isphal/IDngInfo.h"
#include "mtkcam-interfaces/isphal/IspTuningMeta.h"
#include "mtkcam-interfaces/utils/odt/IOnDeviceTuning.h"
#include "mtkcam-interfaces/utils/ndd/ndd_autogen_def.h"
#include "mtkcam-interfaces/utils/cat/CamAutoTestLogger.h"
#include "mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3AAssist.h"
#include "mtkcam-interfaces/utils/exif/DebugExifUtils.h"
#include "mtkcam-interfaces/feature/utils/FeatureCache.h"
#include "tuning_mapping/cam_idx_struct_ext.h"
#include "tuning_mapping/cam_idx_struct_sw_top_ctrl.h"
#include "MappinginfoConverter/MappinginfoConverter.h"
#include "imgsys/mtk_img_metabuf.h"
//
#include "featurePipe/capture/thread/CaptureTaskQueue.h"
#define PIPE_CLASS_TAG "P2ANode"
#define PIPE_TRACE TRACE_P2A_NODE

#define FD_TOLERANCE_NS 100000000

#include "featurePipe/core/include/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_FPIPE);

using NSCam::NSSImager::IImageTransform;
using NSCam::TuningUtils::DUMP_FEATURE_CAPTURE;
using NSCam::TuningUtils::DUMP_FEATURE_OFF;
using NSCam::NSImgStream::IMG_RESIZE_DOWN4;

using NSCam::TuningUtils::scenariorecorder::ExecResultInput;
using NSCam::TuningUtils::scenariorecorder::DecisionType::DECISION_FEATURE;
using NSCam::Utils::ULog::MOD_P2_CAPTURE_FPIPE;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

// flag for workround that resize yuv force use the time sharing mode
static MBOOL USING_TIME_SHARING = MTRUE;

enum DeubgMode {
  AUTO = -1,
  OFF = 0,
  ON = 1,
};

MINT32 getIspSupportColorSpace() {
  static const MINT32 colorSpace = []() {
    const char* prop = "ro.vendor.camera.isp.support.colorspace";
    MINT32 ret = NSCam::Utils::Properties::property_get_int32(prop, 0);
    MY_LOGD("prop:%s, value:%d", prop, ret);
    return ret;
  }();

  return colorSpace;
}

MUINT32 getBitDepth(EImageFormat imageFmt) {
  static std::unordered_map<EImageFormat, MUINT32> gMapFmt2BitDepth = {
     {eImgFmt_BAYER8,   8},
     {eImgFmt_BAYER10, 10},
     {eImgFmt_BAYER12, 12},
     {eImgFmt_BAYER14, 14},
     {eImgFmt_BAYER8_UNPAK,   8},
     {eImgFmt_BAYER10_UNPAK, 10},
     {eImgFmt_BAYER12_UNPAK, 12},
     {eImgFmt_BAYER14_UNPAK, 14},
     {eImgFmt_BAYER15_UNPAK, 15},
     {eImgFmt_BAYER16_UNPAK, 16} };

  auto itr = gMapFmt2BitDepth.find(imageFmt);
  if (itr != gMapFmt2BitDepth.end()) {
    return itr->second;
  } else {
    MY_LOGW("unkown fmt(0x%x), return 16bit", static_cast<int32_t>(imageFmt));
  }
  return 16;
}

EImageFormat getUnpackBayerFmt(EImageFormat imageFmt) {
  bool isUnpack = isHalUnpackRawFormat(static_cast<EImageFormat>(imageFmt));
  if (isUnpack) {
    return imageFmt;
  }

  EImageFormat ret = eImgFmt_BAYER14_UNPAK;
  switch (imageFmt) {
    case eImgFmt_BAYER8:
      ret = eImgFmt_BAYER8_UNPAK;
      break;
    case eImgFmt_BAYER10:
      ret = eImgFmt_BAYER10_UNPAK;
      break;
    case eImgFmt_BAYER12:
      ret = eImgFmt_BAYER12_UNPAK;
      break;
    case eImgFmt_BAYER14:
      ret = eImgFmt_BAYER14_UNPAK;
      break;
    default:
      MY_LOGW("cannot get corresponding unpack bayer format. use default one");
      ret = eImgFmt_BAYER14_UNPAK;
      break;
  }

  return ret;
}

EImageFormat getUnpackBayerFmtByBit(MINT32 bit) {
  EImageFormat ret = eImgFmt_BAYER16_UNPAK;
  switch (bit) {
    case 8:
      ret = eImgFmt_BAYER8_UNPAK;
      break;
    case 10:
      ret = eImgFmt_BAYER10_UNPAK;
      break;
    case 12:
      ret = eImgFmt_BAYER12_UNPAK;
      break;
    case 14:
      ret = eImgFmt_BAYER14_UNPAK;
      break;
    case 15:
      ret = eImgFmt_BAYER15_UNPAK;
      break;
    case 16:
      ret = eImgFmt_BAYER16_UNPAK;
      break;
    default:
      MY_LOGW("cannot get correspond bit unpack format (%d). use default one",
          bit);
      ret = eImgFmt_BAYER16_UNPAK;
      break;
  }

  return ret;
}

/*******************************************************************************
 *
 ******************************************************************************/
MBOOL
IEnqueISPWorker::enqueISP(std::vector<std::shared_ptr<P2EnqueData>>& pEnqueData,
                          const std::shared_ptr<sem_t>& waitForTiming,
                          eWaitTiming timing) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  RequestPtr& pRequest = mInfo->mpRequest;
  P2ANode* pNode = mInfo->mNode;
  std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq =
      pRequest->getNodeRequest(mInfo->mNodeId);
  EnquePackage* pPackage = NULL;
  bool isMainCam = isMainCamTask(mTaskId);
  auto aiSegFlow = isMainCam ? mInfo->mAiSegFlow : mInfo->mSubAiSegFlow;

#define ASSERT(predict, mesg) \
  do {                        \
    if (!(predict)) {         \
      if (pPackage != NULL)   \
        delete pPackage;      \
      CAM_ULOGM_FATAL(mesg);  \
      return MFALSE;          \
    }                         \
  } while (0)

  // create enquePackage
  pPackage = new EnquePackage();
  pPackage->mpEnqueData = pEnqueData;
  pPackage->mpNode = pNode;
  pPackage->mbNeedToDump = pNode->needToDump(pRequest);

  for (size_t i = 0; i < pEnqueData.size(); i++) {
    std::shared_ptr<P2EnqueData>& rEnqueData = pEnqueData.at(i);
    P2EnqueData& enqueData = *rEnqueData.get();

    // Trigger Dump
    enqueData.mDebugDump = pNode->mDumpControl.mDebugDump;
    enqueData.mDebugDumpMDP = pNode->mDumpControl.mDebugDumpMDP;
    enqueData.mDebugUnpack = pNode->mDumpControl.mDebugUnpack;
    enqueData.mDebugDumpFilter = pNode->mDumpControl.mDebugDumpFilter;

    ASSERT(getBuffer(rEnqueData), "getBuffer error");

    mcam::IImageBuffer* pTIMGI = enqueData.mTIMGI.mpBuf;
    mcam::IImageBuffer* pTIMGWI = enqueData.mTIMGWI.mpBuf;
    mcam::IImageBuffer* pIMGI = enqueData.mIMGI.mpBuf;
    mcam::IImageBuffer* pPIMGI = enqueData.mPIMGI.mpBuf;
    mcam::IImageBuffer* pRECDSI = enqueData.mRECDSI.mpBuf;
    mcam::IImageBuffer* pTYUVO = enqueData.mTYUVO.mpBuf;
    mcam::IImageBuffer* pTYUV2O = enqueData.mTYUV2O.mpBuf;
    mcam::IImageBuffer* pTYUV3O = enqueData.mTYUV3O.mpBuf;
    mcam::IImageBuffer* pTYUV4O = enqueData.mTYUV4O.mpBuf;
    mcam::IImageBuffer* pTYUV5O = enqueData.mTYUV5O.mpBuf;
    mcam::IImageBuffer* pIMG2O = enqueData.mIMG2O.mpBuf;
    mcam::IImageBuffer* pIMG3O = enqueData.mIMG3O.mpBuf;
    mcam::IImageBuffer* pWROTO = enqueData.mWROTO.mpBuf;
    mcam::IImageBuffer* pWDMAO = enqueData.mWDMAO.mpBuf;
    mcam::IImageBuffer* pCopy1 = enqueData.mCopy1.mpBuf;
    mcam::IImageBuffer* pCopy2 = enqueData.mCopy2.mpBuf;

    mcam::IImageBuffer* pInputBuf = (pTIMGI != nullptr) ? pTIMGI
                              : (pIMGI != nullptr) ? pIMGI : pPIMGI;
    mcam::IImageBuffer* pInputWBuf = pTIMGWI;

    MBOOL bIMGIRawFmt =
        (NSCam::isHalRawFormat((EImageFormat)pInputBuf->getImgFormat()) ||
        NSCam::isHalUfbcBayerFormat((EImageFormat)pInputBuf->getImgFormat()));
    MINT32 isMainSensor =
        (pRequest->getMainSensorIndex() == enqueData.mSensorId);
    MBOOL bHasOutYuv = pTYUVO || pTYUV2O || pTYUV3O || pTYUV4O || pTYUV5O
                       || pIMG2O || pIMG3O || pWROTO || pWDMAO;

    enqueData.mDebugLoadIn =
        pNode->mDumpControl.mDebugLoadIn && isMainSensor;

    MY_LOGD_IF(pNode->mLogLevel,
               "Online device tuning:%d, mDebugLoadIn:%d hasTIMGIIn:%d "
               "bIMGIRawFmt:%d bHasOutYuv:%d isMainSensor:%d",
               enqueData.mDebugLoadIn, pNode->mDumpControl.mDebugLoadIn,
               (pTIMGI != nullptr), bIMGIRawFmt, bHasOutYuv, isMainSensor);

    // to invalidate raw buffer because it is HW write before P2ANode
    if (pNode->mDumpControl.mDebugDump)
      pInputBuf->syncCache(mcam::eCACHECTRL_INVALID);

    const MSize& rImgiSize = pInputBuf->getImgSize();
    MY_LOGD(
        "Sensor(%d) Resized(%d) R/F Num: %d/%d, EnQ: %s Fmt(0x%x) Size(%dx%d)"
        " VA(%#" PRIxPTR ")",
        enqueData.mSensorId, enqueData.mResized, pRequest->getRequestNo(),
        pRequest->getFrameNo(),
        (pTIMGI != nullptr) ? "TIMGI" : (pIMGI != nullptr) ? "IMGI" : "PIMGI",
        pInputBuf->getImgFormat(), rImgiSize.w, rImgiSize.h,
        pInputBuf->getBufVA(0));

    if (pInputWBuf != nullptr) {
      const MSize& rImgiWSize = pInputWBuf->getImgSize();
      MY_LOGD(
        "Sensor(%d) Resized(%d) R/F Num: %d/%d, EnQ: %s Fmt(0x%x) Size(%dx%d)"
        " VA(%#" PRIxPTR ")",
        enqueData.mSensorId, enqueData.mResized, pRequest->getRequestNo(),
        pRequest->getFrameNo(), "TIMGWI", pInputWBuf->getImgFormat(),
        rImgiWSize.w, rImgiWSize.h, pInputWBuf->getBufVA(0));
    }

    if (pRECDSI != nullptr) {
      const MSize& rRecdsiSize = pRECDSI->getImgSize();
      MY_LOGD(
          "RECDSI Fmt(0x%x) Size(%dx%d)"
          " VA(%#" PRIxPTR ")",
          pRECDSI->getImgFormat(), rRecdsiSize.w, rRecdsiSize.h,
          pRECDSI->getBufVA(0));
    }

    // Crop Calculation
    std::shared_ptr<CropCalculator::Factor> pFactor;
    ret &= getCropRegion(rEnqueData, pFactor);
    ASSERT(ret, "getCropRegion fail");

    if (pNode->mDumpControl.mDebugUnpack && bIMGIRawFmt) {
      pPackage->mUnpackBuffer = pNode->mpBufferPool->getImageBuffer(
          pTIMGI->getImgSize(), eImgFmt_BAYER10_UNPAK, mInfo->mColorSpace);
    }

    P2Output* pFirstHit = NULL;
    if (pCopy1 != NULL) {
      if (isCovered(enqueData.mIMG2O, enqueData.mCopy1))
          pFirstHit = &enqueData.mIMG2O;
      else if (isCovered(enqueData.mWROTO, enqueData.mCopy1))
          pFirstHit = &enqueData.mWROTO;
      else if (isCovered(enqueData.mWDMAO, enqueData.mCopy1))
          pFirstHit = &enqueData.mWDMAO;
      else
          MY_LOGE("Copy1's FOV is not covered by P2 first round output");
    }

    if (pCopy2 != NULL) {
      if (pFirstHit != NULL && isCovered(*pFirstHit, enqueData.mCopy2)) {
        MY_LOGD("Use the same output to serve two PQDIP outputs");
      } else if (pFirstHit != &enqueData.mIMG2O &&
                isCovered(enqueData.mIMG2O, enqueData.mCopy2)) {
        if (!isCovered(enqueData.mIMG2O, enqueData.mCopy1))
          MY_LOGD("Use different output to serve two PQDIP outputs");
      } else if (pFirstHit != &enqueData.mWROTO &&
                isCovered(enqueData.mWROTO, enqueData.mCopy2)) {
        if (isCovered(enqueData.mWROTO, enqueData.mCopy1))
          MY_LOGD("Use different output to serve two PQDIP outputs");
      } else if (pFirstHit != &enqueData.mWDMAO &&
                isCovered(enqueData.mWDMAO, enqueData.mCopy2)) {
        if (!isCovered(enqueData.mWDMAO, enqueData.mCopy1))
          MY_LOGD("Use different output to serve two PQDIP outputs");
      } else {
        MY_LOGE("Copy2's FOV is not covered by P2 first round output");
      }
    }
  }

  // ISP tuning
  std::map<int, std::shared_ptr<IIBuffer>> tuningBufP2;
  // setP2ISP
  ret &= setP2ISP(pPackage, tuningBufP2, waitForTiming, timing);
  ASSERT(ret, "setP2ISP fail");

  // create enque param
  std::shared_ptr<ImgParams> imgParams = std::make_shared<ImgParams>();
  ret &= createImgParams(pPackage, tuningBufP2, imgParams);
  ASSERT(ret, "create ImgParams fail");

  // if have next task which needs to wait
  if ((mWaitForTiming) != NULL) {
    pPackage->mWait = mWaitForTiming;
  }

  // enque
  pPackage->mTimer.start();

  // callbacks
  imgParams->mHWSharing = true;
  imgParams->mFps = 0;
  imgParams->mpCookie = reinterpret_cast<MVOID*>(pPackage);
  imgParams->mRequestNo = pRequest->getRequestNo();
  imgParams->mFrameNo = pRequest->getFrameNo();
  imgParams->mpfnCB = onP2SuccessCallback;


  CAM_TRACE_ASYNC_BEGIN("P2_Enque", getAsyncTraceCookie(mInfo->mFrameNo,
      pEnqueData.back()->mTaskId, pEnqueData.back()->mTypeId));
  dumpImgParams(imgParams);

  // p2 enque
  MY_LOGD("enquedata size %zu", pEnqueData.size());
  if (pEnqueData.size() == 1 && pEnqueData.back()->mbdirectRawBufCopy) {
    std::shared_ptr<P2EnqueData>& rEnqueData = pEnqueData.back();
    P2EnqueData& enqueData = *rEnqueData.get();
    ret = directBufCopy(
              enqueData.mTIMGI.mpBuf, enqueData.mTIMGO.mpBuf, imgParams);
    if (ret != CAP_OK) {
      MY_LOGE("fail to copy buffer");
      return MFALSE;
    }
  } else {
    MY_LOGD("enque imgStream +");
    if (aiSegFlow == AiSegHelper::LPNR_AISEG_FLOW_CAP_YUV &&
        (pEnqueData[0]->mTaskId == TASK_LPNR_MAIN_1st ||
        pEnqueData[0]->mTaskId == TASK_LPNR_SUB_1st)) {
      MY_LOGD("wait TR_AISEG enque done +");
      int retSem = sem_wait(mWaitForTiming.get());
      if (retSem != 0) {
        MY_LOGE("sem_wait() failed");
      }
      MY_LOGD("wait TR_AISEG enque done -");
    }
    bool bRet =
        pNode->mISPOperators[pEnqueData.back()->mSensorId].mImgStream->enque(
            imgParams);
    MY_LOGD("enque imgStream -");
    ASSERT(bRet == true, "fail to enque P2");
  }

  TRACE_FUNC_EXIT();
  return MTRUE;

#undef ASSERT
}

/*******************************************************************************
 *
 ******************************************************************************/
MVOID
IEnqueISPWorker::onP2SuccessCallback(
  const std::shared_ptr<const ImgParams> rParams) {
  EnquePackage* pPackage = static_cast<EnquePackage*>(rParams->mpCookie);
  P2ANode* pNode = pPackage->mpNode;
  P2EnqueData& rEndData = *(pPackage->mpEnqueData.back()).get();
  MBOOL hasCopyTask = MFALSE;
  CAM_TRACE_ASYNC_END("P2_Enque", getAsyncTraceCookie(rEndData.mFrameNo,
      rEndData.mTaskId, rEndData.mTypeId));
  pPackage->mTimer.stop();

  // TODO(MTK): work around for CShot, remove it later
  auto timeconsuming = pPackage->mTimer.getElapsed();
  int32_t timesleeping = 0;
  {
    auto isCShot =
        rEndData.mpHolder->mpRequest->hasParameter(PID_CSHOT_REQUEST);
    auto isTRAW = (rEndData.mTaskId == TASK_LPNR_MAIN_1st);
    if (CSHOT_DESIRE_TIME && isCShot && isTRAW) {
      timesleeping = CSHOT_DESIRE_TIME - timeconsuming;
    }
  }

  MY_LOGI("(%d) R/F/S Num: %d/%d/%d, task:%d, "
          "timeconsuming:%dms, timesleeping:%dms",
          rEndData.mNodeId, rEndData.mRequestNo, rEndData.mFrameNo,
          rEndData.mSensorId, rEndData.mTaskId, timeconsuming, timesleeping);

  // show the real hardware processing time
  if (pNode->mLogLevel) {
    static timeval lastCallbacktime = {0};
    static int lastRequNo = rEndData.mRequestNo;
    // reset lastCallbacktime when different request comes
    if (lastRequNo != rEndData.mRequestNo)
      lastCallbacktime = {0};
    struct timeval callback_time;
    int retTimeOfDay = gettimeofday(&callback_time, NULL);
    if (retTimeOfDay != 0) {
      MY_LOGE("gettimeofday() failed");
    }
    if (lastCallbacktime.tv_sec != 0) {
      // hardwareProctime unit: us
      uint64_t hardwareProcTime =
          (callback_time.tv_sec - lastCallbacktime.tv_sec) * 1e6 +
          callback_time.tv_usec - lastCallbacktime.tv_usec;
      MY_LOGD(
          "(%d) R/F/S Num: %d/%d/%d, task:%d, hardware timeconsuming: %lums",
          rEndData.mNodeId, rEndData.mRequestNo, rEndData.mFrameNo,
          rEndData.mSensorId, rEndData.mTaskId, hardwareProcTime / 1000);
      lastCallbacktime = callback_time;
    } else {
      lastCallbacktime = callback_time;
    }
    lastRequNo = rEndData.mRequestNo;
  }

  for (auto& pEnqueData : pPackage->mpEnqueData) {
    P2EnqueData& rData = *pEnqueData.get();
    RequestPtr pRequest = rData.mpHolder->mpRequest;

    MINT32 hdrType = -1, sensorExpType = -1;
    if (tryGetMetadata<MINT32>(  // For reprocessing flow
          rData.mpIMetaApp, MTK_CONTROL_CAPTURE_HDR_TYPE, hdrType)) {
      if (hdrType != -1) {
        switch (hdrType) {
          case MTK_CONTROL_CAPTURE_HDR_TYPE_ME:
            sensorExpType = static_cast<MINT32>
                            (NSCam::TuningUtils::eSensorExp::kMIDEXP);
            break;
          case MTK_CONTROL_CAPTURE_HDR_TYPE_SE:
            sensorExpType = static_cast<MINT32>
                            (NSCam::TuningUtils::eSensorExp::kSHTEXP);
            break;
          default: break;  // Skip setting of normal case
        }
      }
    } else {  // For core device flow
      switch (rData.mTypeId) {
        case TID_MAN_FULL_RAW_ME:
          sensorExpType = static_cast<MINT32>
                          (NSCam::TuningUtils::eSensorExp::kMIDEXP);
          break;
        case TID_MAN_FULL_RAW_SE:
          sensorExpType = static_cast<MINT32>
                          (NSCam::TuningUtils::eSensorExp::kSHTEXP);
          break;
        default: break;
      }
    }

    {
      auto DumpInBuffer = [&](P2Input input = {},
                              eModule port = eModule::kDEBUGPORT,
                              MBOOL bLoadIn = MFALSE) -> MVOID {
        if (input.mpBuf == nullptr)
          return;

        DumpData dumpData = DumpData(port, rData.mStage, rData.mSensorId);
        dumpData.mSensorExp = sensorExpType;
        dumpData.mRawCell = input.mRawCell;
        CaptureNddProvider::dump(
            PIPE_CLASS_TAG, *rData.mpIMetaHal, input.mpBuf, dumpData);
      };

      auto DumpOutBuffer = [&](P2Output output = {},
                               eModule port = eModule::kDEBUGPORT,
                               MBOOL bLoadIn = MFALSE) -> MVOID {
        if (output.mpBuf == nullptr)
          return;
        if (output.mEarlyRelease)
          return;

        DumpData dumpData = DumpData(port, rData.mStage, rData.mSensorId);
        dumpData.mSensorExp = sensorExpType;
        dumpData.mIsMainImg = output.mIsMainImage;
        if (rData.mYuvRep)
          dumpData.mDebugStr = "yuvrep";
        CaptureNddProvider::dump(
            PIPE_CLASS_TAG, *rData.mpIMetaHal, output.mpBuf, dumpData);

        if (dumpData.mIsMainImg) {
          ExecResultInput resultParam = {};
          resultParam.staticInfo.sensorId = rData.mSensorId;
          resultParam.staticInfo.moduleId =
            NSCam::Utils::ULog::MOD_P2_CAPTURE_FPIPE;
          resultParam.stageId = rData.mStage;
          resultParam.decisionType =
            NSCam::TuningUtils::scenariorecorder::DECISION_NORMAL_DATA_DUMP;
          resultParam.writeToHeadline = false;
          resultParam.isCapture = true;
          WRITE_EXECUTION_LOG_INTO_FILE(rData.mpIMetaHal, resultParam,
            "Output(%s) crop region (%d, %d, %dx%d)",
            TypeID2Name(output.mTypeId),
            output.mCropRegion.p.x, output.mCropRegion.p.y,
            output.mCropRegion.s.w, output.mCropRegion.s.h);
        }
      };

      {
        // Standard case dump
        if (!rData.mYuvRep && (rData.mTIMGI.mpBuf != nullptr)) {
          if (rData.mDebugUnpack && (pPackage->mUnpackBuffer != nullptr)) {
            std::shared_ptr<IIBuffer> pWorkingBuffer = pPackage->mUnpackBuffer;
            unpackRawBuffer(rData.mTIMGI.mpBuf,
                            pWorkingBuffer->getBufPtr());
            P2Input unpckOut;
            unpckOut.mpBuf = pWorkingBuffer->getBufPtr();
            DumpInBuffer(unpckOut, eModule::kIMGI_T1);
          } else {
            DumpInBuffer(rData.mTIMGI, eModule::kIMGI_T1);
          }
        } else {
          DumpInBuffer(rData.mTIMGI, eModule::kIMGI_T1, rData.mDebugLoadIn);
        }
        DumpInBuffer(rData.mTIMGWI,  eModule::kUFDI_T1,  rData.mDebugLoadIn);
        DumpInBuffer(rData.mIMGI,    eModule::kIMGI_D1,  rData.mDebugLoadIn);
        DumpInBuffer(rData.mRECDSI,  eModule::kRECI_D1,  rData.mDebugLoadIn);
        DumpInBuffer(rData.mPIMGI,   eModule::kPIMGI_P1, rData.mDebugLoadIn);
        DumpInBuffer(rData.mCSMCSI,  eModule::kCSMCSI,   rData.mDebugLoadIn);
        DumpOutBuffer(rData.mTYUVO,  eModule::kYUVO_T1,  rData.mDebugLoadIn);
        DumpOutBuffer(rData.mTYUV2O, eModule::kYUVO_T2,  rData.mDebugLoadIn);
        DumpOutBuffer(rData.mTYUV3O, eModule::kYUVO_T3,  rData.mDebugLoadIn);
        DumpOutBuffer(rData.mTYUV4O, eModule::kYUVO_T4,  rData.mDebugLoadIn);
        DumpOutBuffer(rData.mTYUV5O, eModule::kYUVO_T5,  rData.mDebugLoadIn);
        DumpOutBuffer(rData.mTNCSO,  eModule::kTNCSO_T1, rData.mDebugLoadIn);
        DumpOutBuffer(rData.mIMG3O,  eModule::kIMG3O,    rData.mDebugLoadIn);
        DumpOutBuffer(rData.mIMG2O,  eModule::kIMG2O,    rData.mDebugLoadIn);
        DumpOutBuffer(rData.mWDMAO,  eModule::kWDMAO,    rData.mDebugLoadIn);
        DumpOutBuffer(rData.mWROTO,  eModule::kWROTO,    rData.mDebugLoadIn);
        DumpOutBuffer(rData.mTIMGO,  eModule::kTIMGO_T1, rData.mDebugLoadIn);
      }
      if (rData.mStage == EStage_BFBLD_BASE) {
        CAT_LOGD("[CAT][MFNR] EStage_BFBLD_BASE:1");
      } else if (rData.mStage == EStage_BFBLD_REF) {
        CAT_LOGD("[CAT][MFNR] EStage_BFBLD_REF:1");
      }

      DumpData dumpData = DumpData(eModule::kSWDATA, rData.mStage,
          rData.mSensorId);
      CaptureNddProvider::dump(PIPE_CLASS_TAG, *rData.mpIMetaHal,
          reinterpret_cast<void*>(&rData.swDumpData), sizeof(rData.swDumpData),
          dumpData);
    }
    // Legacy Standard case dump
    if (rData.mDebugDump) {
      TuningUtils::FILE_DUMP_NAMING_HINT hint;
      hint.UniqueKey          = rData.mUniqueKey;
      hint.RequestNo          = rData.mRequestNo;
      hint.FrameNo            = rData.mFrameNo;

      extract_by_SensorOpenId(&hint, rData.mSensorId);
      std::string str;

      if (rData.mRound > 1) {
          if (str.length() != 0)
              str += "-";

          str += std::to_string(rData.mRound);
      }

      const char* pStr = str.c_str();
      LegacyDump::DumpYuvBuffer(
        rData.mIMGI.mpBuf, TuningUtils::YUV_PORT_IMGI, hint, pStr);
      if (!rData.mYuvRep && (rData.mTIMGI.mpBuf != nullptr)) {
        if (rData.mDebugUnpack && (pPackage->mUnpackBuffer != nullptr)) {
          std::shared_ptr<IIBuffer> pWorkingBuffer = pPackage->mUnpackBuffer;
          unpackRawBuffer(rData.mTIMGI.mpBuf,
                          pWorkingBuffer->getBufPtr());
          LegacyDump::DumpRawBuffer(pWorkingBuffer->getBufPtr(),
              TuningUtils::RAW_PORT_NULL, hint, NULL);
        } else {
          LegacyDump::DumpRawBuffer(
              rData.mTIMGI.mpBuf, TuningUtils::RAW_PORT_IMGO, hint, NULL);
        }
      } else {
        LegacyDump::DumpYuvBuffer(
          rData.mTIMGI.mpBuf, TuningUtils::YUV_PORT_IMGI, hint, NULL);
      }
      LegacyDump::DumpYuvBuffer(
        rData.mRECDSI.mpBuf, TuningUtils::YUV_PORT_RECDSI, hint, pStr);
      LegacyDump::DumpYuvBuffer(
        rData.mTYUVO.mpBuf, TuningUtils::YUV_PORT_YUVO, hint, pStr);
      LegacyDump::DumpYuvBuffer(
        rData.mTYUV2O.mpBuf, TuningUtils::YUV_PORT_YUV2O, hint, pStr);
      LegacyDump::DumpYuvBuffer(
        rData.mTYUV3O.mpBuf, TuningUtils::YUV_PORT_YUV3O, hint, pStr);
      LegacyDump::DumpYuvBuffer(
        rData.mTYUV4O.mpBuf, TuningUtils::YUV_PORT_YUV4O, hint, pStr);
      LegacyDump::DumpYuvBuffer(
        rData.mIMG3O.mpBuf, TuningUtils::YUV_PORT_IMG3O, hint, pStr);
      LegacyDump::DumpYuvBuffer(
        rData.mIMG2O.mpBuf, TuningUtils::YUV_PORT_IMG2O, hint, pStr);
      if (!rData.mWDMAO.mEarlyRelease)
        LegacyDump::DumpYuvBuffer(
          rData.mWDMAO.mpBuf, TuningUtils::YUV_PORT_WDMAO, hint, pStr);
      LegacyDump::DumpYuvBuffer(
        rData.mWROTO.mpBuf, TuningUtils::YUV_PORT_WROTO, hint, pStr);
      LegacyDump::DumpYuvBuffer(
        rData.mTIMGO.mpBuf, TuningUtils::YUV_PORT_TIMGO, hint, pStr);
    }

    if (pPackage->mWait != nullptr) {
      if (rData.mTNCSO.mpBuf != NULL || rData.mbIsFR == MTRUE ||
          rData.mbIsAIColor == MTRUE || rData.mTaskId == TASK_OFFLINE_AFDGN ||
          rData.mTaskId == TASK_OFFLINE_AFLSC) {
        int retSem = sem_post(pPackage->mWait.get());
        if (retSem != 0) {
          MY_LOGE("sem_post() failed");
        }
      }
    }

    // TODO(MTK): work around for CShot, remove it later
    if (timesleeping > 0) {
      CAM_ULOGM_TAGLIFE("cshot sleep");
      int retUsleep = usleep(timesleeping*1000);  // ms
      if (retUsleep != 0) {
        MY_LOGE("usleep() failed");
      }
    }

    // LPNR shot to shot callback after R2Y
    if (rData.mTaskId == TASK_LPNR_MAIN_1st) {
      pNode->onNotifyNextCapture(NSPipelinePlugin::eTiming_Traw, pRequest);
    }

    // Could early callback only if there is no copy task
    if (rData.mCopy1.mpBuf == NULL || rData.mCopy2.mpBuf == NULL) {
      if (rData.mWROTO.mEarlyRelease || rData.mWDMAO.mEarlyRelease) {
        RequestPtr pRequest = rData.mpHolder->mpRequest;
        std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq =
            pRequest->getNodeRequest(rData.mNodeId);

        if (rData.mWROTO.mBufId != NULL_BUFFER)
          pNodeReq->releaseBuffer(rData.mWROTO.mBufId);
        if (rData.mWDMAO.mBufId != NULL_BUFFER)
          pNodeReq->releaseBuffer(rData.mWDMAO.mBufId);
      }
    }
  }
  // release source in another thread in order not to occupy P2 hardware
  // thread
  std::shared_ptr<CaptureTaskQueue> pTaskQueue = pNode->mpTaskQueue;
  if (rEndData.mCopy1.mpBuf != NULL || rEndData.mCopy2.mpBuf != NULL) {
    pPackage->miSensorIdx = rEndData.mSensorId;
    if (pTaskQueue != NULL) {
      std::function<void()> func = [pPackage]() {
        copyBuffers(pPackage);
        delete pPackage;
      };
      pTaskQueue->addTask(func, MTRUE);
      hasCopyTask = MTRUE;
    }
  }

  if (!hasCopyTask) {
    // Could early callback only if there is no copy task
    if (rEndData.mWROTO.mEarlyRelease || rEndData.mWDMAO.mEarlyRelease) {
      RequestPtr pRequest = rEndData.mpHolder->mpRequest;
      std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq =
          pRequest->getNodeRequest(rEndData.mNodeId);

      if (rEndData.mWROTO.mBufId != NULL_BUFFER)
        pNodeReq->releaseBuffer(rEndData.mWROTO.mBufId);
      if (rEndData.mWDMAO.mBufId != NULL_BUFFER)
        pNodeReq->releaseBuffer(rEndData.mWDMAO.mBufId);
    }
    if (rEndData.mTaskId == TASK_LPNR_MAIN_1st) {
      RequestPtr pRequest = rEndData.mpHolder->mpRequest;
      std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq =
          pRequest->getNodeRequest(rEndData.mNodeId);

      pNodeReq->releaseBuffer(BID_MAN_IN_FULL);
      pNodeReq->releaseBuffer(BID_MAN_IN_RSZ);
      if (rEndData.mAiSegFlow != AiSegHelper::LPNR_AISEG_FLOW_CAP_YUV &&
          rEndData.mAiSegFlow !=
              AiSegHelper::LPNR_AISEG_FLOW_AI_CAPTURE) {
        pNodeReq->releaseBuffer(BID_MAN_IN_CAP_YUV);
      }
    }
    if (rEndData.mTaskId == TASK_LPNR_SUB_1st) {
      RequestPtr pRequest = rEndData.mpHolder->mpRequest;
      std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq =
          pRequest->getNodeRequest(rEndData.mNodeId);

      pNodeReq->releaseBuffer(BID_SUB_IN_FULL);
      pNodeReq->releaseBuffer(BID_SUB_IN_RSZ);
      if (rEndData.mSubAiSegFlow !=
          AiSegHelper::LPNR_AISEG_FLOW_CAP_YUV &&
          rEndData.mSubAiSegFlow !=
              AiSegHelper::LPNR_AISEG_FLOW_AI_CAPTURE) {
        pNodeReq->releaseBuffer(BID_SUB_IN_CAP_YUV);
      }
    }
    if (rEndData.mTaskId == TASK_LPNR_MAIN_2nd) {
      RequestPtr pRequest = rEndData.mpHolder->mpRequest;
      std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq =
          pRequest->getNodeRequest(rEndData.mNodeId);

      if (rEndData.mAiSegFlow == AiSegHelper::LPNR_AISEG_FLOW_CAP_YUV ||
          rEndData.mAiSegFlow ==
              AiSegHelper::LPNR_AISEG_FLOW_AI_CAPTURE) {
        pNodeReq->releaseBuffer(BID_MAN_IN_CAP_YUV);
      }
    }
    if (rEndData.mTaskId == TASK_LPNR_SUB_2nd) {
      RequestPtr pRequest = rEndData.mpHolder->mpRequest;
      std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq =
          pRequest->getNodeRequest(rEndData.mNodeId);

      if (rEndData.mSubAiSegFlow ==
              AiSegHelper::LPNR_AISEG_FLOW_CAP_YUV ||
          rEndData.mSubAiSegFlow ==
              AiSegHelper::LPNR_AISEG_FLOW_AI_CAPTURE) {
        pNodeReq->releaseBuffer(BID_SUB_IN_CAP_YUV);
      }
    }
    // release source in another thread in order not to
    // occupy P2 hardware thread
    if (pTaskQueue != NULL) {
      std::function<void()> func = [pPackage]() { delete pPackage; };
      pTaskQueue->addTask(func, MTRUE);
    } else {
      delete pPackage;
    }
  }
}

/*******************************************************************************
 *
 ******************************************************************************/
MVOID
IEnqueISPWorker::onP2FailedCallback(
  const std::shared_ptr<const ImgParams>& rParams) {
  EnquePackage* pPackage = static_cast<EnquePackage*>(rParams->mpCookie);
  P2EnqueData& rData = *(pPackage->mpEnqueData.back()).get();
  rData.mpHolder->mStatus = CAP_UNKNOWN_ERROR;

  CAM_TRACE_ASYNC_END("P2_Enque", getAsyncTraceCookie(rData.mFrameNo,
      rData.mTaskId, rData.mTypeId));
  pPackage->mTimer.stop();

  MY_LOGE("R/F/S Num: %d/%d/%d, task:%d, timeconsuming: %dms", rData.mRequestNo,
          rData.mFrameNo, rData.mSensorId, rData.mTaskId,
          pPackage->mTimer.getElapsed());

  delete pPackage;
}

/*******************************************************************************
 *
 ******************************************************************************/
MVOID
IEnqueISPWorker::onP2EarlyCallback(void* cookie) {
  FrameEnquePackage* pPackage =
      static_cast<FrameEnquePackage*>(cookie);
  P2ANode* pNode = pPackage->mpNode;
  P2EnqueData& rData = *(pPackage->mpEnqueData).get();

  MY_LOGI("(%d) R/F/S Num: %d/%d/%d, task:%d",
          rData.mNodeId, rData.mRequestNo, rData.mFrameNo,
          rData.mSensorId, rData.mTaskId);
  CAM_TRACE_FMT_BEGIN("p2a:earlyCallback|r%df%ds%d",
                      rData.mRequestNo, rData.mFrameNo, rData.mSensorId);

  auto DumpOutBuffer = [&](P2Output output = {},
                            eModule port = eModule::kDEBUGPORT,
                            MBOOL bLoadIn = MFALSE) -> MVOID {
    if (output.mpBuf == nullptr)
      return;

    DumpData dumpData = DumpData(port, rData.mStage, rData.mSensorId);
    dumpData.mIsMainImg = output.mIsMainImage;
    if (rData.mYuvRep)
      dumpData.mDebugStr = "yuvrep";
    CaptureNddProvider::dump(
        PIPE_CLASS_TAG, *rData.mpIMetaHal, output.mpBuf, dumpData);
  };

  DumpOutBuffer(rData.mWDMAO, eModule::kWDMAO, rData.mDebugLoadIn);
  if (rData.mDebugDump) {
    TuningUtils::FILE_DUMP_NAMING_HINT hint;
    hint.UniqueKey = rData.mUniqueKey;
    hint.RequestNo = rData.mRequestNo;
    hint.FrameNo = rData.mFrameNo;

    extract_by_SensorOpenId(&hint, rData.mSensorId);
    std::string str;

    if (rData.mRound > 1) {
        if (str.length() != 0)
            str += "-";

        str += std::to_string(rData.mRound);
    }
    const char* pStr = str.c_str();
    LegacyDump::DumpYuvBuffer(
          rData.mWDMAO.mpBuf, TuningUtils::YUV_PORT_WDMAO, hint, pStr);
  }
  // early callback postview for LPNR
  if (rData.mWDMAO.mEarlyRelease) {
    RequestPtr pRequest = rData.mpHolder->mpRequest;
    std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq =
        pRequest->getNodeRequest(rData.mNodeId);

    if (rData.mWDMAO.mBufId != NULL_BUFFER)
      pNodeReq->releaseBuffer(rData.mWDMAO.mBufId);
  }

  // release source in another thread in order not to
  // occupy P2 hardware thread
  std::shared_ptr<CaptureTaskQueue> pTaskQueue = pNode->mpTaskQueue;
  if (pTaskQueue != NULL) {
    std::function<void()> func = [pPackage]() { delete pPackage; };
    pTaskQueue->addTask(func);
  } else {
    delete pPackage;
  }
  CAM_TRACE_FMT_END();
}

/*******************************************************************************
 *
 ******************************************************************************/
IEnqueISPWorker::EnqueWorkerInfo::EnqueWorkerInfo(P2ANode* node,
                                                  NodeID_T nodeId,
                                                  RequestPtr& pRequest) {
  mNode = node;
  mpRequest = pRequest;
  mpNodeRequest = pRequest->getNodeRequest(nodeId);
  mRequestNo = pRequest->getRequestNo();
  mFrameNo = pRequest->getFrameNo();
  mSensorId = pRequest->getMainSensorIndex();
  mSubSensorId = pRequest->getSubSensorIndex();
  isPhysical = pRequest->isPhysicalStream();
  mNodeId = nodeId;
  mColorSpace = pRequest->getColorSpace();

  mSensorFmt =
      (mSensorId >= 0) ? getSensorRawFmt(mSensorId) : SENSOR_RAW_FMT_NONE;
  mSubSensorFmt =
      (mSubSensorId >= 0) ? getSensorRawFmt(mSubSensorId) : SENSOR_RAW_FMT_NONE;
  MY_LOGD(
      "mSensorId:%d -> sensorFmt:%#09x, mSubSensorId:%d -> sensorFmt2:%#09x",
      mSensorId, mSensorFmt, mSubSensorId, mSubSensorFmt);

  mpIMetaDynamic = mpNodeRequest->acquireMetadata(MID_MAN_IN_P1_DYNAMIC);
  mpIMetaApp = mpNodeRequest->acquireMetadata(MID_MAN_IN_APP);
  mpIMetaHal = mpNodeRequest->acquireMetadata(MID_MAN_IN_HAL);
  mpOMetaApp = mpNodeRequest->acquireMetadata(MID_MAN_OUT_APP);
  mpOMetaHal = mpNodeRequest->acquireMetadata(MID_MAN_OUT_HAL);
  mpIMetaHal2 = nullptr;
  mpIMetaDynamic2 = nullptr;
  if (mSubSensorId >= 0) {
    mpIMetaHal2 = mpNodeRequest->acquireMetadata(MID_SUB_IN_HAL);
    mpIMetaDynamic2 = mpNodeRequest->acquireMetadata(MID_SUB_IN_P1_DYNAMIC);
  }

  tryGetMetadata<MINT32>(mpIMetaHal, MTK_PIPELINE_UNIQUE_KEY, mUniqueKey);
  if ((getIspSupportColorSpace() != 0) || mcam::isP3(mColorSpace)) {
    trySetMetadata<MINT32>(
        mpOMetaHal, MTK_ISP_COLOR_SPACE, MTK_ISP_COLOR_SPACE_DISPLAY_P3);
  }

  // feature checking
  isYuvRep = mpNodeRequest->mapBufferID(TID_MAN_FULL_YUV, INPUT) != NULL_BUFFER;
  isVsdof = isVSDoFMode(node->mUsageHint) && !isYuvRep;
  isZoom = isZoomMode(node->mUsageHint) && !isYuvRep;
  isCShot = pRequest->hasParameter(PID_CSHOT_REQUEST);

  const MBOOL isBayerBayer =
      (mSensorFmt != SENSOR_RAW_MONO) && (mSubSensorFmt != SENSOR_RAW_MONO);
  const MBOOL isBayerMono =
      (mSensorFmt != SENSOR_RAW_MONO) && (mSubSensorFmt == SENSOR_RAW_MONO);
  MY_LOGD("isBayerBayer: %d, isBayerMono: %d", isBayerBayer, isBayerMono);

  isForceMargin = (NSCam::Utils::Properties::property_get_int32(
                       "vendor.debug.camera.p2capture.forceMargin", 0) > 0);

  hasYUVOutput = checkHasYUVOutput(mpNodeRequest);

  // keep input image size
  TypeID_T typeId = isYuvRep ? TID_MAN_FULL_YUV : TID_MAN_FULL_RAW;
  BufferID_T bufId = mpNodeRequest->mapBufferID(typeId, INPUT);
  mcam::IImageBuffer* fullRawbuf = mpNodeRequest->acquireBuffer(bufId);
  mInMainFullSize = fullRawbuf->getImgSize();
  if (mSubSensorId >= 0) {
    typeId = isYuvRep ? TID_SUB_FULL_YUV : TID_SUB_FULL_RAW;
    bufId = mpNodeRequest->mapBufferID(typeId, INPUT);
    fullRawbuf = mpNodeRequest->acquireBuffer(bufId);
    mInSubFullSize = fullRawbuf->getImgSize();
  }

  MINT32 rgbwMode = MTK_SENSOR_RGBW_OFF;
  tryGetMetadata<MINT32>(mpIMetaHal, MTK_SENSOR_RGBW_MODE, rgbwMode);
  MBOOL isMulti = MFALSE;
  if (!isYuvRep) {
    isMulti = mpNodeRequest->isMulti(bufId);
  }
  if (isMulti && rgbwMode == MTK_SENSOR_RGBW_DUAL) {
    isRgbwIn = MTRUE;
  }

  // update vsdof crop
  if (isVsdof && pRequest->isActiveFirstFrame()) {
    if (mNode->mpFOVCalculator->getIsEnable()) {
      mNode->mpFOVCalculator->updateFovInfo(mNode->mSensorList);
    } else {
      MY_LOGW("cannot update fovInfo when vsdof, use default crop");
    }
  }

  updateFdInfo();
  mFRCtrler = FRController::createInstance(mpIMetaHal, mColorSpace);
  bool isFR = mFRCtrler != nullptr;

  // Case: R2Y, only need one YUV (from Normal Exposure case)
  if (hasYUVOutput && !pRequest->hasFeature(FID_MFNR)) {
    MINT32 inputType = pRequest->hasParameter(PID_REPROCESSING) ?
                        pRequest->getParameter(PID_REPROCESSING) : 0;
    LPNRModeParam param = {
      .openId         = mSensorId,
      .subOpenId      = mSubSensorId,
      .inputType      = inputType,
      .isRgbwIn       = static_cast<bool>(isRgbwIn),
      .isFR           = isFR,
      .isNeedRecorder = true,
      .isISPHidl      = static_cast<bool>(mNode->mUsageHint.mIsHidlIsp),
      .pAppMeta       = mpIMetaApp,
      .pHalMeta       = mpIMetaHal,
      .pDynMeta       = mpIMetaDynamic,
      .pHalMeta2      = mpIMetaHal2,
      .pDynMeta2      = mpIMetaDynamic2,
      .inImgSize      = mInMainFullSize,
      .inSubImgSize   = mInSubFullSize,
    };
    LPNRModeResult lPNRModeRes = getLPNRMode(param);
    if (pRequest->hasFeature(FID_NR)) {
      mLPNRMode = lPNRModeRes.lpnrMode;
      mScaleLayer = lPNRModeRes.scaleLayer;
      mSubScaleLayer = lPNRModeRes.subScaleLayer;
      MUINT32 forceScaleLayer = NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.LPNR.scale.layer", 0);
      if (forceScaleLayer >= 2) {
        mScaleLayer = forceScaleLayer;
        mSubScaleLayer = forceScaleLayer;
      }

      writeCommonExifData(mpOMetaHal, LPNR_ISO_LOW_TH,
          lPNRModeRes.low_threshold);
      writeCommonExifData(mpOMetaHal, LPNR_ISO_HIGH_TH,
          lPNRModeRes.high_threshold);
      writeCommonExifData(mpOMetaHal, LPNR_TOTAL_SCALE_NUM, mScaleLayer);
    }
  }

  if (!isCShot && mLPNRMode != LPNRMODE_OFF) {
    MINT32 aiSegKey = -1;
    IMetadata::getEntry<MINT32>(mpIMetaHal, MTK_FEATURE_CAPTURE_AI_COLOR_KEY,
                                aiSegKey);

    auto capYuvBufId = mpNodeRequest->mapBufferID(TID_MAN_CAP_YUV, INPUT);
    mcam::IImageBuffer* capYuv = mpNodeRequest->acquireBuffer(capYuvBufId);
    MSize capYuvSize = capYuv != nullptr ? capYuv->getImgSize() : MSize(0, 0);

    auto aisegMapBufId = mpNodeRequest->mapBufferID(TID_AISEG_MAP_YUV, OUTPUT);
    mcam::IImageBuffer* aisegMapBuf = mpNodeRequest->acquireBuffer(
        aisegMapBufId);
    mIsCallbackAiSeg = aisegMapBuf != nullptr;

    auto initParam = AiSegHelper::InitParam {
      .halMeta = mpIMetaHal,
      .appMeta = mpIMetaApp,
      .sensorId = mSensorId,
      .aiSegKey = aiSegKey,
      .capYuvSize = capYuvSize,
      .f1YuvSize = MSize(getScaledSize(mInMainFullSize.w),
          getScaledSize(mInMainFullSize.h)),
      .f0YuvSize = MSize(mInMainFullSize.w, mInMainFullSize.h),
      .isCallbackAiSeg = mIsCallbackAiSeg,
    };
    auto aiSegHelper = std::make_shared<AiSegHelper>(initParam);
    mCaptureAiSeg = aiSegHelper->getCaptureAiSeg();
    mAIColorEnable = aiSegHelper->queryAIColorEnable();
    mNrEnable = aiSegHelper->queryNrEnable();
    mEeEnable = aiSegHelper->queryEeEnable();
    mAiSegFlow = aiSegHelper->queryFlow();
    MY_LOGD("isAIColorEnable: %d, isNrEnable: %d, isEeEnable: %d, "
        "aiSegFlow: %d, pAiSeg: %p",
        mAIColorEnable, mNrEnable, mEeEnable, static_cast<int>(mAiSegFlow),
        mCaptureAiSeg.get());

    if (mSubSensorId >= 0) {
      auto subCapYuvBufId = mpNodeRequest->mapBufferID(TID_SUB_CAP_YUV, INPUT);
      mcam::IImageBuffer* subCapYuv =
          mpNodeRequest->acquireBuffer(subCapYuvBufId);
      MSize subCapYuvSize = subCapYuv != nullptr ? subCapYuv->getImgSize() :
          MSize(0, 0);
      auto subInitParam = AiSegHelper::InitParam {
        .halMeta = mpIMetaHal2,
        .appMeta = mpIMetaApp,
        .sensorId = mSubSensorId,
        .capYuvSize = subCapYuvSize,
        .f1YuvSize = MSize(getScaledSize(mInSubFullSize.w),
            getScaledSize(mInSubFullSize.h)),
        .f0YuvSize = MSize(mInSubFullSize.w, mInSubFullSize.h),
      };
      auto subAiSegHelper = std::make_shared<AiSegHelper>(subInitParam);
      mSubCaptureAiSeg = subAiSegHelper->getCaptureAiSeg();
      mSubAIColorEnable = subAiSegHelper->queryAIColorEnable();
      mSubNrEnable = subAiSegHelper->queryNrEnable();
      mSubEeEnable = subAiSegHelper->queryEeEnable();
      mSubAiSegFlow = subAiSegHelper->queryFlow();
      MY_LOGD("subIsAIColorEnable: %d, subIsNrEnable: %d, subIsEeEnable: %d"
          ", subAiSegFlow: %d, subPAiSeg: %p", mSubAIColorEnable, mSubNrEnable,
          mSubEeEnable, static_cast<int>(mSubAiSegFlow),
          mSubCaptureAiSeg.get());
    }
  }
}

void IEnqueISPWorker::EnqueWorkerInfo::updateFdInfo() {
  auto fdContainer = IFDContainer::createInstance(
      LOG_TAG, IFDContainer::eFDContainer_ISP_Opt_Read);

  MINT64 timestamp = 0;
  if (!tryGetMetadata<MINT64>(mpIMetaHal,
      MTK_P1NODE_FRAME_START_TIMESTAMP, timestamp)) {
    MY_LOGW("cannot parse MTK_P1NODE_FRAME_START_TIMESTAMP");
    return;
  }

  auto createFaceDataPtr = [&fdContainer](
      const MINT64& tsStart,
      const MINT64& tsEnd) {
    using FaceData = std::vector<FD_DATATYPE*>;
    FaceData* pFaceData = new FaceData();
    (*pFaceData) = fdContainer->queryLock(tsStart, tsEnd);
    using FaceDataPtr =
        std::unique_ptr<FaceData, std::function<MVOID(FaceData*)>>;
    return FaceDataPtr(pFaceData, [&fdContainer](FaceData* p) {
        fdContainer->queryUnlock(*p);
        delete p;
    });
  };

  auto faceDataPtr =
      createFaceDataPtr(timestamp-FD_TOLERANCE_NS, timestamp);
  auto foundItem =
      std::find_if(faceDataPtr->rbegin(), faceDataPtr->rend(),
                   [](const FD_DATATYPE* e) { return e != nullptr; });

  if (foundItem == faceDataPtr->rend()) {
    MY_LOGW("reqNo:%d frameNo:%d timestamp:%" PRId64 " get FD failed",
        mRequestNo, mFrameNo, timestamp);
    if (mNode->mLogLevel) {
      fdContainer->dumpInfo();
    }
    return;
  }

  MY_LOGD("reqNo:%d frameNo:%d "
      "timestamp:%" PRId64 " get FD(timestamp:%" PRId64 ")",
      mRequestNo, mFrameNo,
      timestamp, (*foundItem)->facedata.timestamp);

  // AA to TG domain
  MINT32 sensorMode = 0;
  if (!tryGetMetadata<MINT32>(mpIMetaHal,
      MTK_P1NODE_SENSOR_MODE, sensorMode)) {
    MY_LOGW("cannot parse MTK_P1NODE_SENSOR_MODE");
    return;
  }

  mFdInfo = std::make_shared<MtkCameraFaceMetadata>((*foundItem)->facedata);
  auto pFaceResultHandler =
      std::make_shared<NSCam::faceresult::IFaceResultHandler>();
  pFaceResultHandler->convertResultToTGDomain(
      mSensorId, sensorMode, mFdInfo.get());
}

MBOOL
IEnqueISPWorker::getBuffer(std::shared_ptr<P2EnqueData>& pEnqueData) {
  P2EnqueData& enqueData = *pEnqueData.get();
  auto GetBuffer = [&](mcam::IImageBuffer*& rpBuf, BufferID_T bufId) {
    if (bufId != NULL_BUFFER && rpBuf == NULL) {
      rpBuf = mInfo->mpNodeRequest->acquireBuffer(bufId);
    }
  };

  MBOOL ret = MTRUE;

  GetBuffer(enqueData.mTIMGI.mpBuf, enqueData.mTIMGI.mBufId);
  GetBuffer(enqueData.mIMGI.mpBuf, enqueData.mIMGI.mBufId);
  GetBuffer(enqueData.mPIMGI.mpBuf, enqueData.mPIMGI.mBufId);
  GetBuffer(enqueData.mRECDSI.mpBuf, enqueData.mRECDSI.mBufId);
  GetBuffer(enqueData.mTNCI.mpBuf, enqueData.mTNCI.mBufId);
  GetBuffer(enqueData.mTNCSO.mpBuf, enqueData.mTNCSO.mBufId);
  GetBuffer(enqueData.mTYUVO.mpBuf, enqueData.mTYUVO.mBufId);
  GetBuffer(enqueData.mTYUV2O.mpBuf, enqueData.mTYUV2O.mBufId);
  GetBuffer(enqueData.mTYUV3O.mpBuf, enqueData.mTYUV3O.mBufId);
  GetBuffer(enqueData.mTYUV4O.mpBuf, enqueData.mTYUV4O.mBufId);
  GetBuffer(enqueData.mTYUV5O.mpBuf, enqueData.mTYUV5O.mBufId);
  GetBuffer(enqueData.mIMG2O.mpBuf, enqueData.mIMG2O.mBufId);
  GetBuffer(enqueData.mIMG3O.mpBuf, enqueData.mIMG3O.mBufId);
  GetBuffer(enqueData.mWROTO.mpBuf, enqueData.mWROTO.mBufId);
  GetBuffer(enqueData.mWDMAO.mpBuf, enqueData.mWDMAO.mBufId);
  GetBuffer(enqueData.mTIMGO.mpBuf, enqueData.mTIMGO.mBufId);

  // TODO(MTK): Make GetBuffer for multi-buffer more general
  auto RemapBuffer = [&](mcam::IImageBuffer*& rpBuf, BufferID_T bufId) {
    if (bufId != NULL_BUFFER) {
      MBOOL isMulti = MFALSE;
      TypeID_T typeId = NULL_TYPE;
      Direction dir = INPUT;

      mInfo->mpNodeRequest->mapTypeID(bufId, typeId, dir);
      if (typeId == TID_MAN_FULL_RAW && dir == INPUT) {
        isMulti = mInfo->mpNodeRequest->isMulti(bufId);
      }

      if (isMulti) {
        auto vpBuf = mInfo->mpNodeRequest->acquireBufferMulti(bufId);
        int bufferIndex = 0;
        if (IMetadata::getEntry<MINT32>(
            mInfo->mpIMetaHal, MTK_FEATURE_VALID_IMAGE_INDEX, bufferIndex)) {
          MY_LOGD("RemapBuffer to bufferIndex = %d "
              "(from MTK_FEATURE_VALID_IMAGE_INDEX)", bufferIndex);
        } else if (mInfo->isRgbwIn && enqueData.mStage == EStage_TR_W) {
          bufferIndex = 1;
          MY_LOGD("RemapBuffer to bufferIndex = %d "
              "(RGBW: from the second half of blob)", bufferIndex);
        } else {
          IMetadata::IEntry entry =
              mInfo->mpIMetaHal->entryFor(MTK_HDR_BLOB_IMGO_ORDER);
          if (!entry.isEmpty()) {
            auto entrySize = entry.count();
            for (int idx = 0; idx < entrySize; ++idx) {
              auto tmp = entry.itemAt(idx, Type2Type<MUINT8>());
              if (tmp == MTK_HDR_IMGO_NE) {
                bufferIndex = idx;
                break;
              }
            }
            MY_LOGD("RemapBuffer to bufferIndex = %d "
                "(from MTK_HDR_BLOB_IMGO_ORDER)", bufferIndex);
          } else {
            MY_LOGW("RemapBuffer to default bufferIndex = %d "
                "(Can not get bufferIndex from metadata)", bufferIndex);
          }
        }
        rpBuf = vpBuf.at(bufferIndex);
      }
    }
  };

  RemapBuffer(enqueData.mTIMGI.mpBuf, enqueData.mTIMGI.mBufId);

  // check if output buffer needed
  ret = (!!(enqueData.mTYUVO.mpBuf) || !!(enqueData.mTYUV2O.mpBuf) ||
         !!(enqueData.mTYUV3O.mpBuf) || !!(enqueData.mTYUV4O.mpBuf) ||
         !!(enqueData.mTYUV5O.mpBuf) ||
         !!(enqueData.mIMG2O.mpBuf) || !!(enqueData.mIMG3O.mpBuf) ||
         !!(enqueData.mWROTO.mpBuf) || !!(enqueData.mWDMAO.mpBuf) ||
         !!(enqueData.mTIMGO.mpBuf) || !!(enqueData.mTNCSO.mpBuf));
  if (!ret) {
    MY_LOGE("do not have output buffer");
    return ret;
  }

  ret = (!!enqueData.mIMGI.mpBuf || !!enqueData.mTIMGI.mpBuf ||
         !!enqueData.mPIMGI.mpBuf);
  if (!ret) {
    MY_LOGE("do not have input buffer");
    return ret;
  }

  return ret;
}

MINT32
IEnqueISPWorker::getHDRType(const P2EnqueData& rEnqueData) {
  // Try get HDR type: NE, ME or SE
  MINT32 hdrType = -1;
  MINT32 hdrHalMode = -1;
  if (!tryGetMetadata<MINT32>(  // For reprocessing flow
        rEnqueData.mpIMetaApp, MTK_CONTROL_CAPTURE_HDR_TYPE, hdrType) &&
      tryGetMetadata<MINT32>(
        rEnqueData.mpIMetaHal, MTK_HDR_FEATURE_HDR_HAL_MODE, hdrHalMode)) {
    // If not reprocessing flow, make sure hdr hal mode is multi-exposure
    if (!(hdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER) &&
        !(hdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE) &&
        !(hdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF)) {
      return hdrType;
    }
    // From stream use case
    BufferID_T inBufId =
        mInfo->mpNodeRequest->mapBufferID(rEnqueData.mTypeId, INPUT);
    if (inBufId != NULL_BUFFER) {  // Ensure R2R case
      switch (inBufId) {
        case BID_MAN_IN_FULL:
          hdrType = MTK_CONTROL_CAPTURE_HDR_TYPE_NE;
          break;
        case BID_MAN_IN_FULL_ME:
          hdrType = MTK_CONTROL_CAPTURE_HDR_TYPE_ME;
          break;
        case BID_MAN_IN_FULL_SE:
          hdrType = MTK_CONTROL_CAPTURE_HDR_TYPE_SE;
          break;
        default:
          MY_LOGW("HDR usecase: wrong buffer id %d", inBufId);
          break;
      }
      MY_LOGI("manually set hdrType: %d", hdrType);
    }
  }
  return hdrType;
}

MINT32
IEnqueISPWorker::getSensorExp(const P2EnqueData& rEnqueData) {
  MINT32 hdrType = -1, sensorExpType = -1;
  if (tryGetMetadata<MINT32>(  // For reprocessing flow
        rEnqueData.mpIMetaApp, MTK_CONTROL_CAPTURE_HDR_TYPE, hdrType)) {
    if (hdrType != -1) {
      switch (hdrType) {
        case MTK_CONTROL_CAPTURE_HDR_TYPE_ME:
          sensorExpType = static_cast<MINT32>
                                     (NSCam::TuningUtils::eSensorExp::kMIDEXP);
          break;
        case MTK_CONTROL_CAPTURE_HDR_TYPE_SE:
          sensorExpType = static_cast<MINT32>
                                     (NSCam::TuningUtils::eSensorExp::kSHTEXP);
          break;
        default: break;  // Skip setting of normal case
      }
    }
  } else {  // For core device flow
    switch (rEnqueData.mTypeId) {
      case TID_MAN_FULL_RAW_ME:
        sensorExpType = static_cast<MINT32>
                                   (NSCam::TuningUtils::eSensorExp::kMIDEXP);
        break;
      case TID_MAN_FULL_RAW_SE:
        sensorExpType = static_cast<MINT32>
                                   (NSCam::TuningUtils::eSensorExp::kSHTEXP);
        break;
      default: break;
    }
  }
  return sensorExpType;
}

MBOOL
IEnqueISPWorker::setP2ISP(EnquePackage* pPackage,
    std::map<int, std::shared_ptr<IIBuffer>>& tuningBufP2,
    const std::shared_ptr<sem_t>& waitForTiming, eWaitTiming timing) {
  P2ANode* pNode = mInfo->mNode;
  RequestPtr& pRequest = mInfo->mpRequest;
  bool isMainCam = isMainCamTask(mTaskId);
  auto aiSegFlow = isMainCam ? mInfo->mAiSegFlow : mInfo->mSubAiSegFlow;
  bool aiColorEnable = isMainCam ? mInfo->mAIColorEnable :
      mInfo->mSubAIColorEnable;
  bool nrEnable = isMainCam ? mInfo->mNrEnable : mInfo->mSubNrEnable;
  bool eeEnable = isMainCam ? mInfo->mEeEnable : mInfo->mSubEeEnable;

  if (NEED_CPU_PERF && pNode->mPerfCtrler != nullptr) {
    pNode->mPerfCtrler->perfBoost();
  }

  for (size_t i = 0; i < pPackage->mpEnqueData.size(); i++) {
    std::shared_ptr<P2EnqueData>& pEnqueData = pPackage->mpEnqueData.at(i);
    P2EnqueData& enqueData = *pEnqueData.get();
    const MBOOL master = pRequest->isMasterIndex(enqueData.mSensorId);
    const MBOOL isMainSensor = (pRequest->getMainSensorIndex() ==
                                enqueData.mSensorId);
    const MBOOL isTrawIn = (enqueData.mTIMGI.mpBuf != nullptr);
    const MBOOL isImgo = isTrawIn ?
        (NSCam::isHalRawFormat(
            (EImageFormat)enqueData.mTIMGI.mpBuf->getImgFormat()) ||
        NSCam::isHalUfbcBayerFormat(
            (EImageFormat)enqueData.mTIMGI.mpBuf->getImgFormat())) : MFALSE;
    bool ret = true;

    auto converter = MappinginfoConverter::createInstance();
    const char* tuningStageName = converter->factorToString(
            NSIspTuning::EDim_Stage, enqueData.mStage);
    MY_LOGD("set p2 isp, R/F/S Num: %d/%d/%d, taskId:%d, stage:%s(%d), "
        "master:%d, mainSensor:%d, imgo:%d, yuvRep:%d, rgbwwIn:%d, mfb:%d, "
        "vsdof:%d, zoom:%d, tnci:%d, tncso:%d, timgo:%d, csmcsi:%d, csmcso:%d, "
        "out_csmci: %d, in_csmcso:%d, csmci:%d",
        enqueData.mRequestNo, enqueData.mFrameNo, enqueData.mSensorId,
        enqueData.mTaskId, tuningStageName, enqueData.mStage, master,
        isMainSensor, isImgo, enqueData.mYuvRep, enqueData.mRgbwIn,
        enqueData.mEnableMFB, enqueData.mEnableVSDoF, enqueData.mEnableZoom,
        enqueData.mTNCI.mpBuf != nullptr, enqueData.mTNCSO.mpBuf != nullptr,
        enqueData.mTIMGO.mpBuf != nullptr, enqueData.mCSMCSI.mpBuf != nullptr,
        enqueData.mCSMCSO.mpBuf != nullptr,
        enqueData.mOUT_CSMCI.mpBuf != nullptr,
        enqueData.mIN_CSMCSO.mpBuf != nullptr,
        enqueData.mCSMCI.mpBuf != nullptr);

    // check if the Raw buffer can be copied directly (pure raw to pure raw with
    // same format)
    {
      if (isImgo && enqueData.mTIMGO.mpBuf != nullptr &&
          !pNode->mDumpControl.mDumpTimgo && !mInfo->isRgbwIn) {
        MBOOL isDirectRawBufCopy = checkIsDirectRawBufCopy(enqueData);
        if (isDirectRawBufCopy) {
          enqueData.mbdirectRawBufCopy = MTRUE;
          continue;
        }
      }
    }

    // Construct tuning statistics + setP2Isp
    {
      mtk::isphal::IspTuningStatisticsP2 tuningStat;
      IMetadata::Memory ltmBuffer;
      IMetadata::Memory tncBuffer;
      IMetadata::Memory tsfsBuffer;
      mtk::isphal::AiCaptureTsfInfo isp_tsf_info;
      struct mtk::isphal::UserSettingTnc tncSetting;
      TSFS_EXIF_DATA tsfsExifData{};
      // offline LSC or AWB
      MINT32 offLineLsbAwbMode = MTK_CONTROL_CAPTURE_RECAL_MODE_NONE;
      tryGetMetadata<MINT32>(enqueData.mpIMetaApp,
          MTK_CONTROL_CAPTURE_RECAL_MODE, offLineLsbAwbMode);
      MINT32 debugOffLineLsbAwbMode =
          NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.camera.recal.mode", -1);
      if (debugOffLineLsbAwbMode != -1) {
        offLineLsbAwbMode = debugOffLineLsbAwbMode;
      }
      bool isSwTsfs = false;
      bool isSwAA = false;

      // [in] P1 statistics buffer
      {}

      // [in] P2 statistics buffer
      if (enqueData.mTNCI.mpBuf != NULL) {
        tuningStat.imgsys_statistics =
            ISPHalUtility::toIspHalBuffer(enqueData.mTNCI.mpBuf);
      }

      // [in] reserved buffer
      {
        bool hasAINR = enqueData.mpHolder->mpRequest->hasFeature(FID_AINR);
        bool hasAIHDR = enqueData.mpHolder->mpRequest->hasFeature(FID_AIHDR);
        bool hasAISHUTTER2 = enqueData.mpHolder->mpRequest->hasFeature(
            FID_AISHUTTER2);

        int64_t feature_hint = EFeature_Capture_default;
        tryGetMetadata<MINT64>(enqueData.mpIMetaHal,
            MTK_TUNING_FEATURE_CAPTURE_HINT, feature_hint);
        bool hasAISHUTTER2_LDR =
            ((feature_hint == EFeature_Capture_aimotion_unblur_ldr) ||
             (feature_hint == EFeature_Capture_aimotion_unblur_ldr_aifr));

        if (enqueData.mTypeId != NULL_TYPE) {
          // check if do recalculate under multi FD's data collection
          if (!isDoRecalByHdrRawType(enqueData)) {
            offLineLsbAwbMode = MTK_CONTROL_CAPTURE_RECAL_MODE_NONE;
          }
        }
        isSwTsfs = isDoSwTsfs(offLineLsbAwbMode, enqueData.mStage,
            enqueData.mTaskId);
        isSwAA = isDoSwAA(offLineLsbAwbMode, enqueData.mStage,
            enqueData.mTaskId);

        // set customized TSFS for AINR
        if ((hasAINR || hasAISHUTTER2_LDR) &&
            enqueData.mStage == EStage_TR_R2Y) {
          MY_LOGD("AINR set customized tsfs info");
          if (IMetadata::getEntry<IMetadata::Memory>(
              enqueData.mpIMetaHal, MTK_ISP_TSF_INFO, tsfsBuffer)) {
            isp_tsf_info = getAinrAiCaptureTsfInfo(tsfsBuffer);
            tuningStat.reserved[mtk::isphal::kISPExtBif_IN_AI_CAPTURE_TSF_INFO]
                = mtk::isphal::Buffer((intptr_t)(&isp_tsf_info), 0, 0,
                sizeof(mtk::isphal::AiCaptureTsfInfo));
          }
        } else if (isSwTsfs) {
          if (offLineLsbAwbMode ==
                  MTK_CONTROL_CAPTURE_RECAL_MODE_LSC_NEED_PREPROCESS ||
              offLineLsbAwbMode ==
                  MTK_CONTROL_CAPTURE_RECAL_MODE_LSC_AWB_NEED_PREPROCESS) {
            MY_LOGD("Offline LSC: wait OB RAW processed done");
            int retSem = sem_wait(waitForTiming.get());
            if (retSem != 0) {
              MY_LOGE("sem_wait() failed");
            }
          }

          TSFS_OUTPUT_STRUCT tsfsOutput = doSwTsfs(enqueData, pNode,
              offLineLsbAwbMode);

          tsfsExifData = tsfsOutput.exif_data;
          isp_tsf_info.pTsfsExifData = reinterpret_cast<void*>(&tsfsExifData);
          tuningStat.reserved[mtk::isphal::kISPExtBif_IN_AI_CAPTURE_TSF_INFO] =
              mtk::isphal::Buffer((intptr_t)(&isp_tsf_info), 0, 0,
              sizeof(mtk::isphal::AiCaptureTsfInfo));

          IMetadata::Memory tsfMeta;
          MBOOL isGetTsfMeta = tryGetMetadata<IMetadata::Memory>(
              enqueData.mpIMetaHal, MTK_LSC_TSF_DATA, tsfMeta);
          if (isGetTsfMeta) {
            void* dst = memcpy(tsfMeta.editArray(),
                reinterpret_cast<void*>(tsfsOutput.tsfs_stat), tsfMeta.size());
            trySetMetadata<IMetadata::Memory>(enqueData.mpIMetaHal,
                MTK_LSC_TSF_DATA, tsfMeta);
            trySetMetadata<MINT32>(enqueData.mpIMetaHal,
                MTK_CAP_SW_TSFS_BIT_DEPTH,
                static_cast<MINT32>(tsfsOutput.stat_bd));
            MY_LOGD("Overwrite MTK_LSC_TSF_DATA(SW TSFS tsfso) and "
                "MTK_CAP_SW_TSFS_BIT_DEPTH(%d)",
                static_cast<MINT32>(tsfsOutput.stat_bd));
          }

          writeCommonExifData(enqueData.mpOMetaHal, OFFLINE_STAT_LSC, isSwTsfs);
        } else if (isSwAA) {
          if (offLineLsbAwbMode ==
                  MTK_CONTROL_CAPTURE_RECAL_MODE_AWB_NEED_PREPROCESS ||
              offLineLsbAwbMode ==
                  MTK_CONTROL_CAPTURE_RECAL_MODE_LSC_AWB_NEED_PREPROCESS ||
              offLineLsbAwbMode ==
                  MTK_CONTROL_CAPTURE_RECAL_MODE_LSC_AWB) {
            MY_LOGD("Offline AWB: wait LSC RAW processed done");
            int retSem = sem_wait(waitForTiming.get());
            if (retSem != 0) {
              MY_LOGE("sem_wait() failed");
            }
          }
          doSwAA(enqueData, pNode, offLineLsbAwbMode);
          writeCommonExifData(enqueData.mpOMetaHal, OFFLINE_STAT_WB, isSwAA);
        }

        // set customized LTM curve for AIHDR & AISHUTTER2
        if ((hasAIHDR || hasAISHUTTER2) && enqueData.mStage == EStage_TR_R2Y) {
          MY_LOGD("AI Capture set customized LTM curve");

          if (!IMetadata::getEntry<IMetadata::Memory>(enqueData.mpIMetaHal,
                      MTK_ISP_DRC_CURVE, ltmBuffer)) {
            MY_LOGW("cannot get customized LTM curve");
          } else {
            if (ltmBuffer.size() != sizeof(mtk::isphal::UserSettingLtm)) {
              MY_LOGF("ltmBuffer size mismatch. input:%lu, expected:%zu",
                  ltmBuffer.size(), sizeof(mtk::isphal::UserSettingLtm));
            } else {
              tuningStat.reserved[mtk::isphal::kISPExtBif_LtmSetting] =
                  mtk::isphal::Buffer(reinterpret_cast<intptr_t>(
                  ltmBuffer.array()), 0, 0, ltmBuffer.size());
            }
          }
        }

        // set customized TNC info for AISHUTTER2
        // Low ISO (w/o, w/ FR): EStage_P2_PQ_DIP_MS_F0/EStage_P2_MS_F0
        // High ISO (w/o, w/ FR): EStage_P2_PQ_DIP_Y2Y/EStage_P2_Y2Y
        if (hasAISHUTTER2 &&
            (enqueData.mStage == EStage_P2_PQ_DIP_MS_F0 ||
             enqueData.mStage == EStage_P2_PQ_DIP_Y2Y ||
             enqueData.mStage == EStage_P2_MS_F0 ||
             enqueData.mStage == EStage_P2_Y2Y)) {
          if (IMetadata::getEntry<IMetadata::Memory>(enqueData.mpIMetaHal,
                      MTK_FEATURE_AI_SHUTTER_TNC_INFO, tncBuffer)) {
            MY_LOGD("AI Capture set customized tnc info");
            tncSetting.aishutter2_info =
                const_cast<uint8_t*>(tncBuffer.array());
            tncSetting.aishutter2_info_size = tncBuffer.size();
            tuningStat.reserved[mtk::isphal::kISPExtBif_TncSetting] =
                mtk::isphal::Buffer(reinterpret_cast<intptr_t>(&tncSetting),
                          0, 0, sizeof(tncSetting));
          }
        }

        // set fd data, except for MFNR stages
        if ((mInfo->mFdInfo) &&
            (enqueData.mStage != EStage_BFBLD_BASE &&
             enqueData.mStage != EStage_BFBLD_BASE_RGBWM)) {
          tuningStat.reserved[mtk::isphal::kISPExtBif_IN_P2_PRECISE_FD_INFO] =
              mtk::isphal::Buffer(
              reinterpret_cast<intptr_t>(mInfo->mFdInfo.get()), 0, 0,
              sizeof(MtkCameraFaceMetadata));
        }

        // AIColor: stage F1, CS NR/EE
        if (((nrEnable || eeEnable) && enqueData.mbIsRec) ||
            (aiColorEnable && enqueData.mbIsAIColor)) {
          MY_LOGD("set IN_AI_CAPTURE_INFO");
          tuningStat.reserved[mtk::isphal::kISPExtBif_IN_AI_CAPTURE_INFO]
              = mtk::isphal::Buffer(reinterpret_cast<intptr_t>(
              &(isMainSensor? mInfo->aiCaptureInfo : mInfo->subAiCaptureInfo)),
              0, 0, sizeof(mtk::isphal::AiCaptureInfo));
        }
        // AIColor: stage F1
        if (aiColorEnable && enqueData.mbIsAIColor) {
          tuningStat.reserved[mtk::isphal::kISPExtBif_OUT_CSMCI] =
              ISPHalUtility::toIspHalBuffer(enqueData.mOUT_CSMCI.mpBuf);
        }
        // AIColor: stage F0
        if (aiColorEnable && enqueData.mIN_CSMCSO.mpBuf != nullptr) {
          tuningStat.reserved[mtk::isphal::kISPExtBif_IN_CSMCSO] =
              ISPHalUtility::toIspHalBuffer(enqueData.mIN_CSMCSO.mpBuf);
          enqueData.swDumpData.isAIColorEnable = true;
        }
        // CS NR/EE: stage F0
        if (nrEnable && enqueData.mbIsRec) {
          MY_LOGD("set OUT_AI_CS_SNR_MAP_INFO");
          tuningStat.reserved[mtk::isphal::kISPExtBif_OUT_AI_CS_SNR_MAP_INFO] =
              mtk::isphal::Buffer(reinterpret_cast<intptr_t>(
                  &(isMainSensor? mInfo->mNrStrengthMapInfo :
                  mInfo->mSubNrStrengthMapInfo)),
                  0, 0, sizeof(mtk::isphal::AiStrengthMapInfo));
          enqueData.swDumpData.isCsNrEnable = true;
        }
        if (eeEnable && enqueData.mbIsRec) {
          MY_LOGD("set OUT_AI_CS_EE_MAP_INFO");
          tuningStat.reserved[mtk::isphal::kISPExtBif_OUT_AI_CS_EE_MAP_INFO] =
              mtk::isphal::Buffer(reinterpret_cast<intptr_t>(
                  &(isMainSensor? mInfo->mEeStrengthMapInfo :
                  mInfo->mSubEeStrengthMapInfo)),
                  0, 0, sizeof(mtk::isphal::AiStrengthMapInfo));
          enqueData.swDumpData.isCsEeEnable = true;
        }
      }

      // [out] P2 meta tuning buffer
      mtk::isphal::IspTuningBufferP2 tuningOut;
      {
        MSize imgSysMetaSize {};
        if (isTrawIn) {
          MSize timgiSize = enqueData.mTIMGI.mpBuf->getImgSize();
          imgSysMetaSize = MSize(getImgsysMetaSizeByTimgiSize(pNode, timgiSize,
              enqueData.mSensorId), 1);
          MY_LOGD("get isp hal imgsys meta size (%dx%d) by main TIMGI size"
              " (%dx%d)", imgSysMetaSize.w, imgSysMetaSize.h, timgiSize.w,
              timgiSize.h);
        } else {
          imgSysMetaSize = MSize(ISPHalUtility::getTuningSize(
            ISPHalUtility::Imgsys_Meta), 1);
        }
        std::shared_ptr<IIBuffer> tuningBuf = nullptr;
        tuningBuf = pNode->mpBufferPool->getImageBuffer(imgSysMetaSize,
                                                        eImgFmt_ISP_TUNING);
        enqueData.mpHolder->mpBuffers.push_back(tuningBuf);
        mcam::IImageBuffer* bufTuningP2 = tuningBuf->getBufPtr();
        tuningOut.p2_meta_buffer = ISPHalUtility::toIspHalBuffer(bufTuningP2);
        tuningBufP2.insert({i, tuningBuf});
      }

      // set image descriptor
      {
        mcam::IImageBuffer* pInImg = (enqueData.mTIMGI.mpBuf != nullptr)
            ? enqueData.mTIMGI.mpBuf : (enqueData.mIMGI.mpBuf != nullptr)
            ? enqueData.mIMGI.mpBuf : enqueData.mPIMGI.mpBuf;
        tuningOut.in_image =
            std::make_pair(ISPHalUtility::toIspHalImageBuffer(pInImg), 0);

        const mcam::IImageBuffer* outImgBufs[] = {
            enqueData.mTYUVO.mpBuf,  enqueData.mTYUV2O.mpBuf,
            enqueData.mTYUV3O.mpBuf, enqueData.mTYUV4O.mpBuf,
            enqueData.mTYUV5O.mpBuf,
            enqueData.mIMG2O.mpBuf,  enqueData.mIMG3O.mpBuf,
            enqueData.mWROTO.mpBuf,  enqueData.mWDMAO.mpBuf,
            enqueData.mTIMGO.mpBuf};
        for (auto buf : outImgBufs) {
          if (buf != nullptr) {
            tuningOut.out_image.push_back(std::make_pair(
                ISPHalUtility::toIspHalImageBuffer(buf), 0));
          }
        }

        // set cropinfo according to p1 processing
        tuningOut.p2In_p1Src_CropRzinfo.isFullSize = true;
      }

      // set PQInfo if needed
      {
        auto SetPQInfo = [&](P2Output& o, const uint32_t sID,
            const char* port = "") {
          if (o.mpBuf != nullptr) {
            mtk::isphal::PQInfo info = {
                .CropSize = ISPHalUtility::toIspHalSize(o.mCropRegion.s),
                .OutSize = ISPHalUtility::toIspHalSize(o.mpBuf->getImgSize()),
                .serial_id = sID,
                .ctrl = mtk::isphal::kIspPQControlModeAuto};
            tuningOut.pq_info.push_back(info);
            MY_LOGD("set %s PQInfo id(%d) crop(%dx%d) out(%dx%d)", port,
                    info.serial_id, info.CropSize.width, info.CropSize.height,
                    info.OutSize.width, info.OutSize.height);
          }
        };

        SetPQInfo(enqueData.mWDMAO, WDMAO_SID, "WDMAO");
        SetPQInfo(enqueData.mWROTO, WROTO_SID, "WROTO");
      }

      // meta used to send to setP2ISP
      // camsys meta
      mtk_halisp_metaset camsysIMetaSet(enqueData.mpIMetaApp,
          enqueData.mpIMetaHal);

      // imgsys meta
      IMetadata appMeta, halMeta;
      mtk_halisp_metaset imgsysIMetaSet(&appMeta, &halMeta);

      MINT32 regenShadingMapType = MTK_CONTROL_CAPTURE_REGEN_SHADING_MAP_OFF;
      MBOOL isGetRegenShadingMapMeta =
          tryGetMetadata<MINT32>(enqueData.mpIMetaApp,
          MTK_CONTROL_CAPTURE_REGEN_SHADING_MAP, regenShadingMapType);
      MBOOL isSetRegenShading = isSetImgsysRegenShadingMeta(isSwTsfs,
          offLineLsbAwbMode, enqueData.mTaskId);
      if (isGetRegenShadingMapMeta && isSetRegenShading &&
          isDoRecalByHdrRawType(enqueData)) {
        trySetMetadata<MINT32>(imgsysIMetaSet.appMeta,
            MTK_CONTROL_CAPTURE_REGEN_SHADING_MAP, regenShadingMapType);
        MY_LOGD("Set imgsys meta MTK_CONTROL_CAPTURE_REGEN_SHADING_MAP: %d",
            regenShadingMapType);
      }

      if (enqueData.mTNCSO.mpBuf != nullptr) {
        MRect tncsCropRegion = getTncStatCropRegion(pNode, enqueData,
            isMainSensor, isImgo);
        trySetMetadata<MRect>(imgsysIMetaSet.halMeta,
                              MTK_ISP_P2_TNCS_CROP_INFO, tncsCropRegion);
        MSize tncTargetSize = isMainSensor ? mInfo->mInMainFullSize
                                            : mInfo->mInSubFullSize;
        if (aiColorEnable) {
          // set F0, F1 target size for aicolor flow
          IMetadata::IEntry entry(MTK_ISP_P2_TNC_TARGET_SIZE);
          entry.push_back(tncTargetSize, Type2Type<MSize>());
          entry.push_back(tncTargetSize/4, Type2Type<MSize>());
          imgsysIMetaSet.halMeta->update(MTK_ISP_P2_TNC_TARGET_SIZE, entry);
        } else {
          trySetMetadata<MSize>(imgsysIMetaSet.halMeta,
                                MTK_ISP_P2_TNC_TARGET_SIZE, tncTargetSize);
        }
        MY_LOGD("tncs crop info (%d, %d, %dx%d) tncs target size (%dx%d)",
                 tncsCropRegion.p.x, tncsCropRegion.p.y, tncsCropRegion.s.w,
                 tncsCropRegion.s.h, tncTargetSize.w, tncTargetSize.h);
        CAT_LOGD("[CAT][LPNR] TNCS_req_no:%d TNCS_buf:%p",
                   enqueData.mRequestNo, enqueData.mTNCSO.mpBuf);
      }

      if (enqueData.mTNCI.mpBuf != nullptr ||
          enqueData.mIN_CSMCSO.mpBuf != nullptr) {
        MSize fullSize = isMainSensor ? mInfo->mInMainFullSize
            : mInfo->mInSubFullSize;
        MRect tncCropRegion = getTncCropRegion(pNode, enqueData, isMainSensor);
        if (aiColorEnable) {
          // set F0, F1 target size for aicolor flow
          IMetadata::IEntry entry(MTK_ISP_P2_TNC_TARGET_SIZE);
          entry.push_back(fullSize, Type2Type<MSize>());
          entry.push_back(fullSize/4, Type2Type<MSize>());
          imgsysIMetaSet.halMeta->update(MTK_ISP_P2_TNC_TARGET_SIZE, entry);
          trySetMetadata<MRect>(imgsysIMetaSet.halMeta,
                              MTK_ISP_P2_TNC_CROP_INFO, tncCropRegion);
        } else {
          trySetMetadata<MSize>(imgsysIMetaSet.halMeta,
              MTK_ISP_P2_TNC_TARGET_SIZE, fullSize);
          trySetMetadata<MRect>(imgsysIMetaSet.halMeta,
                              MTK_ISP_P2_TNC_CROP_INFO, tncCropRegion);
        }

        CAT_LOGD("[CAT][LPNR] TNC_req_no:%d TNC_buf:%p",
                   enqueData.mRequestNo, enqueData.mTNCI.mpBuf);
      }
      {
        // set swcrop from thirdparty
        IMetadata::IEntry cropEntry = camsysIMetaSet.appMeta->entryFor(
                                           MTK_POSTPROCDEV_PROCESSED_CROP_INFO);
        MRect swCrop;
        if (cropEntry.count() == 4) {
          swCrop.p.x = cropEntry.itemAt(0, Type2Type<MINT32>());
          swCrop.p.y = cropEntry.itemAt(1, Type2Type<MINT32>());
          swCrop.s.w = cropEntry.itemAt(2, Type2Type<MINT32>());
          swCrop.s.h = cropEntry.itemAt(3, Type2Type<MINT32>());
          MY_LOGI("input sw crop (%d, %d, %dx%d)", swCrop.p.x, swCrop.p.y,
                                                   swCrop.s.w, swCrop.s.h);
          trySetMetadata<MRect>(imgsysIMetaSet.halMeta,
                                        MTK_3A_ISP_P2IN_SW_CROP_REGION, swCrop);
        } else if (!cropEntry.isEmpty()) {
          MY_LOGW("get incorrect size of sw crop!(%d)", cropEntry.count());
        }
      }

      mtk_halisp_metaset outMetaSet(enqueData.mpOMetaApp, enqueData.mpOMetaHal);
      mtk_halisp_metaset* outMetaPtr = &outMetaSet;

      if (enqueData.mScaleIndex != UINT_MAX) {
        // send scale index to isp, for example F0 = 0. F1 = 1
        trySetMetadata<MINT32>(imgsysIMetaSet.halMeta, MTK_ISP_TNR_SCALE_INDEX,
                              static_cast<MINT32>(enqueData.mScaleIndex));
        // set LPNR DS mode, 0: DS2, 1: DS4, 2: DS42
        trySetMetadata<MINT32>(imgsysIMetaSet.halMeta, MTK_SW_DS_MODE, 1);
        MY_LOGD("set scale index:%d ds mode:1",
            static_cast<MINT32>(enqueData.mScaleIndex));
      }

      if (mInfo->isRgbwIn) {
        trySetMetadata<uint8_t>(imgsysIMetaSet.halMeta, MTK_ISP_P2_RGBW_INFO,
            1);
      }

      { //  Identify if the reprocessing flow is HDR case or not
        MINT32 hdrType = getHDRType(enqueData);
        if (hdrType != -1) {
          //  Set HDR type to ISP hal
          trySetMetadata<MINT32>(imgsysIMetaSet.halMeta,
                              MTK_CONTROL_CAPTURE_HDR_TYPE, hdrType);
          writeHdrAeExifData(enqueData, hdrType);
        } else {
          //  Set default HDR type (NE) to ISP hal
          trySetMetadata<MINT32>(imgsysIMetaSet.halMeta,
                              MTK_CONTROL_CAPTURE_HDR_TYPE,
                              MTK_CONTROL_CAPTURE_HDR_TYPE_NE);
        }
      }
      // isprm only for output yuv not output raw
      if (isImgo && (enqueData.mTIMGO.mpBuf == nullptr)) {
        MINT32 sensorMode = 0;
        if (!tryGetMetadata<MINT32>(
              enqueData.mpIMetaHal, MTK_P1NODE_SENSOR_MODE, sensorMode)) {
          MY_LOGW("cannot parse MTK_P1NODE_SENSOR_MODE");
        } else if (isImgo &&
                   getSensorOutputNCell(enqueData.mSensorId, sensorMode)) {
          MINT32 rawInputType = -1;
          if (tryGetMetadata<MINT32>(camsysIMetaSet.appMeta,
                  MTK_CONTROL_CAPTURE_HINT_FOR_RAW_INPUT_TYPE, rawInputType) &&
              (rawInputType ==
                          MTK_CONTROL_CAPTURE_HINT_FOR_RAW_INPUT_TYPE_BAYER)) {
            MY_LOGI("sensor output 4cell, remosaic to bayer by 3rdParty");
          } else {  // set tag
            trySetMetadata<MUINT8>(imgsysIMetaSet.halMeta,
                                  MTK_HAL_REQUEST_ISP_REMOSAIC_MODE,
                                  static_cast<MUINT8>(MTK_ISPRM_MODE_P2_APPLY));
            enqueData.mTIMGI.mRawCell = 4;
          }
          MY_LOGD("rawInputType %d", rawInputType);
        }
      }

      // wait for the previous task P2 callback
      if (waitForTiming != NULL && timing == BEFORE_SETP2ISP &&
          enqueData.mTNCI.mpBuf != NULL) {
        if (aiSegFlow == AiSegHelper::LPNR_AISEG_FLOW_NONE ||
            aiSegFlow == AiSegHelper::LPNR_AISEG_FLOW_CAP_YUV ||
            aiSegFlow == AiSegHelper::LPNR_AISEG_FLOW_AI_CAPTURE) {
          MY_LOGD_IF(pNode->mLogLevel, "waitForTiming: BEFORE_SETP2ISP");
          int retSem = sem_wait(waitForTiming.get());
          if (retSem != 0) {
            MY_LOGE("sem_wait() failed");
          }
        }
      }

      {
        CAM_TRACE_BEGIN("p2a:setIsp");
        // SetP2Isp
        mtk::isphal::IspTuningControl tuningControl = {
          .stage = enqueData.mStage,
          .action = NSIspTuning::EAction_Capture,
          .update_mode = mtk::isphal::kIspUpdateModeAuto
        };
        if (enqueData.mYuvRep) {
          tuningControl.update_mode = mtk::isphal::kIspUpdateModeWithoutHistory;
        }

        MY_LOGD("getImgSysMetaTuning +");
        ret = pNode->mISPOperators[enqueData.mSensorId]
                  .mIspHal->getImgSysMetaTuning(camsysIMetaSet, imgsysIMetaSet,
                                                tuningControl, tuningStat,
                                                tuningOut, outMetaPtr);
        MY_LOGD("getImgSysMetaTuning -");

        CAM_TRACE_END();
      }
      if (!ret) {
        MY_LOGE("fail to set ISP");
        return MFALSE;
      }
    }
  }

  if (NEED_CPU_PERF && pNode->mPerfCtrler != nullptr) {
    pNode->mPerfCtrler->perfRelease();
  }

  return MTRUE;
}

MBOOL
IEnqueISPWorker::checkIsDirectRawBufCopy(const P2EnqueData& rEnqueData) {
  MINT infmt = rEnqueData.mTIMGI.mpBuf->getImgFormat();
  MINT outfmt = rEnqueData.mTIMGO.mpBuf->getImgFormat();
  const MBOOL isRawIn = (isHalRawFormat(static_cast<EImageFormat>(infmt)) ||
      isHalUfbcBayerFormat(static_cast<EImageFormat>(infmt)));
  MINT32 iAPRawType = -1;
  // check the returned RAW type set by AP, P1 only output pure raw after isp7
  tryGetMetadata<MINT32>(rEnqueData.mpIMetaApp,
      MTK_CONTROL_CAPTURE_PROCESS_RAW_ENABLE, iAPRawType);
  if (isRawIn && (iAPRawType <= 0) &&
      infmt == outfmt && rEnqueData.mTaskId != TASK_OFFLINE_AFDGN &&
      rEnqueData.mTaskId != TASK_OFFLINE_AFLSC) {
    MY_LOGD("bdirectRawBufCopy is setting to MTRUE, skip setP2ISP");
    return MTRUE;
  }
  return MFALSE;
}


mcam::IImageBuffer* IEnqueISPWorker::acquireTNCSOBuffer(bool isMainCam) {
  std::shared_ptr<CaptureFeatureNodeRequest> pNodeRequest =
      mInfo->mpNodeRequest;
  std::shared_ptr<P2ANode::RequestHolder> pHolder = mInfo->pHolder;
  mcam::IImageBuffer* pTNCS_Buf = nullptr;
  P2ANode* pNode = mInfo->mNode;
  BufferID_T uOBufTNC = NULL_BUFFER;
  if (isMainCam) {
    uOBufTNC = pNodeRequest->mapBufferID(TID_MAN_TNCS, OUTPUT);
  } else {
    uOBufTNC = pNodeRequest->mapBufferID(TID_SUB_TNCS, OUTPUT);
  }

  if (uOBufTNC != NULL_BUFFER) {
    pTNCS_Buf = pNodeRequest->acquireBuffer(uOBufTNC);
  } else {
    MSize p2StatSize =
        MSize(ISPHalUtility::getTuningSize(ISPHalUtility::Imgsys_Stat), 1);
    std::shared_ptr<IIBuffer> pWorkingBuffer =
        pNode->mpBufferPool->getImageBuffer(p2StatSize, eImgFmt_BLOB);
    pTNCS_Buf = pWorkingBuffer->getBufPtr();
    pHolder->mpBuffers.push_back(pWorkingBuffer);
  }
  return pTNCS_Buf;
}

MBOOL
IEnqueISPWorker::checkHasYUVOutput(
    std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq) {
  // check if there is any output in request
  MBOOL hasYUVOutput = MFALSE;
  TypeID_T typeId;
  for (typeId = TID_YUV_START; typeId < TID_OTHER; typeId++) {
    BufferID_T bufId = pNodeReq->mapBufferID(typeId, OUTPUT);
    if (bufId == NULL_BUFFER)
      continue;

    mcam::IImageBuffer* pBuf = pNodeReq->acquireBuffer(bufId);
    if (pBuf != NULL) {
      MY_LOGI("request has yuv output. type:%d, buf:%d", typeId, bufId);
      hasYUVOutput = MTRUE;
      break;
    }
  }
  return hasYUVOutput;
}

// copy buffer by using cpu
MERROR
IEnqueISPWorker::directBufCopy(const mcam::IImageBuffer* pSrcBuf,
                               mcam::IImageBuffer* pDstBuf,
                               std::shared_ptr<ImgParams>& rParams) {
  CAM_TRACE_BEGIN("p2a:directBufCopy");
  if (pSrcBuf->getBufSizeInBytes(0) > pDstBuf->getBufSizeInBytes(0)) {
    MY_LOGE(
        "directBufCopy fail due to source buffer larger than destination, "
        "pSrcBuf/pDstBuf: %zu/%zu",
        pSrcBuf->getBufSizeInBytes(0), pDstBuf->getBufSizeInBytes(0));
    this->onP2FailedCallback(rParams);
    CAM_TRACE_END();
    return CAP_BAD_VALUE;
  }
  size_t src_stride = pSrcBuf->getBufStridesInBytes(0);
  size_t dst_stride = pDstBuf->getBufStridesInBytes(0);
  MY_LOGD("directBufCopy start, pSrcBuf/stride: %p/%zu, pDstBuf/strid: %p/%zu",
          pSrcBuf, src_stride, pDstBuf, dst_stride);
  if (src_stride == dst_stride) {
    memcpy(reinterpret_cast<void*>(pDstBuf->getBufVA(0)),
           reinterpret_cast<void*>(pSrcBuf->getBufVA(0)),
           pSrcBuf->getBufSizeInBytes(0));
  } else {
    char* psrcBufferVa = reinterpret_cast<char*>(pSrcBuf->getBufVA(0));
    char* pdstBufferVa = reinterpret_cast<char*>(pDstBuf->getBufVA(0));
    for (int i = 0; i < pSrcBuf->getImgSize().h; i++) {
      memcpy(reinterpret_cast<void*>(pdstBufferVa + i * dst_stride),
             reinterpret_cast<void*>(psrcBufferVa + i * src_stride),
             src_stride);
    }
  }
  pDstBuf->syncCache(mcam::eCACHECTRL_FLUSH);
  MY_LOGD("directBufCopy finished");
  this->onP2SuccessCallback(rParams);
  CAM_TRACE_END();
  return CAP_OK;
}

void
IEnqueISPWorker::prepareEnqueData(std::shared_ptr<P2EnqueData>& pEnqueData,
                                  bool isMainCam) {
  P2EnqueData& rEnqueData = *pEnqueData.get();
  if (isMainCam) {
    rEnqueData.mpIMetaDynamic = mInfo->mpIMetaDynamic;
    rEnqueData.mpIMetaHal = mInfo->mpIMetaHal;
    rEnqueData.mpOMetaApp = mInfo->mpOMetaApp;
    rEnqueData.mpOMetaHal = mInfo->mpOMetaHal;
    rEnqueData.mSensorId = mInfo->mSensorId;
  } else {
    rEnqueData.mpIMetaDynamic = mInfo->mpIMetaDynamic2;
    rEnqueData.mpIMetaHal = mInfo->mpIMetaHal2;
    rEnqueData.mSensorId = mInfo->mSubSensorId;
  }
  rEnqueData.mpHolder = mInfo->pHolder;
  rEnqueData.mpIMetaApp = mInfo->mpIMetaApp;
  rEnqueData.mEnableVSDoF = mInfo->isVsdof;
  rEnqueData.mEnableZoom = mInfo->isZoom;
  rEnqueData.mUniqueKey = mInfo->mUniqueKey;
  rEnqueData.mRequestNo = mInfo->mRequestNo;
  rEnqueData.mFrameNo = mInfo->mFrameNo;
  rEnqueData.mNodeId = mInfo->mNodeId;
  rEnqueData.mYuvRep = mInfo->isYuvRep;
  rEnqueData.mRgbwIn = mInfo->isRgbwIn;
  rEnqueData.mTimeSharing = USING_TIME_SHARING;
  rEnqueData.mAiSegFlow = mInfo->mAiSegFlow;
  rEnqueData.mSubAiSegFlow = mInfo->mSubAiSegFlow;
  rEnqueData.mTypeId = mInfo->mInFullRawTypeId;
}

MVOID
IEnqueISPWorker::addDebugBuffer(std::shared_ptr<P2EnqueData>& pEnqueData) {
  P2ANode* pNode = mInfo->mNode;
  std::shared_ptr<P2ANode::RequestHolder>& pHolder = mInfo->pHolder;
  mcam::IImageBuffer* pSrcBuf = (pEnqueData->mTIMGI.mpBuf != nullptr)
                              ? pEnqueData->mTIMGI.mpBuf
                              : (pEnqueData->mIMGI.mpBuf != nullptr)
                                ? pEnqueData->mIMGI.mpBuf
                                : pEnqueData->mPIMGI.mpBuf;
  const MSize& rSize = pSrcBuf->getImgSize();
  {
    // Debug: Dump IMG3O
    DumpData dumpData = DumpData(eModule::kIMG3O,
                                 pEnqueData->mStage,
                                 pEnqueData->mSensorId);
    MBOOL dumpIMG3O =
            CaptureNddProvider::checkDumpEnable(PIPE_CLASS_TAG,
                                               *pEnqueData->mpIMetaHal,
                                               dumpData);
    if ((pNode->mDumpControl.mDumpImg3o || dumpIMG3O) &&
        pEnqueData->mIMG3O.mpBuf == NULL) {
      MUINT32 img3oFormat = eImgFmt_MTK_YUV_P010;
      MUINT32 img3oAlign = 16;
      std::shared_ptr<IIBuffer> pDebugBuffer =
          pNode->mpBufferPool->getImageBuffer(
              rSize, img3oFormat, mInfo->mColorSpace, MSize(img3oAlign, 1));
      pHolder->mpBuffers.push_back(pDebugBuffer);
      pEnqueData->mIMG3O.mpBuf = pDebugBuffer->getBufPtr();
    }
  }
}

MBOOL
IEnqueISPWorker::copyBuffers(EnquePackage* pPackage) {
  P2EnqueData& rData = *pPackage->mpEnqueData.back().get();
  MINT32 requestNo = rData.mRequestNo;
  MINT32 frameNo = rData.mFrameNo;
  MINT32 sensorId = rData.mSensorId;
  NodeID_T nodeId = rData.mNodeId;
  CAM_TRACE_FMT_BEGIN("p2a:copy|r%df%ds%d", requestNo, frameNo, sensorId);
  MY_LOGD("(%d) +, R/F/S Num: %d/%d/%d", nodeId, requestNo, frameNo, sensorId);

  mcam::IImageBuffer* pSource1 = rData.mCopy1.mpSource;
  mcam::IImageBuffer* pSource2 = rData.mCopy2.mpSource;
  mcam::IImageBuffer* pCopy1 = rData.mCopy1.mpBuf;
  mcam::IImageBuffer* pCopy2 = rData.mCopy2.mpBuf;
  MUINT32 uTrans1 = rData.mCopy1.mSourceTrans;
  MUINT32 uTrans2 = rData.mCopy2.mSourceTrans;
  MRect& rCrop1 = rData.mCopy1.mSourceCrop;
  MRect& rCrop2 = rData.mCopy2.mSourceCrop;
  MBOOL hasCopy2 = pCopy2 != NULL;
  MBOOL hasSameSrc = hasCopy2 ? pSource1 == pSource2 : MFALSE;

  if (pSource1 == NULL || pCopy1 == NULL) {
    MY_LOGE("should have source1 & copy1 buffer here. src:%p, dst:%p", pSource1,
            pCopy1);
    return MFALSE;
  }

  if (hasCopy2 && pSource2 == NULL) {
    MY_LOGE("should have source2 buffer here. src:%p", pSource1);
    return MFALSE;
  }

  std::ostringstream oss;

  auto InputLog = [&](const char* sPort, mcam::IImageBuffer* pBuf) mutable {
    oss << "Sensor(" << rData.mSensorId << ") Resized(" << rData.mResized
        << ") R/F Num: " << requestNo << '/' << frameNo;
    oss << ", Copy: " << sPort << " Fmt(" << std::hex << std::showbase
        << pBuf->getImgFormat() << ") Size(" << std::dec;
    oss << pBuf->getImgSize().w << 'x' << pBuf->getImgSize().h << ") VA(";
    oss << std::hex << std::showbase << pBuf->getBufVA(0) << ')' << std::dec;
  };

  auto OutputLog = [&](const char* sPort, MDPOutput& rOut) mutable {
    oss << ", " << sPort << " Rot(" << rOut.mSourceTrans << ") Crop("
        << rOut.mSourceCrop.p.x << ',' << rOut.mSourceCrop.p.y << ")(";
    oss << rOut.mSourceCrop.s.w << 'x' << rOut.mSourceCrop.s.h << ") Size("
        << rOut.mpBuf->getImgSize().w << 'x' << rOut.mpBuf->getImgSize().h;
    oss << ") VA(" << std::hex << std::showbase << rOut.mpBuf->getBufVA(0)
        << ')' << std::dec;
  };

  InputLog("SRC1", pSource1);
  OutputLog("COPY1", rData.mCopy1);

  if (hasCopy2) {
    if (!hasSameSrc) {
      MY_LOGD("%s", oss.str().c_str());
      oss.str("");
      InputLog("SRC2", pSource2);
    }
    OutputLog("COPY2", rData.mCopy2);
  }
  MY_LOGD("%s", oss.str().c_str());

  // use IImageTransform to handle image cropping
  std::unique_ptr<IImageTransform, std::function<void(IImageTransform*)>>
  transform(
      IImageTransform::createInstance(PIPE_CLASS_TAG, pPackage->miSensorIdx,
                                      IImageTransform::OPMode_DisableWPE),
      [](IImageTransform* p) {
        if (p)
          p->destroyInstance();
      });

  if (transform.get() == NULL) {
    MY_LOGE("IImageTransform is NULL, cannot generate output");
    return MFALSE;
  }

  MBOOL ret = MTRUE;
  IImageTransform::DumpInfos info = IImageTransform::DumpInfos();
  info.FrameNo   = static_cast<MUINT32>(frameNo);
  info.RequestNo = static_cast<MUINT32>(requestNo);
  info.Timestamp = rData.mUniqueKey;
  info.SensorId  = sensorId;
  info.Stage     = rData.mStage;
  info.HalMeta   = rData.mpIMetaHal;
  transform->setDumpInfo(info);
  ret = transform->execute(pSource1, pCopy1, (hasSameSrc) ? pCopy2 : nullptr,
                           rCrop1, (hasSameSrc) ? rCrop2 : MRect(), uTrans1,
                           (hasSameSrc) ? uTrans2 : 0, 3000, rData.mStage,
                           pPackage->mbNeedToDump);

  if (!ret) {
    MY_LOGE("fail to do image transform: first round");
    return MFALSE;
  }

  if (hasCopy2 && !hasSameSrc) {
    ret = transform->execute(pSource2, pCopy2, nullptr, rCrop2, MRect(),
                             uTrans2, 0, 3000, rData.mStage,
                             pPackage->mbNeedToDump);

    if (!ret) {
      MY_LOGE("fail to do image transform: second round");
      return MFALSE;
    }
  }

  {
    auto DumpOutBuffer = [&](P2Output output = {},
                             eModule port = eModule::kDEBUGPORT,
                             MBOOL bLoadIn = MFALSE) -> MVOID {
      if (output.mpBuf == nullptr)
        return;

      DumpData dumpData = DumpData(port, rData.mStage, rData.mSensorId);
      dumpData.mIsMainImg = output.mIsMainImage;
      dumpData.mDebugStr = "copyPort";
      CaptureNddProvider::dump(
          PIPE_CLASS_TAG, *rData.mpIMetaHal, output.mpBuf, dumpData);
    };

    DumpOutBuffer(rData.mCopy1, eModule::kWDMAO);
    DumpOutBuffer(rData.mCopy2, eModule::kWROTO);
  }
  // Legacy Standard case dump
  if (rData.mDebugDump) {
    TuningUtils::FILE_DUMP_NAMING_HINT hint;
    hint.UniqueKey = rData.mUniqueKey;
    hint.RequestNo = rData.mRequestNo;
    hint.FrameNo = rData.mFrameNo;

    extract_by_SensorOpenId(&hint, sensorId);
    std::string str;

    if (rData.mRound > 1) {
        if (str.length() != 0)
            str += "-";

        str += std::to_string(rData.mRound);
    }
    str += "-copyPort";

    const char* pStr = str.c_str();
    LegacyDump::DumpYuvBuffer(
      rData.mCopy1.mpBuf, TuningUtils::YUV_PORT_WDMAO, hint, pStr);
    LegacyDump::DumpYuvBuffer(
      rData.mCopy2.mpBuf, TuningUtils::YUV_PORT_WROTO, hint, pStr);
  }

  CAM_TRACE_FMT_END();
  MY_LOGD("(%d) -, R/F Num: %d/%d", nodeId, requestNo, frameNo);
  return MTRUE;
}

IEnqueISPWorker::EnquePackage::~EnquePackage() {}

IEnqueISPWorker::FrameEnquePackage::~FrameEnquePackage() {}

MVOID
IEnqueISPWorker::updateSensorCropRegion(RequestPtr& pRequest,
                                        MRect cropRegion) {
  const MINT32 requestNo = pRequest->getRequestNo();
  const MINT32 frameNo = pRequest->getFrameNo();
  const MINT32 sensorId = pRequest->getMainSensorIndex();
  MetadataID_T metaId = MID_MAN_OUT_APP;
  std::shared_ptr<MetadataHandle> metaPtr = pRequest->getMetadata(metaId);
  IMetadata* pMetaPtr = (metaPtr != nullptr) ? metaPtr->native() : nullptr;
  if (pMetaPtr == nullptr) {
    MY_LOGW("failed to get meta, R/F/S Num: %d/%d/%d, metaId:%d", requestNo,
            frameNo, sensorId, metaId);
    return;
  }

  auto updateCropRegion = [&](IMetadata::IEntry& entry, IMetadata* meta) {
    entry.push_back(cropRegion.p.x, Type2Type<MINT32>());
    entry.push_back(cropRegion.p.y, Type2Type<MINT32>());
    entry.push_back(cropRegion.s.w, Type2Type<MINT32>());
    entry.push_back(cropRegion.s.h, Type2Type<MINT32>());
    meta->update(entry.tag(), entry);
  };

  IMetadata::IEntry sensorCropRegionEntry(MTK_MULTI_CAM_SENSOR_CROP_REGION);
  updateCropRegion(sensorCropRegionEntry, pMetaPtr);
  MY_LOGD(
      "update sensor crop region, R/F Num: %d/%d, sensorIndex:%d, metaId:%d, "
      "region:(%d, %d)x(%d, %d)",
      requestNo, frameNo, sensorId, metaId, cropRegion.p.x, cropRegion.p.y,
      cropRegion.s.w, cropRegion.s.h);
}

MBOOL
IEnqueISPWorker::getCropRegion(
    std::shared_ptr<P2EnqueData>& pEnqueData,
    std::shared_ptr<CropCalculator::Factor> pFactor) {
  P2EnqueData& enqueData = *pEnqueData.get();
  RequestPtr pRequest = mInfo->mpRequest;
  mcam::IImageBuffer* pInputBuf = (enqueData.mTIMGI.mpBuf != nullptr)
                              ? enqueData.mTIMGI.mpBuf
                              : (enqueData.mIMGI.mpBuf != nullptr)
                                ? enqueData.mIMGI.mpBuf
                                : enqueData.mPIMGI.mpBuf;
  const MSize& rImgiSize = pInputBuf->getImgSize();
  P2ANode* pNode = mInfo->mNode;
  std::shared_ptr<CropCalculator> pCropCalculator = pNode->mpCropCalculator;

  if (enqueData.mWDMAO.mHasCrop || enqueData.mWROTO.mHasCrop ||
      enqueData.mIMG2O.mHasCrop || enqueData.mCopy1.mHasCrop ||
      enqueData.mCopy2.mHasCrop) {
    pFactor = pCropCalculator->getFactor(enqueData.mpIMetaApp,
        enqueData.mpIMetaHal, enqueData.mSensorId);
    if (pFactor == nullptr) {
      MY_LOGE("can not get crop factor");
      return MFALSE;
    }

    if (enqueData.mpOMetaApp != NULL) {
      MRect cropRegion = pFactor->mActiveCrop;
      if (pFactor->mEnableEis) {
        cropRegion.p.x += pFactor->mActiveEisMv.p.x;
        cropRegion.p.y += pFactor->mActiveEisMv.p.y;
      }
      // Update crop region to output app metadata
      trySetMetadata<MRect>(enqueData.mpOMetaApp, MTK_SCALER_CROP_REGION,
                            cropRegion);
    }
  }

  auto GetCropRegion = [&](const char* sPort, P2Output& rOut,
                           mcam::IImageBuffer* pImg) mutable {
    if (pImg == NULL)
      return;
    if (rOut.mHasCrop) {
      bool isSourceCropped = false;
      MRect srcCropRegion(MPoint(0, 0), MSize(0, 0));
      MSize cropSize = pImg->getImgSize();

      if (enqueData.mpIMetaApp != NULL) {
        IMetadata::IEntry entry =
          enqueData.mpIMetaApp->entryFor(MTK_CONTROL_CAPTURE_REPROCESS_CROP);

        if (!entry.isEmpty()) {
          srcCropRegion.p.x = entry.itemAt(0, Type2Type<int32_t>());
          srcCropRegion.p.y = entry.itemAt(1, Type2Type<int32_t>());
          srcCropRegion.s.w = entry.itemAt(2, Type2Type<int32_t>());
          srcCropRegion.s.h = entry.itemAt(3, Type2Type<int32_t>());
          isSourceCropped = true;
          MY_LOGD_IF(pNode->mLogLevel, "set cropRegion from srcCrop tag");
        }
      }

      // Pass if already have
      if (!rOut.mCropRegion.s) {
        MINT32 isEnableEisCacheCrop =
            NSCam::Utils::Properties::property_get_int32(
            "vendor.debug.camera.capture.eisCrop.enable", 1);
        MRect eisCropRegion = (isEnableEisCacheCrop && !mInfo->isYuvRep) ?
            getCropFromEisCache(enqueData) : MRect {};

        if (rOut.mTrans & eTransform_ROT_90)
          std::swap(cropSize.w, cropSize.h);
        /***REFACTOR NOTES: use different name: CropCalculator::evaluate, this
         * is totally differnt function, cannot use same name which is too
         * confuse, THIS IS FUNTION OVERLPOADING MISUSAGE **/
        if (pRequest->hasParameter(PID_IGNORE_CROP)) {
          CropCalculator::evaluate(rImgiSize, cropSize, rOut.mCropRegion);
        } else if (isSourceCropped) {
          CropCalculator::evaluate(
              rImgiSize, cropSize, srcCropRegion, rOut.mCropRegion);
        } else if (isEnableEisCacheCrop && eisCropRegion != MRect {} &&
            rOut.mTypeId == TID_POSTVIEW &&
            checkRatioEqualEisCrop(eisCropRegion, cropSize)) {
          // refine the eisCropRegion in case that imgiSize != tgSize
          MSize tgSize {};
          tryGetMetadata<MSize>(enqueData.mpIMetaHal,
              MTK_HAL_REQUEST_SENSOR_SIZE, tgSize);
          if (tgSize.w != 0 && tgSize.h != 0) {
            CropCalculator::refineSize(tgSize, mInfo->mInMainFullSize,
                eisCropRegion);
          }

          MY_LOGD("BufType(%s): isRefineEisCrop(%d), eisCrop(%d,%d)(%dx%d), "
              "TG Size(%dx%d)", TypeID2Name(rOut.mTypeId), tgSize != MSize{},
              eisCropRegion.p.x, eisCropRegion.p.y, eisCropRegion.s.w,
              eisCropRegion.s.h, tgSize.w, tgSize.h);

          CropCalculator::evaluate(mInfo->mInMainFullSize, cropSize,
              eisCropRegion, rOut.mCropRegion);
        } else if (pRequest->hasParameter(PID_REPROCESSING)) {
          srcCropRegion = MRect(rImgiSize.w, rImgiSize.h);
          CropCalculator::evaluate(
              rImgiSize, cropSize, srcCropRegion, rOut.mCropRegion);
        } else {
          pCropCalculator->evaluate(pFactor, cropSize, rOut.mCropRegion,
                                    enqueData.mResized, MTRUE);
        }
      }

      if (rOut.mSrcRelatedCrop) {
        MSize fullSize = mInfo->mInMainFullSize;
        if (isSourceCropped) {
          CropCalculator::evaluate(
              fullSize, cropSize, srcCropRegion, rOut.mCropRegion);
        }
        CropCalculator::refineSize(fullSize, rImgiSize, rOut.mCropRegion);
      }
    } else {
      if (!rOut.mCropRegion.s) {
        rOut.mCropRegion = MRect(rImgiSize.w, rImgiSize.h);
      }
    }

    // output buffer no need to fulfill
    MBOOL isSetNoMargin = MTRUE;
    if (enqueData.mpIMetaApp != NULL) {
      tryGetMetadata<MINT32>(enqueData.mpIMetaApp,
                             MTK_CONTROL_CAPTURE_YUV_NO_MARGIN, isSetNoMargin);
    }
    if ((!isSetNoMargin || mInfo->isForceMargin) &&
        pRequest->isTargetBuffer(rOut.mBufId)) {
      MY_LOGD(
          "buffer Id(%d) is target buffer, setNoMargin(%d), forceMargin(%d)",
          rOut.mBufId, isSetNoMargin, mInfo->isForceMargin);
      MSize cropSize = rOut.mCropRegion.s;
      if (rOut.mTrans & eTransform_ROT_90) {
        std::swap(cropSize.w, cropSize.h);
      }
      enqueData.mpHolder->mpHolders.push_back(
          IHolder::createResizerInstance(pImg, cropSize));

      updateSensorCropRegion(pRequest, rOut.mCropRegion);
    }

    MY_LOGD("%s Rot(%d) Crop(%d,%d)(%dx%d) Size(%dx%d) VA(%#" PRIxPTR ") "
            "Format(%x) BufType(%s) ColorSpace(%d)",
            sPort, rOut.mTrans, rOut.mCropRegion.p.x, rOut.mCropRegion.p.y,
            rOut.mCropRegion.s.w, rOut.mCropRegion.s.h, pImg->getImgSize().w,
            pImg->getImgSize().h, pImg->getBufVA(0),
            pImg->getImgFormat(), TypeID2Name(rOut.mTypeId),
            pImg->getColorSpace());
  };

  GetCropRegion("TYUVO", enqueData.mTYUVO, enqueData.mTYUVO.mpBuf);
  GetCropRegion("TYUV2O", enqueData.mTYUV2O, enqueData.mTYUV2O.mpBuf);
  GetCropRegion("TYUV3O", enqueData.mTYUV3O, enqueData.mTYUV3O.mpBuf);
  GetCropRegion("TYUV4O", enqueData.mTYUV4O, enqueData.mTYUV4O.mpBuf);
  GetCropRegion("TYUV5O", enqueData.mTYUV5O, enqueData.mTYUV5O.mpBuf);
  GetCropRegion("TNCSO", enqueData.mTNCSO, enqueData.mTNCSO.mpBuf);
  GetCropRegion("WDMAO", enqueData.mWDMAO, enqueData.mWDMAO.mpBuf);
  GetCropRegion("WROTO", enqueData.mWROTO, enqueData.mWROTO.mpBuf);
  GetCropRegion("IMG2O", enqueData.mIMG2O, enqueData.mIMG2O.mpBuf);
  GetCropRegion("IMG3O", enqueData.mIMG3O, enqueData.mIMG3O.mpBuf);
  GetCropRegion("TIMGO", enqueData.mTIMGO, enqueData.mTIMGO.mpBuf);
  GetCropRegion("COPY1", enqueData.mCopy1, enqueData.mCopy1.mpBuf);
  GetCropRegion("COPY2", enqueData.mCopy2, enqueData.mCopy2.mpBuf);

  return MTRUE;
}

MBOOL
IEnqueISPWorker::createImgParams(
    EnquePackage* pPackage,
    std::map<int, std::shared_ptr<IIBuffer>>& tuningBufP2,
    std::shared_ptr<ImgParams>& imgParams) {
  P2ANode* pNode = mInfo->mNode;
  bool isMainCam = isMainCamTask(mTaskId);
  MUINT32 scaleLayer = isMainCam ? mInfo->mScaleLayer : mInfo->mSubScaleLayer;
  for (size_t n = 0; n < pPackage->mpEnqueData.size(); n++) {
    std::shared_ptr<P2EnqueData>& pEnqueData = pPackage->mpEnqueData.at(n);
    P2EnqueData& enqueData = *pEnqueData.get();

    // read data for online-device tuning
    if (enqueData.mDebugLoadIn) {
      onDeviceTuning(pEnqueData);
    }

    // ImgParams generate
    ImgParamsGenerator imgParamsGen =
        ImgParamsGenerator(NSImgStream::IMG_SCENARIO_NORMAL);

    // add inputs
    auto AddInput = [&](NSImgStream::IMG_PORT port, P2Input& in,
                        bool setResizeRatio = false ) {
      if (in.mpBuf != nullptr)
        imgParamsGen.addInput(port, in.mpBuf, setResizeRatio);
    };

    AddInput(NSImgStream::IMG_PORT_TIMGI, enqueData.mTIMGI);
    AddInput(NSImgStream::IMG_PORT_TUFDI, enqueData.mTIMGWI);
    AddInput(NSImgStream::IMG_PORT_IMGI, enqueData.mIMGI);
    AddInput(NSImgStream::IMG_PORT_PIMGI, enqueData.mPIMGI);
    AddInput(NSImgStream::IMG_PORT_REC_DSI, enqueData.mRECDSI, true);
    AddInput(NSImgStream::IMG_PORT_CSMCI, enqueData.mCSMCI);
    AddInput(NSImgStream::IMG_PORT_CSMCSI, enqueData.mCSMCSI);
    AddInput(NSImgStream::IMG_PORT_SNRCSI, enqueData.mSNRCSI);
    AddInput(NSImgStream::IMG_PORT_EECSI, enqueData.mEECSI);

    if (tuningBufP2.find(n) != tuningBufP2.end()) {
      imgParamsGen.addInput(NSImgStream::IMG_PORT_METAI,
                            tuningBufP2.at(n)->getBufPtr());

      if (enqueData.mDebugLoadIn) {
        // for bit-true, check lsc table/snr map address is correctly passed
        mtk_img_uapi_meta_raw_stats_cfg* metai =
            reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                tuningBufP2.at(n)->getBufPtr()->getBufVA(0));
        MY_LOGD(
            "tuningBuf FD:%d addr:%p, lsc table offset:%d, snr map offset:%d",
            tuningBufP2.at(n)->getBufPtr()->getPlaneFD(0),
            reinterpret_cast<void*>(metai),
            metai->lsc_param.lsci_buf.offset,
            metai->snr_param.snri_buf.offset);
      }
    }

    // add outputs
    auto AddOutput = [&](NSImgStream::IMG_PORT port, P2Output& o,
                         bool setResizeRatio = false) {
      if (o.mpBuf != nullptr)
        imgParamsGen.addOutput(port, o.mpBuf, o.mCropRegion, o.mTrans,
                               setResizeRatio);
    };

    AddOutput(NSImgStream::IMG_PORT_TYUVO, enqueData.mTYUVO);
    AddOutput(NSImgStream::IMG_PORT_TYUV2O, enqueData.mTYUV2O, true);
    AddOutput(NSImgStream::IMG_PORT_TYUV3O, enqueData.mTYUV3O, true);
    AddOutput(NSImgStream::IMG_PORT_TYUV4O, enqueData.mTYUV4O, true);
    AddOutput(NSImgStream::IMG_PORT_TYUV5O, enqueData.mTYUV5O, true);
    AddOutput(NSImgStream::IMG_PORT_IMGSTATO, enqueData.mTNCSO);
    AddOutput(NSImgStream::IMG_PORT_IMG2O, enqueData.mIMG2O);
    AddOutput(NSImgStream::IMG_PORT_IMG3O, enqueData.mIMG3O);
    AddOutput(NSImgStream::IMG_PORT_WROTO, enqueData.mWROTO);
    AddOutput(NSImgStream::IMG_PORT_WDMAO, enqueData.mWDMAO);
    AddOutput(NSImgStream::IMG_PORT_TIMGO, enqueData.mTIMGO);
    AddOutput(NSImgStream::IMG_PORT_CSMCSO, enqueData.mCSMCSO);

    if (enqueData.mScaleIndex != UINT_MAX) {
      imgParamsGen.addExtraParam(
          NSImgStream::IMG_EXTRA_PARAM_ID_DIP_MULTISCALE_INFO,
          ExtraParamStruct{
              .mMutiScaleInfo.mScaleRatio = NSImgStream::IMG_MULTI_SCALE_DOWN4,
              .mMutiScaleInfo.mScaleIdx = enqueData.mScaleIndex,
              .mMutiScaleInfo.mScaleTotal = scaleLayer});
    }

    if (enqueData.mWDMAO.mpBuf != nullptr ||
        enqueData.mWROTO.mpBuf != nullptr) {
      imgParamsGen.addExtraParam(
          NSImgStream::IMG_EXTRA_PARAM_ID_PQ_PORT_INFO,
          ExtraParamStruct{
              .mPQPortInfo.mWdmaoPQIdx = static_cast<MUINT32>(WDMAO_SID),
              .mPQPortInfo.mWdmaoUserString = (enqueData.mWDMAO.mIsMainImage)?
                                                  EIGHTCC("MainImg").u64():0,
              .mPQPortInfo.mWrotoPQIdx = static_cast<MUINT32>(WROTO_SID),
              .mPQPortInfo.mWrotoUserString = (enqueData.mWROTO.mIsMainImage)?
                                                  EIGHTCC("MainImg").u64():0});
      MY_LOGD("set PQ_PORT_INFO ExtraParam: mWdmaoPQIdx(%d) mWrotoPQIdx(%d)",
                                                          WDMAO_SID, WROTO_SID);
    }

    if (enqueData.mTIMGO.mpBuf != nullptr &&
        enqueData.mStage == EStage_TR_W) {
      imgParamsGen.setPortSel(NSImgStream::IMG_PORT_TIMGO,
                              NSImgStream::IMG_OUTPUT_SEL_TIMGO_AFTER_DM);
    }

    // Handle TIMGI high bits raw in
    if (enqueData.mTIMGI.mpBuf &&
        enqueData.mTIMGI.mpBuf->getImgFormat() == eImgFmt_BAYER16_UNPAK) {
      if (enqueData.mStage == EStage_TR_R2Y) {
        bool hasAINR =
            enqueData.mpHolder->mpRequest->hasFeature(FID_AINR);
        bool hasAIHDR =
            enqueData.mpHolder->mpRequest->hasFeature(FID_AIHDR);

        int64_t feature_hint = EFeature_Capture_default;
        tryGetMetadata<MINT64>(enqueData.mpIMetaHal,
            MTK_TUNING_FEATURE_CAPTURE_HINT, feature_hint);
        bool hasAISHUTTER2_LDR =
            ((feature_hint == EFeature_Capture_aimotion_unblur_ldr) ||
             (feature_hint == EFeature_Capture_aimotion_unblur_ldr_aifr));
        bool hasAISHUTTER2_HDR =
            ((feature_hint == EFeature_Capture_aimotion_unblur_hdr) ||
             (feature_hint == EFeature_Capture_aimotion_unblur_hdr_aifr));

        if (hasAINR || hasAISHUTTER2_LDR) {
          // set AINR 16b R2Y, TIMGO before DGN in
          MY_LOGD("AINR 16b R2Y set DGN in");
          imgParamsGen.setPortSel(
              NSImgStream::IMG_PORT_TIMGI,
              NSImgStream::IMG_INPUT_SEL_PRC_RAW_I_1);
        } else if (hasAIHDR || hasAISHUTTER2_HDR) {
          // set AIHDR/AISHUTTER2 16b R2Y, TIMGO before LSC in
          MY_LOGD("AIHDR 16b R2Y set LSC in");
          imgParamsGen.setPortSel(
              NSImgStream::IMG_PORT_TIMGI,
              NSImgStream::IMG_INPUT_SEL_PRC_RAW_I_2);
        }
      }
    }

    // add notify synctoken if it is not empty
    if (!enqueData.notifyTokenList.empty()) {
      imgParamsGen.setNotifyToken(enqueData.notifyTokenList);
    }

    // add wait synctoken if it is not empty
    if (!enqueData.waitTokenList.empty()) {
      imgParamsGen.setWaitToken(enqueData.waitTokenList);
    }

    if (enqueData.mTIMGO.mpBuf != nullptr && !pNode->mDumpControl.mDumpTimgo) {
      // check the current RAW type got from P1
      MINT32 iP2RawType = -1;
      tryGetMetadata<MINT32>(enqueData.mpIMetaHal, MTK_ISP_P2_PROCESSED_RAW,
                            iP2RawType);
      MINT32 iAPRawType = -1;
      tryGetMetadata<MINT32>(enqueData.mpIMetaApp,
                            MTK_CONTROL_CAPTURE_PROCESS_RAW_ENABLE, iAPRawType);
      // exclude the case that pTIMGO is set by dump debug TIMGO,
      // which tuning setiing should not be changed.
      MINT fmt = enqueData.mTIMGO.mpBuf->getImgFormat();
      if (isHalRawFormat((EImageFormat)fmt)) {
        // this case should not be occurred
        if (iP2RawType == 1 && iAPRawType == 0) {
          CAM_ULOGM_FATAL(
              "wrong APPMeta MTK_CONTROL_CAPTURE_PROCESS_RAW_ENABLE might be "
              "used ");
        } else if (iAPRawType > 0) {  // processed raw is needed
          trySetMetadata<MINT32>(enqueData.mpOMetaHal, MTK_ISPHAL_IMGO_TYPE, 0);
          // reset MTK_ISP_P2_PROCESSED_RAW to 0 after setP2ISP
          trySetMetadata<MINT32>(enqueData.mpIMetaHal, MTK_ISP_P2_PROCESSED_RAW,
                                 0);
          MY_LOGD("P2ANode output processed raw");
        } else {  // pure raw
          MY_LOGD("P2ANode output pure raw");
        }
      } else {
        MY_LOGE("nonRaw format(%x) is set", fmt);
      }
    }

    // CS NR/EE
    if (enqueData.mSNRCSI.mpBuf != nullptr) {
      enqueData.mSNRCSI.mpBuf->syncCache(mcam::eCACHECTRL_FLUSH);
      MY_LOGD("Cache flush: SNRCSI");
    }
    if (enqueData.mEECSI.mpBuf != nullptr) {
      enqueData.mEECSI.mpBuf->syncCache(mcam::eCACHECTRL_FLUSH);
      MY_LOGD("Cache flush: EECSI");
    }

    ImgParamsGenerator::FrameInfo info = {
        .FrameNo   = static_cast<MUINT32>(enqueData.mFrameNo),
        .RequestNo = static_cast<MUINT32>(enqueData.mRequestNo),
        .UniqueKey = enqueData.mUniqueKey,
        .SensorId  = enqueData.mSensorId,
        .Stage     = enqueData.mStage,
        .HalMeta   = enqueData.mpIMetaHal,
        .SensorExp = getSensorExp(enqueData)};
    auto dumpFlag =
        pPackage->mbNeedToDump ? DUMP_FEATURE_CAPTURE : DUMP_FEATURE_OFF;
    imgParamsGen.setInfo(info, dumpFlag);
    auto ret = imgParamsGen.generate(imgParams);
    if (!ret)
      return false;
    // frame param early callback
    if (enqueData.mWDMAO.mEarlyRelease &&
        (enqueData.mStage == EStage_P2_MS_F1 ||
         enqueData.mStage == EStage_P2_MS_F1_H)) {
      RequestPtr& pRequest = mInfo->mpRequest;
      FrameEnquePackage* package = new FrameEnquePackage();

      package->mpEnqueData = pEnqueData;
      package->mpNode = pNode;
      package->miSensorIdx = enqueData.mSensorId;
      package->mbNeedToDump = pNode->needToDump(pRequest);

      auto& frameParam = imgParams->mvFrameParams.back();

      frameParam.mpCookie = reinterpret_cast<MVOID*>(package);
      frameParam.mpfnCallback = onP2EarlyCallback;
    }
  }

  return true;
}

MVOID
IEnqueISPWorker::unpackRawBuffer(mcam::IImageBuffer* pInPackBuf,
                                 mcam::IImageBuffer* pOutUnpackBuf) {
  DngOpResultInfo dngResult;
  DngOpImageInfo dngImage;

  int i4ImgWidth = pInPackBuf->getImgSize().w;
  int i4ImgHeight = pInPackBuf->getImgSize().h;
  int i4BufSize = pInPackBuf->getBufSizeInBytes(0);
  int i4ImgStride = pInPackBuf->getBufStridesInBytes(0);
  MUINT32 u4BufSize = DNGOP_BUFFER_SIZE(i4ImgWidth * 2, i4ImgHeight);

  // unpack algorithm
  MY_LOGD("Unpack +");
  MTKDngOp* pDngOp = MTKDngOp::createInstance(DRV_DNGOP_UNPACK_OBJ_SW);
  if (pDngOp == nullptr) {
    MY_LOGW("Create MTKDngOp failed");
    return;
  }
  dngImage.Width = i4ImgWidth;
  dngImage.Height = i4ImgHeight;
  dngImage.Stride_src = i4ImgStride;
  dngImage.Stride_dst = pOutUnpackBuf->getBufStridesInBytes(0);
  dngImage.BIT_NUM = 10;
  dngImage.BIT_NUM_DST = 10;
  dngImage.Buff_size = u4BufSize;
  dngImage.srcAddr = reinterpret_cast<void*>(pInPackBuf->getBufVA(0));
  dngResult.ResultAddr = reinterpret_cast<void*>(pOutUnpackBuf->getBufVA(0));
  pDngOp->DngOpMain(static_cast<void*>(&dngImage),
                    static_cast<void*>(&dngResult));
  pDngOp->destroyInstance(pDngOp);
  MY_LOGD("Unpack -");
  MY_LOGD("unpack processing. va[in]:%p, va[out]:%p", dngImage.srcAddr,
          dngResult.ResultAddr);
  MY_LOGD(
      "img size(%dx%d) src stride(%d) bufSize(%d) -> dst stride(%d) "
      "bufSize(%zu)",
      i4ImgWidth, i4ImgHeight, dngImage.Stride_src, i4BufSize,
      dngImage.Stride_dst, pOutUnpackBuf->getBufSizeInBytes(0));
}

MBOOL
IEnqueISPWorker::isCovered(P2Output& rSrc, MDPOutput& rDst) {
  if (rSrc.mpBuf == NULL || rDst.mpBuf == NULL)
    return MFALSE;

  // Ignore grey image
  MINT srcFmt = rSrc.mpBuf->getImgFormat();
  if (srcFmt == eImgFmt_Y8 ||
      isHalAfbcFormat(static_cast<EImageFormat>(srcFmt)))
    return MFALSE;

  MSize& srcCrop = rSrc.mCropRegion.s;
  MSize& dstCrop = rDst.mCropRegion.s;
// Make sure that the source FOV covers the destination FOV
#define FOV_THRES (1)
  if (srcCrop.w * (100 + FOV_THRES) < dstCrop.w * 100 ||
      srcCrop.h * (100 + FOV_THRES) < dstCrop.h * 100)
    return MFALSE;
#undef FOV_THRES

  MSize srcSize = rSrc.mpBuf->getImgSize();
  MSize dstSize = rDst.mpBuf->getImgSize();
  if (rSrc.mTrans & eTransform_ROT_90)
    std::swap(srcSize.w, srcSize.h);

  if (rDst.mTrans & eTransform_ROT_90)
    std::swap(dstSize.w, dstSize.h);

// Make sure that the source image is bigger than destination image
#define SIZE_THRES (5)
  if (srcSize.w * (100 + SIZE_THRES) < dstSize.w * 100 ||
      srcSize.h * (100 + SIZE_THRES) < dstSize.h * 100)
    return MFALSE;
#undef SIZE_THRES

  simpleTransform tranCrop2SrcBuf(rSrc.mCropRegion.p, rSrc.mCropRegion.s,
                                  srcSize);
  MRect& rCropRegion = rDst.mSourceCrop;
  rCropRegion = transform(tranCrop2SrcBuf, rDst.mCropRegion);

  // Boundary Check for FOV tolerance
  if (rCropRegion.p.x < 0)
    rCropRegion.p.x = 0;
  if (rCropRegion.p.y < 0)
    rCropRegion.p.y = 0;

  if ((rCropRegion.p.x + rCropRegion.s.w) > srcSize.w)
    rCropRegion.s.w = srcSize.w - rCropRegion.p.x;
  if ((rCropRegion.p.y + rCropRegion.s.h) > srcSize.h)
    rCropRegion.s.h = srcSize.h - rCropRegion.p.y;

  // Make 2 bytes alignment
  rCropRegion.s.w &= ~(0x1);
  rCropRegion.s.h &= ~(0x1);

  if (rSrc.mTrans & eTransform_ROT_90) {
    std::swap(rCropRegion.p.x, rCropRegion.p.y);
    std::swap(rCropRegion.s.w, rCropRegion.s.h);
  }

  rDst.mpSource = rSrc.mpBuf;
  MUINT32& rSrcTrans = rSrc.mTrans;
  MUINT32& rDstTrans = rDst.mTrans;
  // Use XOR to calucate the transform, where the source image has a rotation or
  // flip
  rDst.mSourceTrans = rSrcTrans ^ rDstTrans;
  // MDP does image rotation after flip.
  // If the source has a rotation and the destinatio doesn't, do the exceptional
  // rule
  if (rSrcTrans & eTransform_ROT_90 && ~rDstTrans & eTransform_ROT_90) {
    if ((rSrcTrans & eTransform_ROT_180) == (rDstTrans & eTransform_ROT_180))
      rDst.mSourceTrans =
          eTransform_ROT_90 | eTransform_FLIP_V | eTransform_FLIP_H;
    else if ((rSrcTrans & eTransform_ROT_180) ==
             (~rDstTrans & eTransform_ROT_180))
      rDst.mSourceTrans = eTransform_ROT_90;
  }
  return MTRUE;
}

MVOID
IEnqueISPWorker::onDeviceTuning(std::shared_ptr<P2EnqueData>& pEnqueData) {
  P2EnqueData& enqueData = *pEnqueData.get();
  MINT32 index = 0;
  RequestPtr pRequest = mInfo->mpRequest;

  auto odt = NSCam::TuningUtils::IOdtUtils::getInstance(enqueData.mSensorId);
  if (odt && odt->is_enable()) {
    NSCam::TuningUtils::mtk_tuning_cfg_info info;

    // for IMGO
    if (pRequest->hasFeature(FID_MFNR)) {  // MFNR
      index = pRequest->getParameter(PID_FRAME_INDEX_FORCE_BSS);
    }

    auto loadImage = [&](eModule port, mcam::IImageBuffer* pOdtBuf,
                                       std::string portname) -> bool {
      bool result = false;
      if (pOdtBuf == nullptr) {
        result = false;
        return result;
      }

      info = odt->get_cfg_info(port, enqueData.mStage, index);
      if (info.error == TuningUtils::kOK) {
        // Open file with info.file_path
        MY_LOGD("Stage:%d Load %s from (%s)", enqueData.mStage,
                                      portname.c_str(), info.file_path.c_str());
        mcam::IImageBuffer* buf = pOdtBuf;
        buf->unlockBuf("Cap_P2ANode");
        if (!buf->loadFromFile(info.file_path.c_str())) {
          MY_LOGW("Stage:%d Fail to load %s from (%s)", enqueData.mStage,
                  portname.c_str(), info.file_path.c_str());
          result = false;
        } else {
          result = true;
        }
        const auto __usage =
            (mcam::eBUFFER_USAGE_SW_READ_OFTEN |
             mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
             mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);
        MBOOL retLockBuf = buf->lockBuf("Cap_P2ANode", __usage);
        if (!retLockBuf) {
          MY_LOGE("Lock buffer failed");
          return false;
        }
        buf->syncCache();
        return result;
      } else {
        MY_LOGW("Odt get %s info failed(%d, %d)", portname.c_str(),
                                                  enqueData.mStage, index);
      }
      result = false;
      return result;
    };
    /** List all possible inputs,
     *  but config will decide which inputs should be overwritten.
    **/
    // check traw input
    if (enqueData.mTIMGI.mpBuf != nullptr) {
      if (!loadImage(eModule::kIMGI_T1, enqueData.mTIMGI.mpBuf, "IMGI_T1")) {
          MY_LOGW("load IMGI_T1 fail, use original content");
      }
    }
    if (enqueData.mTIMGWI.mpBuf != nullptr) {
      if (!loadImage(eModule::kUFDI_T1, enqueData.mTIMGWI.mpBuf, "IMGWI_T1")) {
          MY_LOGW("load IMGWI_T1 fail, use original content");
      }
    }
    // check dip input
    if (enqueData.mIMGI.mpBuf != nullptr) {
      if (!loadImage(eModule::kIMGI_D1, enqueData.mIMGI.mpBuf, "IMGI_D1")) {
          MY_LOGW("load IMGI_D1 fail, use original content");
      }
    }
    if (enqueData.mRECDSI.mpBuf != nullptr) {
      if (!loadImage(eModule::kRECI_D1, enqueData.mRECDSI.mpBuf, "RECI_D1")) {
          MY_LOGW("load RECI_D1 fail, use original content");
      }
    }
    if (enqueData.mCSMCSI.mpBuf != nullptr) {
      if (!loadImage(eModule::kCSMCSI, enqueData.mCSMCSI.mpBuf, "CSMCSI")) {
          MY_LOGW("load CSMCSI fail, use original content");
      }
    }
    // check pq_dip input
    if (enqueData.mPIMGI.mpBuf != nullptr) {
      if (!loadImage(eModule::kPIMGI_P1, enqueData.mPIMGI.mpBuf, "PIMGI_P1")) {
          MY_LOGW("load PIMGI_P1 fail, use original content");
      }
    }
  } else {
    MY_LOGW("IOdtUtils is not enable");
  }
}

MBOOL
IEnqueISPWorker::getCrop(P2EnqueData& rEnqueData,
                         BufferID_T typeId,
                         MRect& cropRegion,
                         MUINT32& trans,
                         MUINT32& scaleRatio,
                         MBOOL& needCrop) {
  P2ANode* pNode = mInfo->mNode;
  std::shared_ptr<CropCalculator::Factor> pFactor =
      pNode->mpCropCalculator->getFactor(rEnqueData.mpIMetaApp,
          rEnqueData.mpIMetaHal, rEnqueData.mSensorId);
  std::shared_ptr<CaptureFeatureNodeRequest> pNodeRequest =
      mInfo->mpNodeRequest;
  RequestPtr& pRequest = mInfo->mpRequest;
  BufferID_T bufId = pNodeRequest->mapBufferID(typeId, OUTPUT);
  mcam::IImageBuffer* pBuf = pNodeRequest->acquireBuffer(bufId);
  mcam::IImageBuffer* pSrcBuf = (rEnqueData.mTIMGI.mpBuf != nullptr)
                              ? rEnqueData.mTIMGI.mpBuf
                              : (rEnqueData.mIMGI.mpBuf != nullptr)
                                ? rEnqueData.mIMGI.mpBuf
                                : rEnqueData.mPIMGI.mpBuf;
  MSize srcSize = pSrcBuf->getImgSize();
  const MBOOL isCroppedFSYUV =
      (pRequest->hasParameter(PID_CROPPED_FSYUV)
           ? (pRequest->getParameter(PID_CROPPED_FSYUV) > 0)
           : MFALSE);
  MBOOL bFullByImg3o =
      (pRequest->hasFeature(FID_NR) &&
       (pRequest->getActiveFrameCount() == 1)) ||
      (pRequest->hasFeature(FID_MFNR) && (pRequest->getActiveFrameCount() > 1));

  needCrop = typeId == TID_JPEG || typeId == TID_MAN_CROP1_YUV ||
             typeId == TID_MAN_CROP2_YUV || typeId == TID_MAN_CROP3_YUV ||
             typeId == TID_MAN_FD_YUV || typeId == TID_POSTVIEW ||
             typeId == TID_MAN_CLEAN || typeId == TID_THUMBNAIL;

  MBOOL needDualCamCrop =
      typeId == TID_MAN_FULL_YUV || typeId == TID_MAN_CROP1_YUV ||
      typeId == TID_MAN_CROP2_YUV || typeId == TID_MAN_SPEC_YUV  ||
      typeId == TID_POSTVIEW || typeId == TID_MAN_CLEAN ||
      typeId == TID_MAN_FULL_PURE_YUV || typeId == TID_SUB_FULL_YUV;

  auto GetCustomedCrop = [&](MRect& rCrop) mutable {
    FovCalculator::FovInfo fovInfo;

    if (pNode->mpFOVCalculator->getIsEnable() &&
        pNode->mpFOVCalculator->getFovInfo(rEnqueData.mSensorId, fovInfo)) {
      needCrop = MTRUE;
      rCrop.p = fovInfo.mFOVCropRegion.p;
      rCrop.s = fovInfo.mFOVCropRegion.s;

      if (typeId == TID_POSTVIEW) {
        // calculate crop region
        const MSize srcSize =
            MSize(fovInfo.mFOVCropRegion.s.w, fovInfo.mFOVCropRegion.s.h);
        const MSize imgSize = pBuf->getImgSize();
        const MSize dstSize = MSize(imgSize.w, imgSize.h);

        MRect srcCrop;
        // pillarbox
        if ((srcSize.w * dstSize.h) > (srcSize.h * dstSize.w)) {
          srcCrop.s.w = div_round(srcSize.h * dstSize.w, dstSize.h);
          srcCrop.s.h = srcSize.h;
          srcCrop.p.x = ((srcSize.w - srcCrop.s.w) >> 1);
          srcCrop.p.y = 0;
        } else {
          // letterbox
          srcCrop.s.w = srcSize.w;
          srcCrop.s.h = div_round(srcSize.w * dstSize.h, dstSize.w);
          srcCrop.p.x = 0;
          srcCrop.p.y = ((srcSize.h - srcCrop.s.h) >> 1);
        }
        // add offset
        rCrop.p.x = fovInfo.mFOVCropRegion.p.x + srcCrop.p.x;
        rCrop.p.y = fovInfo.mFOVCropRegion.p.y + srcCrop.p.y;
        rCrop.s = srcCrop.s;
      }

      MY_LOGD("VSDOF Sensor(%d) FOV Crop(%d,%d)(%dx%d) TYPE Id(%s)",
              rEnqueData.mSensorId, fovInfo.mFOVCropRegion.p.x,
              fovInfo.mFOVCropRegion.p.y, fovInfo.mFOVCropRegion.s.w,
              fovInfo.mFOVCropRegion.s.h, TypeID2Name(typeId));
    }
  };

  auto GetScaleCrop = [&](MRect& rCrop, MUINT32& rScaleRatio) mutable {
    if (needCrop) {
      MSize imgSize = pBuf->getImgSize();

      if (trans & eTransform_ROT_90) {
        std::swap(imgSize.w, imgSize.h);
      }

      bool isSourceCropped = false;
      MRect srcCropRegion(MPoint(0, 0), MSize(0, 0));
      if (rEnqueData.mpIMetaApp != NULL) {
        IMetadata::IEntry entry =
          rEnqueData.mpIMetaApp->entryFor(MTK_CONTROL_CAPTURE_REPROCESS_CROP);

        if (!entry.isEmpty()) {
          srcCropRegion.p.x = entry.itemAt(0, Type2Type<int32_t>());
          srcCropRegion.p.y = entry.itemAt(1, Type2Type<int32_t>());
          srcCropRegion.s.w = entry.itemAt(2, Type2Type<int32_t>());
          srcCropRegion.s.h = entry.itemAt(3, Type2Type<int32_t>());
          isSourceCropped = true;
          MY_LOGD_IF(pNode->mLogLevel, "set cropRegion from srcCrop tag");
        }
      }

      MINT32 isEnableEisCacheCrop =
          NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.camera.capture.eisCrop.enable", 1);
      MRect eisCropRegion = (isEnableEisCacheCrop && !mInfo->isYuvRep) ?
          getCropFromEisCache(rEnqueData) : MRect {};
      if (pRequest->hasParameter(PID_IGNORE_CROP)) {
        CropCalculator::evaluate(srcSize, imgSize, rCrop);
      } else if (isSourceCropped) {
        CropCalculator::evaluate(srcSize, imgSize, srcCropRegion, rCrop);
      } else if (isEnableEisCacheCrop && eisCropRegion != MRect {} &&
          (typeId == TID_JPEG || typeId == TID_THUMBNAIL ||
          typeId == TID_MAN_CROP1_YUV || typeId == TID_MAN_CROP2_YUV ||
          typeId == TID_MAN_CROP3_YUV)
          && checkRatioEqualEisCrop(eisCropRegion, imgSize)) {
        // refine the eisCropRegion in case that imgiSize != tgSize
        MSize tgSize {};
        tryGetMetadata<MSize>(rEnqueData.mpIMetaHal,
            MTK_HAL_REQUEST_SENSOR_SIZE, tgSize);
        if (tgSize.w != 0 && tgSize.h != 0) {
          CropCalculator::refineSize(tgSize, srcSize, eisCropRegion);
        }

        MY_LOGD("BufType(%s): isRefineEisCrop(%d), eisCrop(%d,%d)(%dx%d), "
            "TG Size(%dx%d)", TypeID2Name(typeId), tgSize != MSize{},
            eisCropRegion.p.x, eisCropRegion.p.y, eisCropRegion.s.w,
            eisCropRegion.s.h, tgSize.w, tgSize.h);

        CropCalculator::evaluate(srcSize, imgSize, eisCropRegion, rCrop);
      } else if (pRequest->hasParameter(PID_REPROCESSING)) {
        srcCropRegion = MRect(srcSize.w, srcSize.h);
        CropCalculator::evaluate(srcSize, imgSize, srcCropRegion, rCrop);
      } else {
        pNode->mpCropCalculator->evaluate(pFactor, imgSize, rCrop, MFALSE);
      }
      if (rCrop.s.w == 0 || rCrop.s.h == 0) {
        MY_LOGF("non valid crop size (%dx%d)", rCrop.s.w, rCrop.s.h);
      }
      rScaleRatio = imgSize.w * 100 / rCrop.s.w;
    } else {
      rCrop = MRect(srcSize.w, srcSize.h);
      rScaleRatio = 1;
    }
  };

#if MTKCAM_EARLY_FLIP_SUPPORT == 1
  {
    // Do the flip in P2A
    auto doFlipInP2A = [&](MUINT32& trans, MINT32 dvOri) -> MVOID {
      if (dvOri == 90 || dvOri == 270) {
        MY_LOGD("Capture vertical");
        trans = eTransform_FLIP_V;
      }
      if (dvOri == 0 || dvOri == 180) {
        MY_LOGD("Capture horizontal");
        trans = eTransform_FLIP_H;
      }
    };

    if (!bFullByImg3o && (typeId == TID_MAN_FULL_YUV)) {
      MINT32 jpegFlipProp = NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.camera.Jpeg.flip", 0);
      MINT32 jpegFlip = 0;
      if (!tryGetMetadata<MINT32>(rEnqueData.mpIMetaApp,
                                  MTK_CONTROL_CAPTURE_JPEG_FLIP_MODE, jpegFlip))
        MY_LOGD("cannot get MTK_CONTROL_CAPTURE_JPEG_FLIP_MODE");
      if (jpegFlip || jpegFlipProp) {
        MINT32 jpegOri = 0;
        tryGetMetadata<MINT32>(rEnqueData.mpIMetaApp, MTK_JPEG_ORIENTATION,
                               jpegOri);
        MY_LOGD("before trans 0x%" PRIx64, trans);
        doFlipInP2A(trans, jpegOri);
        MY_LOGD("after trans 0x%" PRIx64, trans);
        trySetMetadata<MINT32>(rEnqueData.mpOMetaHal,
                               MTK_FEATURE_FLIP_IN_P2A, 1);
      }
    }
  }
#endif

  // Apply customized crop region to full-size domain
  if (rEnqueData.mEnableVSDoF && needDualCamCrop) {
    GetCustomedCrop(cropRegion);
  } else if (isCroppedFSYUV && (typeId == TID_MAN_FULL_YUV)) {
    needCrop = MTRUE;
    MSize imgSize = pBuf->getImgSize();
    pNode->mpCropCalculator->evaluate(pFactor, imgSize, cropRegion, MFALSE);
    MY_LOGD(
        "CropedFSYUV Sensor(%d) FOV Crop (%d, %d, %d, %d), dstSize:(%d, %d)",
        rEnqueData.mSensorId, cropRegion.p.x, cropRegion.p.y, cropRegion.s.w,
        cropRegion.s.h, imgSize.w, imgSize.h);
  } else {
    GetScaleCrop(cropRegion, scaleRatio);
  }

  return MTRUE;
}

MRect
IEnqueISPWorker::getCropFromEisCache(P2EnqueData& rEnqueData) {
  MRect retCrop {};

  if (rEnqueData.mDebugLoadIn) {
    // for ODT
    CAPTURE_SW_DUMP_DATA swDataODT = CaptureNddProvider::readSwData(
        rEnqueData.mSensorId, rEnqueData.mStage, rEnqueData.mpIMetaHal);
    if (swDataODT.eisCrop != MRect{}) {
      retCrop = swDataODT.eisCrop;
      MY_LOGD("Get the EIS Crop from ODT (%d,%d)(%dx%d)", retCrop.p.x,
          retCrop.p.y, retCrop.s.w, retCrop.s.h);
      return retCrop;
    } else {
      MY_LOGE("Cannot get the EIS Crop from ODT (%d,%d)(%dx%d)",
          swDataODT.eisCrop.p.x, swDataODT.eisCrop.p.y, swDataODT.eisCrop.s.w,
          swDataODT.eisCrop.s.h);
    }
  }

  auto eisCache = NSCam::Feature::EISCache::getInstance();
  if (eisCache == nullptr) {
    MY_LOGW("eisCache is nullptr, return null crop");
    return retCrop;
  }

  NSCam::Feature::EISCache::TGCropInfo tgCropInfo{};
  MINT64 zslSelectFrame = -1;
  tryGetMetadata<MINT64>(rEnqueData.mpIMetaApp, MTK_FEATURE_ZSL_SELECTED_FRAME,
      zslSelectFrame);
  bool isGetTGCrop = false;
  if (zslSelectFrame != -1) {
    MY_LOGD("try to get tg crop of zslSelectFrame(%ld) from EIS cache",
        zslSelectFrame);
    isGetTGCrop = eisCache->getTGCrop(zslSelectFrame, tgCropInfo);
  } else {
    MY_LOGD("try to get the latest tg crop from EIS cache");
    isGetTGCrop = eisCache->getLatestTGCrop(tgCropInfo);
  }

  if (!isGetTGCrop) {
    MY_LOGD("cannot get TG crop from EIS cache (frame: %ld), bypass",
        zslSelectFrame);
    return retCrop;
  }

  if (tgCropInfo.camId != rEnqueData.mSensorId) {
    MY_LOGD("Sensor id (%d) is different from sensor id (%d) of EIS cache, "
        "bypass", rEnqueData.mSensorId, tgCropInfo.camId);
    return retCrop;
  }

  retCrop = tgCropInfo.tgCrop.toMRect();
  MY_LOGD("Get the Crop from EIS cache(%d,%d)(%dx%d)", retCrop.p.x,
      retCrop.p.y, retCrop.s.w, retCrop.s.h);

  // for NDD
  rEnqueData.swDumpData.eisCrop = retCrop;

  return retCrop;
}

MBOOL
IEnqueISPWorker::checkRatioEqualEisCrop(const MRect& eisCrop,
    const MSize& dstSize) {
  float eisCropW = static_cast<float>(eisCrop.s.w);
  float eisCropH = static_cast<float>(eisCrop.s.h);
  float cropW = static_cast<float>(dstSize.w);
  float cropH = static_cast<float>(dstSize.h);

  float eisRatio = eisCropW / eisCropH;
  float ratio = cropW / cropH;
  float diff = fabs(eisRatio - ratio);
  if (diff > 0.05) {
    MY_LOGD("Diff from EIS crop and crop is %f", diff);
    return MFALSE;
  } else {
    return MTRUE;
  }
}

MBOOL
IEnqueISPWorker::fMainFullCommon(
    std::vector<std::shared_ptr<P2EnqueData>>& pEnqueData,
    const std::shared_ptr<sem_t>& waitForTiming,
    eWaitTiming timing) {
  P2EnqueData& rEnqueData = *(pEnqueData.back()).get();
  rEnqueData.mpHolder = mInfo->pHolder;
  RequestPtr& pRequest = mInfo->mpRequest;
  P2ANode* pNode = mInfo->mNode;
  std::shared_ptr<CaptureFeatureNodeRequest> pNodeRequest =
      mInfo->mpNodeRequest;

  // the larger size has higher priority, the smaller size could using larger
  // image to copy via MDP
  const TypeID_T typeIds[] = {
      TID_MAN_FULL_YUV,  TID_MAN_FULL_PURE_YUV, TID_JPEG,
      TID_MAN_CROP1_YUV, TID_MAN_CROP2_YUV,     TID_MAN_CROP3_YUV,
      TID_MAN_FD_YUV,    TID_POSTVIEW,          TID_THUMBNAIL,
      TID_MAN_CLEAN};

  MBOOL hasCopyBuffer = MFALSE;
  MBOOL bFullByImg3o = pRequest->hasFeature(FID_NR) ||
                       (pRequest->hasFeature(FID_MFNR) &&
                       (pRequest->getActiveFrameCount() > 1));

  MBOOL hasOutput = MFALSE;
  bool isCSCTriggered = false;

  for (TypeID_T typeId : typeIds) {
    BufferID_T bufId = pNodeRequest->mapBufferID(typeId, OUTPUT);
    if (bufId == NULL_BUFFER)
      continue;

    // reconstruct flow set postview at F1 stage
    if (rEnqueData.mbIsRec && (typeId == TID_POSTVIEW))
      continue;

    mcam::IImageBuffer* pBuf = pNodeRequest->acquireBuffer(bufId);
    if (pBuf == NULL) {
      MY_LOGE("should not have null buffer. type:%d, buf:%d", typeId, bufId);
      continue;
    }

    MUINT32 trans = pNodeRequest->getImageTransform(bufId);
    MRect cropRegion;
    MUINT32 scaleRatio = 1;
    MBOOL needCrop = MFALSE;

    rEnqueData.mDebugLoadIn = pNode->mDumpControl.mDebugLoadIn;
    getCrop(rEnqueData, typeId, cropRegion, trans, scaleRatio, needCrop);

    if (mInfo->mIsCallbackAiSeg && typeId == TID_MAN_CROP1_YUV) {
      if (rEnqueData.mIMGI.mpBuf != nullptr) {
        MRect aiSegCropInfo = cropRegion;
        CropCalculator::refineSize(rEnqueData.mIMGI.mpBuf->getImgSize(),
            MSize(mInfo->aiCaptureInfo.width, mInfo->aiCaptureInfo.height),
            aiSegCropInfo);
        trySetMetadata<MRect>(mInfo->mpOMetaApp,
            MTK_POSTPROCDEV_CAPTURE_AISEG_CROP_INFO, aiSegCropInfo);
        MY_LOGD("set MTK_POSTPROCDEV_CAPTURE_AISEG_CROP_INFO: crop info"
            "(%d, %d, %dx%d)", aiSegCropInfo.p.x, aiSegCropInfo.p.y,
            aiSegCropInfo.s.w, aiSegCropInfo.s.h);
      } else {
        MY_LOGF("Cannot set MTK_POSTPROCDEV_CAPTURE_AISEG_CROP_INFO "
            "because the IMGI is nullptr");
      }
    }

    auto IsMainImage = [&](TypeID_T& typeId) -> MBOOL {
      return (typeId == TID_MAN_FULL_YUV) || (typeId == TID_JPEG) ||
             (typeId == TID_MAN_CROP1_YUV) || (typeId == TID_MAN_CROP2_YUV) ||
             (typeId == TID_MAN_CROP3_YUV);
    };

    auto SetOutput = [&](P2Output& o, MBOOL isMDPDMA = MFALSE,
                         mcam::IImageBuffer* pWorkingBuf = nullptr) {
      hasOutput = MTRUE;
      o.mpBuf = pWorkingBuf ? pWorkingBuf : pBuf;
      o.mBufId = bufId;
      o.mTypeId = typeId;
      o.mHasCrop = needCrop;
      o.mTrans = trans;
      o.mCropRegion = cropRegion;
      o.mScaleRatio = scaleRatio;
      if (isMDPDMA && IsMainImage(o.mTypeId)) o.mIsMainImage = MTRUE;
    };

    auto UsedOutput = [&](P2Output& o) -> MBOOL {
      return o.mBufId != NULL_BUFFER || o.mpBuf != NULL;
    };

    auto getSrcBuffer = [&]() -> mcam::IImageBuffer* {
      mcam::IImageBuffer* pSrcBuf = (rEnqueData.mTIMGI.mpBuf != nullptr)
                                     ? rEnqueData.mTIMGI.mpBuf
                                     : (rEnqueData.mIMGI.mpBuf != nullptr)
                                     ? rEnqueData.mIMGI.mpBuf
                                     : rEnqueData.mPIMGI.mpBuf;
      return pSrcBuf;
    };

    auto AcceptedByPort = [&](NSImgStream::IMG_PORT portIdx) -> bool {
      const MSize& rDstSize = pBuf->getImgSize();
      mcam::IImageBuffer* pSrcBuf = getSrcBuffer();
      const MSize& rSrcSize = pSrcBuf->getImgSize();
      if ((trans != 0) &&
          !PortCap::isSupport(portIdx, PortCap::Cap_Transform)) {
        MY_LOGD_IF(pNode->mLogLevel, "PortIdx %d not support transform",
                   portIdx);
        return false;
      }
      if (needCrop) {
        if (!PortCap::isSupport(portIdx, PortCap::Cap_SrcCrop)) {
          MY_LOGD_IF(pNode->mLogLevel, "PortIdx %d not support source crop",
                     portIdx);
          return false;
        } else {
          if ((cropRegion.s != rDstSize) &&
              !PortCap::isSupport(portIdx, PortCap::Cap_Resizable)) {
            MY_LOGD_IF(pNode->mLogLevel,
                       "PortIdx %d not support resize, needCrop(%d)", portIdx,
                       needCrop);
              return false;
          }
          if ((cropRegion.s.w < rDstSize.w || cropRegion.s.h < rDstSize.h) &&
              (portIdx != NSImgStream::IMG_PORT_WROTO &&
               portIdx != NSImgStream::IMG_PORT_WDMAO)) {
            MY_LOGD_IF(pNode->mLogLevel,
                       "PortIdx %d not support scaling up, needCrop(%d)",
                       portIdx, needCrop);
            return false;
          }
        }
      } else {
        if ((rSrcSize != rDstSize) &&
            !PortCap::isSupport(portIdx, PortCap::Cap_Resizable)) {
          MY_LOGD_IF(pNode->mLogLevel,
                     "PortIdx %d not support resize, needCrop(%d)", portIdx,
                     needCrop);
            return false;
        }
        if ((rSrcSize.w < rDstSize.w || rSrcSize.h < rDstSize.h) &&
            (portIdx != NSImgStream::IMG_PORT_WROTO &&
             portIdx != NSImgStream::IMG_PORT_WDMAO)) {
          MY_LOGD_IF(pNode->mLogLevel,
                     "PortIdx %d not support scaling up, needCrop(%d)",
                     portIdx, needCrop);
          return false;
        }
      }
      if (!IImgStream::queryPortFmtSupport(
              portIdx, static_cast<EImageFormat>(pBuf->getImgFormat()))) {
        MY_LOGD_IF(pNode->mLogLevel, "PortIdx %d not support format(%s)",
                   portIdx, ImgFmt2Name(pBuf->getImgFormat()));
        return false;
      }

      return true;
    };

    auto AcceptedByIMG2O = [&]() -> bool {
      const MSize& rDstSize = pBuf->getImgSize();
      const MSize& cropSize = cropRegion.s;
      bool ret = true;
      // size after crop cannot smaller than output size
      if (needCrop)
          ret = ((cropSize.w >= rDstSize.w) && (cropSize.h >= rDstSize.h));
      return ret;
    };

    auto is8bYuv420 = [](mcam::IImageBuffer* buf) -> bool {
      auto fmt = static_cast<EImageFormat>(buf->getImgFormat());
      return (fmt == eImgFmt_YCBCR_420_888)
             || (fmt == eImgFmt_NV21)
             || (fmt == eImgFmt_NV12)
             || (fmt == eImgFmt_YV12)
             || (fmt == eImgFmt_I420);
    };

    auto isCSCenable = [&]() -> bool {
      bool ret = false;
      // check sw db CSC enable
      bool swDBCtrl = false;
      {
        auto tuningProvider =
                  std::make_shared<CaptureTuningProvider>(rEnqueData.mSensorId);
        if (tuningProvider == nullptr || tuningProvider.get() == nullptr) {
          MY_LOGW("Cannot get capture tuning provider");
        } else {
          auto cscTop = tuningProvider->query<SW_TOP_CONTROL_DATA_CSC>(
                                                       rEnqueData.mpIMetaHal,
                                                       EStage_TR_CSC);
          MY_LOGD("get swtop csc:%d", cscTop->CSC);
          if (cscTop->CSC == 1) {
            swDBCtrl = true;
          }
        }
      }
      // check if output is yuv420 8 bit format
      bool is8bYUV420OutTask = is8bYuv420(pBuf);
      // check type id
      bool isMainOutput = IsMainImage(typeId);

      ret = swDBCtrl && is8bYUV420OutTask && isMainOutput;
      MINT32 debugCSCEnable = NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.camera.csc.enable", -1);
      if (debugCSCEnable != -1) {
        ret = debugCSCEnable;
      }

      return ret;
    };
    auto addCSCJob = [&](P2Output& csc1stRoundO) -> void {
        // 1. allocate wrk buf for pqdip out
        std::list<MUINT32> syncTokenList;

        mcam::IImageBuffer* pInputBuf = getSrcBuffer();
        auto cscSize = pBuf->getImgSize();
        auto cscFmt = (cscSize.w % 4 != 0 || cscSize.h % 4 != 0) ?
                                        eImgFmt_YUV_P010 : eImgFmt_MTK_YUV_P010;
        std::shared_ptr<IIBuffer> pWorkingBuffer =
                           pNode->mpBufferPool->getImageBuffer(cscSize , cscFmt,
                                              mInfo->mColorSpace, MSize(64, 4));
        SetOutput(csc1stRoundO, MTRUE, pWorkingBuffer->getBufPtr());
        if (!isCSCTriggered) {
          syncTokenList.push_back(NSImgStream::IImgStream::getFrameSyncToken());
          rEnqueData.notifyTokenList = syncTokenList;
        } else {
          MY_LOGW("there is former csc, not set token");
        }
        mInfo->pHolder->mpBuffers.push_back(pWorkingBuffer);
        // 2. add csc job for pqdip out to p2c out
        auto cscData = std::make_shared<P2EnqueData>();
        cscData->mTIMGI.mpBuf = pWorkingBuffer->getBufPtr();
        fPrepareCSCData(cscData, typeId, syncTokenList, true, isCSCTriggered);
        pEnqueData.push_back(cscData);
        isCSCTriggered = true;
        return;
    };
    const bool isPQDIPIn = (rEnqueData.mPIMGI.mpBuf != nullptr);
    const bool isSmallOutput = (typeId == TID_POSTVIEW ||
                                typeId == TID_THUMBNAIL ||
                                typeId == TID_MAN_FD_YUV);
    const bool isForceIMG3O = (typeId == TID_MAN_FULL_YUV) && !mInfo->isVsdof;
    // Use P2 resizer to serve FD or thumbnail buffer
    if (isSmallOutput && !isPQDIPIn && !UsedOutput(rEnqueData.mIMG2O) &&
        AcceptedByIMG2O() && AcceptedByPort(NSImgStream::IMG_PORT_IMG2O)) {
      SetOutput(rEnqueData.mIMG2O);
    } else if (!UsedOutput(rEnqueData.mWDMAO) && !isForceIMG3O &&
               AcceptedByPort(NSImgStream::IMG_PORT_WDMAO)) {
      if (isCSCenable()) {
        MY_LOGD("wdamo enable csc");
        addCSCJob(rEnqueData.mWDMAO);
      } else {
        SetOutput(rEnqueData.mWDMAO, MTRUE);
      }
    } else if (!UsedOutput(rEnqueData.mWROTO) && !isForceIMG3O &&
               AcceptedByPort(NSImgStream::IMG_PORT_WROTO)) {
      if (isCSCenable()) {
        MY_LOGD("wroto enable csc");
        addCSCJob(rEnqueData.mWROTO);
      } else {
        SetOutput(rEnqueData.mWROTO, MTRUE);
      }
    } else if ((!isSmallOutput || isForceIMG3O) && !isPQDIPIn &&
               !UsedOutput(rEnqueData.mIMG3O) &&
               AcceptedByPort(NSImgStream::IMG_PORT_IMG3O)) {
      SetOutput(rEnqueData.mIMG3O);
    } else if (!UsedOutput(rEnqueData.mCopy1)) {
      SetOutput(rEnqueData.mCopy1);
      hasCopyBuffer = MTRUE;
    } else if (!UsedOutput(rEnqueData.mCopy2)) {
      SetOutput(rEnqueData.mCopy2);
      hasCopyBuffer = MTRUE;
    } else {
      MY_LOGE("the buffer is not served, type:%s", TypeID2Name(typeId));
    }
  }

  if (!hasOutput) {
    MY_LOGW("no output");
    return MTRUE;
  }

  rEnqueData.mEnableMFB =
      pRequest->hasFeature(FID_MFNR) && (pRequest->getActiveFrameCount() > 1);

  for (int i = pEnqueData.size()-1; i >= 0; i--) {
    std::shared_ptr<P2EnqueData>& data = pEnqueData.at(i);
    if (data->mStage == EStage_TR_CSC) {
      MY_LOGD("Because the %dth one is CSC, see the previous one", i);
    } else {
      MY_LOGD("Choose the %dth one to try to add debug buffer", i);
      addDebugBuffer(data);
      break;
    }
  }

  if (!rEnqueData.mEnableMFB) {
    // write csc tuning log
    ExecResultInput param = {};
    param.decisionType = DECISION_FEATURE;
    param.staticInfo.moduleId = MOD_P2_CAPTURE_FPIPE;
    param.staticInfo.sensorId = rEnqueData.mSensorId;
    param.writeToHeadline = true;
    param.isCapture = true;
    WRITE_EXECUTION_LOG_INTO_FILE(rEnqueData.mpIMetaHal, param,
                                  "CSC: %s", (isCSCTriggered) ?
                                  "Enable" : "Disable");
  }

  auto ret = enqueISP(pEnqueData, waitForTiming, timing);

  if (!ret) {
    MY_LOGE("main sensor: enqueISP failed!");
    return MFALSE;
  }

  return MTRUE;
}

MBOOL
IEnqueISPWorker::fSubFullCommon(
    std::vector<std::shared_ptr<P2EnqueData>>& pEnqueData,
    const std::shared_ptr<sem_t>& waitForTiming,
    eWaitTiming timing) {
  P2EnqueData& rEnqueData = *(pEnqueData.back()).get();
  rEnqueData.mpHolder = mInfo->pHolder;
  RequestPtr& pRequest = mInfo->mpRequest;
  P2ANode* pNode = mInfo->mNode;
  std::shared_ptr<CaptureFeatureNodeRequest> pNodeRequest =
      mInfo->mpNodeRequest;

  // the larger size has higher priority, the smaller size could using larger
  // image to copy via MDP
  const TypeID_T typeIds[] = { TID_SUB_FULL_YUV };

  MBOOL hasCopyBuffer = MFALSE;
  MBOOL hasOutput = MFALSE;
  for (TypeID_T typeId : typeIds) {
    BufferID_T bufId = pNodeRequest->mapBufferID(typeId, OUTPUT);
    if (bufId == NULL_BUFFER)
      continue;

    mcam::IImageBuffer* pBuf = pNodeRequest->acquireBuffer(bufId);
    if (pBuf == NULL) {
      MY_LOGE("should not have null buffer. type:%d, buf:%d", typeId, bufId);
      continue;
    }

    MUINT32 trans = pNodeRequest->getImageTransform(bufId);
    MRect cropRegion;
    MUINT32 scaleRatio = 1;
    MBOOL needCrop = MFALSE;
    getCrop(rEnqueData, typeId, cropRegion, trans, scaleRatio, needCrop);

    auto IsMainImage = [&](TypeID_T& typeId) -> MBOOL {
      return (typeId == TID_SUB_FULL_YUV);
    };

    auto SetOutput = [&](P2Output& o, MBOOL isMDPDMA = MFALSE) {
      hasOutput = MTRUE;
      o.mpBuf = pBuf;
      o.mBufId = bufId;
      o.mTypeId = typeId;
      o.mHasCrop = needCrop;
      o.mTrans = trans;
      o.mCropRegion = cropRegion;
      o.mScaleRatio = scaleRatio;
      if (isMDPDMA && IsMainImage(o.mTypeId)) o.mIsMainImage = MTRUE;
    };

    auto UsedOutput = [&](P2Output& o) -> MBOOL {
      return o.mBufId != NULL_BUFFER || o.mpBuf != NULL;
    };

    auto AcceptedByPort = [&](NSImgStream::IMG_PORT portIdx) -> bool {
      const MSize& rDstSize = pBuf->getImgSize();
      mcam::IImageBuffer* pSrcBuf = (rEnqueData.mTIMGI.mpBuf != nullptr)
                              ? rEnqueData.mTIMGI.mpBuf
                              : (rEnqueData.mIMGI.mpBuf != nullptr)
                                ? rEnqueData.mIMGI.mpBuf
                                : rEnqueData.mPIMGI.mpBuf;
      const MSize& rSrcSize = pSrcBuf->getImgSize();
      if ((trans != 0) &&
          !PortCap::isSupport(portIdx, PortCap::Cap_Transform)) {
        MY_LOGD_IF(pNode->mLogLevel, "PortIdx %d not support transform",
                   portIdx);
        return false;
      }
      if (needCrop) {
        if (!PortCap::isSupport(portIdx, PortCap::Cap_SrcCrop)) {
          MY_LOGD_IF(pNode->mLogLevel, "PortIdx %d not support source crop",
                     portIdx);
          return false;
        } else {
          if ((cropRegion.s != rDstSize) &&
              !PortCap::isSupport(portIdx, PortCap::Cap_Resizable)) {
            MY_LOGD_IF(pNode->mLogLevel,
                       "PortIdx %d not support resize, needCrop(%d)", portIdx,
                       needCrop);
              return false;
          }
        }
      } else {
        if ((rSrcSize != rDstSize) &&
            !PortCap::isSupport(portIdx, PortCap::Cap_Resizable)) {
          MY_LOGD_IF(pNode->mLogLevel,
                     "PortIdx %d not support resize, needCrop(%d)", portIdx,
                     needCrop);
            return false;
        }
      }
      if (!IImgStream::queryPortFmtSupport(
              portIdx, static_cast<EImageFormat>(pBuf->getImgFormat()))) {
        MY_LOGD_IF(pNode->mLogLevel, "PortIdx %d not support format(%s)",
                   portIdx, ImgFmt2Name(pBuf->getImgFormat()));
        return false;
      }

      return true;
    };
    // Use P2 resizer to serve FD or thumbnail buffer
    if (typeId == TID_SUB_FULL_YUV &&
        AcceptedByPort(NSImgStream::IMG_PORT_IMG3O)) {
      SetOutput(rEnqueData.mIMG3O);
    } else if (!UsedOutput(rEnqueData.mWDMAO) &&
               AcceptedByPort(NSImgStream::IMG_PORT_WDMAO)) {
      SetOutput(rEnqueData.mWDMAO, MTRUE);
    } else if (!UsedOutput(rEnqueData.mWROTO) &&
               AcceptedByPort(NSImgStream::IMG_PORT_WROTO)) {
      SetOutput(rEnqueData.mWROTO, MTRUE);
    } else if (!UsedOutput(rEnqueData.mCopy1)) {
      SetOutput(rEnqueData.mCopy1);
      hasCopyBuffer = MTRUE;
    } else if (!UsedOutput(rEnqueData.mCopy2)) {
      SetOutput(rEnqueData.mCopy2);
      hasCopyBuffer = MTRUE;
    } else {
      MY_LOGE("the buffer is not served, type:%s", TypeID2Name(typeId));
    }
  }
  if (!hasOutput) {
    MY_LOGW("no output");
    return MTRUE;
  }

  addDebugBuffer(pEnqueData.back());

  auto ret = enqueISP(pEnqueData, waitForTiming, timing);
  if (!ret) {
    MY_LOGE("sub sensor: enqueISP failed!");
    return MFALSE;
  }

  return MTRUE;
}

/*******************************************************************************
 *
 ******************************************************************************/

// Raw to Raw worker
MBOOL
EnqueISPWorker_R2R::run(const std::shared_ptr<sem_t>& waitForTiming,
                        eWaitTiming timing) {
  MY_LOGD("taskId: %d", mTaskId);
  switch (mTaskId) {
    case TASK_OFFLINE_AFDGN:
      this->fOfflineAfDgnRound(waitForTiming, timing);
      break;
    case TASK_OFFLINE_AFLSC:
      this->fOfflineAfLscRound(waitForTiming, timing);
      break;
    case TASK_FULL_RAWOUT:
      this->fR2RRound(waitForTiming, timing);
      break;
    default:
      MY_LOGD("no matched raw to yuv process");
      return MFALSE;
      break;
  }

  if (mNextWorker != nullptr) {
    mNextWorker->run(mWaitForTiming, mTiming);
  }
  return MTRUE;
}

MBOOL
EnqueISPWorker_R2R::fR2RRound(const std::shared_ptr<sem_t>& waitForTiming,
    eWaitTiming timing) {
  std::shared_ptr<P2EnqueData> enqueData = std::make_shared<P2EnqueData>();
  P2EnqueData& rEnqueData = *enqueData.get();
  P2ANode* pNode = mInfo->mNode;
  std::shared_ptr<CaptureFeatureNodeRequest> pNodeRequest =
      mInfo->mpNodeRequest;

  TypeID_T typeId = mInfo->mInFullRawTypeId;
  rEnqueData.mTIMGI.mBufId = pNodeRequest->mapBufferID(typeId, INPUT);
  rEnqueData.mTIMGI.mpBuf =
      pNodeRequest->acquireBuffer(rEnqueData.mTIMGI.mBufId);
  int colorOrder = rEnqueData.mTIMGI.mpBuf->getColorArrangement();
  prepareEnqueData(enqueData, true);

  {  // output TIMGO port
    MSize fullSize = rEnqueData.mTIMGI.mpBuf->getImgSize();
    auto addRawOutput = [&]() -> MBOOL {
      BufferID_T bufId = pNodeRequest->mapBufferID(typeId, OUTPUT);
      if (bufId == NULL_BUFFER)
        return MFALSE;

      mcam::IImageBuffer* pBuf = pNodeRequest->acquireBuffer(bufId);
      if (pBuf == NULL) {
        MY_LOGE("should not have null buffer. type:%d, buf:%d", typeId, bufId);
        return MFALSE;
      }

      pBuf->setColorArrangement(colorOrder);

      MUINT32 trans = pNodeRequest->getImageTransform(bufId);
      MRect cropRegion = MRect(fullSize.w, fullSize.h);
      MUINT32 scaleRatio = 1;

      P2Output& o = rEnqueData.mTIMGO;
      o.mpBuf = pBuf;
      o.mBufId = bufId;
      o.mTypeId = typeId;
      o.mHasCrop = MFALSE;
      o.mTrans = trans;
      o.mCropRegion = cropRegion;
      o.mScaleRatio = scaleRatio;

      return MTRUE;
    };
    auto ret = addRawOutput();
    if (ret)
      MY_LOGD("add RawImg Fmt(0x%x) VA(%#" PRIxPTR ") to output port",
              rEnqueData.mTIMGO.mpBuf->getImgFormat(),
              rEnqueData.mTIMGO.mpBuf->getBufVA(0));
  }

  rEnqueData.mTaskId = mTaskId;
  rEnqueData.mStage = EStage_TR_R2R_3rd;

  // if processed raw out, MTK_ISP_P2_PROCESSED_RAW should inform setP2Isp 1
  MINT32 iAPRawType = -1;
  MINT32 iP1RawType = -1;
  tryGetMetadata<MINT32>(mInfo->mpIMetaApp,
                         MTK_CONTROL_CAPTURE_PROCESS_RAW_ENABLE, iAPRawType);
  tryGetMetadata<MINT32>(mInfo->mpIMetaHal, MTK_ISPHAL_IMGO_TYPE, iP1RawType);
  if (iAPRawType > 0 && iP1RawType != 0) {
    trySetMetadata<MINT32>(mInfo->mpIMetaHal, MTK_ISP_P2_PROCESSED_RAW, 1);
    MY_LOGD("MTK_ISP_P2_PROCESSED_RAW is set to 1");
  }

  // update DNG info to meta
  if (!pNode->mUsageHint.mIsHidlIsp) {
    if (rEnqueData.mpIMetaHal != NULL && rEnqueData.mpIMetaApp != NULL &&
        rEnqueData.mpOMetaApp != NULL) {
      if (auto pDngInfo =
              NS3Av3::IDngInfo::getInstance(LOG_TAG, rEnqueData.mSensorId)) {
        IMetadata rDngMeta = pDngInfo->getShadingMapFromHal(
                                *rEnqueData.mpIMetaHal, *rEnqueData.mpIMetaApp);
        *rEnqueData.mpOMetaApp += rDngMeta;
        MY_LOGD("update DNG info to output app meta");
      } else {
        MY_LOGE("IDngInfo::getInstance is nullptr");
      }
    }
  }

  std::vector<std::shared_ptr<P2EnqueData>> pEnqueData { enqueData };
  auto ret = enqueISP(pEnqueData, waitForTiming, timing);
  if (!ret) {
    MY_LOGE("main sensor: full raw out failed!");
    return MFALSE;
  }

  return MTRUE;
}

MBOOL
EnqueISPWorker_R2Y::run(const std::shared_ptr<sem_t>& waitForTiming,
                        eWaitTiming timing) {
  MY_LOGD("taskId: %d", mTaskId);
  switch (mTaskId) {
    case TASK_OFFLINE_AFDGN:
      this->fOfflineAfDgnRound(waitForTiming, timing);
      break;
    case TASK_OFFLINE_AFLSC:
      this->fOfflineAfLscRound(waitForTiming, timing);
      break;
    case TASK_LPNR_MAIN_1st:
    case TASK_LPNR_SUB_1st:
      this->fLPNR1stRound(waitForTiming, timing);
      break;
    case TASK_LPNR_MAIN_2nd:
    case TASK_LPNR_SUB_2nd:
      this->fLPNR2ndRound(waitForTiming, timing);
      break;
    case TASK_LPNR_MAIN_AIColor:
    case TASK_LPNR_SUB_AIColor:
      this->fLPNRAIColorRound(waitForTiming, timing);
      break;
    case TASK_LPNR_MAIN_FR:
    case TASK_LPNR_SUB_FR:
      this->fLPNRFrRound(waitForTiming, timing);
      break;
    case TASK_TNC_MAIN:
    case TASK_TNC_SUB:
      this->fTncRound(waitForTiming, timing);
      break;
    case TASK_FULL_MAIN:
      this->fFullMain(waitForTiming, timing);
      break;
    case TASK_FULL_SUB:
      this->fFullsub(waitForTiming, timing);
      break;
    case TASK_SW_LTM:
      this->fSwLtmRound(waitForTiming, timing);
      break;
    default:
      MY_LOGD("no matched raw to yuv process");
      return MFALSE;
      break;
  }
  if (mNextWorker != nullptr) {
    mNextWorker->run(mWaitForTiming, mTiming);
  }
  return MTRUE;
}

MBOOL
EnqueISPWorker_R2Y::fLPNR1stRound(const std::shared_ptr<sem_t>& waitForTiming,
                                  eWaitTiming timing) {
  std::vector<std::shared_ptr<P2EnqueData>> pEnqueData{};
  std::shared_ptr<P2EnqueData> enqueData = std::make_shared<P2EnqueData>();
  P2EnqueData& rEnqueData = *enqueData.get();
  P2ANode* pNode = mInfo->mNode;
  bool isMainCam = isMainCamTask(mTaskId);
  std::shared_ptr<CaptureFeatureNodeRequest> pNodeRequest =
      mInfo->mpNodeRequest;
  MUINT32 scaleLayer = isMainCam ? mInfo->mScaleLayer : mInfo->mSubScaleLayer;

  // process AiSeg by CapYuv or not
  auto aiSegFlow = isMainCam ? mInfo->mAiSegFlow : mInfo->mSubAiSegFlow;
  auto captureAiSeg = isMainCam ? mInfo->mCaptureAiSeg :
                                    mInfo->mSubCaptureAiSeg;
  if (aiSegFlow == AiSegHelper::LPNR_AISEG_FLOW_CAP_YUV) {
    auto bufId = isMainCam ? pNodeRequest->mapBufferID(TID_MAN_CAP_YUV, INPUT) :
                             pNodeRequest->mapBufferID(TID_SUB_CAP_YUV, INPUT);
    ICaptureAIColor::ProcessInParam processInParam = {
      .image = pNodeRequest->acquireBuffer(bufId),
      .semaphore = mWaitForTiming,
      .timing = ICaptureAIColor::TIMING_POST_AFTER_ENQUE_TRAW,
    };
    captureAiSeg->process(processInParam);
  }

  if (mInfo->isCShot) {
    mInfo->mpRequest->addParameter(PID_THUMBNAIL_TIMING,
                                   NSPipelinePlugin::eTiming_Traw);
  }
  if (mInfo->isYuvRep) {
    rEnqueData.mTIMGI.mBufId =
        pNodeRequest->mapBufferID(TID_MAN_FULL_YUV, INPUT);
    mInfo->mpTNCSBuf = acquireTNCSOBuffer(isMainCam);
    rEnqueData.mTNCSO.mpBuf = mInfo->mpTNCSBuf;
    rEnqueData.mStage = EStage_TR_Y2Y;
  } else if (mInfo->isRgbwIn) {
    // first half of RGBW-in: W->W
    std::shared_ptr<P2EnqueData> data = std::make_shared<P2EnqueData>();
    MBOOL isWPrepared = fPrepareWTrawEnqueData(data);
    if (isWPrepared == MTRUE)
      pEnqueData.push_back(data);
    MY_LOGI("Prepare W enqueData of TR_W under RGBW-in mode %s",
            isWPrepared ? "succeed" : "fail");

    // second half of RGBW-in: W+RGB->YUV
    if (isMainCam) {
      rEnqueData.mTIMGI.mBufId =
          pNodeRequest->mapBufferID(TID_MAN_FULL_RAW, INPUT);
      mInfo->mpTNCSBuf = acquireTNCSOBuffer(isMainCam);
      rEnqueData.mTNCSO.mpBuf = mInfo->mpTNCSBuf;
    } else {
      rEnqueData.mTIMGI.mBufId =
          pNodeRequest->mapBufferID(TID_SUB_FULL_RAW, INPUT);
      mInfo->mpTNCSBufSub = acquireTNCSOBuffer(isMainCam);
      rEnqueData.mTNCSO.mpBuf = mInfo->mpTNCSBufSub;
    }

    if (pNode->mDumpControl.mPerStgOdt) {
      auto refbuf = data->mTIMGO.mpBuf;
      MSize inputSize = refbuf->getImgSize();
      EImageFormat fmt = static_cast<EImageFormat>(refbuf->getImgFormat());
      std::shared_ptr<IIBuffer> pWorkingBuffer =
          pNode->mpBufferPool->getImageBuffer(
              inputSize, fmt, mInfo->mColorSpace, MSize(64, 4));
      rEnqueData.mTIMGWI.mpBuf = pWorkingBuffer->getBufPtr();
      // Push to resource holder
      mInfo->pHolder->mpBuffers.push_back(pWorkingBuffer);
    } else {
      rEnqueData.mTIMGWI.mpBuf = data->mTIMGO.mpBuf;
    }

    rEnqueData.mStage = EStage_TR_R2Y_RGBWM;
  } else if (mInfo->isSwLtm) {
    auto fmt = mInfo->mpSwLtmOutBuf->getImgFormat();
    if (isRgbFormat((EImageFormat)fmt)) {
      MY_LOGD("get rgb input(0x%x)", fmt);
      rEnqueData.mStage = EStage_TR_G2Y;
      mInfo->isRgbRep = MTRUE;
    } else {
      MY_LOGE("Invalid input format(0x%x)", fmt);
      return MFALSE;
    }
    mInfo->mpTNCSBuf = acquireTNCSOBuffer(isMainCam);
    rEnqueData.mTNCSO.mpBuf = mInfo->mpTNCSBuf;
  } else {
    if (isMainCam) {
      rEnqueData.mTIMGI.mBufId =
          pNodeRequest->mapBufferID(TID_MAN_FULL_RAW, INPUT);
      mInfo->mpTNCSBuf = acquireTNCSOBuffer(isMainCam);
      rEnqueData.mTNCSO.mpBuf = mInfo->mpTNCSBuf;
    } else {
      rEnqueData.mTIMGI.mBufId =
          pNodeRequest->mapBufferID(TID_SUB_FULL_RAW, INPUT);
      mInfo->mpTNCSBufSub = acquireTNCSOBuffer(isMainCam);
      rEnqueData.mTNCSO.mpBuf = mInfo->mpTNCSBufSub;
    }
    // decide raw or rgb input
    auto fmt =
          pNodeRequest->acquireBuffer(rEnqueData.mTIMGI.mBufId)->getImgFormat();
    if (isRgbFormat((EImageFormat)fmt)) {
      MY_LOGD("get rgb input(0x%x)", fmt);
      rEnqueData.mStage = EStage_TR_G2Y;
      mInfo->isRgbRep = MTRUE;
    } else {
      rEnqueData.mStage = EStage_TR_R2Y;
    }
  }
  prepareEnqueData(enqueData, isMainCam);

  MY_LOGI("isYuvRep: %d, isRgbRep: %d, isRgbwIn: %d, scaleNum: %u"
          ", isLowIso: %d, AiSegFlow: %d, isFR: %d",
          mInfo->isYuvRep, mInfo->isRgbRep, mInfo->isRgbwIn, scaleLayer,
          (mInfo->mLPNRMode == LPNRMODE_LOW_ISO), aiSegFlow,
          (mInfo->mFRCtrler != nullptr));

  // prepare TIMGI buffer(s)
  if (mInfo->isRgbwIn) {
    rEnqueData.mTIMGI.mpBuf = fGetBufferFromBatch(rEnqueData.mTIMGI.mBufId,
                                                  BATCH_BUFFER_TYPE_RGBW_RGB);
  } else if (mInfo->isSwLtm) {
    rEnqueData.mTIMGI.mpBuf = mInfo->mpSwLtmOutBuf;
  } else {
    rEnqueData.mTIMGI.mpBuf =
        pNodeRequest->acquireBuffer(rEnqueData.mTIMGI.mBufId);
  }
  if (rEnqueData.mTIMGI.mpBuf == nullptr) {
    MY_LOGE("mTIMGI is nullptr");
    return MFALSE;
  }

  MSize fullSize = rEnqueData.mTIMGI.mpBuf->getImgSize();
  auto& round1Buf = isMainCam ? mInfo->mpRound1 : mInfo->mpRound1Sub;

  std::vector<MSize> sizeList(scaleLayer);
  for (size_t i = 0; i < scaleLayer; i++) {
    if (i == 0) {
      sizeList[i] = fullSize;
      continue;
    }
    MSize inSize = sizeList[i - 1];
    sizeList[i] = MSize(getScaledSize(inSize.w), getScaledSize(inSize.h));
  }

  // prepare YUVOs output buffer, from small to large
  for (int i = (scaleLayer - 1); i >= 0; i--) {
    // prepare buffer of layer 4 in another function if layer 4 exists
    if (i >= 4)
      continue;

    // TODO(MTK): align limitation?
    EImageFormat fmt = (i == 0) ? eImgFmt_MTK_YUV_P010 : eImgFmt_MTK_YUV_P012;
    std::shared_ptr<IIBuffer> pWorkingBuffer =
        pNode->mpBufferPool->getImageBuffer(
            sizeList[i], fmt, mInfo->mColorSpace, MSize(64, 4));

    auto SetOutput = [&](int layer, mcam::IImageBuffer* buf) {
      P2Output* o;

      if (layer == 0) {
        o = &rEnqueData.mTYUVO;
      } else if (layer == 1) {
        o = &rEnqueData.mTYUV2O;
      } else if (layer == 2) {
        o = &rEnqueData.mTYUV3O;
      } else if (layer == 3) {
        o = &rEnqueData.mTYUV4O;
      } else {
        MY_LOGW("out of support layers, layer(%d)", i);
        return;
      }

      o->mpBuf = buf;
      o->mHasCrop = MFALSE;
      o->mCropRegion =
          MRect(MPoint(0, 0), (i == 0) ? fullSize : sizeList[i - 1]);
    };

    SetOutput(i, pWorkingBuffer->getBufPtr());
    // Push to resource holder
    mInfo->pHolder->mpBuffers.push_back(pWorkingBuffer);
    round1Buf.push_back(pWorkingBuffer);
  }
  rEnqueData.mTaskId = mTaskId;
  pEnqueData.push_back(enqueData);

  if (scaleLayer == 5) {
    std::shared_ptr<P2EnqueData> data = std::make_shared<P2EnqueData>();
    MBOOL isL4Prepared = fPrepareL4TrawEnqueData(data, sizeList);
    if (isL4Prepared)
      pEnqueData.push_back(data);
    MY_LOGI("Prepare Layer 4 enqueData %s", isL4Prepared ? "succeed" : "fail");
  }

  auto ret = enqueISP(pEnqueData, waitForTiming, timing);
  if (!ret) {
    MY_LOGE("main sensor: downsize failed!");
    return MFALSE;
  }
  if (!mInfo->isCShot)
    pNode->onNotifyNextCapture(
              NSPipelinePlugin::eTiming_P2_Begin, mInfo->mpRequest);

  return MTRUE;
}

MBOOL
EnqueISPWorker_R2Y::fPrepareWTrawEnqueData(
    std::shared_ptr<P2EnqueData>& enqueData) {
  if (enqueData == nullptr) {
    return MFALSE;
  }

  P2EnqueData& rEnqueData = *enqueData.get();
  bool isMainCam = isMainCamTask(mTaskId);
  std::shared_ptr<CaptureFeatureNodeRequest> pNodeRequest =
      mInfo->mpNodeRequest;

  if (isMainCam) {
    rEnqueData.mTIMGI.mBufId =
        pNodeRequest->mapBufferID(TID_MAN_FULL_RAW, INPUT);
  } else {
    rEnqueData.mTIMGI.mBufId =
        pNodeRequest->mapBufferID(TID_SUB_FULL_RAW, INPUT);
  }
  rEnqueData.mTIMGI.mpBuf = fGetBufferFromBatch(rEnqueData.mTIMGI.mBufId,
                                                BATCH_BUFFER_TYPE_RGBW_W);
  if (rEnqueData.mTIMGI.mpBuf == nullptr) {
    MY_LOGE("TIMGI is nullptr");
    return MFALSE;
  }

  prepareEnqueData(enqueData, isMainCam);

  P2ANode* pNode = mInfo->mNode;
  MSize wSize = rEnqueData.mTIMGI.mpBuf->getImgSize();
  EImageFormat fmt = eImgFmt_BAYER12;
  std::shared_ptr<IIBuffer> pWorkingBuffer =
      pNode->mpBufferPool->getImageBuffer(
          wSize, fmt, mInfo->mColorSpace, MSize(64, 4));
  rEnqueData.mTIMGO.mpBuf = pWorkingBuffer->getBufPtr();
  mInfo->pHolder->mpBuffers.push_back(pWorkingBuffer);

  rEnqueData.mStage = EStage_TR_W;
  rEnqueData.mTaskId = mTaskId;

  return MTRUE;
}

mcam::IImageBuffer*
EnqueISPWorker_R2Y::fGetBufferFromBatch(BufferID_T bufferId,
                                        BATCH_BUFFER_TYPE bufferType) {
  mcam::IImageBuffer* ret = nullptr;
  std::vector<mcam::IImageBuffer*> buffers =
      mInfo->mpNodeRequest->acquireBufferMulti(bufferId);

  if (buffers.size() < 2) {
    MY_LOGE("buffers number is %lu less than 2", buffers.size());
    return ret;
  }

  if (bufferType == BATCH_BUFFER_TYPE_RGBW_RGB) {
    ret = buffers[0];
  } else if (bufferType == BATCH_BUFFER_TYPE_RGBW_W) {
    ret = buffers[1];
  }

  return ret;
}

MBOOL
EnqueISPWorker_R2Y::fPrepareL4TrawEnqueData(
    std::shared_ptr<P2EnqueData> &enqueData,
    const std::vector<MSize> &sizeList) {
  int layer = 4;
  P2EnqueData& rEnqueData = *enqueData.get();
  P2ANode* pNode = mInfo->mNode;
  bool isMainCam = isMainCamTask(mTaskId);
  auto& round1Buf = isMainCam ? mInfo->mpRound1 : mInfo->mpRound1Sub;

  if (!round1Buf.empty()) {
    rEnqueData.mTIMGI.mpBuf = round1Buf[0]->getBufPtr();

    if (mInfo->isYuvRep)
      rEnqueData.mStage = EStage_TR_Y2Y_F4_Y;
    else if (mInfo->isRgbRep)
      rEnqueData.mStage = EStage_TR_Y2Y_F4_G;
    else
      rEnqueData.mStage = EStage_TR_Y2Y_F4;

    prepareEnqueData(enqueData, isMainCam);

    EImageFormat fmt = eImgFmt_MTK_YUV_P012;
    std::shared_ptr<IIBuffer> pWorkingBuffer =
        pNode->mpBufferPool->getImageBuffer(
            sizeList[layer], fmt, mInfo->mColorSpace, MSize(64, 4));

    P2Output* o = &rEnqueData.mTYUV2O;;
    o->mpBuf = pWorkingBuffer->getBufPtr();
    o->mHasCrop = MFALSE;
    o->mCropRegion = MRect(MPoint(0, 0), sizeList[layer-1]);

    mInfo->pHolder->mpBuffers.push_back(pWorkingBuffer);
    // push the yuv_F4 at the begin of round1Buf[]
    round1Buf.insert(round1Buf.begin(), pWorkingBuffer);

    rEnqueData.mTaskId = mTaskId;
  } else {
    MY_LOGW("can not find LPNR first round buffer");
    return MFALSE;
  }
  return MTRUE;
}

MBOOL
EnqueISPWorker_R2Y::fLPNR2ndRound(const std::shared_ptr<sem_t>& waitForTiming,
                                  eWaitTiming timing) {
  MBOOL ret = MTRUE;
  bool isMainCam = isMainCamTask(mTaskId);
  auto& round1Buf = isMainCam ? mInfo->mpRound1 : mInfo->mpRound1Sub;
  if (round1Buf.empty()) {
    MY_LOGF("can not find LPNR first round buffer");
    return MFALSE;
  }

  std::vector<std::shared_ptr<P2EnqueData>> pEnqueData;
  MBOOL isLowISO = (mInfo->mLPNRMode == LPNRMODE_LOW_ISO);
  MUINT32 scaleLayer = isMainCam ? mInfo->mScaleLayer : mInfo->mSubScaleLayer;
  P2ANode* pNode = mInfo->mNode;
  std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq = mInfo->mpNodeRequest;
  MUINT32 lastLayer = mInfo->mScaleLayer - 1;
  // FR only support main cam so far
  auto frCtrler = mInfo->pHolder->mpFRCtrler;
  bool isFR = ((frCtrler && isMainCam) ? true : false);

  // process AI Color by Traw F1 or not
  bool aiColorEnable = isMainCam ? mInfo->mAIColorEnable :
      mInfo->mSubAIColorEnable;
  bool nrEnable = isMainCam ? mInfo->mNrEnable : mInfo->mSubNrEnable;
  bool eeEnable = isMainCam ? mInfo->mEeEnable : mInfo->mSubEeEnable;
  auto aiSegFlow = isMainCam ? mInfo->mAiSegFlow : mInfo->mSubAiSegFlow;
  auto captureAiSeg = isMainCam ? mInfo->mCaptureAiSeg :
                                    mInfo->mSubCaptureAiSeg;
  if (aiSegFlow == AiSegHelper::LPNR_AISEG_FLOW_TRAW_F1 ||
      aiSegFlow == AiSegHelper::LPNR_AISEG_FLOW_TRAW_F0) {
    ICaptureAIColor::ProcessInParam processInParam = {
      .image = aiSegFlow == AiSegHelper::LPNR_AISEG_FLOW_TRAW_F1 ?
          round1Buf[lastLayer-1]->getBufPtr() :
          round1Buf[lastLayer]->getBufPtr(),
    };
    MY_LOGD("wait 1stRound process done +");
    int retSem = sem_wait(waitForTiming.get());
    if (retSem != 0) {
      MY_LOGE("sem_wait() failed");
    }
    MY_LOGD("wait 1stRound process done -");
    captureAiSeg->process(processInParam);
  }

  int round = 1;
  for (int i = 0; i < scaleLayer; i++) {
    MUINT32 lastLayer = scaleLayer - 1;
    bool isLastLayer = (i == lastLayer);
    std::shared_ptr<P2EnqueData> enqueData = std::make_shared<P2EnqueData>();
    P2EnqueData& rEnqueData = *enqueData.get();

    prepareEnqueData(enqueData, isMainCam);
    rEnqueData.mRound = (++round);
    rEnqueData.mTaskId = mTaskId;
    rEnqueData.mScaleIndex = (scaleLayer - i - 1);

    // prepare imgi
    if (pNode->mDumpControl.mPerStgOdt) {
      auto refbuf = round1Buf[i]->getBufPtr();
      MSize inputSize = refbuf->getImgSize();
      EImageFormat fmt =
          static_cast<EImageFormat>(refbuf->getImgFormat());
      std::shared_ptr<IIBuffer> pWorkingBuffer =
          pNode->mpBufferPool->getImageBuffer(
              inputSize, fmt, mInfo->mColorSpace, MSize(64, 4));
      rEnqueData.mIMGI.mpBuf = pWorkingBuffer->getBufPtr();
      // Push to resource holder
      mInfo->pHolder->mpBuffers.push_back(pWorkingBuffer);
    } else {
      rEnqueData.mIMGI.mpBuf = round1Buf[i]->getBufPtr();
    }

    // prepare recdsi
    if (!pEnqueData.empty()) {
      if (pNode->mDumpControl.mPerStgOdt) {
        auto refbuf = pEnqueData.back()->mIMG3O.mpBuf;
        MSize recSize = refbuf->getImgSize();
        EImageFormat fmt =
            static_cast<EImageFormat>(refbuf->getImgFormat());
        std::shared_ptr<IIBuffer> pWorkingBuffer =
            pNode->mpBufferPool->getImageBuffer(
                recSize, fmt, mInfo->mColorSpace, MSize(64, 4));
        rEnqueData.mRECDSI.mpBuf = pWorkingBuffer->getBufPtr();
        // Push to resource holder
        mInfo->pHolder->mpBuffers.push_back(pWorkingBuffer);
      } else {
        rEnqueData.mRECDSI.mpBuf = pEnqueData.back()->mIMG3O.mpBuf;
      }
    }

    // prepare output buffer for each layer recontruction
    // For low ISO mode, the output of last layer would be set into JPEG YUV
    if (!(isLowISO && isLastLayer)) {
      MSize recSize = rEnqueData.mIMGI.mpBuf->getImgSize();
      EImageFormat fmt =
          static_cast<EImageFormat>(rEnqueData.mIMGI.mpBuf->getImgFormat());
      std::shared_ptr<IIBuffer> pWorkingBuffer =
          pNode->mpBufferPool->getImageBuffer(
              recSize, fmt, mInfo->mColorSpace, MSize(64, 4));
      rEnqueData.mIMG3O.mpBuf = pWorkingBuffer->getBufPtr();
      // Push to resource holder
      mInfo->pHolder->mpBuffers.push_back(pWorkingBuffer);
    }

    // Set stage
    switch (rEnqueData.mScaleIndex) {
      case 0:
        if (mInfo->isYuvRep) {
          if (isLowISO) {
            rEnqueData.mStage = EStage_P2_PQ_DIP_MS_F0_Y;
            rEnqueData.mTNCI.mpBuf = mInfo->mpTNCSBuf;
          } else {
            rEnqueData.mStage = EStage_P2_MS_F0_H_Y;
          }
        } else if (mInfo->isRgbRep) {
          if (isLowISO) {
            rEnqueData.mStage = EStage_P2_PQ_DIP_MS_F0_G;
            rEnqueData.mTNCI.mpBuf = mInfo->mpTNCSBuf;
          } else {
            rEnqueData.mStage = EStage_P2_MS_F0_H_G;
          }
        } else {
          if (isLowISO) {
            if (isFR) {
              rEnqueData.mStage = EStage_P2_MS_F0;
              rEnqueData.mIMG2O.mpBuf = frCtrler->dipImg2oBuf().get();
              rEnqueData.mIMG3O.mpBuf = frCtrler->dipImg3oBuf().get();
              rEnqueData.mTNCI.mpBuf = mInfo->mpTNCSBuf;
            } else {
              rEnqueData.mStage = EStage_P2_PQ_DIP_MS_F0;
              rEnqueData.mTNCI.mpBuf = isMainCam ? mInfo->mpTNCSBuf
                                                : mInfo->mpTNCSBufSub;
            }
          } else {
            rEnqueData.mStage = EStage_P2_MS_F0_H;
          }
        }
        break;
      case 1:
        if (mInfo->isYuvRep) {
          if (1 == lastLayer) {
            rEnqueData.mStage =
                isLowISO ? EStage_P2_MS_F1L_Y : EStage_P2_MS_F1L_H_Y;
          } else {
            rEnqueData.mStage =
                isLowISO ? EStage_P2_MS_F1_Y : EStage_P2_MS_F1_H_Y;
          }
        } else if (mInfo->isRgbRep) {
          if (1 == lastLayer) {
            rEnqueData.mStage =
                isLowISO ? EStage_P2_MS_F1L_G : EStage_P2_MS_F1L_H_G;
          } else {
            rEnqueData.mStage =
                isLowISO ? EStage_P2_MS_F1_G : EStage_P2_MS_F1_H_G;
          }
        } else {
          if (1 == lastLayer) {
            rEnqueData.mStage =
                isLowISO ? EStage_P2_MS_F1L : EStage_P2_MS_F1L_H;
          } else {
            rEnqueData.mStage = isLowISO ? EStage_P2_MS_F1 : EStage_P2_MS_F1_H;
          }
        }
        break;
      case 2:
        if (mInfo->isYuvRep) {
          if (2 == lastLayer) {
            rEnqueData.mStage =
                isLowISO ? EStage_P2_MS_F2L_Y : EStage_P2_MS_F2L_H_Y;
          } else {
            rEnqueData.mStage =
                isLowISO ? EStage_P2_MS_F2_Y : EStage_P2_MS_F2_H_Y;
          }
        } else if (mInfo->isRgbRep) {
          if (2 == lastLayer) {
            rEnqueData.mStage =
                isLowISO ? EStage_P2_MS_F2L_G : EStage_P2_MS_F2L_H_G;
          } else {
            rEnqueData.mStage =
                isLowISO ? EStage_P2_MS_F2_G : EStage_P2_MS_F2_H_G;
          }
        } else {
          if (2 == lastLayer) {
            rEnqueData.mStage =
                isLowISO ? EStage_P2_MS_F2L : EStage_P2_MS_F2L_H;
          } else {
            rEnqueData.mStage = isLowISO ? EStage_P2_MS_F2 : EStage_P2_MS_F2_H;
          }
        }
        break;
      case 3:
        if (mInfo->isYuvRep) {
          if (3 == lastLayer) {
            rEnqueData.mStage =
                isLowISO ? EStage_P2_MS_F3L_Y : EStage_P2_MS_F3L_H_Y;
          } else {
            rEnqueData.mStage =
                isLowISO ? EStage_P2_MS_F3_Y : EStage_P2_MS_F3_H_Y;
          }
        } else if (mInfo->isRgbRep) {
          if (3 == lastLayer) {
            rEnqueData.mStage =
                isLowISO ? EStage_P2_MS_F3L_G : EStage_P2_MS_F3L_H_G;
          } else {
            rEnqueData.mStage =
                isLowISO ? EStage_P2_MS_F3_G : EStage_P2_MS_F3_H_G;
          }
        } else {
          if (3 == lastLayer) {
            rEnqueData.mStage =
                isLowISO ? EStage_P2_MS_F3L : EStage_P2_MS_F3L_H;
          } else {
            rEnqueData.mStage = isLowISO ? EStage_P2_MS_F3 : EStage_P2_MS_F3_H;
          }
        }
        break;
      case 4:
        if (mInfo->isYuvRep) {
          rEnqueData.mStage =
              isLowISO ? EStage_P2_MS_F4L_Y : EStage_P2_MS_F4L_H_Y;
        } else if (mInfo->isRgbRep) {
          rEnqueData.mStage =
              isLowISO ? EStage_P2_MS_F4L_G : EStage_P2_MS_F4L_H_G;
        } else {
          rEnqueData.mStage = isLowISO ? EStage_P2_MS_F4L : EStage_P2_MS_F4L_H;
        }
        break;
      default:
        break;
    }

    // shot to thumbnail (postview) from reconstruction layer 3
    if (rEnqueData.mScaleIndex == 1 && isMainCam) {
      BufferID_T uOPostview = pNodeReq->mapBufferID(TID_POSTVIEW, OUTPUT);

      if (uOPostview != NULL_BUFFER) {
        MUINT32 trans = pNodeReq->getImageTransform(uOPostview);
        rEnqueData.mWDMAO.mBufId = uOPostview;
        rEnqueData.mWDMAO.mTypeId = TID_POSTVIEW;
        rEnqueData.mWDMAO.mHasCrop = MTRUE;
        rEnqueData.mWDMAO.mTrans = trans;
        rEnqueData.mWDMAO.mEarlyRelease = true;
        rEnqueData.mWDMAO.mSrcRelatedCrop = true;

        if (mInfo->isVsdof) {
          FovCalculator::FovInfo fovInfo;
          if (pNode->mpFOVCalculator->getIsEnable() &&
              pNode->mpFOVCalculator->getFovInfo(mInfo->mSensorId, fovInfo)) {
            const MSize srcSize =
                MSize(fovInfo.mFOVCropRegion.s.w, fovInfo.mFOVCropRegion.s.h);
            mcam::IImageBuffer* pBuf = pNodeReq->acquireBuffer(uOPostview);
            const MSize imgSize = pBuf->getImgSize();
            const MSize dstSize = MSize(imgSize.w, imgSize.h);
            MRect srcCrop;
            CropCalculator::evaluate(srcSize, dstSize, srcCrop);
            rEnqueData.mWDMAO.mCropRegion.p.x =
                fovInfo.mFOVCropRegion.p.x + srcCrop.p.x;
            rEnqueData.mWDMAO.mCropRegion.p.y =
                fovInfo.mFOVCropRegion.p.y + srcCrop.p.y;
            rEnqueData.mWDMAO.mCropRegion.s = srcCrop.s;
          }
        }
      }
    }

    // get AiSeg Result.
    if ((aiColorEnable && rEnqueData.mScaleIndex == 1) ||
        ((nrEnable || eeEnable) && rEnqueData.mScaleIndex == 0) ||
        (mInfo->mIsCallbackAiSeg && rEnqueData.mScaleIndex == 1)) {
      fPrepareAiCaptureInfo();
      if (mInfo->mIsCallbackAiSeg) {
        fCallbackAiSegMap();
      }
    }

    // prepare AIColor EnqueData
    // under AIColor, last P2-PQ-DIP are processed in AI Color round
    if (aiColorEnable && rEnqueData.mScaleIndex == 1) {
      MY_LOGI("prepare pre AI Color enqueData");
      fPrepareAIColorEnqueData(enqueData);
      pEnqueData.push_back(enqueData);
      pEnqueData.back()->mbIsAIColor = MTRUE;

      ret = enqueISP(pEnqueData, waitForTiming, timing);
      return ret;
    }

    pEnqueData.push_back(enqueData);
  }

  // set DIP-PQDIP for high ISO mode
  if (!isLowISO) {
    std::shared_ptr<P2EnqueData> enqueData = std::make_shared<P2EnqueData>();
    P2EnqueData& rEnqueData = *enqueData.get();

    rEnqueData.mIMGI.mpBuf = pEnqueData.back()->mIMG3O.mpBuf;
    rEnqueData.mRound = (pEnqueData.back()->mRound + 1);
    rEnqueData.mTNCI.mpBuf = isMainCam ? mInfo->mpTNCSBuf
                                      : mInfo->mpTNCSBufSub;
    prepareEnqueData(enqueData, isMainCam);
    rEnqueData.mTaskId = isMainCam ? TASK_LPNR_MAIN_PQ : TASK_LPNR_SUB_PQ;

    if (mInfo->isYuvRep) {
      rEnqueData.mStage = EStage_P2_PQ_DIP_Y2Y_Y;
    } else if (mInfo->isRgbRep) {
      rEnqueData.mStage = EStage_P2_PQ_DIP_Y2Y_G;
    } else {
      if (isFR) {
        rEnqueData.mStage = EStage_P2_Y2Y;
        rEnqueData.mIMG2O.mpBuf = frCtrler->dipImg2oBuf().get();
        rEnqueData.mIMG3O.mpBuf = frCtrler->dipImg3oBuf().get();
      } else {
        rEnqueData.mStage = EStage_P2_PQ_DIP_Y2Y;
      }
    }

    pEnqueData.push_back(enqueData);
  }

  if (nrEnable) {
    fPrepareNrEnqueData(pEnqueData.back());
  }
  if (eeEnable) {
    fPrepareEeEnqueData(pEnqueData.back());
  }

  pEnqueData.back()->mbIsRec = MTRUE;
  if (isFR) {
    pEnqueData.back()->mbIsFR = MTRUE;
  }

  if (isFR) {
    ret = enqueISP(pEnqueData, waitForTiming, timing);
  } else {
    if (isMainCam) {
      ret = fMainFullCommon(pEnqueData, waitForTiming, timing);
    } else {
      ret = fSubFullCommon(pEnqueData, waitForTiming, timing);
    }
  }

  return ret;
}

MBOOL
EnqueISPWorker_R2Y::fPrepareAIColorEnqueData(
    std::shared_ptr<P2EnqueData> &enqueData) {
  P2EnqueData& rEnqueData = *enqueData.get();
  // prepare AI Color enqueData
  bool isMainCam = isMainCamTask(mTaskId);
  P2ANode* pNode = mInfo->mNode;
  MBOOL isLowISO = (mInfo->mLPNRMode == LPNRMODE_LOW_ISO);

  rEnqueData.mCSMCSI.mpBuf = isMainCam ? mInfo->label_map.get() :
      mInfo->sub_label_map.get();

  // allocate CSMC"S" buffer
  MSize csmcsoSize =
      MSize(ISPHalUtility::getTuningSize(ISPHalUtility::AIColor_Stat), 1);
  std::shared_ptr<IIBuffer> csmcsoWorkingBuffer =
      pNode->mpBufferPool->getImageBuffer(csmcsoSize, eImgFmt_STA_BYTE);
  rEnqueData.mCSMCSO.mpBuf = csmcsoWorkingBuffer->getBufPtr();
  mInfo->pHolder->mpBuffers.push_back(csmcsoWorkingBuffer);
  // allocate CSMC buffer
  MSize out_csmciSize = MSize(400, 400);
  std::shared_ptr<IIBuffer> out_csmciWorkingBuffer =
      pNode->mpBufferPool->getImageBuffer(out_csmciSize, eImgFmt_STA_3BYTE);
  rEnqueData.mOUT_CSMCI.mpBuf = out_csmciWorkingBuffer->getBufPtr();
  mInfo->pHolder->mpBuffers.push_back(out_csmciWorkingBuffer);

  // Do TNC at F1 stage
  rEnqueData.mTNCI.mpBuf = isMainCam ? mInfo->mpTNCSBuf : mInfo->mpTNCSBufSub;

  if (isMainCam) {
    mInfo->aIColorBufs.mpIMG3O =  rEnqueData.mIMG3O.mpBuf;
    mInfo->aIColorBufs.mpCSMCSOBuf = rEnqueData.mCSMCSO.mpBuf;
    mInfo->aIColorBufs.mpCSMCIBuf = rEnqueData.mOUT_CSMCI.mpBuf;
  } else {
    mInfo->aIColorBufs.mpSubIMG3O =  rEnqueData.mIMG3O.mpBuf;
    mInfo->aIColorBufs.mpCSMCSOBufSub = rEnqueData.mCSMCSO.mpBuf;
    mInfo->aIColorBufs.mpCSMCIBufSub = rEnqueData.mOUT_CSMCI.mpBuf;
  }

  // if there are only 2 layer, stage CSMC is the last layer
  bool isLayerNum2 = mInfo->mScaleLayer == 2;
  if (mInfo->isYuvRep) {
    rEnqueData.mStage =
        isLayerNum2 ?
            (isLowISO ? EStage_P2_MS_F1L_CSMC_Y : EStage_P2_MS_F1L_H_CSMC_Y) :
            (isLowISO ? EStage_P2_MS_F1_CSMC_Y : EStage_P2_MS_F1_H_CSMC_Y);
  } else if (mInfo->isRgbRep) {
    rEnqueData.mStage =
        isLayerNum2 ?
            (isLowISO ? EStage_P2_MS_F1L_CSMC_G : EStage_P2_MS_F1L_H_CSMC_G) :
            (isLowISO ? EStage_P2_MS_F1_CSMC_G : EStage_P2_MS_F1_H_CSMC_G);
  } else {
    rEnqueData.mStage =
        isLayerNum2 ?
            (isLowISO ? EStage_P2_MS_F1L_CSMC : EStage_P2_MS_F1L_H_CSMC) :
            (isLowISO ? EStage_P2_MS_F1_CSMC : EStage_P2_MS_F1_H_CSMC);
  }

  return MTRUE;
}

MVOID
EnqueISPWorker_R2Y::fPrepareNrEnqueData(
    std::shared_ptr<P2EnqueData> &enqueData) {
  bool isMainCam = isMainCamTask(mTaskId);
  P2EnqueData& rEnqueData = *enqueData.get();
  P2ANode* pNode = mInfo->mNode;
  auto captureAiSeg = isMainCam ? mInfo->mCaptureAiSeg :
      mInfo->mSubCaptureAiSeg;

  // CS NR AiStrengthMapInfo
  MSize strengthMapSize = MSize(400, 400);
  std::shared_ptr<IIBuffer> pNrMapWorkingBuffer =
      pNode->mpBufferPool->getImageBuffer(strengthMapSize, eImgFmt_STA_BYTE);
  rEnqueData.mSNRCSI.mpBuf = pNrMapWorkingBuffer->getBufPtr();
  mInfo->pHolder->mpBuffers.push_back(pNrMapWorkingBuffer);
  mtk::isphal::AiStrengthMapInfo nrStrengthMapInfo = {
    .mapAddress = reinterpret_cast<uint8_t*>(
        pNrMapWorkingBuffer->getBufPtr()->getBufVA(0)),
    .mapWidth = static_cast<uint32_t>(strengthMapSize.w),
    .mapHeight = static_cast<uint32_t>(strengthMapSize.h)
  };
  if (isMainCam) {
    mInfo->mNrStrengthMapInfo = nrStrengthMapInfo;
  } else {
    mInfo->mSubNrStrengthMapInfo = nrStrengthMapInfo;
  }

  MY_LOGD("SNRCSI: buf ptr(%p), map size(%ux%u)",
      nrStrengthMapInfo.mapAddress, nrStrengthMapInfo.mapWidth,
      nrStrengthMapInfo.mapHeight);
}

MVOID
EnqueISPWorker_R2Y::fPrepareEeEnqueData(
    std::shared_ptr<P2EnqueData> &enqueData) {
  bool isMainCam = isMainCamTask(mTaskId);
  P2EnqueData& rEnqueData = *enqueData.get();
  P2ANode* pNode = mInfo->mNode;
  auto captureAiSeg = isMainCam ? mInfo->mCaptureAiSeg :
      mInfo->mSubCaptureAiSeg;

  // CS EE AiStrengthMapInfo
  MSize strengthMapSize = MSize(400, 400);
  std::shared_ptr<IIBuffer> pEeMapWorkingBuffer =
      pNode->mpBufferPool->getImageBuffer(strengthMapSize, eImgFmt_STA_BYTE);
  rEnqueData.mEECSI.mpBuf = pEeMapWorkingBuffer->getBufPtr();
  mInfo->pHolder->mpBuffers.push_back(pEeMapWorkingBuffer);
  mtk::isphal::AiStrengthMapInfo eeStrengthMapInfo = {
    .mapAddress = reinterpret_cast<uint8_t*>(
        pEeMapWorkingBuffer->getBufPtr()->getBufVA(0)),
    .mapWidth = static_cast<uint32_t>(strengthMapSize.w),
    .mapHeight = static_cast<uint32_t>(strengthMapSize.h)
  };
  if (isMainCam) {
    mInfo->mEeStrengthMapInfo = eeStrengthMapInfo;
  } else {
    mInfo->mSubEeStrengthMapInfo = eeStrengthMapInfo;
  }

  MY_LOGD("EECSI: buf ptr(%p), map size(%ux%u)",
      eeStrengthMapInfo.mapAddress, eeStrengthMapInfo.mapWidth,
      eeStrengthMapInfo.mapHeight);
}

MVOID
EnqueISPWorker_R2Y::fPrepareAiCaptureInfo() {
  bool isMainCam = isMainCamTask(mTaskId);
  auto captureAiSeg = isMainCam ? mInfo->mCaptureAiSeg :
      mInfo->mSubCaptureAiSeg;
  // get AI Color result
  std::shared_ptr<IImageBuffer> label_map;
  mtk::isphal::AiCaptureInfo aiCaptureInfo;
  CAM_TRACE_BEGIN("p2a:AiSeg:getResult");
  captureAiSeg->getResult(label_map, aiCaptureInfo);
  CAM_TRACE_END();
  if (label_map == nullptr || aiCaptureInfo.mapAddress == nullptr ||
      aiCaptureInfo.imgAddress == nullptr) {
    MY_LOGF("null label_map: %d, null aiCaptureInfo.mapAddress: %d, "
        "null aiCaptureInfo.imgAddress: %d", label_map == nullptr,
        aiCaptureInfo.mapAddress == nullptr,
        aiCaptureInfo.imgAddress == nullptr);
  }
  if (isMainCam) {
    mInfo->aiCaptureInfo = aiCaptureInfo;
    mInfo->label_map = label_map;
  } else {
    mInfo->subAiCaptureInfo = aiCaptureInfo;
    mInfo->sub_label_map = label_map;
  }
  MY_LOGD("get AiSeg result done");
}

MVOID
EnqueISPWorker_R2Y::fCallbackAiSegMap() {
  std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq = mInfo->mpNodeRequest;
  auto aisegMapBufId = pNodeReq->mapBufferID(TID_AISEG_MAP_YUV, OUTPUT);
  mcam::IImageBuffer* aisegMapBuf = pNodeReq->acquireBuffer(aisegMapBufId);

  uint32_t mapSize = mInfo->aiCaptureInfo.width * mInfo->aiCaptureInfo.height;
  memcpy(reinterpret_cast<void*>(aisegMapBuf->getBufVA(0)),
      reinterpret_cast<void*>(mInfo->aiCaptureInfo.PersonMapAddress +
      mInfo->aiCaptureInfo.PersonLabelMapOffset), mapSize);
  memcpy(reinterpret_cast<void*>(aisegMapBuf->getBufVA(0) + mapSize),
      reinterpret_cast<void*>(mInfo->aiCaptureInfo.PersonMapAddress +
      mInfo->aiCaptureInfo.PersonCVMapOffset), mapSize);
  MY_LOGD("copy the ai seg. map to output stream");
}

MBOOL
EnqueISPWorker_R2Y::fLPNRAIColorRound(
    const std::shared_ptr<sem_t>& waitForTiming, eWaitTiming timing) {
  if (waitForTiming != NULL) {
    MY_LOGD("wait CSMCS done +");
    int retSem = sem_wait(waitForTiming.get());
    if (retSem != 0) {
      MY_LOGE("sem_wait() failed");
    }
    MY_LOGD("wait CSMCS done -");
  } else {
    MY_LOGF("should wait previous CSMCS finished");
  }

  MBOOL ret = MTRUE;
  std::vector<std::shared_ptr<P2EnqueData>> pEnqueData;
  bool isMainCam = isMainCamTask(mTaskId);
  MBOOL isLowISO = (mInfo->mLPNRMode == LPNRMODE_LOW_ISO);
  P2ANode* pNode = mInfo->mNode;
  std::shared_ptr<P2EnqueData> enqueData = std::make_shared<P2EnqueData>();
  P2EnqueData& rEnqueData = *enqueData.get();
  rEnqueData.mTaskId = mTaskId;

  // FR only support main cam so far
  auto frCtrler = mInfo->pHolder->mpFRCtrler;
  bool isFR = ((frCtrler && isMainCam) ? true : false);

  prepareEnqueData(enqueData, isMainCam);
  auto& round1Buf = isMainCam ? mInfo->mpRound1 : mInfo->mpRound1Sub;
  if (round1Buf.empty()) {
    MY_LOGF("can not find LPNR first round buffer");
    return MFALSE;
  }

  // cache control before next user using
  if (isMainCam) {
    mInfo->aIColorBufs.mpCSMCIBuf->syncCache(mcam::eCACHECTRL_FLUSH);
    mInfo->aIColorBufs.mpCSMCSOBuf->syncCache(mcam::eCACHECTRL_INVALID);
  } else {
    mInfo->aIColorBufs.mpCSMCIBufSub->syncCache(mcam::eCACHECTRL_FLUSH);
    mInfo->aIColorBufs.mpCSMCSOBufSub->syncCache(mcam::eCACHECTRL_INVALID);
  }

  // prepare input buffers
  rEnqueData.mIMGI.mpBuf = round1Buf[mInfo->mScaleLayer-1]->getBufPtr();
  rEnqueData.mRECDSI.mpBuf = isMainCam ? mInfo->aIColorBufs.mpIMG3O :
                                         mInfo->aIColorBufs.mpSubIMG3O;
  if (isLowISO) {
    if (isMainCam) {
      rEnqueData.mCSMCI.mpBuf = mInfo->aIColorBufs.mpCSMCIBuf;
      rEnqueData.mIN_CSMCSO.mpBuf = mInfo->aIColorBufs.mpCSMCSOBuf;
    } else {
      rEnqueData.mCSMCI.mpBuf = mInfo->aIColorBufs.mpCSMCIBufSub;
      rEnqueData.mIN_CSMCSO.mpBuf = mInfo->aIColorBufs.mpCSMCSOBufSub;
    }
  }

  // If high iso, prepare output buffer of P2
  if (!isLowISO) {
    MSize recSize = rEnqueData.mIMGI.mpBuf->getImgSize();
    EImageFormat fmt =
        static_cast<EImageFormat>(rEnqueData.mIMGI.mpBuf->getImgFormat());
    std::shared_ptr<IIBuffer> pWorkingBuffer =
        pNode->mpBufferPool->getImageBuffer(
            recSize, fmt, mInfo->mColorSpace, MSize(64, 4));
    rEnqueData.mIMG3O.mpBuf = pWorkingBuffer->getBufPtr();
    // Push to resource holder
    mInfo->pHolder->mpBuffers.push_back(pWorkingBuffer);
  }

  // set stage
  if (mInfo->isYuvRep) {
    if (isLowISO) {
      rEnqueData.mStage = EStage_P2_PQ_DIP_MS_F0_Y;
    } else {
      rEnqueData.mStage = EStage_P2_MS_F0_H_Y;
    }
  } else if (mInfo->isRgbRep) {
    if (isLowISO) {
      rEnqueData.mStage = EStage_P2_PQ_DIP_MS_F0_G;
    } else {
      rEnqueData.mStage = EStage_P2_MS_F0_H_G;
    }
  } else {
    if (isLowISO) {
      if (isFR) {
        rEnqueData.mStage = EStage_P2_MS_F0;
        rEnqueData.mIMG2O.mpBuf = frCtrler->dipImg2oBuf().get();
        rEnqueData.mIMG3O.mpBuf = frCtrler->dipImg3oBuf().get();
      } else {
        rEnqueData.mStage = EStage_P2_PQ_DIP_MS_F0;
      }
    } else {
      rEnqueData.mStage = EStage_P2_MS_F0_H;
    }
  }
  pEnqueData.push_back(enqueData);

  // set DIP-PQDIP for high ISO mode
  if (!isLowISO) {
    std::shared_ptr<P2EnqueData> data = std::make_shared<P2EnqueData>();
    P2EnqueData& rData = *data.get();

    rData.mIMGI.mpBuf = pEnqueData.back()->mIMG3O.mpBuf;
    if (isMainCam) {
      rData.mCSMCI.mpBuf = mInfo->aIColorBufs.mpCSMCIBuf;
      rData.mIN_CSMCSO.mpBuf = mInfo->aIColorBufs.mpCSMCSOBuf;
    } else {
      rData.mCSMCI.mpBuf = mInfo->aIColorBufs.mpCSMCIBufSub;
      rData.mIN_CSMCSO.mpBuf = mInfo->aIColorBufs.mpCSMCSOBufSub;
    }
    prepareEnqueData(data, isMainCam);
    rData.mTaskId = isMainCam ? TASK_LPNR_MAIN_PQ : TASK_LPNR_SUB_PQ;

    if (mInfo->isYuvRep) {
      rData.mStage = EStage_P2_PQ_DIP_Y2Y_Y;
    } else if (mInfo->isRgbRep) {
      rData.mStage = EStage_P2_PQ_DIP_Y2Y_G;
    } else {
      if (isFR) {
        rData.mStage = EStage_P2_Y2Y;
        rData.mIMG2O.mpBuf = frCtrler->dipImg2oBuf().get();
        rData.mIMG3O.mpBuf = frCtrler->dipImg3oBuf().get();
      } else {
        rData.mStage = EStage_P2_PQ_DIP_Y2Y;
      }
    }

    pEnqueData.push_back(data);
  }

  // set CS NR/EE
  bool nrEnable = isMainCam ? mInfo->mNrEnable : mInfo->mSubNrEnable;
  bool eeEnable = isMainCam ? mInfo->mEeEnable : mInfo->mSubEeEnable;
  if (nrEnable) {
    fPrepareNrEnqueData(pEnqueData.back());
  }
  if (eeEnable) {
    fPrepareEeEnqueData(pEnqueData.back());
  }

  pEnqueData.back()->mbIsRec = MTRUE;
  if (isFR) {
    pEnqueData.back()->mbIsFR = MTRUE;
  }

  if (isFR) {
    ret = enqueISP(pEnqueData, waitForTiming, timing);
  } else {
    if (isMainCam) {
      ret = fMainFullCommon(pEnqueData, waitForTiming, timing);
    } else {
      ret = fSubFullCommon(pEnqueData, waitForTiming, timing);
    }
  }

  return ret;
}

MBOOL
EnqueISPWorker_R2Y::fLPNRFrRound(const std::shared_ptr<sem_t>& waitForTiming,
                                  eWaitTiming timing) {
  MBOOL ret = MTRUE;
  bool isMainCam = isMainCamTask(mTaskId);
  auto frCtrler = mInfo->pHolder->mpFRCtrler;

  if (!isMainCam) {
    MY_LOGF("do not support sub cam do FR so far...");
  }

  if (waitForTiming != NULL) {
    MY_LOGD("wait DIP done+");
    int retSem = sem_wait(waitForTiming.get());
    if (retSem != 0) {
      MY_LOGE("sem_wait() failed");
    }
    MY_LOGD("wait DIP done-");
  } else {
    MY_LOGF("should wait previous DIP finished");
  }

  MY_LOGD("do relighting");
  frCtrler->relight();

  MY_LOGD("do pq-dip");
  MBOOL isLowISO = (mInfo->mLPNRMode == LPNRMODE_LOW_ISO);
  std::vector<std::shared_ptr<P2EnqueData>> pEnqueData;
  std::shared_ptr<P2EnqueData> enqueData = std::make_shared<P2EnqueData>();
  P2EnqueData& rEnqueData = *enqueData.get();

  prepareEnqueData(enqueData, isMainCam);
  rEnqueData.mPIMGI.mpBuf = frCtrler->pqDipImgiBuf().get();
  rEnqueData.mTaskId = mTaskId;

  if (isLowISO == MTRUE) {
    rEnqueData.mStage = EStage_PQ_DIP_MS_F0;
  } else {
    rEnqueData.mStage = EStage_PQ_DIP_Y2Y;
  }

  pEnqueData.push_back(enqueData);
  pEnqueData.back()->mbIsRec = MTRUE;

  ret = fMainFullCommon(pEnqueData, waitForTiming, NO_NEED_WAIT);

  return ret;
}

MBOOL
EnqueISPWorker_R2Y::fTncRound(
    const std::shared_ptr<sem_t>& waitForTiming,
    eWaitTiming timing) {
  MINT32 singleStatMode = -1;
  tryGetMetadata<MINT32>(mInfo->mpIMetaApp,
      MTK_CONTROL_CAPTURE_SINGLE_STAT_MODE, singleStatMode);
  if (singleStatMode == 0) {
    MY_LOGD("Simple Capture doesn't need STAT stage");
    return false;
  }

  std::shared_ptr<P2EnqueData> enqueData = std::make_shared<P2EnqueData>();
  P2EnqueData& rEnqueData = *enqueData.get();
  bool isMainCam = isMainCamTask(mTaskId);
  std::shared_ptr<CaptureFeatureNodeRequest> pNodeRequest =
      mInfo->mpNodeRequest;

  auto isBufferNull = [&](const TypeID_T typeId) -> bool {
    BufferID_T bufId = pNodeRequest->mapBufferID(typeId, INPUT);
    if (bufId == NULL_BUFFER) {
      MY_LOGD("simple capture flow without P1 %s buffer input, taskId: %d",
          TypeID2Name(typeId), mTaskId);
      return true;
    }
    return false;
  };

  bool isInYuv = true;
  const TypeID_T capYuvTypeId = isMainCam ? TID_MAN_CAP_YUV : TID_SUB_CAP_YUV;
  const TypeID_T fullRawTypeId = isMainCam ? TID_MAN_FULL_RAW :
      TID_SUB_FULL_RAW;
  if (!isBufferNull(capYuvTypeId)) {
    isInYuv = true;
  } else if (!isBufferNull(fullRawTypeId)) {
    isInYuv = false;
  } else {
    return MFALSE;
  }

  // force to choose the input image format. 1: capture yuv, 0: full raw
  MINT32 debugIsInYuv = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.simple.capture.input.fmt", -1);
  if (debugIsInYuv != -1) {
    isInYuv = !!debugIsInYuv;
    MY_LOGD("Force simple capture flow isYuvIn: %d", isInYuv);
  }

  TypeID_T typeId = isInYuv ? capYuvTypeId : fullRawTypeId;
  MY_LOGD("simple capture flow using P1 %s buffer input, taskId: %d",
      TypeID2Name(typeId), mTaskId);

  writeCommonExifData(mInfo->mpOMetaHal, SIMPLE_CAPTURE_Y2Y_STAT, isInYuv);

  rEnqueData.mpHolder = mInfo->pHolder;
  rEnqueData.mTIMGI.mBufId = pNodeRequest->mapBufferID(typeId, INPUT);
  if (isMainCam) {
    mInfo->mpTNCSBuf = acquireTNCSOBuffer(isMainCam);
    rEnqueData.mTNCSO.mpBuf = mInfo->mpTNCSBuf;
  } else {
    mInfo->mpTNCSBufSub = acquireTNCSOBuffer(isMainCam);
    rEnqueData.mTNCSO.mpBuf = mInfo->mpTNCSBufSub;
  }
  prepareEnqueData(enqueData, isMainCam);

  rEnqueData.mTaskId = mTaskId;
  rEnqueData.mStage = isInYuv ? EStage_TR_Y2Y_STAT : EStage_TR_R2Y_STAT;

  std::vector<std::shared_ptr<P2EnqueData>> pEnqueData { enqueData };
  auto ret = enqueISP(pEnqueData, waitForTiming, timing);
  if (!ret) {
    MY_LOGE("%s sensor: tnc failed!", isMainCam ? "main" : "sub");
    return MFALSE;
  }

  return MTRUE;
}

MBOOL
EnqueISPWorker_R2Y::fFullMain(
    const std::shared_ptr<sem_t>& waitForTiming,
    eWaitTiming timing) {
  std::vector<std::shared_ptr<P2EnqueData>> pEnqueData {};
  std::shared_ptr<P2EnqueData> enqueData = std::make_shared<P2EnqueData>();
  P2EnqueData& rEnqueData = *enqueData.get();

  if (mInfo->isRgbwIn) {
    // first run of RGBW: W->W
    std::shared_ptr<P2EnqueData> data = std::make_shared<P2EnqueData>();
    MBOOL isWPrepared = fPrepareWTrawEnqueData(data);
    if (isWPrepared == MTRUE)
      pEnqueData.push_back(data);
    MY_LOGI("Prepare W enqueData of TR_W under RGBW-in mode %s",
            isWPrepared ? "succeed" : "fail");
    // set W input of second run of RGBW-in: W+RGB->YUV
    rEnqueData.mTIMGWI.mpBuf = data->mTIMGO.mpBuf;
  }
  std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq = mInfo->mpNodeRequest;
  RequestPtr& pRequest = mInfo->mpRequest;
  rEnqueData.mTIMGI.mBufId = pNodeReq->mapBufferID(TID_MAN_FULL_RAW, INPUT);
  rEnqueData.mEnableMFB =
    pRequest->hasFeature(FID_MFNR) && (pRequest->getActiveFrameCount() > 1);
  // Check Raw type
  auto IsPureRaw = [](mcam::IImageBuffer* pBuf) -> MBOOL {
    if (pBuf == NULL)
      return MFALSE;
    MINT64 rawType;
    if (pBuf->getImgDesc(eIMAGE_DESC_ID_RAW_TYPE, rawType))
      return rawType == eIMAGE_DESC_RAW_TYPE_PURE;
    return MFALSE;
  };
  if (mInfo->isRgbwIn) {
    rEnqueData.mTIMGI.mpBuf = fGetBufferFromBatch(rEnqueData.mTIMGI.mBufId,
                                                  BATCH_BUFFER_TYPE_RGBW_RGB);
  } else {
    rEnqueData.mTIMGI.mpBuf = pNodeReq->acquireBuffer(rEnqueData.mTIMGI.mBufId);
  }
  MBOOL isPureRaw = IsPureRaw(rEnqueData.mTIMGI.mpBuf);

  rEnqueData.mTIMGI.mPureRaw = isPureRaw;

  EStage_T stage;
  if (rEnqueData.mEnableMFB) {
    rEnqueData.mbMainFrame = pRequest->isActiveFirstFrame();
    if (rEnqueData.mbMainFrame) {
      stage = mInfo->isRgbwIn ? EStage_BFBLD_BASE_RGBWM : EStage_BFBLD_BASE;
      rEnqueData.mTNCSO.mpBuf = acquireTNCSOBuffer();
      rEnqueData.mTNCSO.mBufId = pNodeReq->mapBufferID(TID_MAN_TNCS, OUTPUT);
      rEnqueData.mTNCSO.mTypeId = TID_MAN_TNCS;
    } else {
      stage = mInfo->isRgbwIn ? EStage_BFBLD_REF_RGBWM : EStage_BFBLD_REF;
    }
    // set specific yuv using IMG2O
    BufferID_T uOSpecYuv = pNodeReq->mapBufferID(TID_MAN_SPEC_YUV, OUTPUT);
    if (uOSpecYuv != NULL_BUFFER) {
      rEnqueData.mIMG2O.mBufId = uOSpecYuv;
      rEnqueData.mIMG2O.mTypeId = TID_MAN_SPEC_YUV;
      rEnqueData.mIMG2O.mHasCrop = mInfo->isVsdof ? MTRUE : MFALSE;
    }
  } else {
    stage = mInfo->isRgbwIn ? EStage_TR_P2_PQ_DIP_RGBWM : EStage_TR_P2_PQ_DIP;
    rEnqueData.mTNCI.mpBuf = mInfo->mpTNCSBuf;
  }
  prepareEnqueData(enqueData, true);
  rEnqueData.mStage = stage;

  pEnqueData.push_back(enqueData);
  bool ret = fMainFullCommon(pEnqueData, waitForTiming, timing);
  return ret;
}

MBOOL
EnqueISPWorker_R2Y::fFullsub(const std::shared_ptr<sem_t>& waitForTiming,
                             eWaitTiming timing) {
  std::shared_ptr<P2EnqueData> enqueData = std::make_shared<P2EnqueData>();
  P2EnqueData& rEnqueData = *enqueData.get();

  std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq = mInfo->mpNodeRequest;
  RequestPtr& pRequest = mInfo->mpRequest;
  rEnqueData.mTIMGI.mBufId = pNodeReq->mapBufferID(TID_SUB_FULL_RAW, INPUT);
  rEnqueData.mTIMGI.mpBuf = pNodeReq->acquireBuffer(rEnqueData.mTIMGI.mBufId);
  rEnqueData.mEnableMFB =
      pRequest->hasFeature(FID_MFNR) && (pRequest->getActiveFrameCount() > 1);
  rEnqueData.mStage = EStage_TR_P2_PQ_DIP;
  rEnqueData.mTNCI.mpBuf = mInfo->mpTNCSBufSub;

  prepareEnqueData(enqueData, false);

  std::vector<std::shared_ptr<P2EnqueData>> pEnqueData { enqueData };
  auto ret = fSubFullCommon(pEnqueData, waitForTiming, timing);
  if (!ret) {
    MY_LOGE("sub sensor: full yuv failed!");
    return MFALSE;
  }
  return MTRUE;
}

MBOOL
EnqueISPWorker_R2Y::fSwLtmRound(
    const std::shared_ptr<sem_t>& waitForTiming, eWaitTiming timing) {
  // prepare SW LTM input rgb buffer
  std::shared_ptr<CaptureFeatureNodeRequest> pNodeRequest =
      mInfo->mpNodeRequest;
  std::shared_ptr<P2EnqueData> enqueData = std::make_shared<P2EnqueData>();
  P2EnqueData& rEnqueData = *enqueData.get();

  rEnqueData.mTIMGI.mBufId =
      pNodeRequest->mapBufferID(TID_MAN_FULL_RAW, INPUT);
  rEnqueData.mTIMGI.mpBuf =
      pNodeRequest->acquireBuffer(rEnqueData.mTIMGI.mBufId);
  if (rEnqueData.mTIMGI.mpBuf == nullptr) {
    MY_LOGE("mTIMGI is nullptr");
    return MFALSE;
  }
  auto fmt = rEnqueData.mTIMGI.mpBuf->getImgFormat();
  if (!isRgbFormat(static_cast<EImageFormat>(fmt))) {
    MY_LOGE("mTIMGI is not RGB format: 0x%x", fmt);
    return MFALSE;
  }

  // prepare SW LTM output rgb buffer
  P2ANode* pNode = mInfo->mNode;
  std::shared_ptr<IIBuffer> pOutRgbBuffer =
      pNode->mpBufferPool->getImageBuffer(
          rEnqueData.mTIMGI.mpBuf->getImgSize(),
          eImgFmt_RGB12_UNPAK_3PLANE,
          mcam::Dataspace::UNKNOWN, MSize(64, 4));
  mInfo->pHolder->mpBuffers.push_back(pOutRgbBuffer);
  mInfo->mpSwLtmOutBuf = pOutRgbBuffer->getBufPtr();

  // prepare crop info
  IMetadata::IEntry cropEntry = mInfo->mpIMetaApp->entryFor(
      MTK_POSTPROCDEV_PROCESSED_CROP_INFO);
  MRect rgbCrop;
  if (cropEntry.count() == 4) {
    rgbCrop.p.x = cropEntry.itemAt(0, Type2Type<MINT32>());
    rgbCrop.p.y = cropEntry.itemAt(1, Type2Type<MINT32>());
    rgbCrop.s.w = cropEntry.itemAt(2, Type2Type<MINT32>());
    rgbCrop.s.h = cropEntry.itemAt(3, Type2Type<MINT32>());
    MY_LOGI("input rgbCrop (%d, %d, %dx%d)", rgbCrop.p.x, rgbCrop.p.y,
                                             rgbCrop.s.w, rgbCrop.s.h);
  } else if (!cropEntry.isEmpty()) {
    MY_LOGE("get incorrect size of rgbCrop!(%d)", cropEntry.count());
    return MFALSE;
  }

  auto initParam = SwLtmWrapper::InitParam {
    .halMeta = mInfo->mpIMetaHal,
    .appMeta = mInfo->mpIMetaApp,
    .sensorId = rEnqueData.mSensorId,
    .pRgbInBuf = rEnqueData.mTIMGI.mpBuf,
    .pRgbOutBuf = mInfo->mpSwLtmOutBuf,
    .cropRegion = rgbCrop,
  };
  auto swLtmWrapper = std::make_shared<SwLtmWrapper>(initParam);
  if (!swLtmWrapper->process()) {
    MY_LOGE("SW LTM process failed");
    return MFALSE;
  }

  MY_LOGD("SW LTM process done");
  return MTRUE;
}

MBOOL
IEnqueISPWorker::fPrepareCSCData(std::shared_ptr<P2EnqueData>& pEnqueData,
                TypeID_T typeId,
                std::list<MUINT32> waitTokenList,
                bool isMainCam,
                bool isCSCTriggered) {
  P2EnqueData& rEnqueData = *pEnqueData.get();

  std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq = mInfo->mpNodeRequest;
  RequestPtr& pRequest = mInfo->mpRequest;

  rEnqueData.mStage = EStage_TR_CSC;
  rEnqueData.mTYUVO.mBufId = pNodeReq->mapBufferID(typeId, OUTPUT);
  rEnqueData.mTYUVO.mpBuf = pNodeReq->acquireBuffer(rEnqueData.mTYUVO.mBufId);
  if (!isCSCTriggered) {
    rEnqueData.waitTokenList = waitTokenList;
  } else {
    MY_LOGW("there is former csc, not set token");
  }

  prepareEnqueData(pEnqueData, isMainCam);

  return MTRUE;
}

MUINT32
IEnqueISPWorker::getImgsysMetaSizeByTimgiSize(P2ANode* pNode,
    const MSize& timgiSize, MINT32 sensorId) {
  mtk_isp_buf_info ispBufferInfo;
  mtk::isphal::size ispHalTimgiSize = {
    .width = static_cast<unsigned int>(timgiSize.w),
    .height = static_cast<unsigned int>(timgiSize.h),
  };
  bool ret = pNode->mISPOperators[sensorId].mIspHal->queryISPBufferInfo(
      &ispBufferInfo, ispHalTimgiSize);
  if (!ret) {
    MY_LOGE("Return 0. Cannot query isp buffer info.");
    return 0;
  }
  return ispBufferInfo.imgsys_capture_meta_size;
}

MRect
IEnqueISPWorker::getTncStatCropRegion(const P2ANode* pNode,
    const P2EnqueData& enqueData, const MBOOL& isMainSensor,
    const MBOOL &isImgo) {
  MSize tncTargetSize = isMainSensor ? mInfo->mInMainFullSize
                                      : mInfo->mInSubFullSize;
  MRect tncsCropRegion = MRect();

  std::shared_ptr<CropCalculator::Factor> pFactor =
      pNode->mpCropCalculator->getFactor(enqueData.mpIMetaApp,
          enqueData.mpIMetaHal, enqueData.mSensorId);
  if (isImgo) {
    tncsCropRegion = pFactor->mSensorCrop;
    if (enqueData.mEnableVSDoF) {
      FovCalculator::FovInfo fovInfo;
      if (pNode->mpFOVCalculator->getIsEnable() &&
          pNode->mpFOVCalculator->getFovInfo(
              enqueData.mSensorId, fovInfo)) {
        tncsCropRegion = fovInfo.mFOVCropRegion;
      } else {
        MY_LOGW("cannot get fovInfo when vsdof, use sensor crop");
      }
    }
  } else {  // YUVR4 in, simple capture
    MSize imageSize = MSize(0, 0);
    if (enqueData.mTIMGI.mpBuf == nullptr) {
      MY_LOGE("mTIMGI is nullptr");
    } else {
      imageSize = enqueData.mTIMGI.mpBuf->getImgSize();
    }
    tncsCropRegion = MRect(MPoint(0, 0), imageSize);
  }
  if (enqueData.mpIMetaApp != NULL) {
    IMetadata::IEntry entry =
      enqueData.mpIMetaApp->entryFor(MTK_CONTROL_CAPTURE_REPROCESS_CROP);

    if (!entry.isEmpty()) {
      tncsCropRegion.p.x = entry.itemAt(0, Type2Type<int32_t>());
      tncsCropRegion.p.y = entry.itemAt(1, Type2Type<int32_t>());
      tncsCropRegion.s.w = entry.itemAt(2, Type2Type<int32_t>());
      tncsCropRegion.s.h = entry.itemAt(3, Type2Type<int32_t>());
      MY_LOGD("get custom crop (%d, %d, %dx%d)",
                tncsCropRegion.p.x, tncsCropRegion.p.y, tncsCropRegion.s.w,
                tncsCropRegion.s.h);
      MSize inputSize = enqueData.mTIMGI.mpBuf->getImgSize();
      if (tncTargetSize != inputSize) {
        CropCalculator::refineSize(tncTargetSize, inputSize,
                                    tncsCropRegion);
        MY_LOGD("refined custom crop (%d, %d, %dx%d)",
                  tncsCropRegion.p.x, tncsCropRegion.p.y,
                  tncsCropRegion.s.w, tncsCropRegion.s.h);
      }
    }
  }

  return tncsCropRegion;
}

MRect
IEnqueISPWorker::getTncCropRegion(const P2ANode* pNode,
    const P2EnqueData& enqueData, const MBOOL& isMainSensor) {
  MSize fullSize = isMainSensor ? mInfo->mInMainFullSize
                                    : mInfo->mInSubFullSize;
  MRect tncInputCrop = MRect(MPoint(0, 0), fullSize);
  // set tnc crop info based on tnc input buffer
  MRect tncCropRegion = MRect();

  tncCropRegion = tncInputCrop;
  if (enqueData.mEnableVSDoF) {
    FovCalculator::FovInfo fovInfo;
    if (pNode->mpFOVCalculator->getIsEnable() &&
        pNode->mpFOVCalculator->getFovInfo(
        enqueData.mSensorId, fovInfo)) {
      tncCropRegion = fovInfo.mFOVCropRegion;
    } else {
      MY_LOGW("cannot get fovInfo when vsdof, use sensor crop");
    }
  }

  if (enqueData.mpIMetaApp != NULL) {
    IMetadata::IEntry entry =
      enqueData.mpIMetaApp->entryFor(MTK_CONTROL_CAPTURE_REPROCESS_CROP);

    if (!entry.isEmpty()) {
      tncCropRegion.p.x = entry.itemAt(0, Type2Type<int32_t>());
      tncCropRegion.p.y = entry.itemAt(1, Type2Type<int32_t>());
      tncCropRegion.s.w = entry.itemAt(2, Type2Type<int32_t>());
      tncCropRegion.s.h = entry.itemAt(3, Type2Type<int32_t>());
      MY_LOGD("get custom crop (%d, %d, %dx%d)", tncCropRegion.p.x,
          tncCropRegion.p.y, tncCropRegion.s.w, tncCropRegion.s.h);
    }
  }

  MY_LOGD("input crop (%d, %d, %dx%d) input resize(%dx%d) "
          "tnc crop (%d, %d, %dx%d)",
            tncInputCrop.p.x, tncInputCrop.p.y,
            tncInputCrop.s.w, tncInputCrop.s.h,
            fullSize.w, fullSize.h,
            tncCropRegion.p.x, tncCropRegion.p.y,
            tncCropRegion.s.w, tncCropRegion.s.h);

  return tncCropRegion;
}

mtk::isphal::AiCaptureTsfInfo
IEnqueISPWorker::getAinrAiCaptureTsfInfo(IMetadata::Memory& tsfsBuffer) {
  mtk::isphal::AiCaptureTsfInfo isp_tsf_info;
  if (tsfsBuffer.size() < sizeof(aicapture::ICore::TSFInfo)) {
    MY_LOGF("TSF info size too small, memory/struct(%zu/%zu)",
        tsfsBuffer.size(), sizeof(aicapture::ICore::TSFInfo));
  }
  auto ptr = tsfsBuffer.editArray();
  if (ptr == nullptr) {
    MY_LOGF("tsfsBuffer.editArray() is nullptr");
  }
  auto tsf_info = reinterpret_cast<aicapture::ICore::TSFInfo*>(ptr);

  if (tsfsBuffer.size() != tsf_info->total_size) {
    MY_LOGF("TSF info size mismatch memory/struct + buffer(%zu/%d)",
        tsfsBuffer.size(), tsf_info->total_size);
  }

  isp_tsf_info.ptsfso_r1 =
    reinterpret_cast<void*>(ptr + tsf_info->tsfso1_offset);
  isp_tsf_info.ptsfso_r2 =
    reinterpret_cast<void*>(ptr + tsf_info->tsfso2_offset);
  isp_tsf_info.tsfso_r1_size = TSFSO_R1_SIZE;
  isp_tsf_info.tsfso_r2_size = TSFSO_R2_SIZE;
  isp_tsf_info.pTsfsExifData = nullptr;

  return isp_tsf_info;
}

bool
IEnqueISPWorker::isDoRecalByHdrRawType(const P2EnqueData& enqueData) {
  MINT32 offLineLsbAwbRawType = -1;
  IMetadata::getEntry<MINT32>(enqueData.mpIMetaApp,
      MTK_CONTROL_CAPTURE_RECAL_RAW_TYPE, offLineLsbAwbRawType);
  if (offLineLsbAwbRawType == -1) {
    offLineLsbAwbRawType = MTK_CONTROL_CAPTURE_RECAL_RAW_TYPE_NE;
  }
  MINT32 debugOffLineLsbAwbRawType =
      NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.camera.recal.raw.type", -1);
  if (debugOffLineLsbAwbRawType != -1) {
    offLineLsbAwbRawType = debugOffLineLsbAwbRawType;
  }

  TypeID_T typeId = enqueData.mTypeId;
  bool ret = false;
  if (offLineLsbAwbRawType == MTK_CONTROL_CAPTURE_RECAL_RAW_TYPE_NE &&
      typeId == TID_MAN_FULL_RAW) {
    ret = true;
  } else if (offLineLsbAwbRawType == MTK_CONTROL_CAPTURE_RECAL_RAW_TYPE_SE &&
      typeId == TID_MAN_FULL_RAW_SE) {
    ret = true;
  } else if (offLineLsbAwbRawType == MTK_CONTROL_CAPTURE_RECAL_RAW_TYPE_ME &&
      typeId == TID_MAN_FULL_RAW_ME) {
    ret = true;
  }

  if (ret) {
    std::string hdrType {};
    if (typeId == TID_MAN_FULL_RAW) {
      hdrType = std::string("NE");
    } else if (typeId == TID_MAN_FULL_RAW_SE) {
      hdrType = std::string("SE");
    } else if (typeId == TID_MAN_FULL_RAW_ME) {
      hdrType = std::string("ME");
    }
    MY_LOGD("HDR type %s: may do recalculate Offline LSC/AWB", hdrType.c_str());
  }

  return ret;
}

MBOOL
IEnqueISPWorker::isDoSwTsfs(const MINT32 &offLineLsbAwbMode,
                            const EStage_T &stage,
                            const MINT32 &taskId) {
  MBOOL ret = false;
  if (offLineLsbAwbMode ==
      MTK_CONTROL_CAPTURE_RECAL_MODE_LSC_NEED_PREPROCESS &&
      (taskId == TASK_LPNR_MAIN_1st || taskId == TASK_FULL_RAWOUT)) {
    ret = true;
  } else if (offLineLsbAwbMode ==
      MTK_CONTROL_CAPTURE_RECAL_MODE_LSC_AWB_NEED_PREPROCESS &&
      taskId == TASK_OFFLINE_AFLSC) {
    ret = true;
  } else if (offLineLsbAwbMode == MTK_CONTROL_CAPTURE_RECAL_MODE_LSC &&
      (taskId == TASK_LPNR_MAIN_1st || taskId == TASK_FULL_RAWOUT)) {
    ret = true;
  } else if (offLineLsbAwbMode == MTK_CONTROL_CAPTURE_RECAL_MODE_LSC_AWB &&
      taskId == TASK_OFFLINE_AFLSC) {
    ret = true;
  }

  return ret;
}

TSFS_OUTPUT_STRUCT
IEnqueISPWorker::doSwTsfs(const P2EnqueData& rEnqueData, const P2ANode* pNode,
    const MINT32 &offLineLsbAwbMode) {
  CAM_ULOGM_TAGLIFE("p2a:r2tsfs");

  mcam::IImageBuffer* inRawBuf = nullptr;
  if (offLineLsbAwbMode == MTK_CONTROL_CAPTURE_RECAL_MODE_LSC_NEED_PREPROCESS ||
      offLineLsbAwbMode ==
          MTK_CONTROL_CAPTURE_RECAL_MODE_LSC_AWB_NEED_PREPROCESS) {
    inRawBuf = mInfo->offlineAfDgnBuf->getBufPtr();
  } else if (offLineLsbAwbMode == MTK_CONTROL_CAPTURE_RECAL_MODE_LSC ||
      offLineLsbAwbMode == MTK_CONTROL_CAPTURE_RECAL_MODE_LSC_AWB) {
    inRawBuf = rEnqueData.mTIMGI.mpBuf;
  }

  // recalculate tsfso from input raw
  if (inRawBuf == nullptr) {
    MY_LOGF("there is no traw input for tsfs recalc");
  } else {
    MY_LOGD("start to do SW TSFS. IMGI fmt: 0x%x, IMGI size: %dx%d, "
        "VA(%#" PRIxPTR ")", inRawBuf->getImgFormat(), inRawBuf->getImgSize().w,
        inRawBuf->getImgSize().h, inRawBuf->getBufVA(0));
  }
  inRawBuf->syncCache(mcam::eCACHECTRL_INVALID);

  auto fmt = inRawBuf->getImgFormat();
  // start to recalculate tsfso
  MTKTsfs* TsfsWorker = MTKTsfs::createInstance();
  if (TsfsWorker == nullptr) {
    MY_LOGF("no tsfs instance");
  }

  MSize tsfsSize(TSFS_BLOCK_WIDTH, TSFS_BLOCK_HEIGHT);
  TSFS_PARAM_STRUCT inParam = {};
  inParam.raw_wd = inRawBuf->getImgSize().w;
  inParam.raw_ht = inRawBuf->getImgSize().h;
  inParam.raw_bit_no = getBitDepth(static_cast<EImageFormat>(fmt));
  inParam.raw_bpp =
      isHalUnpackRawFormat(static_cast<EImageFormat>(fmt)) ?
      16 : inParam.raw_bit_no;
  inParam.raw_stride = inParam.raw_wd * inParam.raw_bpp / 8;  // unit Bytes
  inParam.bayer =
      static_cast<MTK_BAYER_ORDER_ENUM>(inRawBuf->getColorArrangement());
  inParam.tsfs_wd = tsfsSize.w;
  inParam.tsfs_ht = tsfsSize.h;
  inParam.tsfs_regen_y_en = 1;
  inParam.tsfs_gain = 2048;
  MINT32 obValue = 0;  // default: not minus ob value
  tryGetMetadata<MINT32>(rEnqueData.mpIMetaApp,
      MTK_CONTROL_CAPTURE_RECAL_MODE_OB_VAL, obValue);
  MINT32 debugObValue = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.recalc.mode.sw.ob.val", -1);
  if (debugObValue != -1) {
    obValue = debugObValue;
    MY_LOGD("tsfs OB value is set to %d by property", obValue);
  }
  inParam.OB = static_cast<MUINT32>(obValue);

  // set config info
  TsfsWorker->TsfsFeatureCtrl(MTKTSFS_FEATURE_SET_CONFIG_INFO,
                            static_cast<void*>(&inParam), NULL);

  MSize tsfs_stat_size(MTK_CAM_UAPI_TSFSO_SIZE, 1);
  std::shared_ptr<IIBuffer> tsfsStat = nullptr;
  tsfsStat = pNode->mpBufferPool->getImageBuffer(tsfs_stat_size,
                                                eImgFmt_ISP_TUNING);
  rEnqueData.mpHolder->mpBuffers.push_back(tsfsStat);

  TSFS_OUTPUT_STRUCT outStat = {};
  outStat.tsfs_stat = reinterpret_cast<MINT32*>(
                  tsfsStat->getBufPtr()->getBufVA(0));

  // raw to tsfso
  TsfsWorker->TSFS_Main(reinterpret_cast<MINT32*>(inRawBuf->getBufVA(0)) ,
      &outStat);

  MY_LOGD("tsfs input param: raw(%dx%d) bitdepth(%d) bbp(%d) "
          "stride(%d) bayer(%d) tsfs(%dx%d) en(%d) gain(%d) OB(%d)."
          "tsfs output param: bitdepth(%d), tsfs_stat(%p)",
          inParam.raw_wd, inParam.raw_ht, inParam.raw_bit_no,
          inParam.raw_bpp, inParam.raw_stride,
          inRawBuf->getColorArrangement(),
          inParam.tsfs_wd, inParam.tsfs_ht,
          inParam.tsfs_regen_y_en, inParam.tsfs_gain, inParam.OB,
          outStat.stat_bd, outStat.tsfs_stat);

  auto dumpImage = [&rEnqueData](mcam::IImageBuffer* mpBuf, eModule port)
      -> void {
    DumpData dumpData = DumpData(port, EStage_SWTSFS, rEnqueData.mSensorId);
    CaptureNddProvider::dump(
        PIPE_CLASS_TAG, *rEnqueData.mpIMetaHal, mpBuf, dumpData);
  };
  dumpImage(inRawBuf, eModule::kSW_RAW_IN);
  dumpImage(tsfsStat->getBufPtr(), eModule::kTSFSO_SW1);

  TsfsWorker->destroyInstance();
  return outStat;
}

MBOOL
IEnqueISPWorker::isDoSwAA(const MINT32 &offLineLsbAwbMode,
                          const EStage_T &stage,
                          const MINT32 &taskId) {
  MBOOL ret = false;
  if (taskId != TASK_LPNR_MAIN_1st && taskId != TASK_FULL_RAWOUT) {
    return ret;
  }

  if (offLineLsbAwbMode ==
      MTK_CONTROL_CAPTURE_RECAL_MODE_AWB_NEED_PREPROCESS ||
      offLineLsbAwbMode ==
      MTK_CONTROL_CAPTURE_RECAL_MODE_LSC_AWB_NEED_PREPROCESS ||
      offLineLsbAwbMode == MTK_CONTROL_CAPTURE_RECAL_MODE_AWB ||
      offLineLsbAwbMode == MTK_CONTROL_CAPTURE_RECAL_MODE_LSC_AWB) {
    ret = true;
  }

  return ret;
}

MVOID
IEnqueISPWorker::doSwAA(const P2EnqueData& rEnqueData, const P2ANode* pNode,
    const MINT32 &offLineLsbAwbMode) {
  CAM_ULOGM_TAGLIFE("p2a:swaa");
  std::shared_ptr<CapturePerfCtrler> ctrler = nullptr;
  ctrler = CapturePerfCtrler::createInstance("swaa",
      CapturePerfCtrler::kBoostCPU);
  ctrler->perfBoost(200);

  mcam::IImageBuffer* inRawBuf = nullptr;
  if (offLineLsbAwbMode ==
      MTK_CONTROL_CAPTURE_RECAL_MODE_AWB_NEED_PREPROCESS ||
      offLineLsbAwbMode ==
      MTK_CONTROL_CAPTURE_RECAL_MODE_LSC_AWB_NEED_PREPROCESS ||
      offLineLsbAwbMode == MTK_CONTROL_CAPTURE_RECAL_MODE_LSC_AWB) {
    inRawBuf = mInfo->offlineAfLscBuf->getBufPtr();
  } else if (offLineLsbAwbMode == MTK_CONTROL_CAPTURE_RECAL_MODE_AWB) {
    inRawBuf = rEnqueData.mTIMGI.mpBuf;
  }

  if (inRawBuf == nullptr) {
    MY_LOGF("there is no traw input for SW AA recalc");
  } else {
    MY_LOGD("start to do SW AA. IMGI fmt: 0x%x, IMGI size: %dx%d, "
        "VA(%#" PRIxPTR ")", inRawBuf->getImgFormat(), inRawBuf->getImgSize().w,
        inRawBuf->getImgSize().h, inRawBuf->getBufVA(0));
  }
  inRawBuf->syncCache(mcam::eCACHECTRL_INVALID);

  std::shared_ptr<mtk::hal3a::IHal3AAssist> hal3AInstance =
      mtk::hal3a::IHal3AAssist::createInstance(rEnqueData.mSensorId);
  int32_t statBufferSize = hal3AInstance->getStatBufferSize();

  std::shared_ptr<IIBuffer> pStatBuffer = pNode->mpBufferPool->getImageBuffer(
      MSize(statBufferSize, 1), eImgFmt_ISP_TUNING);
  rEnqueData.mpHolder->mpBuffers.push_back(pStatBuffer);

  auto inputParam = mtk::hal3a::mtk_hal3a_offlineAWB_input {
    .image_input = inRawBuf,
    .stat = reinterpret_cast<void*>(pStatBuffer->getBufPtr()->getBufVA(0)),
    .stat_size = statBufferSize,
    .hal_meta = rEnqueData.mpIMetaHal,
    .app_meta = rEnqueData.mpIMetaApp,
  };
  mtk::hal3a::mtk_hal3a_offlineAWB_output outputParam {};
  outputParam.output_hal_meta = rEnqueData.mpOMetaHal;

  hal3AInstance->doOfflineAWB(inputParam, outputParam);

  // overwrite recalculated 3A param to ISP HAL
  IMetadata::Memory camInfoMeta;
  tryGetMetadata<IMetadata::Memory>(rEnqueData.mpIMetaHal,
      MTK_PROCESSOR_CAMINFO, camInfoMeta);
  auto camInfo = (mtk::isphal::v1_0::IspPerframeControl*)(
      camInfoMeta.array());
  if (camInfo == nullptr) {
    MY_LOGE("CamInfo is nullptr. Skip to replace awb gain");
  } else {
    int cnt = 0;
    for (auto i : outputParam.bss_debug_info) {
      camInfo->awb_info.debug_info[cnt] = i;
      cnt++;
    }
    camInfo->awb_info.pgn.i4R = outputParam.bss_awbgain_r;
    camInfo->awb_info.pgn.i4G = outputParam.bss_awbgain_g;
    camInfo->awb_info.pgn.i4B = outputParam.bss_awbgain_b;
    MY_LOGD("Overwrite the AWB gain: R(%d), G(%d), B(%d)",
        camInfo->awb_info.pgn.i4R, camInfo->awb_info.pgn.i4G,
        camInfo->awb_info.pgn.i4B);
    trySetMetadata<IMetadata::Memory>(rEnqueData.mpIMetaHal,
        MTK_PROCESSOR_CAMINFO, camInfoMeta);
  }
}

MBOOL
IEnqueISPWorker::extractTargetExposureSetting(
  IMetadata* iHalMeta, const MINT32 hdrType,
  mtk::hal3a::mtk_ae_exposure_setting& expSetting) {
  IMetadata::Memory memory;
  if (!IMetadata::getEntry<IMetadata::Memory>(
    iHalMeta, MTK_3A_AE_PERFRAME_RESULT, memory)) {
    MY_LOGW("Fail to get MTK_3A_AE_PERFRAME_RESULT");
    return MFALSE;
  }
  if (memory.size() != sizeof(mtk::hal3a::mtk_hal3a_ae_info)) {
    MY_LOGF("mtk_hal3a_ae_info size mismatch, memory/struct(%zu, %zu)",
      memory.size(), sizeof(mtk::hal3a::mtk_hal3a_ae_info));
    return MFALSE;
  }
  auto ae_info =
    reinterpret_cast<const mtk::hal3a::mtk_hal3a_ae_info*>(memory.array());
  auto const& exp_setting_table = ae_info->ae_exp_table.table;

  int32_t expIndex = -1;
  switch (hdrType) {
    case MTK_CONTROL_CAPTURE_HDR_TYPE_NE:
      expIndex = mtk::hal3a::kExpModeNE;
      break;
    case MTK_CONTROL_CAPTURE_HDR_TYPE_ME:
      expIndex = mtk::hal3a::kExpModeME;
      break;
    case MTK_CONTROL_CAPTURE_HDR_TYPE_SE:
      expIndex = mtk::hal3a::kExpModeSE;
      break;
  }
  if (expIndex == -1 || expIndex >= mtk::hal3a::kExpModeMax) {
    MY_LOGW("Fail to extract target exposure setting, index/table size(%d, %d)",
      expIndex, mtk::hal3a::kExpModeMax);
    return MFALSE;
  }
  expSetting = exp_setting_table[expIndex];
  return MTRUE;
}

MVOID
IEnqueISPWorker::writeHdrAeExifData(
  const P2EnqueData& rEnqueData, const MINT32 hdrType) {
  auto iMetaHal = rEnqueData.mpIMetaHal;
  auto oMetaHal = rEnqueData.mpOMetaHal;
  auto oMetaApp = rEnqueData.mpOMetaApp;
  // extract ae exposure setting from halmeta based on hdr type
  mtk::hal3a::mtk_ae_exposure_setting expSetting {};
  if (!extractTargetExposureSetting(iMetaHal, hdrType, expSetting)) {
    return;
  }

  // write ae info into common exif
  IMetadata exifMeta;
  if (!tryGetMetadata<IMetadata>(oMetaHal, MTK_3A_EXIF_METADATA,
      exifMeta)) {
    MY_LOGW("Fail to get exif metadata");
    return;
  }
  trySetMetadata<MINT64>(&exifMeta, MTK_3A_EXIF_CAP_EXPOSURE_TIME,
                         expSetting.exposure_ns);
  trySetMetadata<MINT32>(&exifMeta, MTK_3A_EXIF_AE_ISO_SPEED,
                         expSetting.iso);
  trySetMetadata<IMetadata>(oMetaHal, MTK_3A_EXIF_METADATA, exifMeta);

  // update new exposure time & sensitivity to output app metadata
  trySetMetadata<MINT64>(oMetaApp, MTK_SENSOR_EXPOSURE_TIME,
                         expSetting.exposure_ns);
  trySetMetadata<MINT32>(oMetaApp, MTK_SENSOR_SENSITIVITY,
                        expSetting.iso);

  MY_LOGD("Update exif exp_time(%lu), iso(%d) with hdr type (%d)",
    expSetting.exposure_ns, expSetting.iso, hdrType);
}

MINT32
IEnqueISPWorker::getAsyncTraceCookie(const MINT32& frameNo,
    const MINT32& taskId, const MINT32& hdrTypeId) {
  int shiftBit = 0;
  MINT32 extraNum = 0;  // range 2 bit (0~3)
  if (hdrTypeId == TID_MAN_FULL_RAW_ME) {
    shiftBit = 2;
    extraNum = 1;
  } else if (hdrTypeId == TID_MAN_FULL_RAW_SE) {
    shiftBit = 2;
    extraNum = 2;
  }
  return (frameNo << (3 + shiftBit)) + (taskId << shiftBit) + extraNum;
}

MBOOL
IEnqueISPWorker::isSetImgsysRegenShadingMeta(const bool &isSwTsfs,
    const MINT32 &offLineLsbAwbMode, const MINT32 &taskId) {
  if (isSwTsfs) {
    return true;
  }

  MBOOL ret = false;
  if (offLineLsbAwbMode ==
      MTK_CONTROL_CAPTURE_RECAL_MODE_AWB_NEED_PREPROCESS &&
      taskId == TASK_OFFLINE_AFLSC) {
    ret = true;
  } else if (offLineLsbAwbMode == MTK_CONTROL_CAPTURE_RECAL_MODE_AWB &&
       taskId == TASK_FULL_RAWOUT) {
    ret = true;
  } else if (offLineLsbAwbMode == MTK_CONTROL_CAPTURE_RECAL_MODE_NONE &&
      taskId == TASK_FULL_RAWOUT) {
    ret = true;
  }
  return ret;
}

MVOID
IEnqueISPWorker::writeCommonExifData(IMetadata* oMetaHal, int tag, int value) {
  IMetadata exifMeta;
  if (!tryGetMetadata<IMetadata>(oMetaHal, MTK_3A_EXIF_METADATA,
      exifMeta)) {
    MY_LOGW("Fail to get exif metadata");
  }
  std::map<MUINT32, MUINT32> exifData;
  exifData[tag] = value;
  MY_LOGD("Write exif tag(%u), value(%u)", tag, exifData[tag]);
  IMetadata* retExif = DebugExifUtils::setDebugExif(
      DebugExifUtils::DebugExifType::DEBUG_EXIF_CAM,
      static_cast<MUINT32>(MTK_CMN_EXIF_DBGINFO_KEY),
      static_cast<MUINT32>(MTK_CMN_EXIF_DBGINFO_DATA), exifData, &exifMeta);
  if (retExif == nullptr) {
    MY_LOGW("Fail to write exif metadata");
  }
  trySetMetadata<IMetadata>(oMetaHal, MTK_3A_EXIF_METADATA, exifMeta);
}

MBOOL
IEnqueISPWorker::fOfflineAfDgnRound(
    const std::shared_ptr<sem_t>& waitForTiming, eWaitTiming timing) {
  std::vector<std::shared_ptr<P2EnqueData>> pEnqueData{};
  std::shared_ptr<P2EnqueData> enqueData = std::make_shared<P2EnqueData>();
  P2EnqueData& rEnqueData = *enqueData.get();
  P2ANode* pNode = mInfo->mNode;
  bool isMainCam = true;
  std::shared_ptr<CaptureFeatureNodeRequest> pNodeRequest =
      mInfo->mpNodeRequest;

  rEnqueData.mTIMGI.mBufId =
      pNodeRequest->mapBufferID(TID_MAN_FULL_RAW, INPUT);
  rEnqueData.mTIMGI.mpBuf =
      pNodeRequest->acquireBuffer(rEnqueData.mTIMGI.mBufId);
  rEnqueData.mStage = EStage_TR_R2R_AFDGN;
  rEnqueData.mTaskId = mTaskId;
  prepareEnqueData(enqueData, isMainCam);

  MY_LOGI("IMGI fmt: 0x%x, IMGI size: %dx%d, VA(%#" PRIxPTR ")",
      rEnqueData.mTIMGI.mpBuf->getImgFormat(),
      rEnqueData.mTIMGI.mpBuf->getImgSize().w,
      rEnqueData.mTIMGI.mpBuf->getImgSize().h,
      rEnqueData.mTIMGI.mpBuf->getBufVA(0));

  EImageFormat imgoFmt = getUnpackBayerFmt(static_cast<EImageFormat>(
      rEnqueData.mTIMGI.mpBuf->getImgFormat()));
  MINT32 imgoBit = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.recal.mode.afDgn.imgo.bit", -1);
  if (imgoBit != -1) {
    imgoFmt = getUnpackBayerFmtByBit(imgoBit);
  }

  std::shared_ptr<IIBuffer> pWorkingBuffer =
      pNode->mpBufferPool->getImageBuffer(rEnqueData.mTIMGI.mpBuf->getImgSize(),
      imgoFmt, mInfo->mColorSpace, MSize(64, 4));
  int colorOrder = rEnqueData.mTIMGI.mpBuf->getColorArrangement();
  pWorkingBuffer->getBufPtr()->setColorArrangement(colorOrder);
  mInfo->pHolder->mpBuffers.push_back(pWorkingBuffer);
  mInfo->offlineAfDgnBuf = pWorkingBuffer;

  P2Output* o = &rEnqueData.mTIMGO;
  o->mpBuf = mInfo->offlineAfDgnBuf->getBufPtr();
  o->mHasCrop = MFALSE;
  o->mCropRegion = MRect(MPoint(0, 0), rEnqueData.mTIMGI.mpBuf->getImgSize());

  pEnqueData.push_back(enqueData);
  auto ret = enqueISP(pEnqueData, waitForTiming, timing);
  if (!ret) {
    MY_LOGE("Offline LSC: before LSC failed!");
    return MFALSE;
  }

  return MTRUE;
}

MBOOL
IEnqueISPWorker::fOfflineAfLscRound(
    const std::shared_ptr<sem_t>& waitForTiming, eWaitTiming timing) {
  std::vector<std::shared_ptr<P2EnqueData>> pEnqueData{};
  std::shared_ptr<P2EnqueData> enqueData = std::make_shared<P2EnqueData>();
  P2EnqueData& rEnqueData = *enqueData.get();
  P2ANode* pNode = mInfo->mNode;
  bool isMainCam = true;
  std::shared_ptr<CaptureFeatureNodeRequest> pNodeRequest =
      mInfo->mpNodeRequest;

  rEnqueData.mTIMGI.mBufId =
      pNodeRequest->mapBufferID(TID_MAN_FULL_RAW, INPUT);
  rEnqueData.mTIMGI.mpBuf =
      pNodeRequest->acquireBuffer(rEnqueData.mTIMGI.mBufId);
  rEnqueData.mStage = EStage_TR_R2R_AFLSC;
  rEnqueData.mTaskId = mTaskId;
  prepareEnqueData(enqueData, isMainCam);

  MY_LOGI("IMGI fmt: 0x%x, IMGI size: %dx%d, VA(%#" PRIxPTR ")",
      rEnqueData.mTIMGI.mpBuf->getImgFormat(),
      rEnqueData.mTIMGI.mpBuf->getImgSize().w,
      rEnqueData.mTIMGI.mpBuf->getImgSize().h,
      rEnqueData.mTIMGI.mpBuf->getBufVA(0));

  EImageFormat imgoFmt = getUnpackBayerFmt(static_cast<EImageFormat>(
      rEnqueData.mTIMGI.mpBuf->getImgFormat()));
  MINT32 imgoBit = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.recal.mode.afLsc.imgo.bit", -1);
  if (imgoBit != -1) {
    imgoFmt = getUnpackBayerFmtByBit(imgoBit);
  }

  std::shared_ptr<IIBuffer> pWorkingBuffer =
      pNode->mpBufferPool->getImageBuffer(rEnqueData.mTIMGI.mpBuf->getImgSize(),
      imgoFmt, mInfo->mColorSpace, MSize(64, 4));
  int colorOrder = rEnqueData.mTIMGI.mpBuf->getColorArrangement();
  pWorkingBuffer->getBufPtr()->setColorArrangement(colorOrder);
  mInfo->pHolder->mpBuffers.push_back(pWorkingBuffer);
  mInfo->offlineAfLscBuf = pWorkingBuffer;

  P2Output* o = &rEnqueData.mTIMGO;
  o->mpBuf = mInfo->offlineAfLscBuf->getBufPtr();
  o->mHasCrop = MFALSE;
  o->mCropRegion = MRect(MPoint(0, 0), rEnqueData.mTIMGI.mpBuf->getImgSize());

  pEnqueData.push_back(enqueData);
  auto ret = enqueISP(pEnqueData, waitForTiming, timing);
  if (!ret) {
    MY_LOGE("Offline AWB: before AWB failed!");
    return MFALSE;
  }

  return MTRUE;
}

MBOOL
EnqueISPWorker_Y2Y::fYuvReprofunction(
    const std::shared_ptr<sem_t>& waitForTiming,
    eWaitTiming timing) {
  P2ANode* pNode = mInfo->mNode;
  std::shared_ptr<P2EnqueData> enqueData = std::make_shared<P2EnqueData>();
  P2EnqueData& rEnqueData = *enqueData.get();
  std::shared_ptr<CaptureFeatureNodeRequest> pNodeRequest =
      mInfo->mpNodeRequest;

  rEnqueData.mTIMGI.mBufId = pNodeRequest->mapBufferID(TID_MAN_FULL_YUV, INPUT);
  rEnqueData.mTIMGI.mpBuf =
      pNodeRequest->acquireBuffer(rEnqueData.mTIMGI.mBufId);
  rEnqueData.mTIMGI.mPureRaw = MFALSE;

  prepareEnqueData(enqueData, true);

  std::shared_ptr<CropCalculator::Factor> pFactor =
      pNode->mpCropCalculator->getFactor(mInfo->mpIMetaApp, mInfo->mpIMetaHal,
                                         mInfo->mSensorId);
  if ((!pNode->mUsageHint.mIsHidlIsp || !pFactor->mbExistActiveCrop)) {
    mInfo->mpRequest->addParameter(PID_IGNORE_CROP, 1);
  }

  rEnqueData.mStage = EStage_TR_Y2Y_P2_PQDIP_3rd;

  std::vector<std::shared_ptr<P2EnqueData>> pEnqueData { enqueData };
  bool ret = fMainFullCommon(pEnqueData, waitForTiming, timing);
  return ret;
}

MBOOL
EnqueISPWorker_Y2Y::fYuvMainPQfunction(
    const std::shared_ptr<sem_t>& waitForTiming,
    eWaitTiming timing) {
  std::shared_ptr<P2EnqueData> enqueData = std::make_shared<P2EnqueData>();
  P2EnqueData& rEnqueData = *enqueData.get();
  std::shared_ptr<CaptureFeatureNodeRequest> pNodeRequest =
      mInfo->mpNodeRequest;
  rEnqueData.mPIMGI.mBufId = pNodeRequest->mapBufferID(TID_MAN_FULL_YUV, INPUT);
  rEnqueData.mPIMGI.mpBuf =
      pNodeRequest->acquireBuffer(rEnqueData.mPIMGI.mBufId);
  rEnqueData.mIMGI.mPureRaw = MFALSE;

  prepareEnqueData(enqueData, true);

  rEnqueData.mStage = EStage_Pure_PQDIP;

  std::vector<std::shared_ptr<P2EnqueData>> pEnqueData { enqueData };
  bool ret = fMainFullCommon(pEnqueData, waitForTiming, timing);
  return ret;
}

MBOOL
EnqueISPWorker_Y2Y::run(const std::shared_ptr<sem_t>& waitForTiming,
                        eWaitTiming timing) {
  fYuvReprofunction(waitForTiming, timing);
  if (mNextWorker != nullptr) {
    mNextWorker->run(mWaitForTiming, mTiming);
  }
  return MTRUE;
}
}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
