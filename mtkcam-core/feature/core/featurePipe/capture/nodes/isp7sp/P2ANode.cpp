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
#include "featurePipe/capture/nodes/isp7sp/P2ANode.h"
//
#include <camera_custom_nvram.h>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
//
#include "isp_tuning/isp_tuning.h"
#include "debug_exif/cam/dbg_cam_param.h"
#include "MTKDngOp.h"
#include "mtkcam-core/feature/lpnr/isp7sp/ILpnr.h"
#include "mtkcam-core/utils/SImager/IImageTransform.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/utils/exif/DebugExifUtils.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileReadRule.h"
//
#include "featurePipe/capture/nodes/isp7sp/EnqueISPWorker.h"
#include "featurePipe/capture/nodes/isp7sp/AiSegHelper.h"
#include "featurePipe/capture/thread/CaptureTaskQueue.h"
#define PIPE_CLASS_TAG "P2ANode"
#define PIPE_TRACE TRACE_P2A_NODE
#include "featurePipe/core/include/PipeLog.h"

#ifndef EARLY_RELEASE_META
#define EARLY_RELEASE_META 0
#endif

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_FPIPE);

using NSCam::NSPipelinePlugin::MTK_FEATURE_NR;
using NSCam::NSPipelinePlugin::MTK_FEATURE_CZ;
using NSCam::NSPipelinePlugin::MTK_FEATURE_HFG;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

enum DeubgMode {
  AUTO = -1,
  OFF = 0,
  ON = 1,
};

MBOOL getIsSupportCroppedFSYUV(CaptureFeatureInferenceData& rInfer __unused) {
  static const MBOOL isForceEnable = []() {
    const char* prop = "vendor.debug.camera.capture.enable.croppedfsyuv";
    MBOOL ret = NSCam::Utils::Properties::property_get_int32(prop, 0);
    MY_LOGD("prop:%s, value:%d", prop, ret);
    return (ret != 0);
  }();

  MBOOL ret = MFALSE;
  // TODO(MTK): Ping-Tsang
  // determine witch feature we need to do croping for FSRAW to dFSYUV in
  // P2ANode ex: const MBOOL isFeatureEnable = rInfer.hasFeature(FID_NR);
  const MBOOL isFeatureEnable = 0;
  if (isFeatureEnable || isForceEnable) {
    MY_LOGD("is need cropped FSYUV, isFeatureEnable:%d, isForceEnable:%d",
            isFeatureEnable, isForceEnable);
    ret = MTRUE;
  }
  return ret;
}

P2ANode::P2ANode(NodeID_T nid, const char* name, MINT32 policy, MINT32 priority)
    : CaptureFeatureNode(nid, name, 0, policy, priority),
      CamNodeULogHandler(Utils::ULog::MOD_P2_CAPTURE_FPIPE) {
  TRACE_FUNC_ENTER();
  this->addWaitQueue(&mRequestPacks);
  TRACE_FUNC_EXIT();
}

P2ANode::~P2ANode() {
  TRACE_FUNC_ENTER();
  MY_LOGI("(%p) dtor", this);
  TRACE_FUNC_EXIT();
}

MVOID P2ANode::setBufferPool(const std::shared_ptr<CaptureBufferPool>& pool) {
  TRACE_FUNC_ENTER();
  mpBufferPool = pool;
  TRACE_FUNC_EXIT();
}

MBOOL P2ANode::onInit() {
  TRACE_FUNC_ENTER();
  CaptureFeatureNode::onInit();
  for (size_t i = 0; i < mSensorList.size(); i++) {
    MINT32 sensorId = mSensorList[i];
    // create ispHal
    mISPOperators[sensorId].mIspHal = IHalISPAdapter::createInstance(sensorId,
        CAPTURE_USER_ID);
    // create & init ImgStream
    std::shared_ptr<IImgStream> imgStream;
    char userName[8] = "CFPP2Ax";
    int n = snprintf(userName, sizeof(userName), "CFPP2A%d", sensorId);
    if (n < 0) {
      MY_LOGE("snprintf failed, use default userName");
    }

    imgStream = IImgStream::createInstance(EIGHTCC(userName));
    if (imgStream == nullptr) {
      MY_LOGE("create ImgStream for sensorId %d failed", sensorId);
      return MFALSE;
    }

    NSCam::NSImgStream::ImgInitParam imgInitParam;
    imgInitParam.mMaxNumOfInflightRequests = 3;
    imgInitParam.mIsCapture = true;
    if (!imgStream->init(imgInitParam)) {
      MY_LOGE("init ImgStream for sensorId %d failed", sensorId);
      return MFALSE;
    }
    mISPOperators[sensorId].mImgStream = imgStream;
  }
  // query tuning buffer size
  if (!ISPHalUtility::isTuningSizeConfig()) {
    mtk_isp_buf_info info;
    mISPOperators[mSensorList[0]].mIspHal->queryISPBufferInfo(&info);
    ISPHalUtility::configTuningSize(info);
  }
  mPerfCtrler = CapturePerfCtrler::createInstance("p2a",
                CapturePerfCtrler::kBoostCPU);

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL P2ANode::onUninit() {
  TRACE_FUNC_ENTER();
  MY_LOGI("(%p) uniqueKey:%d", this, mUsageHint.mPluginUniqueKey);
  for (size_t i = 0; i < mSensorList.size(); i++) {
    if (mISPOperators[mSensorList[i]].mIspHal != nullptr) {
      mISPOperators[mSensorList[i]].mIspHal = nullptr;
    }
    if (mISPOperators[mSensorList[i]].mImgStream != nullptr) {
      mISPOperators[mSensorList[i]].mImgStream->uninit();
      mISPOperators[mSensorList[i]].mImgStream = nullptr;
    }
  }
  mISPOperators.clear();
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL P2ANode::onThreadStart() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL P2ANode::onThreadStop() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL P2ANode::onData(DataID id, const RequestPtr& pRequest) {
  TRACE_FUNC_ENTER();
  MY_LOGD_IF(mLogLevel, "Frame %d: %s arrived", pRequest->getRequestNo(),
             PathID2Name(id));
  NodeID_T srcNodeId;
  NodeID_T dstNodeId;
  MBOOL ret = GetPath(id, srcNodeId, dstNodeId);
  if (!ret) {
    MY_LOGD("Can not find the path: %d", id);
    return ret;
  }
  if (dstNodeId != NID_P2A && dstNodeId != NID_P2B) {
    MY_LOGE("Unexpected dstNode node: %s", NodeID2Name(dstNodeId));
    return MFALSE;
  }
  if (pRequest->isReadyFor(dstNodeId)) {
    RequestPack pack = {.mNodeId = dstNodeId, .mpRequest = pRequest};
    MY_LOGD_IF(mLogLevel, "Frame %d: %s enqued", pRequest->getRequestNo(),
               PathID2Name(id));
    mRequestPacks.enque(pack);
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL P2ANode::onThreadLoop() {
  TRACE_FUNC("Waitloop");
  RequestPack pack;
  CAM_TRACE_CALL();
  if (!waitAllQueue()) {
    return MFALSE;
  }
  if (!mRequestPacks.deque(pack)) {
    MY_LOGE("Request deque out of sync");
    return MFALSE;
  } else if (pack.mpRequest == NULL) {
    MY_LOGE("Request out of sync");
    return MFALSE;
  }
  RequestPtr pRequest = pack.mpRequest;
  TRACE_FUNC_ENTER();

  MBOOL ret = onRequestProcess(pack.mNodeId, pRequest);
  if (ret == MFALSE) {
    pRequest->addParameter(PID_FAILURE, 1);
  }

  onNotifyNextCapture(NSPipelinePlugin::eTiming_P2_Begin, pRequest);

  TRACE_FUNC_EXIT();
  return MTRUE;
}

/*******************************************************************************
 *
 ********************************************************************************/
MVOID
P2ANode::onNotifyNextCapture(MINT32 timing, RequestPtr& pRequest) {
  if (pRequest->getParameter(PID_ENABLE_NEXT_CAPTURE) > 0) {
    if ((pRequest->isSingleFrame() && pRequest->isActiveFirstFrame()) ||
        pRequest->isActiveLastFrame()) {
      const MBOOL isTimingNotFound =
                        !pRequest->hasParameter(PID_THUMBNAIL_TIMING);
      const MBOOL isCShot = pRequest->hasParameter(PID_CSHOT_REQUEST);
      if (pRequest->mpCallback != NULL) {
        bool ret = false;
        const MBOOL isP2BeginTiming =
                        (pRequest->getParameter(PID_THUMBNAIL_TIMING) ==
                            NSPipelinePlugin::eTiming_P2_Begin) &&
                            (timing == NSPipelinePlugin::eTiming_P2_Begin);
        const MBOOL isTrawTiming =
                        (pRequest->getParameter(PID_THUMBNAIL_TIMING) ==
                            NSPipelinePlugin::eTiming_Traw) &&
                            (timing == NSPipelinePlugin::eTiming_Traw);
        const MBOOL isP2EndTiming =
                        (pRequest->getParameter(PID_THUMBNAIL_TIMING) ==
                            NSPipelinePlugin::eTiming_P2) &&
                            (timing == NSPipelinePlugin::eTiming_P2);
        const MBOOL isUnderBSS = pRequest->isUnderBSS();

        const MINT32 frameCount = pRequest->getActiveFrameCount();
        const MINT32 frameIndex = pRequest->getActiveFrameIndex();
        // Default timing of next capture is P2 start
        if ((isTimingNotFound || isP2BeginTiming) && !isCShot) {
          MY_LOGI(
              "Notify next capture at P2 beginning(%d|%d), "
              "isTimingNotFound:%d, isP2BeginTiming:%d, isNotCShot:%d",
              frameIndex, frameCount, isTimingNotFound, isP2BeginTiming,
              !isCShot);
          ret = true;
        } else if (isTrawTiming && isCShot) {
          MY_LOGI("Notify next capture at Traw ending(%d|%d, isbss:%d)",
                  frameIndex, frameCount, isUnderBSS);
          ret = true;
        } else if (isP2EndTiming) {
          MY_LOGI("Notify next capture at P2 ending(%d|%d, isbss:%d)",
                  frameIndex, frameCount, isUnderBSS);
          ret = true;
        }
        if (ret) {
          std::lock_guard<std::mutex> guard(pRequest->mLockNextCapture);
          if (!pRequest->mIsNextCaptureCallBacked) {
            pRequest->mpCallback->onContinue(pRequest);
            pRequest->mIsNextCaptureCallBacked = true;
          }
        }
      } else {
        MY_LOGW(
            "have no request callback instance!, isTimingNotFound:%d, "
            "ThumbnailTiming:%d, isCShot:%d",
            isTimingNotFound, pRequest->getParameter(PID_THUMBNAIL_TIMING),
            isCShot);
      }
    }
  }
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
P2ANode::onRequestProcess(NodeID_T nodeId, RequestPtr& pRequest) {
  // create enqueWorkerInfo that will be used through all EnqueISPWorker
  IEnqueISPWorker::EnqueWorkerInfo enqueWorkerInfo(this, nodeId, pRequest);
#ifdef GTEST
  MY_LOGD("run GTEST, return directly, request:%d", enqueWorkerInfo.mRequestNo);
  dispatch(pRequest);
  return MTRUE;
#endif
  CAM_TRACE_FMT_BEGIN("p2a:process|r%df%ds%d", enqueWorkerInfo.mRequestNo,
                      enqueWorkerInfo.mFrameNo, enqueWorkerInfo.mSensorId);
  MY_LOGI("(%d) +, R/F/S Num: %d/%d/%d", nodeId, enqueWorkerInfo.mRequestNo,
          enqueWorkerInfo.mFrameNo, enqueWorkerInfo.mSensorId);
  // check drop frame
  if (pRequest->isCancelled()) {
    MY_LOGD("Cancel, R/F/S Num: %d/%d/%d", enqueWorkerInfo.mRequestNo,
            enqueWorkerInfo.mFrameNo, enqueWorkerInfo.mSensorId);
    onRequestFinish(nodeId, pRequest);
    return MTRUE;
  }
  //
  MBOOL ret = MTRUE;
  incExtThreadDependency();
  // Create request holder
  std::shared_ptr<RequestHolder> pHolder(
      new RequestHolder(pRequest), [=](RequestHolder* p) mutable {
        if (p->mStatus != CAP_OK)
          p->mpRequest->addParameter(PID_FAILURE, 1);
        p->mpHolders.clear();
        onRequestFinish(nodeId, p->mpRequest);
        decExtThreadDependency();
        delete p;
      });
  // Make sure that requests are finished in order
  {
    std::shared_ptr<RequestHolder> pLastHolder = mpLastHolder.lock();
    if (pLastHolder != NULL)
      pLastHolder->mpPrecedeOver = pHolder;
    mpLastHolder = pHolder;
  }
  enqueWorkerInfo.pHolder = pHolder;
  // do dualCamCrop when stereoFeatureMode is VSDOF
  if (enqueWorkerInfo.isVsdof && mpFOVCalculator->getIsEnable()) {
    pRequest->addParameter(PID_IGNORE_CROP, 1);
    MY_LOGD("R/F/S Num: %d/%d/%d set ignore crop", enqueWorkerInfo.mRequestNo,
            enqueWorkerInfo.mFrameNo, enqueWorkerInfo.mSensorId);
  }
  if (!enqueWorkerInfo.mpIMetaHal->entryFor(MTK_P2NODE_CROP_REGION).isEmpty()) {
    pRequest->addParameter(PID_ENABLE_P2_CROP, 1);
  }

  // Decide if needing offline LSC/AWB or not
  MINT32 offLineLsbAwbMode = MTK_CONTROL_CAPTURE_RECAL_MODE_NONE;
  IMetadata::getEntry<MINT32>(enqueWorkerInfo.mpIMetaApp,
      MTK_CONTROL_CAPTURE_RECAL_MODE, offLineLsbAwbMode);
  MINT32 debugOffLineLsbAwbMode = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.recal.mode", -1);
  if (debugOffLineLsbAwbMode != -1) {
    offLineLsbAwbMode = debugOffLineLsbAwbMode;
  }

  MINT32 offLineLsbAwbRawType = -1;
  IMetadata::getEntry<MINT32>(enqueWorkerInfo.mpIMetaApp,
      MTK_CONTROL_CAPTURE_RECAL_RAW_TYPE, offLineLsbAwbRawType);
  if (offLineLsbAwbRawType == -1)
    offLineLsbAwbRawType = MTK_CONTROL_CAPTURE_RECAL_RAW_TYPE_NE;
  MINT32 debugOffLineLsbAwbRawType =
      NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.camera.recal.raw.type", -1);
  if (debugOffLineLsbAwbRawType != -1) {
    offLineLsbAwbRawType = debugOffLineLsbAwbRawType;
  }

  // RAW output
  auto onRequestProcessRawOut = [&](
      const TypeID_T& rawTypeId,
      const char* bufferName = "") -> bool {
    BufferID_T uORawOut =
      enqueWorkerInfo.mpNodeRequest->mapBufferID(rawTypeId, OUTPUT);
    if (uORawOut != NULL_BUFFER) {
      MY_LOGD("output raw (%s)", bufferName);
      enqueWorkerInfo.mInFullRawTypeId = rawTypeId;

      bool bIsRecalEnable =
          ((offLineLsbAwbRawType == MTK_CONTROL_CAPTURE_RECAL_RAW_TYPE_NE &&
              rawTypeId == TID_MAN_FULL_RAW) ||
          (offLineLsbAwbRawType == MTK_CONTROL_CAPTURE_RECAL_RAW_TYPE_SE &&
              rawTypeId == TID_MAN_FULL_RAW_SE) ||
          (offLineLsbAwbRawType == MTK_CONTROL_CAPTURE_RECAL_RAW_TYPE_ME &&
              rawTypeId == TID_MAN_FULL_RAW_ME));

      if (bIsRecalEnable) {
        bool isDoOfflineLscNeedPreProcess = false;
        bool isDoOfflineAwbNeedPreProcess = false;
        EnqueISPWorker_R2R pWorker_offlineLscNeedPreprocess(&enqueWorkerInfo,
            IEnqueISPWorker::TASK_OFFLINE_AFDGN);
        EnqueISPWorker_R2R pWorker_offlineAwbNeedPreprocess(&enqueWorkerInfo,
            IEnqueISPWorker::TASK_OFFLINE_AFLSC);
        EnqueISPWorker_R2R pWorker_R2R(&enqueWorkerInfo,
            IEnqueISPWorker::TASK_FULL_RAWOUT);

        negotiateOffLscAwbTasks<EnqueISPWorker_R2R>(
            offLineLsbAwbMode,
            pWorker_offlineLscNeedPreprocess,
            pWorker_offlineAwbNeedPreprocess,
            pWorker_R2R, isDoOfflineLscNeedPreProcess,
            isDoOfflineAwbNeedPreProcess);

        if (isDoOfflineLscNeedPreProcess) {
          ret &= pWorker_offlineLscNeedPreprocess.run();
        } else if (isDoOfflineAwbNeedPreProcess) {
          ret &= pWorker_offlineAwbNeedPreprocess.run();
        } else {
          ret &= pWorker_R2R.run();
        }
      } else {
        EnqueISPWorker_R2R pWorker_R2R(&enqueWorkerInfo,
            IEnqueISPWorker::TASK_FULL_RAWOUT);
        ret &= pWorker_R2R.run();
      }

      if (!ret) {
        CAM_ULOGM_FATAL("output raw (%s) fail", bufferName);
        return false;
      }
    }
    return true;
  };

  onRequestProcessRawOut(TID_MAN_FULL_RAW, "NE");
  onRequestProcessRawOut(TID_MAN_FULL_RAW_ME, "ME");
  onRequestProcessRawOut(TID_MAN_FULL_RAW_SE, "SE");

  enqueWorkerInfo.mInFullRawTypeId = NULL_TYPE;  // Reset input full raw type

  // single LPNR process
  if (enqueWorkerInfo.hasYUVOutput) {
    if (isLPNRenable(enqueWorkerInfo.mLPNRMode)) {
      MY_LOGD("Main single LPNR process, %s in",
          enqueWorkerInfo.isYuvRep? "Yuv" : "Raw");

      bool isDoOfflineLscNeedPreProcess = false;
      bool isDoOfflineAwbNeedPreProcess = false;
      EnqueISPWorker_R2Y pWorker_offlineLscNeedPreprocess(&enqueWorkerInfo,
                                IEnqueISPWorker::TASK_OFFLINE_AFDGN);
      EnqueISPWorker_R2Y pWorker_offlineAwbNeedPreprocess(&enqueWorkerInfo,
                                IEnqueISPWorker::TASK_OFFLINE_AFLSC);
      EnqueISPWorker_R2Y pWorker_R2Y(&enqueWorkerInfo,
                                IEnqueISPWorker::TASK_LPNR_MAIN_1st);
      if (!enqueWorkerInfo.isYuvRep) {
        negotiateOffLscAwbTasks<EnqueISPWorker_R2Y>(offLineLsbAwbMode,
            pWorker_offlineLscNeedPreprocess, pWorker_offlineAwbNeedPreprocess,
            pWorker_R2Y, isDoOfflineLscNeedPreProcess,
            isDoOfflineAwbNeedPreProcess);
      } else {
        MY_LOGD("Yuv in doesn't have offline LSC/AWB process");
      }

      // Decide if needing SW LTM or not
      MINT32 isSwLtmEnable = 0;
      IMetadata::getEntry<MINT32>(enqueWorkerInfo.mpIMetaApp,
          MTK_CONTROL_CAPTURE_SW_LTM_MODE, isSwLtmEnable);
      if (isSwLtmEnable) {
        MY_LOGD("SW LTM enable");
        enqueWorkerInfo.isSwLtm = true;
      }
      EnqueISPWorker_R2Y pWorker_R2Y_swLtm(&enqueWorkerInfo,
                                           IEnqueISPWorker::TASK_SW_LTM);
      if (isSwLtmEnable) {
        pWorker_R2Y_swLtm.addNextTask(&pWorker_R2Y,
                                      EnqueISPWorker_R2Y::BEFORE_SETP2ISP);
      }

      EnqueISPWorker_R2Y pWorker_R2Y_2round(
          &enqueWorkerInfo, IEnqueISPWorker::TASK_LPNR_MAIN_2nd);
      EnqueISPWorker_R2Y pWorker_R2Y_AIColor(
        &enqueWorkerInfo, IEnqueISPWorker::TASK_LPNR_MAIN_AIColor);
      pWorker_R2Y.addNextTask(&pWorker_R2Y_2round,
                              EnqueISPWorker_R2Y::BEFORE_SETP2ISP);
      if (enqueWorkerInfo.mAIColorEnable) {
        pWorker_R2Y_2round.addNextTask(&pWorker_R2Y_AIColor,
                                       EnqueISPWorker_R2Y::BEFORE_SETP2ISP);
      }

      // add for face relight
      EnqueISPWorker_R2Y pWorker_R2Y_FR(
          &enqueWorkerInfo, IEnqueISPWorker::TASK_LPNR_MAIN_FR);
      if (enqueWorkerInfo.mFRCtrler) {
        MY_LOGD("add FR into LPNR");
        if (enqueWorkerInfo.mAIColorEnable) {
          pWorker_R2Y_AIColor.addNextTask(&pWorker_R2Y_FR,
                                          EnqueISPWorker_R2Y::BEFORE_SETP2ISP);
        } else {
          pWorker_R2Y_2round.addNextTask(&pWorker_R2Y_FR,
                                EnqueISPWorker_R2Y::BEFORE_SETP2ISP);
        }
        enqueWorkerInfo.pHolder->mpFRCtrler = enqueWorkerInfo.mFRCtrler;
      }

      if (isDoOfflineLscNeedPreProcess) {
        ret &= pWorker_offlineLscNeedPreprocess.run();
      } else if (isDoOfflineAwbNeedPreProcess) {
        ret &= pWorker_offlineAwbNeedPreprocess.run();
      } else if (isSwLtmEnable) {
        ret &= pWorker_R2Y_swLtm.run();
      } else {
        ret &= pWorker_R2Y.run();
      }

      if (!ret) {
        CAM_ULOGM_FATAL("Main single LPNR fail");
        return MFALSE;
      }
    } else {
      // Main Full size enque
      if (enqueWorkerInfo.isYuvRep) {
        MY_LOGD("Yuv repro");
        EnqueISPWorker_Y2Y pWorker_Y2Y(&enqueWorkerInfo);
        ret &= pWorker_Y2Y.run();
        if (!ret) {
          CAM_ULOGM_FATAL("Yuv repro fail");
          return MFALSE;
        }
      } else {
        MY_LOGD("Main Full size enque process");
        EnqueISPWorker_R2Y pWorker_R2Y_Full(&enqueWorkerInfo,
                                            IEnqueISPWorker::TASK_TNC_MAIN);
        EnqueISPWorker_R2Y pWorker_R2Y_FULL_2round(&enqueWorkerInfo,
                                            IEnqueISPWorker::TASK_FULL_MAIN);
        if (pRequest->hasFeature(FID_MFNR)) {
          pWorker_R2Y_Full = EnqueISPWorker_R2Y(
            &enqueWorkerInfo, IEnqueISPWorker::TASK_FULL_MAIN);
        } else {
          pWorker_R2Y_Full.addNextTask(&pWorker_R2Y_FULL_2round,
                                      EnqueISPWorker_R2Y::BEFORE_SETP2ISP);
        }

        ret &= pWorker_R2Y_Full.run();
        if (!ret) {
          CAM_ULOGM_FATAL("Main Full size enque process fail");
          return MFALSE;
        }
      }
    }

    // logical slave sensor
    if (enqueWorkerInfo.mSubSensorId >= 0) {
      BufferID_T uOBufId =
          enqueWorkerInfo.mpNodeRequest->mapBufferID(TID_SUB_FULL_YUV, OUTPUT);
      if (uOBufId != NULL_BUFFER) {
        if (isLPNRenable(enqueWorkerInfo.mLPNRMode)) {
          MY_LOGD("Sub single LPNR process");
          EnqueISPWorker_R2Y pWorker_R2Y(&enqueWorkerInfo,
                                        IEnqueISPWorker::TASK_LPNR_SUB_1st);
          EnqueISPWorker_R2Y pWorker_R2Y_2round(
              &enqueWorkerInfo, IEnqueISPWorker::TASK_LPNR_SUB_2nd);
          EnqueISPWorker_R2Y pWorker_R2Y_AIColor(
              &enqueWorkerInfo, IEnqueISPWorker::TASK_LPNR_SUB_AIColor);
          pWorker_R2Y.addNextTask(&pWorker_R2Y_2round,
                                  EnqueISPWorker_R2Y::BEFORE_SETP2ISP);
          if (enqueWorkerInfo.mSubAIColorEnable) {
            pWorker_R2Y_2round.addNextTask(&pWorker_R2Y_AIColor,
                                          EnqueISPWorker_R2Y::BEFORE_SETP2ISP);
          }
          pWorker_R2Y.addNextTask(&pWorker_R2Y_2round,
                                  EnqueISPWorker_R2Y::BEFORE_SETP2ISP);
          ret &= pWorker_R2Y.run();
          if (!ret) {
            CAM_ULOGM_FATAL("Sub single LPNR fail");
            return MFALSE;
          }
        } else {
          MY_LOGD("Sub Full size enque process");
          EnqueISPWorker_R2Y pWorker_R2Y_Full(&enqueWorkerInfo,
                                                IEnqueISPWorker::TASK_TNC_SUB);
          EnqueISPWorker_R2Y pWorker_R2Y_Full_2round(&enqueWorkerInfo,
                                                IEnqueISPWorker::TASK_FULL_SUB);
          pWorker_R2Y_Full.addNextTask(&pWorker_R2Y_Full_2round,
                                          EnqueISPWorker_R2Y::BEFORE_SETP2ISP);
          ret &= pWorker_R2Y_Full.run();
          if (!ret) {
            CAM_ULOGM_FATAL("Sub Full size enque process fail");
            return MFALSE;
          }
        }
      }
    }
  }

  MY_LOGI("(%d) -, R/F/S Num: %d/%d/%d", enqueWorkerInfo.mNodeId,
          enqueWorkerInfo.mRequestNo, enqueWorkerInfo.mFrameNo,
          enqueWorkerInfo.mSensorId);
  CAM_TRACE_FMT_END();
  return MTRUE;
}

/*******************************************************************************
 *
 ********************************************************************************/
MVOID P2ANode::onRequestFinish(NodeID_T nodeId, RequestPtr& pRequest) {
  MINT32 requestNo = pRequest->getRequestNo();
  MINT32 frameNo = pRequest->getFrameNo();
  MINT32 sensorId = pRequest->getMainSensorIndex();
  MINT32 subSensorId = pRequest->getSubSensorIndex();

  CAM_TRACE_FMT_BEGIN("p2a:finish|r%df%d%d)", requestNo, frameNo, sensorId);
  MY_LOGI("(%d), R/F/S Num: %d/%d/%d", nodeId, requestNo, frameNo, sensorId);

  const MINT32 frameCount = pRequest->getActiveFrameCount();
  const MINT32 frameIndex = pRequest->getActiveFrameIndex();
  const MBOOL isFirstFrame = pRequest->isActiveFirstFrame();

  onNotifyNextCapture(NSPipelinePlugin::eTiming_P2, pRequest);
  // Keep the delay request while user assigns a delay postview
  if (pRequest->hasParameter(PID_THUMBNAIL_DELAY)) {
    MINT32 delay = pRequest->getParameter(PID_THUMBNAIL_DELAY);
    if (delay != 0) {
      // Assign to delay request, and increate postview refernce count to keep
      // the handle
      if (isFirstFrame) {
        std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq =
            pRequest->getNodeRequest(nodeId);
        BufferID_T uPostView = pNodeReq->mapBufferID(TID_POSTVIEW, OUTPUT);
        if (uPostView != NULL_BUFFER) {
          mwpDelayRequest = pRequest;
          pRequest->incBufferRef(uPostView);
          MY_LOGD("Delay Release: Postview(%d|%d)", frameIndex, frameCount);
        }
      }
      // Decrease the reference count of delayed buffer
      if (frameIndex == delay || frameCount == frameIndex + 1) {
        RequestPtr r = mwpDelayRequest.lock();
        if (r != NULL) {
          mwpDelayRequest = std::weak_ptr<CaptureFeatureRequest>();
          std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq =
              r->getNodeRequest(nodeId);
          BufferID_T uPostView = pNodeReq->mapBufferID(TID_POSTVIEW, OUTPUT);
          if (uPostView != NULL_BUFFER) {
            r->decBufferRef(uPostView);
            MY_LOGD("Release: Postview(%d|%d)", frameIndex, frameCount);
          }
        } else {
          MY_LOGW("Release: Postview(%d|%d). But request released earlier",
                  frameIndex, frameCount);
        }
      }
    }
  }

  if (isFirstFrame && mpFOVCalculator->getIsEnable()) {
    updateFovCropRegion(pRequest, sensorId, MID_MAN_IN_HAL);
    updateFovCropRegion(pRequest, subSensorId, MID_SUB_IN_HAL);
  }

  if (EARLY_RELEASE_META) {
    // REMOVE Me !! early release AppMetadata
    if (pRequest->hasFeature(FID_MFNR) && pRequest->isMainFrame()) {
      pRequest->forceReleaseAppMeta();
    }
  }

  pRequest->decNodeReference(nodeId);
  dispatch(pRequest, nodeId);
  CAM_TRACE_FMT_END();
}

MVOID P2ANode::updateFovCropRegion(RequestPtr& pRequest,
                                   MINT32 sensorIndex,
                                   MetadataID_T metaId) {
  const MINT32 requestNo = pRequest->getRequestNo();
  const MINT32 frameNo = pRequest->getFrameNo();
  std::shared_ptr<MetadataHandle> metaPtr = pRequest->getMetadata(metaId);
  IMetadata* pMetaPtr = (metaPtr != nullptr) ? metaPtr->native() : nullptr;

  if (pMetaPtr == nullptr) {
    MY_LOGW("failed to get meta, R/F/S Num: %d/%d/%d, metaId:%d", requestNo,
            frameNo, sensorIndex, metaId);
    return;
  }

  FovCalculator::FovInfo fovInfo;
  if (!mpFOVCalculator->getFovInfo(sensorIndex, fovInfo)) {
    MY_LOGW("failed to get fovInfo, R/F Num: %d/%d, sensorIndex:%d", requestNo,
            frameNo, sensorIndex);
    return;
  }

  auto updateCropRegion = [&](IMetadata::IEntry& entry, IMetadata* meta) {
    entry.push_back(fovInfo.mFOVCropRegion.p.x, Type2Type<MINT32>());
    entry.push_back(fovInfo.mFOVCropRegion.p.y, Type2Type<MINT32>());
    entry.push_back(fovInfo.mFOVCropRegion.s.w, Type2Type<MINT32>());
    entry.push_back(fovInfo.mFOVCropRegion.s.h, Type2Type<MINT32>());
    meta->update(entry.tag(), entry);
  };

  IMetadata::IEntry fovCropRegionEntry(MTK_STEREO_FEATURE_FOV_CROP_REGION);
  updateCropRegion(fovCropRegionEntry, pMetaPtr);
  MY_LOGD(
      "update fov crop region, R/F Num: %d/%d, sensorIndex:%d, metaId:%d, "
      "region:(%d, %d)x(%d, %d)",
      requestNo, frameNo, sensorIndex, metaId, fovInfo.mFOVCropRegion.p.x,
      fovInfo.mFOVCropRegion.p.y, fovInfo.mFOVCropRegion.s.w,
      fovInfo.mFOVCropRegion.s.h);
}

template<typename enqueIspWorkerType>
void P2ANode::negotiateOffLscAwbTasks(const MINT32& offLineLsbAwbMode,
    enqueIspWorkerType& pWorker_offlineLscNeedPreprocess,
    enqueIspWorkerType& pWorker_offlineAwbNeedPreprocess,
    enqueIspWorkerType& pWorker_X2Y, bool& isDoOfflineLscNeedPreProcess,
    bool& isDoOfflineAwbNeedPreProcess) {
  if (offLineLsbAwbMode ==
      MTK_CONTROL_CAPTURE_RECAL_MODE_LSC_NEED_PREPROCESS) {
    MY_LOGD("Do offline LSC_NEED_PREPROCES process");
    isDoOfflineLscNeedPreProcess = true;
    pWorker_offlineLscNeedPreprocess.addNextTask(&pWorker_X2Y,
        enqueIspWorkerType::BEFORE_SETP2ISP);
  } else if (offLineLsbAwbMode ==
      MTK_CONTROL_CAPTURE_RECAL_MODE_AWB_NEED_PREPROCESS) {
    MY_LOGD("Do offline AWB_NEED_PREPROCES process");
    isDoOfflineAwbNeedPreProcess = true;
    pWorker_offlineAwbNeedPreprocess.addNextTask(&pWorker_X2Y,
        enqueIspWorkerType::BEFORE_SETP2ISP);
  } else if (offLineLsbAwbMode ==
      MTK_CONTROL_CAPTURE_RECAL_MODE_LSC_AWB_NEED_PREPROCESS) {
    MY_LOGD("Do offline LSC_AWB_NEED_PREPROCES process");
    isDoOfflineLscNeedPreProcess = true;
    isDoOfflineAwbNeedPreProcess = true;
    pWorker_offlineLscNeedPreprocess.addNextTask(
        &pWorker_offlineAwbNeedPreprocess,
        enqueIspWorkerType::BEFORE_SETP2ISP);
    pWorker_offlineAwbNeedPreprocess.addNextTask(&pWorker_X2Y,
        enqueIspWorkerType::BEFORE_SETP2ISP);
  } else if (offLineLsbAwbMode ==
      MTK_CONTROL_CAPTURE_RECAL_MODE_LSC) {
    MY_LOGD("Do offline LSC process");
  } else if (offLineLsbAwbMode == MTK_CONTROL_CAPTURE_RECAL_MODE_AWB) {
    MY_LOGD("Do offline AWB process");
  } else if (offLineLsbAwbMode ==
      MTK_CONTROL_CAPTURE_RECAL_MODE_LSC_AWB) {
    MY_LOGD("Do offline LSC_AWB process");
    isDoOfflineAwbNeedPreProcess = true;
    pWorker_offlineAwbNeedPreprocess.addNextTask(&pWorker_X2Y,
        enqueIspWorkerType::BEFORE_SETP2ISP);
  } else {
    MY_LOGD("No need offline LSC_AWB process");
  }
}

MERROR P2ANode::evaluate(NodeID_T nodeId, CaptureFeatureInferenceData& rInfer) {
  auto& rSrcData = rInfer.getSharedSrcData();
  auto& rDstData = rInfer.getSharedDstData();
  auto& rFeatures = rInfer.getSharedFeatures();
  auto& rMetadatas = rInfer.getSharedMetadatas();
  const MBOOL isVsdof = isVSDoFMode(mUsageHint) && (rInfer.getInputType() != 1);
  const MBOOL isZoom = isZoomMode(mUsageHint) && (rInfer.getInputType() != 1);

  // Debug
  MUINT32 tag = MTK_FEATURE_CAPTURE;
  if (rInfer.mIsPhysical) {
    tag = MTK_FEATURE_CAPTURE_PHYSICAL;
  }

  if (mDebugItem.mDebugCZ == OFF) {
    rInfer.clearFeature(FID_CZ);

    // update feature to MTK_FEATURE_CAPTURE
    MINT64 feature = 0;
    if (IMetadata::getEntry<MINT64>(rInfer.mpIMetadataHal.get(), tag,
                                    feature)) {
      feature &= ~MTK_FEATURE_CZ;
      IMetadata::setEntry<MINT64>(rInfer.mpIMetadataHal.get(), tag, feature);
      MY_LOGD("Remove MTK_FEATURE_CZ from MTK_FEATURE_CAPTURE");
    }
  } else if (mDebugItem.mDebugCZ == ON) {
    rInfer.markFeature(FID_CZ);
  }

  if (mDebugItem.mDebugHFG == OFF) {
    rInfer.clearFeature(FID_HFG);

    // update feature to MTK_FEATURE_CAPTURE
    MINT64 feature = 0;
    if (IMetadata::getEntry<MINT64>(rInfer.mpIMetadataHal.get(), tag,
                                    feature)) {
      feature &= ~MTK_FEATURE_HFG;
      IMetadata::setEntry<MINT64>(rInfer.mpIMetadataHal.get(), tag, feature);
      MY_LOGD("Remove MTK_FEATURE_HFG from MTK_FEATURE_CAPTURE");
    }
  } else if (mDebugItem.mDebugHFG == ON) {
    rInfer.markFeature(FID_HFG);
  }

  MBOOL isP2A = nodeId == NID_P2A;
  MBOOL hasMain = MFALSE;
  MBOOL hasSub = MFALSE;
  const MUINT8 reqtIndex = rInfer.getRequestIndex();
  const MUINT8 reqCount = rInfer.getRequestCount();
  const MBOOL isMainFrame = rInfer.isMainFrame();
  const MBOOL isBSS = rInfer.isUnderBSS();
  const MINT32 sensorId = rInfer.mSensorIndex;
  const MINT32 subSensorId = rInfer.mSensorIndex2;

  MY_LOGD("RequestIndex:%d RequestCount:%d isMainFrame:%d isBSS:%d", reqtIndex,
          reqCount, isMainFrame, isBSS);

  auto getFSYUVSize = [](NodeID_T nodeId,
                         CaptureFeatureInferenceData& data) -> MSize {
    MSize ret = data.getSize(TID_MAN_FULL_RAW);
    if (getIsSupportCroppedFSYUV(data)) {
      if ((data.mCroppedYUVSize.w > 0) && (data.mCroppedYUVSize.h > 0)) {
        ret = data.mCroppedYUVSize;
        data.markSupportCroppedFSYUV(nodeId);
        MY_LOGD("markSupportCroppedFSYUV and get the FSYUVSize:(%d, %d)", ret.w,
                ret.h);
      } else {
        MY_LOGW("not support CroppedFSYUV due to FSYUVSize:(%d, %d)",
                data.mCroppedYUVSize.w, data.mCroppedYUVSize.h);
      }
    }
    return ret;
  };

  // update single NR status
  IMetadata* pAppMeta = rInfer.mpIMetadataApp.get();
  IMetadata* pHalMeta = rInfer.mpIMetadataHal.get();
  IMetadata* pDynMeta = rInfer.mpIMetadataDynamic.get();
  IMetadata* pHalMeta2 = rInfer.mpIMetadataHal2.get();
  IMetadata* pDynMeta2 = rInfer.mpIMetadataDynamic2.get();

  if (rInfer.hasFeature(FID_NR)) {
    MSize inImgSize = MSize(0, 0);
    if (rInfer.hasType(TID_MAN_FULL_YUV))
      inImgSize = rInfer.getSize(TID_MAN_FULL_YUV);
    else if (rInfer.hasType(TID_MAN_FULL_RAW))
      inImgSize = rInfer.getSize(TID_MAN_FULL_RAW);
    MSize inSubImgSize = MSize(0, 0);
    if (rInfer.hasType(TID_SUB_FULL_RAW))
      inSubImgSize = rInfer.getSize(TID_SUB_FULL_RAW);

    LPNRModeParam param = {
      .openId         = sensorId,
      .subOpenId      = subSensorId,
      .inputType      = rInfer.getInputType(),
      .isRgbwIn       = false,  // don't care param
      .isFR           = false,  // don't care param
      .isNeedRecorder = false,
      .isISPHidl      = static_cast<bool>(mUsageHint.mIsHidlIsp),
      .pAppMeta       = pAppMeta,
      .pHalMeta       = pHalMeta,
      .pDynMeta       = pDynMeta,
      .pHalMeta2      = pHalMeta2,
      .pDynMeta2      = pDynMeta2,
      .inImgSize      = inImgSize,
      .inSubImgSize   = inSubImgSize,
    };
    LPNRModeResult lpnrModeRes = getLPNRMode(param);
    if (lpnrModeRes.lpnrMode == LPNRMODE_OFF) {
      // remove fid nr
      rInfer.clearFeature(FID_NR);
      // remove feature nr
      updateRemovedFeatureToMeta(rInfer.mpIMetadataHal.get(),
                                 MTK_FEATURE_NR, rInfer.mIsPhysical);
      updateRemovedFeatureToMeta(rInfer.mpIMetadataHal2.get(),
                                 MTK_FEATURE_NR, rInfer.mIsPhysical);
      MY_LOGD("Remove MTK_FEATURE_NR from MTK_FEATURE_CAPTURE");
    }
  }

  /*** REFACTOR NOTE: try to shorten this function, ex. split differnt node's
   * operatios, ... ***/
  // Reprocessing
  if (isP2A) {
    if (rInfer.hasType(TID_MAN_FULL_YUV)) {
      CaptureFeatureInferenceData::SrcData src_0;
      src_0.mTypeId = TID_MAN_FULL_YUV;
      src_0.mSizeId = SID_FULL;
      rSrcData.emplace_back(std::move(src_0));

      CaptureFeatureInferenceData::DstData dst_0;
      dst_0.mTypeId = TID_MAN_FULL_YUV;
      dst_0.mSizeId = SID_FULL;
      dst_0.mSize = rInfer.getSize(TID_MAN_FULL_YUV);
      dst_0.setFormat(eImgFmt_YV12);
      dst_0.setAllFmtSupport(MTRUE);
      rDstData.emplace_back(std::move(dst_0));

      CaptureFeatureInferenceData::DstData dst_1;
      dst_1.mTypeId = TID_MAN_CROP1_YUV;
      dst_1.setAllFmtSupport(MTRUE);
      rDstData.emplace_back(std::move(dst_1));

      CaptureFeatureInferenceData::DstData dst_2;
      dst_2.mTypeId = TID_MAN_CROP2_YUV;
      dst_2.setAllFmtSupport(MTRUE);
      rDstData.emplace_back(std::move(dst_2));

      CaptureFeatureInferenceData::DstData dst_3;
      dst_3.mTypeId = TID_MAN_CROP3_YUV;
      dst_3.setAllFmtSupport(MTRUE);
      rDstData.emplace_back(std::move(dst_3));

      CaptureFeatureInferenceData::DstData dst_4;
      dst_4.mTypeId = TID_JPEG;
      dst_4.setAllFmtSupport(MTRUE);
      rDstData.emplace_back(std::move(dst_4));

      CaptureFeatureInferenceData::DstData dst_5;
      dst_5.mTypeId = TID_THUMBNAIL;
      dst_5.setAllFmtSupport(MTRUE);
      rDstData.emplace_back(std::move(dst_5));

      CaptureFeatureInferenceData::DstData dst_6;
      dst_6.mTypeId = TID_MAN_FD_YUV;
      dst_6.setAllFmtSupport(MTRUE);
      rDstData.emplace_back(std::move(dst_6));

      CaptureFeatureInferenceData::DstData dst_7;
      dst_7.mTypeId = TID_POSTVIEW;
      dst_7.setAllFmtSupport(MTRUE);
      rDstData.emplace_back(std::move(dst_7));

      CaptureFeatureInferenceData::DstData dst_8;
      dst_8.mTypeId = TID_AISEG_MAP_YUV;
      dst_8.setAllFmtSupport(MTRUE);
      rDstData.emplace_back(std::move(dst_8));

      hasMain = MTRUE;
    } else {
      if (rInfer.hasType(TID_MAN_FULL_RAW)) {
        CaptureFeatureInferenceData::SrcData src_0;
        src_0.mTypeId = TID_MAN_FULL_RAW;
        src_0.mSizeId = SID_FULL;
        rSrcData.emplace_back(std::move(src_0));

        CaptureFeatureInferenceData::SrcData src_1;
        src_1.mTypeId = TID_MAN_CAP_YUV;
        src_1.mSizeId = SID_ARBITRARY;
        rSrcData.emplace_back(std::move(src_1));

        CaptureFeatureInferenceData::DstData dst_0;
        dst_0.mTypeId = TID_MAN_FULL_YUV;
        dst_0.mSizeId = SID_FULL;
        // Use 10bit as default foramt for ISP 7.0
        dst_0.setFormat(eImgFmt_MTK_YUV_P010);
        dst_0.addSupportFormat(eImgFmt_YV12);
        dst_0.setAllFmtSupport(MTRUE);

        if (isVsdof && mpFOVCalculator->getIsEnable()) {
          FovCalculator::FovInfo fovInfo;
          if (mpFOVCalculator->getFovInfo(sensorId, fovInfo)) {
            dst_0.mSize = fovInfo.mDestinationSize;
          } else {
            dst_0.mSize = rInfer.getSize(TID_MAN_FULL_RAW);
          }
        } else {
          dst_0.mSize = getFSYUVSize(nodeId, rInfer);
        }
        rDstData.emplace_back(std::move(dst_0));

        CaptureFeatureInferenceData::DstData dst_1;
        dst_1.mTypeId = TID_MAN_CROP1_YUV;
        dst_1.setAllFmtSupport(MTRUE);
        rDstData.emplace_back(std::move(dst_1));

        CaptureFeatureInferenceData::DstData dst_2;
        dst_2.mTypeId = TID_MAN_CROP2_YUV;
        dst_2.setAllFmtSupport(MTRUE);
        rDstData.emplace_back(std::move(dst_2));

        CaptureFeatureInferenceData::DstData dst_3;
        dst_3.mTypeId = TID_MAN_CROP3_YUV;
        dst_3.setAllFmtSupport(MTRUE);
        rDstData.emplace_back(std::move(dst_3));

        CaptureFeatureInferenceData::DstData dst_4;
        dst_4.mTypeId = TID_MAN_SPEC_YUV;
        dst_4.setAllFmtSupport(MTRUE);
        rDstData.emplace_back(std::move(dst_4));

        CaptureFeatureInferenceData::DstData dst_5;
        dst_5.mTypeId = TID_JPEG;
        dst_5.setAllFmtSupport(MTRUE);
        rDstData.emplace_back(std::move(dst_5));

        CaptureFeatureInferenceData::DstData dst_6;
        dst_6.mTypeId = TID_THUMBNAIL;
        dst_6.setAllFmtSupport(MTRUE);
        rDstData.emplace_back(std::move(dst_6));

        CaptureFeatureInferenceData::DstData dst_7;
        dst_7.mTypeId = TID_MAN_FD_YUV;
        dst_7.setAllFmtSupport(MTRUE);
        rDstData.emplace_back(std::move(dst_7));

        {
          CaptureFeatureInferenceData::DstData dst_8;
          dst_8.mTypeId = TID_POSTVIEW;
          dst_8.setAllFmtSupport(MTRUE);
          rDstData.emplace_back(std::move(dst_8));
        }

        if (subSensorId >= 0) {
          CaptureFeatureInferenceData::DstData dst_9;
          dst_9.mTypeId = TID_MAN_CLEAN;
          dst_9.setAllFmtSupport(MTRUE);
          rDstData.emplace_back(std::move(dst_9));
        }

        if (rInfer.hasFeature(FID_MFNR)) {
          CaptureFeatureInferenceData::DstData dst_10;
          dst_10.mTypeId = TID_MAN_TNCS;
          dst_10.mSize =
            MSize(ISPHalUtility::getTuningSize(ISPHalUtility::Imgsys_Stat), 1);
          dst_10.setFormat(eImgFmt_BLOB);
          rDstData.emplace_back(std::move(dst_10));
        }

        CaptureFeatureInferenceData::DstData dst_12;
        dst_12.mTypeId = TID_MAN_FULL_RAW;
        dst_12.mSizeId = SID_FULL;
        dst_12.mSize = rInfer.getSize(TID_MAN_FULL_RAW);
        rDstData.emplace_back(std::move(dst_12));

        CaptureFeatureInferenceData::DstData dst_13;
        dst_13.mTypeId = TID_AISEG_MAP_YUV;
        dst_13.setAllFmtSupport(MTRUE);
        rDstData.emplace_back(std::move(dst_13));
      }
      // For HDR ME usecase
      if (rInfer.hasType(TID_MAN_FULL_RAW_ME)) {
        CaptureFeatureInferenceData::SrcData src_0;
        src_0.mTypeId = TID_MAN_FULL_RAW_ME;
        src_0.mSizeId = SID_FULL;
        rSrcData.emplace_back(std::move(src_0));

        CaptureFeatureInferenceData::DstData dst_0;
        dst_0.mTypeId = TID_MAN_FULL_YUV_ME;
        dst_0.mSizeId = SID_FULL;
        // Use 10bit as default foramt for ISP 7.0
        dst_0.setFormat(eImgFmt_MTK_YUV_P010);
        dst_0.addSupportFormat(eImgFmt_YV12);
        dst_0.setAllFmtSupport(MTRUE);

        if (isVsdof && mpFOVCalculator->getIsEnable()) {
          FovCalculator::FovInfo fovInfo;
          if (mpFOVCalculator->getFovInfo(sensorId, fovInfo)) {
            dst_0.mSize = fovInfo.mDestinationSize;
          } else {
            dst_0.mSize = rInfer.getSize(TID_MAN_FULL_RAW_ME);
          }
        } else {
          dst_0.mSize = getFSYUVSize(nodeId, rInfer);
        }
        rDstData.emplace_back(std::move(dst_0));

        CaptureFeatureInferenceData::DstData dst_1;
        dst_1.mTypeId = TID_MAN_FULL_RAW_ME;
        dst_1.mSizeId = SID_FULL;
        dst_1.mSize = rInfer.getSize(TID_MAN_FULL_RAW_ME);
        rDstData.emplace_back(std::move(dst_1));
      }
      // For HDR SE usecase
      if (rInfer.hasType(TID_MAN_FULL_RAW_SE)) {
        CaptureFeatureInferenceData::SrcData src_0;
        src_0.mTypeId = TID_MAN_FULL_RAW_SE;
        src_0.mSizeId = SID_FULL;
        rSrcData.emplace_back(std::move(src_0));

        CaptureFeatureInferenceData::DstData dst_0;
        dst_0.mTypeId = TID_MAN_FULL_YUV_SE;
        dst_0.mSizeId = SID_FULL;
        // Use 10bit as default foramt for ISP 7.0
        dst_0.setFormat(eImgFmt_MTK_YUV_P010);
        dst_0.addSupportFormat(eImgFmt_YV12);
        dst_0.setAllFmtSupport(MTRUE);

        if (isVsdof && mpFOVCalculator->getIsEnable()) {
          FovCalculator::FovInfo fovInfo;
          if (mpFOVCalculator->getFovInfo(sensorId, fovInfo)) {
            dst_0.mSize = fovInfo.mDestinationSize;
          } else {
            dst_0.mSize = rInfer.getSize(TID_MAN_FULL_RAW_SE);
          }
        } else {
          dst_0.mSize = getFSYUVSize(nodeId, rInfer);
        }
        rDstData.emplace_back(std::move(dst_0));

        CaptureFeatureInferenceData::DstData dst_1;
        dst_1.mTypeId = TID_MAN_FULL_RAW_SE;
        dst_1.mSizeId = SID_FULL;
        dst_1.mSize = rInfer.getSize(TID_MAN_FULL_RAW_SE);
        rDstData.emplace_back(std::move(dst_1));
      }
      hasMain = MTRUE;
    }
  } else if (!isP2A) {
    if (rInfer.hasType(TID_MAN_FULL_RAW)) {
      CaptureFeatureInferenceData::SrcData src_0;
      src_0.mTypeId = TID_MAN_FULL_RAW;
      src_0.mSizeId = SID_FULL;
      rSrcData.emplace_back(std::move(src_0));

      CaptureFeatureInferenceData::DstData dst_0;
      dst_0.mTypeId = TID_MAN_FULL_PURE_YUV;
      dst_0.mSizeId = SID_FULL;
      if (isVsdof && mpFOVCalculator->getIsEnable()) {
        FovCalculator::FovInfo fovInfo;
        if (mpFOVCalculator->getFovInfo(sensorId, fovInfo)) {
          dst_0.mSize = fovInfo.mDestinationSize;
        } else {
          dst_0.mSize = rInfer.getSize(TID_MAN_FULL_RAW);
        }
      } else {
        dst_0.mSize = getFSYUVSize(nodeId, rInfer);
      }
      dst_0.setFormat(eImgFmt_YV12);
      dst_0.setAllFmtSupport(MTRUE);
      rDstData.emplace_back(std::move(dst_0));
    }
  }

  if (isP2A && rInfer.hasType(TID_SUB_FULL_RAW)) {
    CaptureFeatureInferenceData::SrcData src_0;
    src_0.mTypeId = TID_SUB_FULL_RAW;
    src_0.mSizeId = SID_FULL;
    rSrcData.emplace_back(std::move(src_0));

    CaptureFeatureInferenceData::SrcData src_1;
    src_1.mTypeId = TID_SUB_CAP_YUV;
    src_1.mSizeId = SID_ARBITRARY;
    rSrcData.emplace_back(std::move(src_1));

    CaptureFeatureInferenceData::DstData dst_0;
    dst_0.mTypeId = TID_SUB_FULL_YUV;
    dst_0.mSizeId = SID_FULL;
    dst_0.setFormat(eImgFmt_YV12);
    dst_0.setAllFmtSupport(MTRUE);
    if (isVsdof && mpFOVCalculator->getIsEnable()) {
      FovCalculator::FovInfo fovInfo;
      if (mpFOVCalculator->getFovInfo(subSensorId, fovInfo)) {
        dst_0.mSize = fovInfo.mDestinationSize;
      } else {
        dst_0.mSize = rInfer.getSize(TID_SUB_FULL_RAW);
      }
    } else {
      dst_0.mSize = rInfer.getSize(TID_SUB_FULL_RAW);
    }
    rDstData.emplace_back(std::move(dst_0));

    hasSub = MTRUE;
  }

  if (isP2A && rInfer.hasType(TID_MAN_RSZ_YUV)) {
    CaptureFeatureInferenceData::SrcData src_0;
    src_0.mTypeId = TID_MAN_RSZ_YUV;
    src_0.mSizeId = SID_RESIZED;
    rSrcData.emplace_back(std::move(src_0));

    CaptureFeatureInferenceData::DstData dst_0;
    dst_0.mTypeId = TID_MAN_RSZ_YUV;
    dst_0.mSizeId = SID_RESIZED;
    dst_0.mSize = rInfer.getSize(TID_MAN_RSZ_YUV);
    dst_0.setFormat(eImgFmt_YV12);
    dst_0.setAllFmtSupport(MTRUE);
    rDstData.emplace_back(std::move(dst_0));

    hasMain = MTRUE;
  }

  if (isP2A && rInfer.hasType(TID_SUB_RSZ_YUV)) {
    CaptureFeatureInferenceData::SrcData src_0;
    src_0.mTypeId = TID_SUB_RSZ_YUV;
    src_0.mSizeId = SID_RESIZED;
    rSrcData.emplace_back(std::move(src_0));

    CaptureFeatureInferenceData::DstData dst_0;
    dst_0.mTypeId = TID_SUB_RSZ_YUV;
    dst_0.mSizeId = SID_RESIZED;
    dst_0.mSize = rInfer.getSize(TID_SUB_RSZ_YUV);
    dst_0.setFormat(eImgFmt_YV12);
    dst_0.setAllFmtSupport(MTRUE);
    rDstData.emplace_back(std::move(dst_0));

    hasSub = MTRUE;
  }

  if (hasMain) {
    rMetadatas.push_back(MID_MAN_IN_P1_DYNAMIC);
    rMetadatas.push_back(MID_MAN_IN_APP);
    rMetadatas.push_back(MID_MAN_IN_HAL);
    rMetadatas.push_back(MID_MAN_OUT_APP);
    rMetadatas.push_back(MID_MAN_OUT_HAL);

    if (rInfer.hasFeature(FID_CZ))
      rFeatures.push_back(FID_CZ);
    if (rInfer.hasFeature(FID_HFG))
      rFeatures.push_back(FID_HFG);
  }

  if (isP2A && hasSub) {
    rMetadatas.push_back(MID_SUB_IN_P1_DYNAMIC);
    rMetadatas.push_back(MID_SUB_IN_HAL);
  }

  if (!rInfer.addNodeIO(nodeId, rSrcData, rDstData, rMetadatas, rFeatures))
    return CAP_BAD_VALUE;
  else
    return CAP_OK;
}
}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
