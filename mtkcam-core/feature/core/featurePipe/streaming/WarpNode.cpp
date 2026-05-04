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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#include "featurePipe/streaming/WarpNode.h"

#include <sys/stat.h>
#include <p2g/wrapper/WMRUtil.h>

#include <algorithm>
#include <memory>
#include <queue>
#include <vector>
#include <string>

#include "WPEWarpStream.h"
#include "StreamingFeature_Common.h"

#define PIPE_CLASS_TAG "WarpNode"
#define PIPE_TRACE TRACE_WARP_NODE
#include "featurePipe/core/include/PipeLog.h"
#include "mtkcam-interfaces/feature/eis/eis_hal.h"
#include "p2g/wrapper/StageUtil.h"
#include "p2g/wrapper/ReadbackUtil.h"
#include "mtkcam-interfaces/feature/utils/FeatureCache.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_STREAMING_EIS_WARP);

#define WPE_MAX_INFLIGHT_REQUESTS 3

using NSCam::NSImgStream::ImgInitParam;
using NSCam::TuningUtils::eModule;
using NSCam::TuningUtils::IOdtUtils;
using NSCam::Feature::EISCache;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

enum DumpMaskIndex {
  MASK_REC_WARP_IN,
  MASK_REC_WARP_OUT,
  MASK_REC_WARP_MAP,
  MASK_REC_MDP_OUT,
  MASK_DISP_WARP_IN,
  MASK_DISP_WARP_OUT,
  MASK_DISP_WARP_MAP,
  MASK_DISP_MDP_OUT,

  MASK_UNKNOWN = 31,
};

const std::vector<DumpFilter> sFilterTable = {
    DumpFilter(MASK_REC_WARP_IN, "rec_warp_in", MTRUE),
    DumpFilter(MASK_REC_WARP_OUT, "rec_warp_out", MTRUE),
    DumpFilter(MASK_REC_WARP_MAP, "rec_warpmap", MTRUE),
    DumpFilter(MASK_REC_MDP_OUT, "rec_mdp_out", MTRUE),
    DumpFilter(MASK_DISP_WARP_IN, "disp_warp_in", MTRUE),
    DumpFilter(MASK_DISP_WARP_OUT, "disp_warp_out", MTRUE),
    DumpFilter(MASK_DISP_WARP_MAP, "disp_warpmap", MTRUE),
    DumpFilter(MASK_DISP_MDP_OUT, "disp_mdp_out", MTRUE)};

enum WARP_FILTER {
  FILTER_WARP_IN,
  FILTER_WARP_OUT,
  FILTER_WARP_MAP,
  FILTER_MDP_OUT,
};

DumpMaskIndex getMaskIndex(WARP_FILTER myFilter, MBOOL isPreview) {
  switch (myFilter) {
    case FILTER_WARP_IN:
      return (isPreview) ? MASK_DISP_WARP_IN : MASK_REC_WARP_IN;
    case FILTER_WARP_OUT:
      return (isPreview) ? MASK_DISP_WARP_OUT : MASK_REC_WARP_OUT;
    case FILTER_WARP_MAP:
      return (isPreview) ? MASK_DISP_WARP_MAP : MASK_REC_WARP_MAP;
    case FILTER_MDP_OUT:
      return (isPreview) ? MASK_DISP_MDP_OUT : MASK_REC_MDP_OUT;
    default:
      MY_LOGF("unsupported Dump Warp Filter %d", myFilter);
      return MASK_UNKNOWN;
  }
}

WarpNode::WarpNode(const char* name, SFN_HINT typeHint, MUINT32 poolID)
    : CamNodeULogHandler(Utils::ULog::MOD_STREAMING_EIS_WARP),
      StreamingFeatureNode(name),
      mSFNHint(typeHint),
      mPoolID(poolID),
      mWarpStream(NULL),
      mJpegEncodeThread(NULL),
      mLog(name) {
  TRACE_N_FUNC_ENTER(mLog);
  setTimerIndex();
  TRACE_N_FUNC_EXIT(mLog);
}

WarpNode::~WarpNode() {
  TRACE_N_FUNC_ENTER(mLog);
  TRACE_N_FUNC_EXIT(mLog);
}

MVOID WarpNode::setInputBufferPool(
    const std::shared_ptr<SharedBufferPool>& pool) {
  TRACE_N_FUNC_ENTER(mLog);
  mInputBufferPool = pool;
  TRACE_N_FUNC_EXIT(mLog);
}

MVOID WarpNode::setOutputBufferPool(const std::shared_ptr<IBufferPool>& pool) {
  TRACE_N_FUNC_ENTER(mLog);
  mOutputBufferPool = pool;
  TRACE_N_FUNC_EXIT(mLog);
}

MVOID WarpNode::clearTSQ() {
  TRACE_N_FUNC_ENTER(mLog);
  mWarpSrcInfoQueue.clear();
  TRACE_N_FUNC_EXIT(mLog);
}

MBOOL WarpNode::updateBufferOwner(const BasicImg& img) {
  if (mInputBufferPool != NULL && img.mBuffer != NULL) {
    // poolID is shared with nextIO of p2a
    mInputBufferPool->changeOwner(mPoolID, img.mBuffer);
  }
  return MTRUE;
}

MBOOL WarpNode::onData(DataID id, const BasicImgData& data) {
  TRACE_N_FUNC(mLog, "Frame %d: %s arrived +", data.mRequest->mRequestNo,
               ID2Name(id));
  MBOOL ret = MFALSE;
  if (id == ID_TO_NEXT_FULL) {
    if (mPipeUsage.supportBypassVMDP()) {
      updateBufferOwner(data.mData);
    }
    this->mInputImgDatas.enque(data, data.getID());
    ret = MTRUE;
  }
  TRACE_N_FUNC_EXIT(mLog);
  return ret;
}

MBOOL WarpNode::onData(DataID id, const DualBasicImgData& data) {
  TRACE_N_FUNC(mLog, "Frame %d: %s arrived +", data.mRequest->mRequestNo,
               ID2Name(id));
  MBOOL ret = MFALSE;
  TRACE_N_FUNC_EXIT(mLog);
  return ret;
}

MBOOL WarpNode::onData(DataID id, const WarpData& warpData) {
  TRACE_N_FUNC(mLog, "Frame %d: arrived +", warpData.mRequest->mRequestNo);
  TRACE_N_FUNC(mLog, "Frame %d: %s arrived +", warpData.mRequest->mRequestNo,
               ID2Name(id));
  MBOOL ret = MFALSE;
  if (id == ID_EIS_TO_WARP || id == ID_PRETPI_TO_WARP) {
    this->mWarpData.enque(warpData, warpData.getID());
    ret = MTRUE;
  }

  TRACE_N_FUNC_EXIT(mLog);
  return ret;
}

MBOOL WarpNode::onData(DataID id, const VMDPReqData& data) {
  TRACE_N_FUNC(mLog, "Frame %d: %s arrived +", data.mRequest->mRequestNo,
               ID2Name(id));
  MBOOL ret = MFALSE;
  /*
  Receive YUV and Warp from VMDP(Result from TPI)
  TPI EIS with warp map mode: No need to change owner
  */
  if (id == ID_TO_NEXT_FULL) {
    if (mPipeUsage.supportBypassVMDP(mSFNHint) &&
        !mPipeUsage.supportTPI_EIS() && !mPipeUsage.supportMultiTPI_EIS()) {
      updateBufferOwner(data.mData.mInputImg.mMaster);
    }
    BasicImgData TPIResult(data.mData.mInputImg.mMaster, data.mRequest);
    this->mInputImgDatas.enque(TPIResult, TPIResult.getID());
    if (!mPipeUsage.supportEISNode() &&
        !mPipeUsage.supportPreTPINonInlineEIS()) {
      WarpData TPIWarpResult(data.mData.mWarpImgGroup, data.mRequest);
      this->mWarpData.enque(TPIWarpResult, TPIWarpResult.getID());
    }
    ret = MTRUE;
  }

  TRACE_N_FUNC_EXIT(mLog);
  return ret;
}

MVOID WarpNode::fillNextIO(const IOReqInfo& reqInfo,
                           IODemand& demand,
                           const unsigned& poolID) {
  NextIO io(reqInfo.mSensorIDs.mMaster);
  io.mAttr.mReadOnly = true;
  io.mAttr.mHighPriority = io.mAttr.mReadOnly && mSFNType.isTwinR();
  io.mPoolID = poolID;

  if (mPipeUsage.isScaledDispBuf() && mSFNType.isTwinP()) {
    io.mAttr.mOutAttr.setScale(mPipeUsage.getScaledDisplaySize());
    io.mAttr.mLoselessCrop = true;
  } else {
    io.mAttr.mOutAttr.setScale(reqInfo.mMasterF0Size);
  }
  demand.add(io, mInputBufferPool);
}

IODemand WarpNode::queryIODemand(const IOReqInfo& reqInfo,
                                 const IODemandHint& hint) {
  (void)hint;
  IODemand demand;
  MBOOL isDivAfterTPI = mPipeUsage.isDivOnTPI() ||
                     mPipeUsage.isDivOnVMDP();
  MBOOL hasTPIRun =
      (mSFNHint == SFN_HINT::PREVIEW)
          ? HAS_TPI_YUV(reqInfo.mFeatureMask)
          : isDivAfterTPI
              ? HAS_TPI_YUV(reqInfo.mFeatureMask)
              : HAS_TPI_YUV_R(reqInfo.mFeatureMask);
  if (HAS_EIS(reqInfo.mFeatureMask) || mPipeUsage.supportPreTPINonInlineEIS()) {
    /*
    Div on P2A: BypassVMDP relies on YUV/YUV_R seperately
    DIV afterTPI: BypassVMDP relies on SFN_HINT::PREVIEW
    */
    demand.setRun(true);
    if (mPipeUsage.supportBypassVMDP(isDivAfterTPI ?
                                    SFN_HINT::PREVIEW :
                                    mSFNHint) && hasTPIRun) {
      // no need nextIO
      return demand;
    }
    fillNextIO(reqInfo, demand, mPoolID);
  } else if (mPipeUsage.supportBypassVMDP(mSFNHint)) {
    /*
    warp map mode: always no need NextIO
    P2A handles output if TPI bypasses.
    */
    demand.setRun(hasTPIRun ? true : false);
  }

  return demand;
}

MBOOL WarpNode::queryHasHWAbility() const {
  return MTRUE;
}

MVOID WarpNode::setSyncCtrlWait(const std::shared_ptr<ISyncCtrl>& syncCtrl) {
  TRACE_N_FUNC_ENTER(mLog);
  mSyncCtrlWait = syncCtrl;
  mSyncCtrlWait->registerObserver(this);
  TRACE_N_FUNC_EXIT(mLog);
}

MVOID WarpNode::setSyncCtrlSignal(const std::shared_ptr<ISyncCtrl>& syncCtrl) {
  TRACE_N_FUNC_ENTER(mLog);
  mSyncCtrlSignal = syncCtrl;
  TRACE_N_FUNC_EXIT(mLog);
}

MVOID WarpNode::setTimerIndex() {
  if (mSFNHint == SFN_HINT::PREVIEW)
    mTimerIndex = 0;
  else if (mSFNHint == SFN_HINT::RECORD)
    mTimerIndex = 1;
  else
    mTimerIndex = 0;
  CAM_ULOGM_ASSERT(mTimerIndex < MAX_WARP_NODE_COUNT, "TimerIndex(%d) error",
                   mTimerIndex);
}

SFN_TYPE::SFN_VALUE WarpNode::getSFNType() {
  SFN_TYPE::SFN_VALUE type = SFN_TYPE::BAD;
  MBOOL twinWarp = mPipeUsage.supportWarpNode(SFN_HINT::TWIN);

  if (!twinWarp)
    type = SFN_TYPE::UNI;
  else if (mSFNHint == SFN_HINT::RECORD)
    type = SFN_TYPE::TWIN_R;
  else if (mSFNHint == SFN_HINT::PREVIEW)
    type = SFN_TYPE::TWIN_P;
  else
    type = SFN_TYPE::BAD;
  return type;
}

MBOOL WarpNode::onInit() {
  TRACE_N_FUNC_ENTER(mLog);
  TRACE_N_FUNC(mLog, "onInit +");
  MBOOL ret = MTRUE;
  StreamingFeatureNode::onInit();
  this->addDataQueue(&mInputImgDatas);
  this->addDataQueue(&mWarpData);
  this->addDataQueue(&mSyncCtrlDatas, IDataQueue::kWorkingDataQueue);
  enableDumpMask(sFilterTable);
  mSFNType = SFN_TYPE(getSFNType());
  mLog = mSFNType.Type2Name();
  mEndTimeDecrease =
      getPropertyValue(KEY_DEBUG_WARP_ENDTIME_DEC, VAL_DEBUG_ENDTIME_DEC);
  mDoneMsg =
      (mSFNType.isTwinP() && mPipeUsage.supportWarpNode(SFN_HINT::RECORD)) ||
              (mSFNHint == SFN_HINT::PREVIEW && mPipeUsage.isPRSplit())
          ? FeaturePipeParam::MSG_DISPLAY_DONE
          : FeaturePipeParam::MSG_FRAME_DONE;
  mOdt = IOdtUtils::getInstance(mPipeUsage.getSensorID().u32());
  // mFPSBase = mPipeUsage.supportWarpNode(SFN_HINT::TWIN) ? 2 : 1;
  mFPSBase = 1;

  NSCam::TuningUtils::INdd* ndd = NSCam::TuningUtils::INdd::getInstance();
  mEnableNDD = ndd && ndd->is_enable_ndd();

  MINT32 forceWOut = getPropertyValue("vendor.debug.fpipe.warpout.buf", -1);
  if (forceWOut &&
      (!mPipeUsage.supportWPE() || mEnableNDD ||
      USE_WPE_STAND_ALONE || (forceWOut == 1))) {
    mNeedWarpoutBuf = MTRUE;
  }

  if (mPipeUsage.supportWPE()) {
    ImgInitParam initParam;
    initParam.mMaxNumOfInflightRequests = WPE_MAX_INFLIGHT_REQUESTS;
    initParam.mSecTag = mPipeUsage.isSecureP2();
    initParam.mBatchNum =
        mPipeUsage.supportSMP2() ? mPipeUsage.getSMVRSpeed() + 1 : 0;
    initParam.mMaxFps = mPipeUsage.getReqFPS();
    // TODO(EIS): check warp group?
    MSize streamingSize = mPipeUsage.getStreamingSize(GID_A);
    initParam.mMaxInOutWidth = streamingSize.w;
    initParam.mMaxInOutHeight = streamingSize.h;
    initParam.mPriority = NSImgStream::IMG_PRIORITY::IMG_PRIORITY_PREVIEW;

    mWarpStream = WPEWarpStream::createInstance(initParam);
  }

  if (mWarpStream == NULL) {
    MY_N_LOGE(mLog, "OOM: failed to create warp module");
    ret = MFALSE;
  }
  if (!mSFNType.isValid()) {
    MY_N_LOGE(mLog, "Invalid node type %s", mSFNType.Type2Name());
    ret = MFALSE;
  }
  mForceExpectMS = getPropertyValue("vendor.debug.fpipe.warp.expect", 0);
  mUseSharedInput = mPipeUsage.supportSharedInput();
  mEisDumpMode = getPropertyValue("vendor.debug.eis.dump.mode", 0);
  TRACE_N_FUNC(mLog, "onInit -");
  TRACE_N_FUNC_EXIT(mLog);
  return ret;
}

MBOOL WarpNode::onUninit() {
  TRACE_N_FUNC_ENTER(mLog);
  mInputBufferPool = NULL;
  mOutputBufferPool = NULL;
  mJpegEncodeThread = NULL;
  if (mWarpStream) {
    mWarpStream->uninit();
    mWarpStream->destroyInstance();
    mWarpStream = NULL;
  }
  mExtraInBufferNeeded = 0;
  IBufferPool::destroy(mDummyWarpMapPool);
  IBufferPool::destroy(mDummyImagePool);
  TRACE_N_FUNC_EXIT(mLog);
  return MTRUE;
}

MBOOL WarpNode::onNodeStart() {
  TRACE_N_FUNC_ENTER(mLog);
  MBOOL ret = MTRUE;
  if (mWarpStream != NULL && mInputBufferPool != NULL &&
      mOutputBufferPool != NULL) {
    MUINT32 inputPoolSize = mPipeUsage.getNumWarpInBuffer();
    MUINT32 outputPoolSize = mPipeUsage.getNumWarpOutBuffer();
    mExtraInBufferNeeded =
        mSFNType.isRecord() ? mPipeUsage.getNumExtraWarpInBuffer() : 0;
    Timer timer(MTRUE);
    if (mSFNType.isPreview()) {
      allocate("warpInBuffer", mInputBufferPool, inputPoolSize);
      mInputBufferPool->addQuota(mPoolID, inputPoolSize);
    }
    if (mPipeUsage.isScaledDispBuf() && mSFNType.isTwinR()) {
      MY_LOGD("Allocate warpR mInputBufferPool for 8K");
      allocate("warpInBuffer", mInputBufferPool, inputPoolSize);
      mInputBufferPool->addQuota(mPoolID, inputPoolSize);
    }
    if (mNeedWarpoutBuf) {
      allocate("warpOutBuffer", mOutputBufferPool, outputPoolSize);
    }
    mInputBufferPool->addQuota(mPoolID, mExtraInBufferNeeded);
    if (mSFNType.isRecord() && mPipeUsage.supportBypassVMDP(SFN_HINT::RECORD) &&
        !mPipeUsage.supportTPI_EIS() && !mPipeUsage.supportMultiTPI_EIS()) {
      mInputBufferPool->addQuota(mPoolID, 4);
      allocate("warpInBuffer", mInputBufferPool, 4);
    }
    mNodeSignal->setSignal(NodeSignal::SIGNAL_GPU_READY);
    MY_N_LOGD(mLog, "WarpNode %s (%d+%d) buf in %d ms, input pool size=%d",
              STR_ALLOCATE, inputPoolSize, outputPoolSize, timer.getNow(),
              mInputBufferPool->peakPoolSize());

    MY_N_LOGI(mLog, "init WarpStream ++");
    P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "WarpStream Init");
    ret = mWarpStream->init(mSensorIndex, mTimerIndex,
                            mInputBufferPool->getImageSize(), MAX_WARP_SIZE,
                            mSFNType.isPreview());
    P2_CAM_TRACE_END(TRACE_DEFAULT);
    MY_N_LOGI(mLog, "init WarpStream --");

    if (mPipeUsage.supportEISNode() ||
        mPipeUsage.supportPreTPINonInlineEIS()) {
      tryAllocateExtraInBuffer();
    }
  }
  TRACE_N_FUNC(mLog, "onNodeStart -");
  TRACE_N_FUNC_EXIT(mLog);
  return ret;
}

MBOOL WarpNode::onNodeStop() {
  TRACE_N_FUNC_ENTER(mLog);
  this->waitWarpStreamBaseDone();
  if (mWarpStream != NULL) {
    mWarpStream->uninit();
  }
  clearTSQ();
  TRACE_N_FUNC_EXIT(mLog);
  return MTRUE;
}

void WarpNode::syncCtrlUpdate() {
  TRACE_N_FUNC_ENTER(mLog);
  {
    // Lock here is to protect mPendingRequestNum & ensure SERIAL_POST order
    std::lock_guard<std::mutex> lock(mLock);
    auto it = mPendingRequestNum.begin();
    while (it != mPendingRequestNum.end()) {
      MUINT32 reqNo = *it;
      SyncCtrlData& syncCtrlData = mSyncCtrlDatas[reqNo];
      if (mSyncCtrlWait->isReady(syncCtrlData, reqNo)) {
        CTM_NODE_SERIAL_POST(_processEnque, reqNo);
        it = mPendingRequestNum.erase(it);
      } else {
        it++;
      }
    }
  }
  TRACE_N_FUNC_EXIT(mLog);
}

void WarpNode::processEnque(uint32_t index) {
  TRACE_N_FUNC_ENTER(mLog);
  RequestPtr& request = mWarpData[index].mRequest;
  SyncCtrlData& syncCtrlData = mSyncCtrlDatas[index];
  MUINT32 reqNo = request->mRequestNo;

  syncCtrlData = request->popSyncCtrlData(this);
  {
    // Lock here is to protect mPendingRequestNum & ensure SERIAL_POST order
    std::lock_guard<std::mutex> lock(mLock);
    if (!mSyncCtrlWait || mSyncCtrlWait->isReady(syncCtrlData, reqNo)) {
      // To ensure flush frame (no sync) always run after previous frame
      if (!mPendingRequestNum.empty()) {
        auto it = mPendingRequestNum.begin();
        while (it != mPendingRequestNum.end()) {
          MUINT32 pendingNo = *it;
          CTM_NODE_SERIAL_POST(_processEnque, pendingNo);
          it = mPendingRequestNum.erase(it);
        }
      }
      CTM_NODE_SERIAL_POST(_processEnque, index);
    } else {
      mPendingRequestNum.push_back(reqNo);
    }
  }
  TRACE_N_FUNC_EXIT(mLog);
}

void WarpNode::errorHandleForDrop(const RequestPtr& request,
                                  const WarpSrcInfo& srcInfo,
                                  MUINT32 cycleMs,
                                  MUINT32 scenarioFPS,
                                  MBOOL flush) {
  // Note: run dummy HW to release hwFence to avoid leak issue
  WarpEnqueData data;
  WarpParam param;

  MY_LOGW("NIL case: error handling since missing some essential buffer");
  // alloc buffer
  if (!mDummyWarpMapPool) {
    mDummyWarpMapPool = ImageBufferPool::create(BUFFER_CLIENT_NAME,
                                      "fpipe.dummyWarpMap",
                                      MSize(4, 2),
                                      eImgFmt_WARP_2PLANE,
                                      ImageBufferPool::USAGE_HW,
                                      mPipeUsage.getColorSpace());
    allocate("dummyWmapBuffer", mDummyWarpMapPool, 1);
    mDummyWmapBuffer = mDummyWarpMapPool->requestIIBuffer();
    mDummyWmapBuffer->setExtParam(MSize(2, 2));
  }
  if (!mDummyImagePool) {
    mDummyImagePool = ImageBufferPool::create(BUFFER_CLIENT_NAME,
                                      "fpipe.dummyImage",
                                      MSize(128, 128),
                                      eImgFmt_NV21,
                                      ImageBufferPool::USAGE_HW,
                                      mPipeUsage.getColorSpace());
    allocate("dummyImageBuffer", mDummyImagePool, 1);
    mDummyImageBuffer = mDummyImagePool->requestIIBuffer();
    mDummyImageBuffer->setExtParam(MSize(128, 128));
  }

  // param
  param.mRequest = request;
  param.mIn = mDummyImageBuffer;
  param.mInSize = param.mIn->getImgSize();
  param.mWarpOutSize = MSizeF(128, 128);

  param.mByPass = false;
  param.mNeedWPEO = false;
  param.mIsFlush = flush;
  param.mIsRecord = mSFNType.isRecord();
  param.mEndTimeMs = cycleMs;
  param.mScenarioFPS = scenarioFPS;
  param.mWarpMap = WarpImg();
  param.mWarpMap.mBuffer = mDummyWmapBuffer;

  MUINT32 sensorId = (srcInfo.mInput.mPQInfo != NULL) ?
    srcInfo.mInput.mPQInfo->getSensorID() : mSensorIndex;
  prepareNDDData(request, sensorId, param);

  // output buffer setting
  auto out = PPIO(mDummyImageBuffer->getBufPtr());
  out.setCrop(MRectF(MPoint(0, 0), MSize(128, 128)));
  out.setPQInfo(srcInfo.mInput.mPQInfo);
  param.mMDPOut = std::vector<PPIO>({out});

  // data
  data.mRequest = request;
  data.mSrc = param.mIn;
  data.mWarpMap = param.mWarpMap;

  enqueWarpStream(std::make_shared<WarpParam>(param), data);
}

void WarpNode::_processEnque(uint32_t index) {
  BasicImgData& inBuffer = mInputImgDatas[index];
  WarpData& warpData = mWarpData[index];
  SyncCtrlData& syncCtrlData = mSyncCtrlDatas[index];
  RequestPtr& request = warpData.mRequest;
  WarpImg& warpImgF0 = warpData.mData.mWarpImgF0;
  MBOOL hasWarp = warpImgF0;

  if (request == NULL) {
    MY_LOGF("NULL request");
    return;
  }

  P2_CAM_TRACE_REQ(TRACE_DEFAULT, request);
  TRACE_N_FUNC_ENTER(mLog);

  request->mTimer.startWarp(mTimerIndex);
  markNodeEnter(request);
  TRACE_N_FUNC(mLog,
               "Frame %d in WarpNode needWarp=%d hasWarp(%d) inBuffer(%p)",
               request->mRequestNo, request->needWarp(), hasWarp,
               inBuffer.mData.mBuffer.get());

  MUINT32 cycleMs = getMaxCycleTimeMs(request);
  MUINT32 fps = request->getAppFPS() * mFPSBase;

  WarpSrcInfo srcInfo = extractSrc(request, inBuffer.mData);
  MBOOL needRun = hasWarp && srcInfo.mNeedWarp;
  MBOOL ret = needRun && processWarp(request, warpImgF0, srcInfo, cycleMs, fps,
                                     warpData.mData.mIsFlush,
                                     warpData.mData.mRefPrvMap);
  if (!ret) {
    MY_N_LOGD(mLog, "Drop warp (req:%d hasWarp:%d needWarp:%d QAction=%d)",
                 request->mRequestNo, hasWarp, srcInfo.mNeedWarp,
                 request->getEISQAction());
    if (mSFNType.isRecord() && request->hasRecordOutput()) {
      request->setVar<MBOOL>(SFP_VAR::EIS_SKIP_RECORD, MTRUE);
    }

    auto haswWaitFence = mSFNType.isPreview() ? request->mEarlyWarpEnqFence_P :
                                                request->mEarlyWarpEnqFence_R;
    if (haswWaitFence) {
      errorHandleForDrop(request, srcInfo, cycleMs, fps,
                         warpData.mData.mIsFlush);
    } else {
      IOReq ioReq = request->popIOReq(this);
      handleResultData(request, TPIAPPRes());
    }
  }
  syncCtrlData.notify(mSyncCtrlSignal, request->mRequestNo);

  freeDataQueue(request->mRequestNo);

  TRACE_N_FUNC_EXIT(mLog);
}

MVOID WarpNode::tryAllocateExtraInBuffer() {
  TRACE_N_FUNC_ENTER(mLog);
  TRACE_N_FUNC(mLog, "FullImgPool=(%d/%d) ExtraNeeded=%d",
               mInputBufferPool->peakAvailableSize(),
               mInputBufferPool->peakPoolSize(), mExtraInBufferNeeded);

  while ((mExtraInBufferNeeded > 0) && (!this->peakAllQueue()) &&
         (!mNodeSignal->getStatus(NodeSignal::STATUS_IN_FLUSH))) {
    mInputBufferPool->allocate();
    mExtraInBufferNeeded--;
    MY_N_LOGD(mLog, "Extra in buffer allocation remain = %d",
              mExtraInBufferNeeded);
  }
  TRACE_N_FUNC_EXIT(mLog);
}

MSize WarpNode::toWarpOutSize(const MSizeF& inSize) {
  TRACE_FUNC_ENTER();
  // Align to vgen_out size formula
  MUINT32 outW = inSize.w;
  MUINT32 outH = inSize.h;
  outW = outW & ~(0x1);
  outH = outH & ~(0x1);
  MSize outSize = MSize(outW, outH);
  TRACE_FUNC("inSize(%f,%f),outSize(%dx%d)", inSize.w, inSize.h, outSize.w,
             outSize.h);
  TRACE_FUNC_EXIT();
  return outSize;
}

ImgBuffer WarpNode::prepareOutBuffer(const WarpSrcInfo& src,
                                     const WarpDstInfo& dst,
                                     const MSizeF& warpOutSize) {
  TRACE_N_FUNC_ENTER(mLog);
  ImgBuffer outBuffer;

  if (dst.mNeedTempOut) {
    if (mNeedWarpoutBuf) {
      MSize size = mPipeUsage.supportWarpCrop()
                       ? toWarpOutSize(warpOutSize)
                       : src.mInput.mBuffer->getImgSize();
      outBuffer = mOutputBufferPool->requestIIBuffer();
      outBuffer->setExtParam(size);
    }
  }

  TRACE_N_FUNC_EXIT(mLog);
  return outBuffer;
}

MBOOL WarpNode::needTempOutBuffer(const RequestPtr& request) {
  TRACE_N_FUNC_ENTER(mLog);
  MBOOL ret = MTRUE;
  if (mPipeUsage.supportWPE()) {
    ret = MTRUE;
  }
  TRACE_N_FUNC_EXIT(mLog);
  return ret;
}

MVOID WarpNode::enqueWarpStream(const std::shared_ptr<WarpParam>& param,
                                const WarpEnqueData& data) {
  TRACE_N_FUNC_ENTER(mLog);
  LogString str;
  if (Utils::ULog::isULogDetailsEnabled(Utils::ULog::DETAILS_DECISION_KEY)) {
    str.append(
      "in(%dx%d),out(%dx%d),warpout(%fx%f),mdp(size=%zu):", param->mInSize.w,
      param->mInSize.h, param->mOutSize.w, param->mOutSize.h,
      param->mWarpOutSize.w, param->mWarpOutSize.h, param->mMDPOut.size());

    for (auto& out : param->mMDPOut) {
      MRectF crop = out.getCrop();
      str.append("crop(%f,%f)(%fx%f).", crop.p.x, crop.p.y, crop.s.w, crop.s.h);
    }
  }
  P2_CAM_TRACE_FUNC(TRACE_DEFAULT, getName());
  MY_SN_LOGDC(data.mRequest->mLog, mLog,
            "Sensor(%d) Frame(%d) sync wait done(%d ms), warp enque start: %s",
            mSensorIndex, data.mRequest->mRequestNo,
            data.mRequest->mTimer.getElapsedWarpWait(mTimerIndex), str.c_str());
  data.mRequest->mTimer.startEnqueWarp(mTimerIndex);

  data.setWatchDog(makeWatchDog(data.mRequest, DISPATCH_KEY_WPE));
  this->enqueWarpStreamBase(mWarpStream, param, data);
  TRACE_N_FUNC_EXIT(mLog);
}

MVOID WarpNode::onWarpStreamBaseCB(
    const std::shared_ptr<const WarpParam>& param,
    const WarpEnqueData& data) {
  // This function is not thread safe,
  // avoid accessing WarpNode class members
  // Do not access ANY dataQueue member here,
  // since we freeDataQueue in _processEnque
  TRACE_N_FUNC_ENTER(mLog);

  data.setWatchDog(nullptr);
  RequestPtr request = data.mRequest;
  if (request == NULL) {
    MY_N_LOGE(mLog, "Missing request");
  } else {
    request->mTimer.stopEnqueWarp(mTimerIndex);
    MY_SN_LOGDC(request->mLog, mLog,
              "sensor(%d) Frame %d warp callback done in %d ms, isPreview=%d "
              "result=%d msg=%d support(p:%d r:%d)",
              mSensorIndex, request->mRequestNo,
              request->mTimer.getElapsedEnqueWarp(mTimerIndex),
              mSFNType.isPreview(), param->mResult, mDoneMsg,
              mPipeUsage.supportWarpNode(SFN_HINT::PREVIEW),
              mPipeUsage.supportWarpNode(SFN_HINT::RECORD));
    CAM_ULOGM_ASSERT(param->mResult, "Frame %d warp enque result failed",
                     request->mRequestNo);

    request->updateResult(param->mResult);

    if (data.mNeedDump || request->needDump()) {
      dump(data, param->mMDPOut, mSFNType.isPreview());
    }
    if (request->needNddDump()) {
      processNDD(param, data.mWarpMap);
    }

    handleResultData(request, data.mTpiAppRes);
    request->mTimer.stopWarp(mTimerIndex);
  }
  TRACE_N_FUNC_EXIT(mLog);
}

MVOID WarpNode::handleResultData(const RequestPtr& request,
                                 const TPIAPPRes& tpiAppRes) {
  TRACE_N_FUNC_ENTER(mLog);
  markNodeExit(request);

  if (mPipeUsage.supportTPIAppNode()) {
    MBOOL twinWarp = mPipeUsage.supportWarpNode(SFN_HINT::TWIN);
    if (twinWarp) {
      handleData(ID_TO_NEXT_FULL, TPIAPPData(tpiAppRes, request));
    } else {
      handleData(ID_TO_NEXT_PREVIEW, TPIAPPData(tpiAppRes, request));
      handleData(ID_TO_NEXT_RECORD, TPIAPPData(TPIAPPRes(tpiAppRes.displayImg,
                                                         tpiAppRes.recordImg)
                                              , request));
    }
  } else {
    HelpReq helperRequest(mDoneMsg);
    handleData(ID_WARP_TO_HELPER, HelperData(helperRequest, request));
  }

  TRACE_N_FUNC_EXIT(mLog);
}

MVOID WarpNode::dump(const WarpEnqueData& data,
                     const MDPWrapper::PPIO_OUTPUT_ARRAY& mdpout,
                     MBOOL isPreview) const {
  TRACE_N_FUNC_ENTER(mLog);
  if (allowDump(getMaskIndex(FILTER_WARP_MAP, isPreview))) {
    dumpData(data.mRequest, data.mWarpMap.mBuffer, "warp_map-%s",
             mSFNType.getDumpPostfix());
  }
  if (allowDump(getMaskIndex(FILTER_WARP_IN, isPreview))) {
    dumpData(data.mRequest, data.mSrc, "warp_in-%s", mSFNType.getDumpPostfix());
  }
  if (allowDump(getMaskIndex(FILTER_WARP_OUT, isPreview))) {
    dumpData(data.mRequest, data.mDst, "warp_out-%s",
             mSFNType.getDumpPostfix());
  }
  if (allowDump(getMaskIndex(FILTER_MDP_OUT, isPreview))) {
    unsigned i = 0;
    for (const auto& out : mdpout) {
      dumpData(data.mRequest, out.mBuffer, "warp_mdp_out_%d-%s", i,
               mSFNType.getDumpPostfix());
      ++i;
    }
  }
  TRACE_N_FUNC_EXIT(mLog);
}

MVOID WarpNode::dumpAdditionalInfo(IPrinter& printer) const {
  TRACE_N_FUNC_ENTER(mLog);
  if (mSyncCtrlWait) {
    printer.printFormatLine("[FPipeStatus] %s syncCtrl waitFrame=%u", mLog,
                            mWaitFrame);
  }
  TRACE_N_FUNC_EXIT(mLog);
}

MVOID WarpNode::processNDD(const std::shared_ptr<const WarpParam>& param,
    const WarpImg& warpMap) {
  TuningUtils::NddData& nddData = *(param->mNddData);
  dumpNDD(eModule::kWPEI, param->mIn->getBufPtr(), nddData);
  dumpNDD(eModule::kWPE_MAP_X, warpMap.mBuffer->getBufPtr(), nddData);
  if (param->mWarpOut != NULL)
    dumpNDD(eModule::kWPEO, param->mWarpOut->getBufPtr(), nddData);

  int usedPort = 0;
  for (auto& out : param->mMDPOut) {
    if (usedPort == 2)
      usedPort = 0;
    eModule module = !usedPort ? eModule::kWDMAO : eModule::kWROTO;
    dumpNDD(module, out.mBuffer, nddData);
    usedPort++;
  }
}

MVOID WarpNode::dumpNDD(const eModule module, mcam::IImageBuffer* buffer,
    TuningUtils::NddData& nddData) {
  TRACE_N_FUNC(mLog,
          "DumpNDD eModule:%d, NDDData(sensorId:%d, stage:%d, layer:%d, "
          "requestNo:%d, frameNo:%d, userStr:%s, timestamp:%d)",
          module, nddData.sensorId, nddData.stage, nddData.layer,
          nddData.requestNo, nddData.frameNo, nddData.userstring.c_str(),
          nddData.timestamp);
  NDD_DUMP(TuningUtils::eCategory::kSTREAMING, module, nddData, buffer);
}

WarpSrcInfo WarpNode::extractSrc(const RequestPtr& request,
                                 const BasicImg& inputImg) {
  TRACE_N_FUNC_ENTER(mLog);
  WarpSrcInfo src;

  src.mID = request->mRequestNo;
  src.mValid = MTRUE;
  src.mNeedWarp =
      (request->needWarp() || mPipeUsage.supportBypassVMDP(mSFNHint) ||
       mPipeUsage.supportPreTPINonInlineEIS());
  src.mP2Pack = request->mP2Pack;
  if (src.mNeedWarp) {
    src.mInput = inputImg;
    if (mSFNType.isRecord()) {
      if (mPipeUsage.supportEIS_TSQ()) {
        EISQ_ACTION action = request->getEISQAction();
        src = processEISQAction<WarpSrcInfo>(action, src, mWarpSrcInfoQueue);
      }
      TRACE_N_FUNC(mLog,
                   "Frame ReqNo:%d RecNo=%d: rqq=%d tsq=%d previewWarpNode=%d "
                   "recordWarpNode=%d qAction=%d qCounter=%d "
                   "WarpSrcInfoQueue=%zu src=%d",
                   request->mRequestNo, request->mRecordNo,
                   mPipeUsage.supportEIS_RQQ(), mPipeUsage.supportEIS_TSQ(),
                   mPipeUsage.supportWarpNode(SFN_HINT::PREVIEW),
                   mPipeUsage.supportWarpNode(SFN_HINT::RECORD),
                   request->getEISQAction(), request->getEISQCounter(),
                   mWarpSrcInfoQueue.size(), src.mID);
    }
  } else if (mWarpSrcInfoQueue.size()) {
    MY_N_LOGD(mLog,
              "clearTSQ (ReqNo:%d RecNo=%d tsq=%d qAction=%d "
              "WarpSrcInfoQueue=%zu src=%d)",
              request->mRequestNo, request->mRecordNo,
              mPipeUsage.supportEIS_TSQ(), request->getEISQAction(),
              mWarpSrcInfoQueue.size(), src.mID);
    clearTSQ();
  }

  TRACE_N_FUNC_EXIT(mLog);
  return src;
}

WarpDstInfo WarpNode::prepareDst(const RequestPtr& request) {
  TRACE_N_FUNC_ENTER(mLog);
  WarpDstInfo dst;
  dst.mID = request->mRequestNo;
  dst.mNeedTempOut = needTempOutBuffer(request);

  TRACE_N_FUNC_EXIT(mLog);
  return dst;
}

MDPWrapper::PPIO_OUTPUT_ARRAY WarpNode::prepareMDPParam(
    const RequestPtr& request,
    const WarpSrcInfo& src,
    const WarpDstInfo& dst,
    const WarpImg& warpMap,
    WarpEnqueData& data,
    const P2G::DomainTransform& transform,
    MRectF& outDisplayCrop) {
  (void)data;
  TRACE_N_FUNC_ENTER(mLog);

  MBOOL skipDisplay = request->skipMDPDisplay();
  MDPWrapper::PPIO_OUTPUT_ARRAY outList;
  PPIO out;
  MRectF displayCrop;
  MUINT32 asyncSrcTrans = 0;
  MUINT32 hwUsedCount = 0;
  IOReq ioReq = request->popIOReq(this);
  PPUtil::IPQInfo_const pqInfo = src.mInput.getPQInfo();

  if (!skipDisplay) {
    NextIOList disp = ioReq.popDisplay();
    if (toPPIO(disp, out) && out.isValid()) {
      MRectF orignalCrop = out.getCrop();
      MRectF newCrop = transform.applyTo(orignalCrop);
      out.setCrop(refineMDPCrop(newCrop, warpMap.mWarpOutSize, request));
      outDisplayCrop = displayCrop = out.getCrop();
      asyncSrcTrans = out.getTransform();
      out.setPQInfo(pqInfo);
      hwUsedCount++;
      out.mBuffer->setTimestamp(src.mInput.mBuffer->getTimestamp());

      prepareTccso(out, disp);
      prepareTPIAPPImg(data.mTpiAppRes.displayImg, out);

      outList.push_back(out);
      TRACE_N_FUNC(mLog,
                   "[Display]MDP Crop before transform=" MCropF_STR
                   ",after=" MCropF_STR,
                   MCropF_ARG(orignalCrop), MCropF_ARG(out.mOutAttr.mCrop));
    }

    NextIOList extra = ioReq.popExtra();
    for (auto& next : extra) {
      PPIO extOut;
      bool ret = toPPIO(next, extOut);

      if (!extOut.isValid()) {
        PPUtil::LogString log;
        next.print(log);
        MY_LOGF("Ext output is NULL: %s", log.c_str());
      }

      MRectF orignalCrop = extOut.getCrop();
      MRectF newCrop = transform.applyTo(orignalCrop);
      extOut.setCrop(refineMDPCrop(newCrop, warpMap.mWarpOutSize, request));
      extOut.setPQInfo(pqInfo);

      extOut.mBuffer->setTimestamp(src.mInput.mBuffer->getTimestamp());

      prepareTccso(extOut, next);
      if (mPipeUsage.supportTPIAppNode()) {
        PPUtil::OutType type = next.mAttr.mOutAttr.mOutType;
        if (type == PPUtil::OutType::VSS) {
          prepareTPIAPPImg(data.mTpiAppRes.vssImg, extOut);
          if (mPipeUsage.supportVssToneMapping())
            continue;
        } else if (type == PPUtil::OutType::THUMBNAIL) {
          prepareTPIAPPImg(data.mTpiAppRes.thumbnailImg, extOut);
          if (mPipeUsage.supportVssToneMapping())
            continue;
        } else if (type == PPUtil::OutType::DUMMY_VSS) {
          prepareTPIAPPImg(data.mTpiAppRes.dummyVssImg, extOut);
        } else if (type == PPUtil::OutType::DUMMY_THUMBNAIL) {
          prepareTPIAPPImg(data.mTpiAppRes.dummyThumbnailImg, extOut);
        }
      }
      hwUsedCount++;
      outList.push_back(extOut);
      TRACE_N_FUNC(mLog,
                   "[Extra]MDP Crop before transform=" MCropF_STR
                   ",after=" MCropF_STR,
                   MCropF_ARG(orignalCrop), MCropF_ARG(extOut.mOutAttr.mCrop));
    }
  }

  NextIOList record = ioReq.popRecord();
  if (toPPIO(record, out) && out.isValid()) {
    // Now only use request queue, so directly use rec crop
    MRectF newCrop = transform.applyTo(out.getCrop());
    out.setCrop(refineMDPCrop(newCrop, warpMap.mWarpOutSize, request));
    out.setPQInfo(pqInfo);
    // out.mType = PPIO::TYPE_RECORD;

    out.mBuffer->setTimestamp(src.mInput.mBuffer->getTimestamp());

    prepareTccso(out, record);
    prepareTPIAPPImg(data.mTpiAppRes.recordImg, out);
    hwUsedCount++;
    outList.push_back(out);
    TRACE_N_FUNC(mLog,
                 "[Record]MDP Crop before transform=" MCropF_STR
                 ",after=" MCropF_STR,
                 MCropF_ARG(src.mCrop), MCropF_ARG(out.getCrop()));
  }
  // asyncImg
  MBOOL asyncNeed = (request->needTPIAsync() &&
                     request->needEarlyAsync(hwUsedCount) &&
                     isValid(displayCrop.s));
  if (asyncNeed) {
    NextIO nextAsync = request->popAsync(this);
    PPIO async;
    if (toPPIO(nextAsync, async)) {
      async.setScale(nextAsync.mBuffer->getImgSize());
      async.setCrop(displayCrop);
      async.setTransform(asyncSrcTrans);
      outList.push_back(async);
    }
  }
  if (outList.empty()) {
    MY_N_LOGW(mLog, "No avalible MDP buffer");
  }

  TRACE_N_FUNC_EXIT(mLog);
  return outList;
}

WarpParam WarpNode::prepareWarpParam(const RequestPtr& request,
                                     const WarpSrcInfo& src,
                                     WarpDstInfo& dst,
                                     const WarpImg& warpMap,
                                     WarpEnqueData& data,
                                     MUINT32 cycleMs,
                                     MUINT32 scenarioFPS,
                                     MBOOL bypass) {
  TRACE_N_FUNC_ENTER(mLog);
  if (MSizeF(src.mInput.mBuffer->getImgSize()) != warpMap.mInputSize) {
    MSize inSize = src.mInput.mBuffer->getImgSize();
    MY_S_LOGE(request->mLog,
              "WarpMap ERROR!, warpTargetInput(" MSizeF_STR
              ") != input(" MSize_STR "), warpCrop(" MCropF_STR ")",
              MSizeF_ARG(warpMap.mInputSize), MSize_ARG(inSize),
              MCropF_ARG(warpMap.mInputCrop));
  }

  WarpParam param;
  param.mIn = src.mInput.mBuffer;
  param.mInSize = param.mIn->getImgSize();

  param.mWarpOutSize = warpMap.mWarpOutSize;
  if (mNeedWarpoutBuf) {
    param.mWarpOut = prepareOutBuffer(src, dst, param.mWarpOutSize);
    param.mOutSize = param.mWarpOut->getImgSize();
  }

  param.mByPass = bypass;
  param.mIsRecord = mSFNType.isRecord();
  param.mNeedWPEO = mNeedWarpoutBuf;
  param.mWarpMap = warpMap;
  param.mEndTimeMs = cycleMs;
  param.mScenarioFPS = scenarioFPS;
  param.mInputPQInfo = src.mInput.mPQInfo;
  P2G::DomainTransform transform = src.mInput.mTransform;
  if (!bypass) {
    const char* str = mSFNType.isPreview() ? "warp-dis" : "warp-rec";
    if (isValid(warpMap.mZoomCrop.s)) {
      MRectF srcZoomROI = transform.applyTo(request->getZoomROI(GID_A));
      transform.accumulate(str, request->mLog, srcZoomROI,
                          warpMap.mZoomCrop, warpMap.mWarpOutSize);
    } else {
      transform.accumulate(str, request->mLog, warpMap.mInputSize,
                          warpMap.mInputCrop, warpMap.mWarpOutSize);
      MRectF zoomROI = request->getZoomROI(GID_A);
    }
  }

  param.mMDPOut = prepareMDPParam(request, src, dst, warpMap, data,
                                  transform, param.mDisplayCrop);

  TRACE_N_FUNC(mLog,
               "In(%dx%d),Out(%dx%d),WarpOut(%fx%f),transform=" MTransF_STR,
               param.mInSize.w, param.mInSize.h, param.mOutSize.w,
               param.mOutSize.h, param.mWarpOutSize.w, param.mWarpOutSize.h,
               MTransF_ARG(transform.mOffset, transform.mScale));
  TRACE_N_FUNC_EXIT(mLog);
  return param;
}

MVOID WarpNode::processEISDump(const RequestPtr& request,
                              const WarpParam& param,
                              const WarpSrcInfo& srcInfo) {
  EISSourceDumpInfo info = request->getEISDumpInfo();
  std::string processedPath;
  if (mEisDumpMode == 2) {
    char path[100];
    if (snprintf(path, sizeof(path), "%s_%s", info.filePath.c_str(),
        mSFNType.isPreview() ? "prv" : "rec") < 0) {
      MY_LOGW("snprintf failed");
    }
    processedPath.assign(path);
  }
  if (mJpegEncodeThread == NULL) {
    mJpegEncodeThread = JpegEncodeThread::getInstance(
        param.mMDPOut[0].getCrop().s,
        (mEisDumpMode == 2) ? processedPath.c_str() :
                              info.filePath.c_str());
  }
  if (info.markFrame) {
    mJpegEncodeThread->compressJpeg(srcInfo.mInput.mBuffer, true);
  } else {
    mJpegEncodeThread->compressJpeg(srcInfo.mInput.mBuffer, false);
  }
}

#define READBACKBUF(module, buffer)                                      \
  if (mOdt->is_enable(frameId, module, stage, layer, action) && buffer) {\
    P2G::ReadbackUtil::readbackBuf(PIPE_CLASS_TAG, mOdt, frameId,        \
                                 module, stage, layer, action,           \
                                 buffer->getBufPtr());                   \
  }

MVOID WarpNode::prepareNDDData(const RequestPtr& request,
                               const MUINT32& sensorId,
                               WarpParam& param) {
  if (request->mP2Debug) {
    uint32_t stage = P2G::StageUtil::toISPStage(P2G::HW_WPE_PQDIP);
    uint32_t action = P2G::StageUtil::toISPAction(
      mSFNType.isRecord() ? P2G::StageUtil::TuningType::RECORD
                          : P2G::StageUtil::TuningType::PREVIEW);

    auto& nd = request->mP2Debug->mP2NddMap[sensorId].mNDDData;
    param.mNddData = std::make_shared<TuningUtils::NddData>(nd);
    param.mNddData->stage = stage;
    param.mNddData->action = action;
  }
}

MBOOL WarpNode::processWarp(const RequestPtr& request,
                            const WarpImg& warpMap,
                            const WarpSrcInfo& srcInfo,
                            MUINT32 cycleMs,
                            MUINT32 scenarioFPS,
                            MBOOL flush,
                            ImgBuffer refPrvMap) {
  TRACE_N_FUNC_ENTER(mLog);
  MBOOL ret = MTRUE;
  WarpEnqueData data;
  MUINT32 sensorId = (srcInfo.mInput.mPQInfo != NULL) ?
    srcInfo.mInput.mPQInfo->getSensorID() : mSensorIndex;

  MY_S_LOGD_IF(request->mLog.getLogLevel(), request->mLog,
               "processWarp #%d src=%d isPreview=%d needWarp=%d valid=%d "
               "warpMap=%p cycleMs=%u fps=%u sensorId=%d",
               request->mRequestNo, srcInfo.mID, mSFNType.isPreview(),
               srcInfo.mNeedWarp, srcInfo.mValid, warpMap.mBuffer.get(),
               cycleMs, scenarioFPS, sensorId);

  // zzz warpDomain should be also queue
  WarpDstInfo dstInfo = prepareDst(request);
  WarpParam param = prepareWarpParam(request, srcInfo, dstInfo, warpMap, data,
                           cycleMs, scenarioFPS, request->useWarpPassThrough());
  updateEISCache(request, srcInfo, param, refPrvMap);
  param.mRequest = data.mRequest = request;
  param.mIsFlush = flush;
  data.mSrc = param.mIn;
  data.mDst = param.mWarpOut;
  data.mWarpMap = param.mWarpMap;
  MBOOL dumpEIS = false;
  if (mEisDumpMode == 0) {
    dumpEIS = mSFNType.isRecord();
  } else if (mEisDumpMode == 1) {
    dumpEIS = mSFNType.isPreview();
  } else if (mEisDumpMode == 2) {
    dumpEIS = true;
  }

  if (dumpEIS && request->getEISDumpInfo().dumpIdx >= 1) {
    processEISDump(request, param, srcInfo);
  }

  if (param.mByPass) {
    WarpBase::makePassThroughWarp(param.mWarpMap.mBuffer, param.mInSize,
                                  param.mOutSize);
  }

  prepareNDDData(request, sensorId, param);

  if (mOdt && mOdt->is_enable()) {
    uint32_t stage = P2G::StageUtil::toISPStage(P2G::HW_WPE_PQDIP);
    uint32_t action = P2G::StageUtil::toISPAction(
      mSFNType.isRecord() ? P2G::StageUtil::TuningType::RECORD
                          : P2G::StageUtil::TuningType::PREVIEW);
    const MUINT32 frameId = request->mMWFrameNo;
    const MINT32 layer = -1;
    READBACKBUF(eModule::kWPEI, data.mSrc);
    READBACKBUF(eModule::kWPE_MAP_X, data.mWarpMap.mBuffer);
  }

  if (!param.mMDPOut.empty()) {
    enqueWarpStream(std::make_shared<WarpParam>(param), data);
  } else {
    ret = MFALSE;
    MY_LOGW("No mdpout and no warpout, bypass wpe-mdp");
  }

  TRACE_N_FUNC_EXIT(mLog);
  return ret;
}

MRectF WarpNode::refineMDPCrop(const MRectF& crop,
                               const MSizeF& warpOutSize,
                               const RequestPtr& request) {
  MRectF outCrop = crop;
  MSizeF vgenOutSize = warpOutSize;
  if (mPipeUsage.supportWarpCrop()) {
    // Refine int-aligned difference
    vgenOutSize = toWarpOutSize(warpOutSize);
  }

  P2G::DomainTransform::refineBoundaryF("WarpNode", vgenOutSize, outCrop,
                                        request->needPrintIO());
  return outCrop;
}

MUINT32 WarpNode::getMaxCycleTimeMs(const RequestPtr& request) {
  MUINT32 cycle = (mPipeUsage.supportWarpNode(SFN_HINT::TWIN)) ? 2 : 1;
  MUINT32 expectMs =
      (mForceExpectMS > 0) ? mForceExpectMS : request->getNodeCycleTimeMs();
  MUINT32 maxTimeMs = expectMs / std::max<MUINT32>(1, cycle);
  maxTimeMs = maxTimeMs - mEndTimeDecrease;
  MY_S_LOGD_IF(request->mLog.getLogLevel(), request->mLog,
               "expect(%d) cycle(%d) cycleMs(%d)", expectMs, cycle, maxTimeMs);
  return maxTimeMs;
}

void WarpNode::prepareTccso(PPIO& ppio, NextIOList& list) {
  if (mPipeUsage.supportHdr10()) {
    auto tccso = acquireTccso(list, getName());
    ppio.setTccso(tccso);
  }
}

void WarpNode::prepareTccso(PPIO& ppio, NextIO& io) {
  if (mPipeUsage.supportHdr10()) {
    auto tccso = acquireTccso(io, getName());
    ppio.setTccso(tccso);
  }
}

void WarpNode::prepareTPIAPPImg(BasicImg& img, const PPIO& ppio) {
  if (mPipeUsage.supportTPIAppNode()) {
    img.mBuffer = makeIIBuffer(ppio.mBuffer);
    img.setTccso(ppio.getTccso());
    img.mRotate = ppio.getTransform();
    img.mStreamInfo = ppio.getStreamInfo();
  }
}

void WarpNode::updateEISCache(const RequestPtr& request,
    const WarpSrcInfo& src, const WarpParam& param, ImgBuffer refPrvMap) {
  if ((mSFNType.isTwinP() || mSFNType.isUni()) &&
      mPipeUsage.supportPreviewEIS() &&
      (refPrvMap != NULL) &&
      (param.mWarpMap.mBuffer != NULL)) {
    IImageBuffer* prvMap = param.mWarpMap.mBuffer->getBufPtr();
    IImageBuffer* refMap = refPrvMap->getBufPtr();
    EISCache::EISCrop cropData;
    PPUtil::ClipInfo clipInfo = P2G::WMRUtil::extractRawClipInfo(prvMap);
    MRectF warpOutCrop = param.mDisplayCrop;
    P2G::DomainTransform::refineBoundaryF("WarpNode", param.mWarpOutSize,
                                          warpOutCrop, request->needPrintIO());

    EISCache::getInstance()->setEISCrop(
                             clipInfo,
                             param.mInSize,
                             MSize(param.mWarpOutSize.w, param.mWarpOutSize.h),
                             src.mInput.mSensorClipInfo.mTGClip.toMRect(),
                             warpOutCrop,
                             prvMap,
                             cropData);
    EISCache::getInstance()->setPrevWMap(refMap, prvMap);

    MY_S_LOGD_IF(request->mLog.getLogLevel(), request->mLog,
            "warpInCrop(%d,%d,%dx%d) warpInSize(%dx%d) warpOutSize(%dx%d) "
            "warpOutCrop(%f,%f,%fx%f) refMap(%p) prvMap(%p)",
            cropData.warpInCrop.p.x, cropData.warpInCrop.p.y,
            cropData.warpInCrop.s.w, cropData.warpInCrop.s.h,
            cropData.warpInSize.w, cropData.warpInSize.h,
            cropData.warpOutSize.w, cropData.warpOutSize.h,
            cropData.warpOutCrop.p.x, cropData.warpOutCrop.p.y,
            cropData.warpOutCrop.s.w, cropData.warpOutCrop.s.h,
            (refMap != NULL) ? refMap : NULL,
            (prvMap != NULL) ? prvMap : NULL);
  }
}

// ToDo WarpMDP timer

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
