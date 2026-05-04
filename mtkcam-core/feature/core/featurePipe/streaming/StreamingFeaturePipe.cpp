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

#include "featurePipe/streaming/StreamingFeaturePipe.h"

#include <algorithm>
#include <memory>
#include <set>

#define PIPE_CLASS_TAG "Pipe"
#define PIPE_TRACE TRACE_STREAMING_FEATURE_PIPE
#include "featurePipe/core/include/PipeLog.h"

#define NORMAL_STREAM_NAME "StreamingFeature"

#include "mtkcam-core/feature/utils/p2/LogReport.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-core/utils/TuningUtils/MappinginfoConverter/MappinginfoConverter.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_STREAMING);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

const char* toStr(IStreamingFeaturePipe::QueueMode mode) {
  switch (mode) {
    case IStreamingFeaturePipe::Queue_None:  return "none";
    case IStreamingFeaturePipe::Queue_P1Out: return "p1";
    case IStreamingFeaturePipe::Queue_PTPIOut: return "ptpi";
    case IStreamingFeaturePipe::Queue_P2Out: return "p2";
    default:                                 return "unknown";
  }
}

static EImageFormat stripUFBC(EImageFormat fmt) {
  if (fmt == eImgFmt_UFBC_NV12) {
    return eImgFmt_NV21;
  } else if (fmt == eImgFmt_UFBC_YUV_P010 || fmt == eImgFmt_UFBC_YVU_P010) {
    return eImgFmt_MTK_YUV_P010;
  } else {
    MY_LOGF("Invalid UFBC format(%d)", fmt);
    return eImgFmt_UNKNOWN;
  }
}

StreamingFeaturePipe::StreamingFeaturePipe(MUINT32 sensorIndex,
                                           const UsageHint& usageHint)
  : CamPipe<StreamingFeatureNode>("StreamingFeaturePipe")
  , mForceOnMask(0)
  , mForceOffMask(~0)
  , mSensorIndex(sensorIndex)
  , mPipeUsage(usageHint, sensorIndex)
  , mCounter(0)
  , mRecordCounter(0)
  , mDebugDump(0)
  , mDebugDumpCount(1)
  , mDebugDumpByRecordNo(MFALSE)
  , mDebugDumpScope(0)
  , mForceIMG3O(MFALSE)
  , mForceWarpPass(MFALSE)
  , mForceGpuOut(NO_FORCE)
  , mForceGpuRGBA(MFALSE)
  , mUsePerFrameSetting(MFALSE)
  , mForcePrintIO(MFALSE)
  , mEarlyInited(MFALSE)
  , mEnSyncCtrl(MTRUE)
  , mRootNode("fpipe.root")
  , mG_P2A("fpipe.g_p2a", GID_A)
  , mG_P2A_B("fpipe.g_p2a_b", GID_B)
  , mG_P2SM("fpipe.g_p2sm", GID_A)
  , mG_ME("fpipe.g_me", GID_A)
  , mG_ME_B("fpipe.g_me_b", GID_B)
  , mG_DS("fpipe.g_ds", GID_A)
  , mG_DS_B("fpipe.g_ds_b", GID_B)
  , mG_DIP("fpipe.g_dip", GID_A)
  , mG_DIP_B("fpipe.g_dip_b", GID_B)
  , mAsync("fpipe.async")
  , mDisp("fpipe.disp")
  , mWarpP("fpipe.warp_p", SFN_HINT::PREVIEW, MAX_TPI_COUNT + 1)
  , mWarpR("fpipe.warp_r", SFN_HINT::RECORD, MAX_TPI_COUNT + 1)
  , mDepth("fpipe.depth")
  , mBokeh("fpipe.bokeh", GID_A)
  , mEIS("fpipe.eis")
  , mHelper("fpipe.helper")
  , mVmdpP("fpipe.vmdp_p", SFN_HINT::PREVIEW)
  , mVmdpR("fpipe.vmdp_r", SFN_HINT::RECORD)
  , mAppP("fpipe.tpi_app_p", SFN_HINT::PREVIEW)
  , mAppR("fpipe.tpi_app_r", SFN_HINT::RECORD) {
  TRACE_FUNC_ENTER();
  const MCNRProp& mcnr = usageHint.mMCNRProp;
  const SFPConfig& sfpCfg = usageHint.mSFPCfg;

  mDebugTopology = getProp(KEY_DEBUG_TOPOLOGY, VAL_DEBUG_TOPOLOGY);

  PPUtil::AutoLog log(MAKE_PRINTER_I());

  log.print(
      "create pipe(%p): SensorIndex=%d sensorNum(%d) dualMode(%d),UsageMode=%d "
      "EisMode=0x%x AISSMode=%d tsq=%d "
      "StreamingSize=%dx%d ExtSSize=%dx%d qMode(%s) "
      "MCNRProp[inline(%d) zoomMargin(%.3f)] ",
      this, mSensorIndex, mPipeUsage.getNumSensor(), mPipeUsage.getDualMode(),
      mPipeUsage.getMode(), mPipeUsage.getEISMode(), mPipeUsage.getAISSMode(),
      usageHint.mUseTSQ, usageHint.mStreamingSize.w, usageHint.mStreamingSize.h,
      usageHint.mExtStreamingSize.w, usageHint.mExtStreamingSize.h,
      toStr(usageHint.mQMode), mcnr.mInLine, mcnr.mZoomReserveMargin);

  log.print("MCNRCfg[");
  for (const auto& it : usageHint.mMCNRCfgMap) {
    const MCNRCfg& inMCNRCfg = it.second;
    log.print(
      "sensor=%d: M/L/P/H/IsoT/IsoO/AIColor/PreTNC/AISeg"
      "(%s/%d/%d/%d/%d/%d/%d/%d/%d) "
      "extM/L/P/H/IsoT/IsoO/AIColor/PreTNC/AISeg(%s/%d/%d/%d/%d/%d/%d/%d/%d), ",
      it.first, MCNR::toName(inMCNRCfg.mDsMode), inMCNRCfg.mLayer,
      inMCNRCfg.mUsePFT, inMCNRCfg.mUseHWMM,
      inMCNRCfg.mIsoThreshold, inMCNRCfg.mIsoOffset,
      inMCNRCfg.mUseAIColor, inMCNRCfg.mPreviousTNC, inMCNRCfg.mUseAISeg,
      MCNR::toName(inMCNRCfg.mExtDsMode), inMCNRCfg.mExtLayer,
      inMCNRCfg.mExtUsePFT, inMCNRCfg.mExtUseHWMM,
      inMCNRCfg.mExtIsoThreshold, inMCNRCfg.mExtIsoOffset,
      inMCNRCfg.mExtUseAIColor, inMCNRCfg.mExtPreviousTNC,
      inMCNRCfg.mExtUseAISeg);
  }
  log.print("] ");

  log.print(
    "SFPCfg(in/out)=(%s/%s)"
    "Out(max/phy/full/fd/disp/video)=(%d/%d/%d/%dx%d/%dx%d/%dx%d) "
    "In(prev/reqfps/p1Batch/f0Fmt/f1Fmt/extf0Fmt)=(%d/%d/%d/0x%x/0x%x/0x%x), "
    "secType=%d HDR10=(%d/%d) "
    "UFBC(YUV)=(%d) SupportStagger=(%d)",
    toName(sfpCfg.mInGroupMode), toName(sfpCfg.mOutGroupMode),
    usageHint.mOutCfg.mMaxOutNum, usageHint.mOutCfg.mHasPhysical,
    usageHint.mOutCfg.mHasFull, usageHint.mOutCfg.mFDSize.w,
    usageHint.mOutCfg.mFDSize.h, usageHint.mOutCfg.mDisplaySize.w,
    usageHint.mOutCfg.mDisplaySize.h, usageHint.mOutCfg.mVideoSize.w,
    usageHint.mOutCfg.mVideoSize.h, usageHint.mInCfg.mPrevFps,
    usageHint.mInCfg.mReqFPS, usageHint.mInCfg.mP1Batch,
    usageHint.mInCfg.mP1F0Fmt, usageHint.mInCfg.mP1F1Fmt,
    usageHint.mInCfg.mP1ExtF0Fmt,
    usageHint.mSecType, usageHint.mIsHdr10,
    usageHint.mHdr10Spec, usageHint.mEnableUFBCYUV, usageHint.mSupportStagger);

  mNodeSignal = std::make_shared<NodeSignal>();
  if (mNodeSignal == NULL) {
    MY_LOGE("OOM: cannot create NodeSignal");
  }

  mEarlyInited = earlyInit();
  TRACE_FUNC_EXIT();
}

StreamingFeaturePipe::~StreamingFeaturePipe() {
  TRACE_FUNC_ENTER();
  MY_LOGI("destroy pipe(%p): SensorIndex=%d", this, mSensorIndex);
  lateUninit();
  // must call dispose to free CamGraph
  this->dispose();
  TRACE_FUNC_EXIT();
}

void StreamingFeaturePipe::setSensorIndex(MUINT32 sensorIndex) {
  TRACE_FUNC_ENTER();
  this->mSensorIndex = sensorIndex;
  TRACE_FUNC_EXIT();
}

MVOID StreamingFeaturePipe::setExtraPipeUsageHint() {
  TRACE_FUNC_ENTER();
  // NOTICE: extra hint shouldn't be used before this function called !
  mPipeUsage.setExtraHint();
  TRACE_FUNC_EXIT();
}

MBOOL StreamingFeaturePipe::init(const char* name) {
  TRACE_FUNC_ENTER();
  (void)name;
  MBOOL ret = MFALSE;

  initP2Group();
  initTPIGroup();  // depends on P2Group due to XTRAW
  initTopology();  // get DIVUsage after this function
  setExtraPipeUsageHint();
  checkPipeUsage();
  initNodes();
  initSyncCtrl();
  mEISQControl.init(mPipeUsage);

  ret = PARENT_PIPE::init();

  mFPDebugee = std::make_shared<FeaturePipeDebugee<StreamingFeaturePipe>>(this);

  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL StreamingFeaturePipe::uninit(const char* name) {
  TRACE_FUNC_ENTER();
  (void)name;
  MBOOL ret;
  mFPDebugee = NULL;
  ret = PARENT_PIPE::uninit();

  uninitNodes();
  uninitTPIGroup();
  uninitP2Group();

  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL StreamingFeaturePipe::enque(
                    const std::shared_ptr<FeaturePipeParam>& param) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  static MBOOL logdEnable =
        Utils::ULog::isULogDetailsEnabled(Utils::ULog::DETAILS_DECISION_KEY);
  if (!param || !param->mP2Pack.isValid()) {
    MY_LOGF("Invalid param (%p) or P2Pack, directly assert.", param.get());
    return MFALSE;
  }
  this->prepareFeatureRequest(*param);
  SyncHubPair prevSync, currSync;
  P2G::LazySync preBokSync, currBokSync;
  P2G::LazyHwFence earlyWarpEnqFence_P, earlyWarpEnqFence_R;
  RequestPtr request;
  CAM_ULOG_SUBREQS(Utils::ULog::MOD_P2_STR_PROC,
                   Utils::ULog::REQ_P2_STR_REQUEST,
                   param->mP2Pack.mLog.getLogFrameID(),
                   Utils::ULog::REQ_STR_FPIPE_REQUEST,
                   mCounter);
  CAM_ULOG_ENTER(Utils::ULog::MOD_FPIPE_STREAMING,
                 Utils::ULog::REQ_STR_FPIPE_REQUEST, mCounter);
  request = std::make_shared<StreamingFeatureRequest>(
      mPipeUsage, param, mCounter, mRecordCounter,
      mEISQControl.getCurrentState());
  if (request == NULL) {
    MY_LOGE("OOM: Cannot allocate StreamingFeatureRequest");
    CAM_ULOG_DISCARD(Utils::ULog::MOD_FPIPE_STREAMING,
                     Utils::ULog::REQ_STR_FPIPE_REQUEST, mCounter);
  } else {
    if (mPipeUsage.useGroupSync() && mPipeUsage.supportP2GroupB()) {
      prevSync = mLastSync;
      bool needHwGpSync = mPipeUsage.useHwGroupSync() &&
                          mPipeUsage.supportInlineQueue() &&
                          request->hasGroupAOutput() &&
                          request->hasGroupBOutput();
      mLastSync = currSync = makeSyncHubPair(mCounter, needHwGpSync);
      request->setSyncHubPair(prevSync, currSync);
    }
    if (mPipeUsage.supportMCNRILBokeh()) {
      request->mDepthBlurmapDoneSync = P2G::GSync::make("D_DONE", mCounter);
    } else if (mPipeUsage.supportBokeh()) {
      P2G::LazySync preBokSync, currBokSync;

      preBokSync = mLastBokSync;
      currBokSync = P2G::GSync::make("B_DONE", mCounter);
      mLastBokSync = currBokSync;
      // hold bok sync life-cycle
      request->setGSyncBokeh(preBokSync, currBokSync);
    }

    request->calcZoomROI();
    request->setDisplayFPSCounter(&mDisplayFPSCounter);
    request->setFrameFPSCounter(&mFrameFPSCounter);
    const TPIOEntrySet& supportTPIOEntrySet = mPipeUsage.getTPIOEntrySet();
    if (mTPIMgr != NULL && (supportTPIOEntrySet.size() > 0) &&
        (request->hasGeneralOutput() || request->hasAsyncSrc())) {
      mTPIMgr->genFrame(request->mTPIFrame,
                        supportTPIOEntrySet,
                        request->getAppMeta());
    }
    if (mPipeUsage.supportTPI(TPIOEntry::YUV) &&
        request->mTPIFrame.needEntry(TPIOEntry::YUV)) {
      ENABLE_TPI_YUV(request->mFeatureMask);
    }
    if (mPipeUsage.supportTPI(TPIOEntry::PRE_YUV) &&
        request->mTPIFrame.needEntry(TPIOEntry::PRE_YUV)) {
      ENABLE_TPI_PRE_YUV(request->mFeatureMask);
    }
    if (mPipeUsage.supportTPI(TPIOEntry::YUV_R) &&
        request->mTPIFrame.needEntry(TPIOEntry::YUV_R) &&
        request->hasRecordOutput() ) {
      ENABLE_TPI_YUV_R(request->mFeatureMask);
    }
    if (mPipeUsage.supportTPI(TPIOEntry::ASYNC) &&
        request->hasAsyncSrc() &&
        request->mTPIFrame.needEntry(TPIOEntry::ASYNC) &&
        mAsync.queryFrameEnable()) {
      ENABLE_TPI_ASYNC(request->mFeatureMask);
    }
    if ( mPipeUsage.supportTPI(TPIOEntry::APP_DISP) &&
        request->mTPIFrame.needEntry(TPIOEntry::APP_DISP) &&
        request->hasDisplayOutput() ) {
        ENABLE_TPI_APP_DISP(request->mFeatureMask);
    }
    if ( mPipeUsage.supportTPI(TPIOEntry::APP_REC) &&
        request->mTPIFrame.needEntry(TPIOEntry::APP_REC) &&
        request->hasRecordOutput() ) {
        ENABLE_TPI_APP_REC(request->mFeatureMask);
    }
    if (logdEnable && request->needPrintIO()) {
      printRequest(request, "BeforeFetch,");
    }

    if (mUsePerFrameSetting) {
      this->prepareDebugSetting();
    }
    this->applyMaskOverride(request);
    this->applyVarMapOverride(request);
    mNodeSignal->notifyEnque();
    prepareTPIReqInfo(request);

    prepareIORequest(request);
    prepareSyncCtrlMap(request);
    // get buf/meta
    fetchMetaAndBuffer(request);
    request->updateP1Data();
    if (request->isMasterChanged()) {
      param->mBasicData.mMasterID = request->mMasterID;
      param->mBasicData.mSlaveID = request->mSlaveID;
      param->mBasicData.mSlaveID2 = request->mSlaveID2;
      prepareIORequest(request);
    }

    if (logdEnable) {
      printRequest(request, "Final,");
    }
    printRequestTrace(request);

    if (mPipeUsage.supportSMP2()) {
      request->setF0InputTimestamp();
    }
    printScenarioLog(request);
    if (request->mIsFetchInputFailed) {
      MY_LOGW("StreamingFeaturepipe drop frame!");
      mLastBokSync = preBokSync;
      mLastSync = prevSync;
      request->resetCounter();
      this->revertFeatureRequest(*param);
      return false;
    }
    if (mPipeUsage.supportEarlyWarpEnq()) {
      earlyWarpEnqFence_P = P2G::Hide::makeFence("DP0_W_P", mCounter);
      earlyWarpEnqFence_R = P2G::Hide::makeFenceIf(
                                (request->hasRecordOutput() &&
                                 mPipeUsage.supportWarpNode(SFN_HINT::RECORD)),
                                "DP0_W_R", mCounter);
      request->setFenceEarlyWarpEnq(earlyWarpEnqFence_P, earlyWarpEnqFence_R);
    }
    parseSFPIn(request);
    ret = CamPipe::enque(ID_ROOT_ENQUE, request);
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MVOID StreamingFeaturePipe::notifyFlush() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC("Notify flush");
  TRACE_FUNC_EXIT();
}

MBOOL StreamingFeaturePipe::flush() {
  TRACE_FUNC_ENTER();
  MY_LOGD("Trigger flush");
  if (mPipeUsage.supportTPI_RQQ() &&
      (mPipeUsage.supportTPI_EIS() || mPipeUsage.supportMultiTPI_EIS())) {
    CamPipe::sync();
  }
  mNodeSignal->setStatus(NodeSignal::STATUS_IN_FLUSH);
  if (mPipeUsage.supportEIS_Q()) {
    TRACE_FUNC("Trigger EIS flush");
    mEIS.onFlush();
  }
  if (mPipeUsage.supportTPI_RQQ()) {
    TRACE_FUNC("Trigger pretpi RQQ flush");
    for (auto& pTPI : mPreTPIs) {
      pTPI->onFlush();
    }

    TRACE_FUNC("Trigger TPI RQQ flush");
    for (MUINT32 i = 0; i < mTPICount; ++i) {
      mTPIs[i].onFlush();
    }
    for (MUINT32 i = 0; i < mTPI2Count; ++i) {
      mTPI2s[i].onFlush();
    }
  }
  CamPipe::sync();
  if (mPipeUsage.supportDPE()) {
    TRACE_FUNC("Trigger DepthNodeL Flush");
    mDepth.onFlush();
  }
  mEISQControl.reset();
  mWarpP.clearTSQ();
  mWarpR.clearTSQ();
  mNodeSignal->clearStatus(NodeSignal::STATUS_IN_FLUSH);
  if (mPipeUsage.supportSMP2()) {
    mG_P2SM.flush();
  }
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL StreamingFeaturePipe::addMultiSensorID(MUINT32 sensorID) {
  (void)sensorID;
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID StreamingFeaturePipe::sync() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC("Sync start");
  CamPipe::sync();
  TRACE_FUNC("Sync finish");
  TRACE_FUNC_EXIT();
}

MBOOL StreamingFeaturePipe::onInit() {
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  TRACE_FUNC_ENTER();
  MY_LOGI("+");
  MBOOL ret;
  ret = mEarlyInited && this->prepareDebugSetting() &&
        this->prepareNodeSetting() && this->prepareNodeConnection() &&
        this->prepareSyncCtrl() && this->prepareIOCtrl() &&
        this->prepareBuffer();

  MY_LOGI("-");
  TRACE_FUNC_EXIT();
  return ret;
}

MVOID StreamingFeaturePipe::onUninit() {
  TRACE_FUNC_ENTER();
  MY_LOGI("+");
  this->releaseBuffer();
  this->releaseSyncSetting();
  this->releaseIOCtrl();
  this->releaseNodeSetting();
  MY_LOGI("-");
  TRACE_FUNC_EXIT();
}

MBOOL StreamingFeaturePipe::onData(DataID, const RequestPtr&) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL StreamingFeaturePipe::earlyInit() {
  // this->prepareGeneralPipe();
  MY_LOGI("earlyInit");
  return MTRUE;
}

MVOID StreamingFeaturePipe::lateUninit() {
  // this->releaseGeneralPipe();
  MY_LOGI("lateUninit");
}

MBOOL StreamingFeaturePipe::initTopology() {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;

  using FuncNode = Topology::FuncNode;
  using TwinNode = Topology::TwinNode;
  using TwinNode_P2A = Topology::TwinNode_P2A;
  using TwinNode_TPI = Topology::TwinNode_TPI;
  using TwinUsage = Topology::TwinUsage;

  bool useInEISQ = mPipeUsage.supportInlineQueue();
  bool useInTkEIS = mPipeUsage.supportInlineEIS();
  bool usePreTPINonInline = mPipeUsage.supportPreTPINonInlineEIS();
  bool useScaledSplit = mPipeUsage.isScaledDispBuf() &&
                        !mPipeUsage.supportTPI_EIS() &&
                       (usePreTPINonInline || mPipeUsage.supportNonInlineEIS());
  bool useGroupB = mPipeUsage.supportP2GroupB();
  bool useP2A_M_S = mPipeUsage.supportMultiPhysical();
  bool useSMVR = mPipeUsage.supportSMP2();
  bool useDepth = mPipeUsage.supportDepth();
  bool useEIS = mPipeUsage.supportEISNode();
  bool useAsync = mPipeUsage.supportTPI(TPIOEntry::ASYNC);
  bool useILBokeh = mPipeUsage.supportMCNRILBokeh();
  bool useBokeh = (!useILBokeh) && mPipeUsage.supportBokeh();
  bool usePTPI = mPipeUsage.supportTPI(TPIOEntry::PRE_YUV);
  bool useTPI_P = mPipeUsage.supportTPI(TPIOEntry::YUV);
  bool useTPI_R = mPipeUsage.supportTPI(TPIOEntry::YUV_R);
  bool useApp_P = mPipeUsage.supportTPI(TPIOEntry::APP_DISP);
  bool useApp_R = mPipeUsage.supportTPI(TPIOEntry::APP_REC);
  bool useVMDP_P = mPipeUsage.supportVMDPNode(SFN_HINT::PREVIEW);
  bool useVMDP_R = mPipeUsage.supportVMDPNode(SFN_HINT::RECORD);
  bool useWarp_P = mPipeUsage.supportWarpNode(SFN_HINT::PREVIEW);
  bool useWarp_R = mPipeUsage.supportWarpNode(SFN_HINT::RECORD);
  bool useTwinP2A = !useSMVR && useGroupB;
  bool useTPI_Twin = useTPI_P && useTPI_R;
  bool useVMDP_Twin = (useVMDP_P && useVMDP_R);
  bool useApp_Twin = useApp_P && useApp_R;
  bool useEarlyVSS = mPipeUsage.supportEarlyVSS();

  MY_LOGD("InEISQ(%d), InTkEIS(%d), PreTPINonInline(%d), "
          "ScaledSplit(%d), GroupB(%d), P2A_M_S(%d), TwinP2A(%d), SMVR(%d), "
          "Depth(%d), EIS(%d), Async(%d), ILBokeh(%d), Bokeh(%d), "
          "PTPI(%d), TPI(P: %d, R: %d, TW: %d), TPIApp(P: %d, R: %d, TW: %d), "
          "VMDP(P: %d, R: %d, TW: %d), Warp(P: %d, R: %d), EarlyVSS(%d)",
          useInEISQ, useInTkEIS, usePreTPINonInline, useScaledSplit, useGroupB,
          useP2A_M_S, useTwinP2A, useSMVR, useDepth, useEIS, useAsync,
          useILBokeh, useBokeh, usePTPI, useTPI_P, useTPI_R, useTPI_Twin,
          useApp_P, useApp_R, useApp_Twin, useVMDP_P, useVMDP_R, useVMDP_Twin,
          useWarp_P, useWarp_R, useEarlyVSS);

  TwinUsage p2aUsage = useP2A_M_S ? TwinUsage::TWO_NODE_M_S
                      : useTwinP2A ? TwinUsage::TWO_NODE_P_R
                                  : TwinUsage::ONE_NODE_P_R;
  TwinUsage bokehUsage = useBokeh ? TwinUsage::ONE_NODE_P_R
                                  : TwinUsage::NOT_USE;
  TwinUsage ptpiUsage = usePTPI ? TwinUsage::ONE_NODE_P_R
                              : TwinUsage::NOT_USE;
  TwinUsage tpiUsage = useTPI_Twin ? TwinUsage::TWO_NODE_P_R :
                        (useTPI_P && !useInEISQ && !useScaledSplit) ?
                                   TwinUsage::ONE_NODE_P_R :
                        useTPI_P ? TwinUsage::ONE_NODE_P_ONLY :
                        useTPI_R ? TwinUsage::ONE_NODE_R_ONLY
                                  : TwinUsage::NOT_USE;
  TwinUsage vmdpUsage = useVMDP_Twin ? TwinUsage::TWO_NODE_P_R :
                        (useVMDP_P && !useInEISQ && !useScaledSplit) ?
                                    TwinUsage::ONE_NODE_P_R :
                        useVMDP_P ? TwinUsage::ONE_NODE_P_ONLY :
                        useVMDP_R ? TwinUsage::ONE_NODE_R_ONLY
                                  : TwinUsage::NOT_USE;
  TwinUsage warpUsage = (useWarp_P && useWarp_R) ? TwinUsage::TWO_NODE_P_R :
                        (useWarp_P && !useInEISQ && !useScaledSplit) ?
                                    TwinUsage::ONE_NODE_P_R :
                        useWarp_P ? TwinUsage::ONE_NODE_P_ONLY :
                        useWarp_R ? TwinUsage::ONE_NODE_R_ONLY
                                  : TwinUsage::NOT_USE;
  TwinUsage tpiAppUsage = useApp_Twin ? TwinUsage::TWO_NODE_P_R :
                          useApp_P ? TwinUsage::ONE_NODE_P_ONLY :
                          useApp_R ? TwinUsage::ONE_NODE_R_ONLY
                                   : TwinUsage::NOT_USE;

  TwinNode_P2A::SubNodes groupA = {
    .mP2A = &mG_P2A, .mME = &mG_ME, .mDS = &mG_DS,
    .mDIP = &mG_DIP
  };
  TwinNode_P2A::SubNodes groupB = {
    .mP2A = &mG_P2A_B, .mME = &mG_ME_B, .mDS = &mG_DS_B,
    .mDIP = &mG_DIP_B
  };
  if (useSMVR) {
    groupA.mP2A = &mG_P2SM;
  }
  TwinNode_TPI::SubNodes ptpi;
  unsigned n = mPreTPIs.size();
  TRACE_FUNC("pretpi mPreTPIs.size(%d)", n);
  for (unsigned i = 0; i < n; ++i) {
    ptpi.mNodes.push_back(mPreTPIs[i]);
    TRACE_FUNC("pretpi mPreTPIs.mNodes.push_back(mPreTPIs[%d]%p)",
                i, mPreTPIs[i]);
  }
  TwinNode_TPI::SubNodes tpi_P;
  TwinNode_TPI::SubNodes tpi_R;
  for (unsigned i = 0; i < mTPICount; ++i) {
    tpi_P.mNodes.push_back(&mTPIs[i]);
  }
  for (unsigned i = 0; i < mTPI2Count; ++i) {
    tpi_R.mNodes.push_back(&mTPI2s[i]);
  }
  Topology::Config cfg;
  cfg.mUseSMVR = useSMVR;
  cfg.mUseInEIS = useInTkEIS;
  cfg.mUsePreTPINonInlineEIS = usePreTPINonInline;
  cfg.mUseGroupB = useGroupB;
  cfg.mNeedEarlyVSS = useEarlyVSS;
  cfg.mILBokeh = useILBokeh;
  cfg.mUseMtkSat = mPipeUsage.getTPMaskHasMtkSat();

  cfg.mRoot = FuncNode(&mRootNode);
  cfg.mHelper = FuncNode(&mHelper);
  cfg.mDepth = FuncNode(&mDepth, useDepth);
  cfg.mEIS = FuncNode(&mEIS, useEIS);
  cfg.mTPI_Async = FuncNode(&mAsync, useAsync);
  cfg.mPTPI = TwinNode_TPI(ptpi, ptpiUsage);

  cfg.mP2A = TwinNode_P2A(groupA, groupB, p2aUsage);
  cfg.mBokeh = TwinNode(&mBokeh, NULL, bokehUsage);
  cfg.mTPI = TwinNode_TPI(tpi_P, tpi_R, tpiUsage);
  cfg.mVMDP = TwinNode(&mVmdpP, &mVmdpR, vmdpUsage);
  cfg.mWarp = TwinNode(&mWarpP, &mWarpR, warpUsage);
  cfg.mApp = TwinNode(&mAppP, &mAppR, tpiAppUsage);

  ret = mTopology.init(cfg);

  if (ret || mDebugTopology) {
    mPipeUsage.setDivUsage(mTopology.getDivUsage());
    mTopology.print();
  } else {
    MY_LOGF("SFP Topology error");
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL StreamingFeaturePipe::initNodes() {
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  TRACE_FUNC_ENTER();
  mNodes.push_back(&mRootNode);

  if (mPipeUsage.supportSMP2()) {
    mNodes.push_back(&mG_P2SM);
  } else {
    mNodes.push_back(&mG_P2A);
  }

  mNodes.push_back(&mG_ME);
  mNodes.push_back(&mG_DS);
  mNodes.push_back(&mG_DIP);

  if (mPipeUsage.supportP2GroupB()) {
    mNodes.push_back(&mG_P2A_B);
    mNodes.push_back(&mG_ME_B);
    mNodes.push_back(&mG_DS_B);
    mNodes.push_back(&mG_DIP_B);
  }

  if (mPipeUsage.supportDepth()) {
    mNodes.push_back(&mDepth);
    if (mPipeUsage.supportBokeh() &&
        !mPipeUsage.supportMCNRILBokeh()) {
      mNodes.push_back(&mBokeh);
    }
  }

  if (mPipeUsage.supportWarpNode(SFN_HINT::PREVIEW))
    mNodes.push_back(&mWarpP);
  if (mPipeUsage.supportWarpNode(SFN_HINT::RECORD))
    mNodes.push_back(&mWarpR);
  if (mPipeUsage.supportEISNode())
    mNodes.push_back(&mEIS);

  for (MUINT32 i = 0; i < mTPICount; ++i) {
    mNodes.push_back(&mTPIs[i]);
  }

  for (MUINT32 i = 0; i < mTPI2Count; ++i) {
    mNodes.push_back(&mTPI2s[i]);
  }
  for (auto *tpi : mPreTPIs) {
    if (tpi) {
      TRACE_FUNC("pretpi mNodes.push_back(%p)", tpi);
      mNodes.push_back(tpi);
    }
  }

  if (mPipeUsage.supportTPI(TPIOEntry::ASYNC)) {
    mAsync.setTPIMgr(mTPIMgr);
    mNodes.push_back(&mAsync);
  }
  if (mPipeUsage.supportTPI(TPIOEntry::META)) {
    mHelper.setTPIMgr(mTPIMgr);
  }

  if (mPipeUsage.supportVMDPNode(SFN_HINT::PREVIEW)) {
    mNodes.push_back(&mVmdpP);
  }
  if (mPipeUsage.supportVMDPNode(SFN_HINT::RECORD)) {
    mNodes.push_back(&mVmdpR);
  }

  if ( mPipeUsage.supportTPI(TPIOEntry::APP_DISP) ||
      mPipeUsage.supportTPI(TPIOEntry::APP_REC)) {
      mAppP.setTPIMgr(mTPIMgr);
      mAppR.setTPIMgr(mTPIMgr);
      mNodes.push_back(&mAppP);
      mNodes.push_back(&mAppR);
  }

  mNodes.push_back(&mHelper);

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL StreamingFeaturePipe::uninitNodes() {
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  TRACE_FUNC_ENTER();

  for (unsigned i = 0, n = mPreTPIs.size(); i < n; ++i) {
    TRACE_FUNC("delete mpretpis[%d](%p)", i, mPreTPIs[i]);
    delete mPreTPIs[i];
    mPreTPIs[i] = NULL;
  }
  mPreTPIs.clear();

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID StreamingFeaturePipe::checkPipeUsage() {
  TRACE_FUNC_ENTER();
  mPipeUsage.refineTPIUsage();
  TRACE_FUNC_EXIT();
}

MVOID StreamingFeaturePipe::initSyncCtrl() {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  ret = mSyncCtrlMediator.init();
  if (!ret) {
    MY_LOGF("SyncMediator init error!");
  }
  TRACE_FUNC_EXIT();
}

MVOID StreamingFeaturePipe::initP2Group() {
  TRACE_FUNC_ENTER();
  MBOOL useP2SM = mPipeUsage.supportSMP2();
  MBOOL useGroupA = MTRUE;
  MBOOL useGroupB = mPipeUsage.supportP2GroupB();

  if (useP2SM) {
    mP2GroupA.init(mPipeUsage, "sfpA", GID_A,
                   &mG_P2SM, &mG_ME, &mG_DS, &mG_DIP);
  } else if (useGroupA) {
    mP2GroupA.init(mPipeUsage, "sfpA", GID_A,
                   &mG_P2A, &mG_ME, &mG_DS, &mG_DIP);
  }
  if (useGroupB) {
    mP2GroupB.init(mPipeUsage, "sfpB", GID_B,
                   &mG_P2A_B, &mG_ME_B, &mG_DS_B, &mG_DIP_B);
  }

  TRACE_FUNC_EXIT();
}

MVOID StreamingFeaturePipe::uninitP2Group() {
  TRACE_FUNC_ENTER();
  mP2GroupA.uninit();
  mP2GroupB.uninit();
  TRACE_FUNC_EXIT();
}

MVOID StreamingFeaturePipe::initTPIGroup() {
  TRACE_FUNC("TPINode init+");
  TRACE_FUNC_ENTER();
  TPIUsage tpiUsage;
  TPI_SessionInfo tpiSessionInfo;
  prepareTPISessionInfo(tpiSessionInfo);
  mTPIMgr = TPIMgr::createInstance();
  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "TPI init_config");
  mTPIMgr->createSession(tpiSessionInfo);
  mTPIMgr->initSession();
  P2_CAM_TRACE_END(TRACE_DEFAULT);

  mPipeUsage.config(mTPIMgr);
  tpiUsage = mPipeUsage.getTPIUsage();

  mTPICount  = mPipeUsage.getTPINodeCount(TPIOEntry::YUV);
  mTPI2Count = mPipeUsage.getTPINodeCount(TPIOEntry::YUV_R);

  TRACE_FUNC("TPINode mgr=%p yuvUse(%d)count(%d)/yuvRUse(%d)count2(%d)",
        mTPIMgr, tpiUsage.useEntry(TPIOEntry::YUV), mTPICount,
        tpiUsage.useEntry(TPIOEntry::YUV_R), mTPI2Count);

  MY_LOGF_IF(mTPICount > MAX_TPI_COUNT
            || mTPI2Count > MAX_TPI_COUNT,
            "invalid tpi count");
  char name[32] = { 0 };
  for (MUINT32 i = 0; i < mTPICount; ++i) {
    TPI_NodeInfo nodeInfo = tpiUsage.getTPIO(TPIOEntry::YUV, i).mNodeInfo;
    int res = snprintf(name, sizeof(name), "fpipe.tpi.%d.%s.%d", i,
                       nodeInfo.mName.c_str(), nodeInfo.mNodeID);
    MY_LOGE_IF((res < 0), "create TPI snprintf FAIL!");
    mTPIs[i].initTPI(name, GID_A, i, TPIOEntry::YUV);
    mTPIs[i].setTPIMgr(mTPIMgr);
  }

  for (MUINT32 i = 0; i < mTPI2Count; ++i) {
    TPI_NodeInfo nodeInfo = tpiUsage.getTPIO(TPIOEntry::YUV_R, i).mNodeInfo;
    int res = snprintf(name, sizeof(name), "fpipe.tpi_r.%d.%s.%d", i,
                       nodeInfo.mName.c_str(), nodeInfo.mNodeID);
    MY_LOGE_IF((res < 0), "create TPI snprintf FAIL!");
    mTPI2s[i].initTPI(name, GID_B, i, TPIOEntry::YUV_R);
    mTPI2s[i].setTPIMgr(mTPIMgr);
  }

  mDisp.setTPIMgr(mTPIMgr);
  mAsync.setTPIMgr(mTPIMgr);
  mHelper.setTPIMgr(mTPIMgr);

  if (mPipeUsage.supportTPI(TPIOEntry::PRE_YUV)) {
    MBOOL useGroupB = mPipeUsage.supportP2GroupB();
    MUINT32 count = mPipeUsage.getTPINodeCount(TPIOEntry::PRE_YUV);
    mPreTPIs.clear();
    mPreTPIs.reserve(count);
    char name[32];
    TPIUsage tpiUsage = mPipeUsage.getTPIUsage();
    for (MUINT32 i = 0; i < count; ++i) {
      TPI_NodeInfo nodeInfo = tpiUsage.getTPIO(TPIOEntry::PRE_YUV, i).mNodeInfo;
      int res = snprintf(name, sizeof(name), "fpipe.pretpi.%d.%s.%d", i,
                         nodeInfo.mName.c_str(), nodeInfo.mNodeID);
      MY_LOGE_IF((res < 0), "create PRE TPI snprintf FAIL!");
      TPINode* tpi = new TPINode(name, GID_A, i, TPIOEntry::PRE_YUV);
      TRACE_FUNC("new TPINode(%s, GID_A, %d), mTPIMgr(%p)", name, i, mTPIMgr);
      tpi->setTPIMgr(mTPIMgr);
      tpi->setP2GMgr(GID_A, mP2GroupA.getP2GMgr());
      if (useGroupB) {
        tpi->setP2GMgr(GID_B, mP2GroupB.getP2GMgr());
      }
      mPreTPIs.push_back(tpi);
    }
  }

  TRACE_FUNC_EXIT();
  TRACE_FUNC("TPINode init-");
}

MVOID StreamingFeaturePipe::uninitTPIGroup() {
  TRACE_FUNC_ENTER();

  for (auto& tpi : mTPIs) {
    tpi.setTPIMgr(NULL);
  }
  for (auto& tpi : mTPI2s) {
    tpi.setTPIMgr(NULL);
  }

  mDisp.setTPIMgr(NULL);
  mAsync.setTPIMgr(NULL);
  mHelper.setTPIMgr(NULL);

  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "TPI uninit");
  mTPIMgr->uninitSession();
  mTPIMgr->destroySession();
  TPIMgr::destroyInstance(mTPIMgr);
  P2_CAM_TRACE_END(TRACE_DEFAULT);
  TRACE_FUNC_EXIT();
}

MBOOL StreamingFeaturePipe::prepareDebugSetting() {
  TRACE_FUNC_ENTER();

  mForceOnMask = 0;
  mForceOffMask = ~0;

#define CHECK_DEBUG_MASK(name)                                          \
  {                                                                     \
    MINT32 prop = getPropertyValue(KEY_FORCE_##name, VAL_FORCE_##name); \
    if (prop == FORCE_ON)                                               \
      ENABLE_##name(mForceOnMask);                                      \
    if (prop == FORCE_OFF)                                              \
      DISABLE_##name(mForceOffMask);                                    \
  }
  CHECK_DEBUG_MASK(EIS);
  CHECK_DEBUG_MASK(EIS_30);
  CHECK_DEBUG_MASK(EIS_QUEUE);
  CHECK_DEBUG_MASK(TPI_YUV);
  CHECK_DEBUG_MASK(TPI_YUV_R);
  CHECK_DEBUG_MASK(TPI_ASYNC);
  CHECK_DEBUG_MASK(TPI_APP_DISP);
  CHECK_DEBUG_MASK(TPI_APP_REC);
#undef CHECK_DEBUG_SETTING

  mDebugDump = getProp(KEY_DEBUG_DUMP, VAL_DEBUG_DUMP);
  mDebugDumpCount = getProp(KEY_DEBUG_DUMP_COUNT, VAL_DEBUG_DUMP_COUNT);
  mDebugDumpByRecordNo = getProp(KEY_DEBUG_DUMP_BY_RECORDNO,
                                 VAL_DEBUG_DUMP_BY_RECORDNO);
  mDebugDumpScope = getProp(KEY_DEBUG_DUMP_SCOPE, VAL_DEBUG_DUMP_SCOPE_ALL);
  mDebugDumpGroupMask = getProp(KEY_DEBUG_DUMP_GROUP, VAL_DEBUG_DUMP_GROUP_ALL);
  mDebugIOCtrl = getProp(KEY_DEBUG_IOCTRL, VAL_DEBUG_IOCTRL);
  mDebugSyncCtrl = getProp(KEY_DEBUG_MEDIATOR, VAL_DEBUG_SYNCCTRL_MEDIATOR);
  mForceIMG3O = getProp(KEY_FORCE_IMG3O, VAL_FORCE_IMG3O);
  mForceWarpPass = getProp(KEY_FORCE_WARP_PASS, VAL_FORCE_WARP_PASS);
  mForceGpuOut = getProp(KEY_FORCE_GPU_OUT, VAL_FORCE_GPU_OUT);
  mForceGpuRGBA = getProp(KEY_FORCE_GPU_RGBA, VAL_FORCE_GPU_RGBA);
  mUsePerFrameSetting = getProp(KEY_USE_PER_FRAME_SETTING,
                                VAL_USE_PER_FRAME_SETTING);
  mForcePrintIO = getProp(KEY_FORCE_PRINT_IO, VAL_FORCE_PRINT_IO);
  mForcePrintTimer = getProp(KEY_FORCE_PRINT_TIMER, VAL_FORCE_PRINT_TIMER);
  mEnSyncCtrl = getProp(KEY_ENABLE_SYNC_CTRL, VAL_ENABLE_SYNC_CTRL);

  if (!mPipeUsage.supportEISNode()) {
    DISABLE_EIS(mForceOffMask);
  }
  if (!mPipeUsage.supportEISNode() || !mPipeUsage.supportEIS_Q()) {
    DISABLE_EIS_QUEUE(mForceOffMask);
  }
  if (!mPipeUsage.supportTPI(TPIOEntry::YUV)) {
    DISABLE_TPI_YUV(mForceOffMask);
  }
  if (!mPipeUsage.supportTPI(TPIOEntry::PRE_YUV)) {
    DISABLE_TPI_PRE_YUV(mForceOffMask);
  }
  if (!mPipeUsage.supportTPI(TPIOEntry::YUV_R)) {
    DISABLE_TPI_YUV_R(mForceOffMask);
  }
  if (!mPipeUsage.supportTPI(TPIOEntry::ASYNC)) {
    DISABLE_TPI_ASYNC(mForceOffMask);
  }
  if ( !mPipeUsage.supportTPI(TPIOEntry::APP_DISP) ) {
      DISABLE_TPI_APP_DISP(mForceOffMask);
  }
  if ( !mPipeUsage.supportTPI(TPIOEntry::APP_REC) ) {
      DISABLE_TPI_APP_REC(mForceOffMask);
  }

  MY_LOGD("forceOnMask=0x%04x, forceOffMask=0x%04x", mForceOnMask,
          ~mForceOffMask);

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL StreamingFeaturePipe::prepareNodeSetting() {
  TRACE_FUNC_ENTER();
  NODE_LIST::iterator it, end;
  uint32_t dataQueueDepth = mPipeUsage.getDataQueueDepth();
  for (it = mNodes.begin(), end = mNodes.end(); it != end; ++it) {
    (*it)->setSensorIndex(mSensorIndex);
    (*it)->setPipeUsage(mPipeUsage);
    (*it)->setNodeSignal(mNodeSignal);
    if (dataQueueDepth > (*it)->depth()) {
      (*it)->setDepth(dataQueueDepth);
    }
  }

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL StreamingFeaturePipe::conn(DataID sID, DataID dID,
                                const NODE_REF& src, const NODE_REF& dst,
                                ConnectionType conn) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return (src && dst) && connectData(sID, dID, *src.mPtr, *dst.mPtr, conn);
}

MBOOL StreamingFeaturePipe::conn(DataID id,
                                const NODE_REF& src, const NODE_REF& dst,
                                ConnectionType conn) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return (src && dst) && connectData(id, id, *src.mPtr, *dst.mPtr, conn);
}

MBOOL StreamingFeaturePipe::prepareNodeConnection() {
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  TRACE_FUNC_ENTER();

  mTopology.applyNodeConn([&](SFPNode& src, SFPNode& dst,
                              DataID srcID, DataID dstID,
                              ConnectionType conn) {
                            this->connectData(srcID, dstID, src, dst, conn);
                          });

  this->setRootNode(&mRootNode);
  mRootNode.registerInputDataID(ID_ROOT_ENQUE);

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL StreamingFeaturePipe::prepareIOCtrl() {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;

  mTopology.applyStreamConn([&](IOStreamType stream, const NODE_LIST& path) {
                            mIOCtrl.configStreamPath(stream, path);
                            });
  mTopology.configHandleMap([&](const SFPNode* dst, const DataID& srcID){
                            mIOCtrl.configNextIDMap(dst, srcID);
                            });
  mTopology.configHelperMap([&](const SFPNode* node, const DataID& srcID){
                            mIOCtrl.configHelperIDMap(node, srcID);
                            });
  ret = mIOCtrl.init();

  if (!ret || mDebugIOCtrl) {
    PPUtil::AutoLog log(MAKE_PRINTER_I());
    log.print("mIOCtrl::init() = %d", ret);
    mIOCtrl.print(log);
  }

  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL StreamingFeaturePipe::prepareBuffer() {
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  TRACE_FUNC_ENTER();

  MSize fullSize(MAX_FULL_WIDTH, MAX_FULL_HEIGHT);
  // TODO(SFP): GID B buffer need prepare
  MSize streamingSize = mPipeUsage.getStreamingSize(GID_A);

  if (streamingSize.w > 0 && streamingSize.h > 0) {
    fullSize.w = align(streamingSize.w, BUF_ALLOC_ALIGNMENT_BIT);
    fullSize.h = align(streamingSize.h, BUF_ALLOC_ALIGNMENT_BIT);
  }

  TRACE_FUNC("sensor(%d) StreamingSize=(%dx%d) align64=(%dx%d)", mSensorIndex,
          streamingSize.w, streamingSize.h, fullSize.w, fullSize.h);

  MBOOL scaledEISDispBuf = mPipeUsage.isScaledDispBuf() &&
                           mPipeUsage.supportWarpNode(SFN_HINT::PREVIEW) &&
                           !mPipeUsage.supportTPI(TPIOEntry::YUV);
  // When bypassVMDP is on, warp node need TPI's sharedbufferpool
  prepareTPIGroupBuffer();

  if (mPipeUsage.supportWarpNode()) {
    MUINT32 eis_factor = mPipeUsage.getEISFactor();

    if (scaledEISDispBuf) {
      // FIXME: check FSC factor

      MSize scaledSize = mPipeUsage.getScaledDisplaySize();

      MY_LOGF_IF(!scaledSize,
        "invalid scaled display size(%dx%d)", scaledSize.w, scaledSize.h);

      MUINT32 scaledOutW = scaledSize.w;
      MUINT32 scaledOutH = scaledSize.h;

      scaledOutW = align(scaledOutW, BUF_ALLOC_ALIGNMENT_BIT);
      scaledOutH = align(scaledOutH, BUF_ALLOC_ALIGNMENT_BIT);

      MSize scaledAlignSize = align(scaledSize, BUF_ALLOC_ALIGNMENT_BIT);
      MY_LOGD("scaledDispSize=(%dx%d) align(%dx%d)",
        scaledSize.w, scaledSize.h, scaledAlignSize.w, scaledAlignSize.h);

      mEisScaledDisplayPool = createEISImgPool("fpipe.eisScaledDisp",
        scaledAlignSize, true);
      mScaledWarpOutputPool = createWarpOutputPool("fpipe.scaledWarpOut",
        MSize(scaledOutW, scaledOutH),
        mEisScaledDisplayPool->getImageFormat());
      mEisScaleSharedPool = SharedBufferPool::create(
          BUFFER_CLIENT_NAME, "fpipe.warp.scale.shared", mEisScaledDisplayPool);
    }

    MUINT32 modifyW = fullSize.w;
    MUINT32 modifyH = fullSize.h;

    modifyW = align(modifyW, BUF_ALLOC_ALIGNMENT_BIT);
    modifyH = align(modifyH, BUF_ALLOC_ALIGNMENT_BIT);

    mEisFullImgPool = createEISImgPool("fpipe.eisFull", fullSize, false);
    mWarpOutputPool = createWarpOutputPool("fpipe.warpOut",
      MSize(modifyW, modifyH), mEisFullImgPool->getImageFormat());
    mWarpInSharedBufferPool = SharedBufferPool::create(
        BUFFER_CLIENT_NAME, "fpipe.warp.shared", mEisFullImgPool);
  }

  if (mPipeUsage.supportDepth()) {
    if (mPipeUsage.supportBokeh() &&
        !mPipeUsage.supportMCNRILBokeh()) {
      mBokeh.setOutputBufferPool(mBokehOutPool,
                                 mPipeUsage.getNumBokehOutBuffer());
    }
  }

  if (mPipeUsage.supportWarpNode(SFN_HINT::PREVIEW)) {
    if (scaledEISDispBuf) {
      mWarpP.setInputBufferPool(mEisScaleSharedPool);
      mWarpP.setOutputBufferPool(mScaledWarpOutputPool);
    } else if (mPipeUsage.supportBypassVMDP(SFN_HINT::PREVIEW)) {
      // share with TPI
      MY_LOGD("Warp_P use TPI(YUV)");
      mWarpP.setInputBufferPool(mTPISharedBufferPool);
      mWarpP.setOutputBufferPool(mWarpOutputPool);
    } else {
      mWarpP.setInputBufferPool(mWarpInSharedBufferPool);
      mWarpP.setOutputBufferPool(mWarpOutputPool);
    }
    // FIXME: check OutputBufferPool later
  }
  if (mPipeUsage.supportWarpNode(SFN_HINT::RECORD)) {
    // TPI EIS or MTK EIS
    MBOOL isDIVBeforeP2 = mPipeUsage.isDivBeforeP2_PR() ||
                      mPipeUsage.isDivOnP2();
    MBOOL isDIVAfterTPI = !isDIVBeforeP2;
    if ((mPipeUsage.supportBypassVMDP(SFN_HINT::PREVIEW) && isDIVAfterTPI) ||
         mPipeUsage.supportBypassVMDP(SFN_HINT::RECORD)) {
      mWarpR.setInputBufferPool(isDIVBeforeP2 ?
                                mTPISharedBufferPool_r:
                                mTPISharedBufferPool);
      MY_LOGD("Warp_R use TPI(%s)", isDIVBeforeP2 ? "YUV_R" : "YUV");
    } else {
      mWarpR.setInputBufferPool(mWarpInSharedBufferPool);
    }
    mWarpR.setOutputBufferPool(mWarpOutputPool);
  }

  if (mPipeUsage.supportHdr10()) {
    mTccsoBufferPool = ImageBufferPool::create(BUFFER_CLIENT_NAME, "fpipe.tccso"
                          , MSize(108*sizeof(int), 1), NSCam::eImgFmt_Y8,
                         (mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE |
                                             mcam::eBUFFER_USAGE_SW_MASK));
    int buffNum = mPipeUsage.getNumTCCSOBuffer();
    mTccsoBufferPool->allocate(buffNum);

    // vss size will be different between config/request stage.
    MSize vssSize = mPipeUsage.getVssSize();
    if (isValid(vssSize) && mPipeUsage.supportVssToneMapping()) {
      MSize vssBufferSize = vssSize.w >= vssSize.h?
        MSize(vssSize.w, vssSize.w) : MSize(vssSize.h, vssSize.h);
      mTenBitVssBufferPool = ImageBufferPool::create(
        BUFFER_CLIENT_NAME, "fpipe.tenBitVss", vssBufferSize,
        NSCam::eImgFmt_YUV_P010,
        mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE | mcam::eBUFFER_USAGE_SW_MASK,
        mPipeUsage.getColorSpace(), MTRUE);
      mTenBitVssBufferPool->allocate(mPipeUsage.getNumVssBuffer());

      mTenBitThumbnailBufferPool = ImageBufferPool::create(
        BUFFER_CLIENT_NAME, "fpipe.tenBitThumbnail", MSize(500, 500),
        NSCam::eImgFmt_YUV_P010,
        mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE | mcam::eBUFFER_USAGE_SW_MASK,
        mPipeUsage.getColorSpace(), MTRUE);
      mTenBitThumbnailBufferPool->allocate(mPipeUsage.getNumVssBuffer());
    }
  }
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID StreamingFeaturePipe::prepareTPISessionInfo(
                  TPI_SessionInfo& tpiSessionInfo) {
  tpiSessionInfo.mainSensorID = mSensorIndex;
  tpiSessionInfo.allSensorIDs = mPipeUsage.getAllSensorIDs_INT();
  tpiSessionInfo.numSensor = mPipeUsage.getNumSensor();
  tpiSessionInfo.masks = mPipeUsage.getTPMask();
  tpiSessionInfo.marginRatio = mPipeUsage.getTPMarginRatio();
  tpiSessionInfo.maxRawSize = mPipeUsage.getStreamingSize(GID_A);
  tpiSessionInfo.maxOutSize = mPipeUsage.getMaxOutSize();
  tpiSessionInfo.displayDataSpace =  mPipeUsage.getDisplayDataSpace();
  tpiSessionInfo.recordDataSpace = mPipeUsage.getRecordDataSpace();
  tpiSessionInfo.displaySize = mPipeUsage.getDisplaySize();
  tpiSessionInfo.videoSize = mPipeUsage.getVideoSize();
  tpiSessionInfo.recordSize = mPipeUsage.has4K2K()?
                              mPipeUsage.getStreamingSize(GID_B):
                              mPipeUsage.getStreamingSize(GID_A);
  tpiSessionInfo.isInlineFlow = mPipeUsage.supportInlineEIS() ||
                                mPipeUsage.supportInlineTPI();
  tpiSessionInfo.fps = mPipeUsage.getReqFPS();
  // to distinguish div & 4k up or not
  tpiSessionInfo.scaledDisplaySize = mPipeUsage.isScaledDispBuf() ?
                                  mPipeUsage.getScaledDisplaySize() : MSize();
  tpiSessionInfo.appMeta = mPipeUsage.getAppSessionMeta();
  tpiSessionInfo.halMetaMap = mPipeUsage.getHalMetadataMap();
  tpiSessionInfo.tpiCustomConfig = mPipeUsage.getTPICustomConfig();
  tpiSessionInfo.camInfos = mPipeUsage.getCameraInfos();
  tpiSessionInfo.is4k2k = mPipeUsage.support4K2K();
  tpiSessionInfo.isHdr10 = mPipeUsage.supportHdr10();
}

MVOID StreamingFeaturePipe::prepareTPIGroupBuffer() {
  MSize streamingSize = mPipeUsage.getStreamingSize(GID_A);
  MSize streamingSize_R = mPipeUsage.getStreamingSize(GID_B);
  if (!isValid(streamingSize_R)) {
    streamingSize_R = mPipeUsage.getStreamingSize(GID_A);
  }
  MY_LOGD("TPIBufferPool:Size A/B:(%d,%d),(%d,%d)",
                                    streamingSize.w,
                                    streamingSize.h,
                                    streamingSize_R.w, streamingSize_R.h);
  if (mPipeUsage.supportTPI(TPIOEntry::YUV)) {
    TPIUsage tpiUsage = mPipeUsage.getTPIUsage();
    EImageFormat fmt =
        tpiUsage.getCustomFormat(TPIOEntry::YUV,
                                 mPipeUsage.getPQDIPF0Format());
    MSize size =
        tpiUsage.getCustomSize(TPIOEntry::YUV,
                               streamingSize);
    // Not including TPI EIS(div)
    if (mPipeUsage.isScaledDispBuf() && mPipeUsage.isDivOnP2()) {
      size = mPipeUsage.getScaledDisplaySize();
      MY_LOGD("Force size to be scaled size(%dx%d)!", size.w, size.h);
    }
    size = align(size, BUF_ALLOC_ALIGNMENT_BIT);
    mcam::Dataspace color = mPipeUsage.getColorSpace();
    if (isGrallocFormat(fmt)) {
      mTPIBufferPool =
          GraphicBufferPool::create(BUFFER_CLIENT_NAME, "fpipe.tpi", size, fmt,
                                  GraphicBufferPool::USAGE_HW_TEXTURE, color);
    } else {
      mTPIBufferPool =
          ImageBufferPool::create(BUFFER_CLIENT_NAME, "fpipe.tpi", size, fmt,
                                  ImageBufferPool::USAGE_HW, color);
    }
    mTPISharedBufferPool = SharedBufferPool::create(
        BUFFER_CLIENT_NAME, "fpipe.tpi.shared", mTPIBufferPool);

    MY_LOGD("create fpipe.tpi.shared size=(%dx%d) format(%d)",
            size.w, size.h, fmt);
    for (int i = 0; i < mTPICount; ++i) {
      mTPIs[i].setSharedBufferPool(mTPISharedBufferPool);
    }
  }
  if (mPipeUsage.supportTPI(TPIOEntry::YUV_R)) {
    TPIUsage tpiUsage = mPipeUsage.getTPIUsage();
    EImageFormat fmt =
        tpiUsage.getCustomFormat(TPIOEntry::YUV_R,
                                 mPipeUsage.getPQDIPF0Format());
    // TODO(TPI): check TPI record group size
    MSize size =
        tpiUsage.getCustomSize(TPIOEntry::YUV_R,
                               streamingSize_R);
    size = align(size, BUF_ALLOC_ALIGNMENT_BIT);
    mcam::Dataspace color = mPipeUsage.getColorSpace();
    if (isGrallocFormat(fmt)) {
      mTPIBufferPool_r =
          GraphicBufferPool::create(BUFFER_CLIENT_NAME, "fpipe.tpi_r",
                                    size, fmt,
                                    GraphicBufferPool::USAGE_HW_TEXTURE, color);
    } else {
      mTPIBufferPool_r =
          ImageBufferPool::create(BUFFER_CLIENT_NAME, "fpipe.tpi_r", size, fmt,
                                  ImageBufferPool::USAGE_HW, color);
    }
    mTPISharedBufferPool_r = SharedBufferPool::create(
        BUFFER_CLIENT_NAME, "fpipe.tpi_r.shared", mTPIBufferPool_r);
    MY_LOGD("create fpipe.tpi_r.shared size=(%dx%d) format(%d)",
            size.w, size.h, fmt);
    for (int i = 0; i < mTPI2Count; ++i) {
      mTPI2s[i].setSharedBufferPool(mTPISharedBufferPool_r);
    }
  }

  if (mPipeUsage.supportTPI(TPIOEntry::PRE_YUV)) {
    TPIUsage tpiUsage = mPipeUsage.getTPIUsage();
    mcam::Dataspace color = mPipeUsage.getColorSpace();
    EImageFormat fmt =
        tpiUsage.getCustomFormat(TPIOEntry::PRE_YUV,
                                 mPipeUsage.getPQDIPF0Format());

    MSize sizeA = mPipeUsage.getStreamingSize(GID_A);
    MSize sizeB = mPipeUsage.getStreamingSize(GID_B);
    MSize size = tpiUsage.getCustomSize(TPIOEntry::PRE_YUV,
                          MSize(std::max(sizeA.w, sizeB.w),
                                std::max(sizeA.h, sizeB.h)));
    size = align(size, BUF_ALLOC_ALIGNMENT_BIT);
    if (isGrallocFormat(fmt)) {
      mPreTPIBufferPool =
          GraphicBufferPool::create(BUFFER_CLIENT_NAME, "fpipe.pretpi",
                                    size, fmt,
                                    GraphicBufferPool::USAGE_HW_TEXTURE,
                                    color);
    } else {
      mPreTPIBufferPool =
          ImageBufferPool::create(BUFFER_CLIENT_NAME, "fpipe.pretpi",
                                  size, fmt,
                                  ImageBufferPool::USAGE_HW, color);
    }
    mPreTPISharedBufferPool = SharedBufferPool::create(
        BUFFER_CLIENT_NAME, "fpipe.pretpi.shared", mPreTPIBufferPool);

    MY_LOGD("create fpipe.pretpi.shared size=(%dx%d) format(%d)",
            size.w, size.h, fmt);

    TRACE_FUNC("pretpi mPreTPIs.size(%d)", mPreTPIs.size());
    for (TPINode* tpi : mPreTPIs) {
      if (tpi) {
        TRACE_FUNC("pretpi preTPI(%p)->setSharedBufferPool(%p)",
                    tpi, mPreTPISharedBufferPool.get());
        tpi->setSharedBufferPool(mPreTPISharedBufferPool);
      }
    }
  }
}

MBOOL StreamingFeaturePipe::prepareSyncCtrl() {
  TRACE_FUNC_ENTER();
  if (mPipeUsage.supportVMDPNode(SFN_HINT::TWIN) ||
      mPipeUsage.supportWarpNode(SFN_HINT::TWIN)) {
    mTopology.configNodeStreamMap([&](SFPNode* last, IOStreamType stream) {
                            mSyncCtrlMediator.configNodeStreamMap(last, stream);
                            });
    mSyncCtrlMediator.applySyncCtrlSetting();
    if (mDebugSyncCtrl) {
      mSyncCtrlMediator.print();
    }
  }
  TRACE_FUNC_EXIT();
  return MTRUE;
}

std::shared_ptr<IBufferPool> StreamingFeaturePipe::createEISImgPool(
    const char* name,
    MSize size,
    MBOOL scaledDisplay) {
  TRACE_FUNC_ENTER();

  std::shared_ptr<IBufferPool> fullImgPool;
  EImageFormat format;
  if (scaledDisplay) {
    format = mPipeUsage.getScaledDisplayFormat();
  } else if (mPipeUsage.supportTPI(TPIOEntry::YUV) ||
             mPipeUsage.supportTPI(TPIOEntry::YUV_R)) {
    format = mPipeUsage.getPQDIPF0Format();
  } else {
    format = mPipeUsage.getDIPF0Format();
  }
  mcam::Dataspace color = mPipeUsage.getColorSpace();
  bool isUseGrallocHeap = mPipeUsage.supportGraphicBuffer() &&
      (!mPipeUsage.supportWPE() ||
       (mPipeUsage.supportTPI(TPIOEntry::YUV) &&
        mPipeUsage.supportSharedInput()));
  if (isUseGrallocHeap) {
    fullImgPool =
        GraphicBufferPool::create(BUFFER_CLIENT_NAME, name, size, format,
                                  GraphicBufferPool::USAGE_HW_TEXTURE, color);
  } else {
    MBOOL useSingle = NSCam::isHalUfbcFormat(format) ? MFALSE : MTRUE;
    fullImgPool = ImageBufferPool::create(BUFFER_CLIENT_NAME, name, size,
                                          format, ImageBufferPool::USAGE_HW,
                                          color, useSingle);
  }

  MY_LOGD("sensor(%d) size=(%dx%d) format(%d) %s", mSensorIndex, size.w, size.h,
          format,
          isUseGrallocHeap ? "GraphicBuffer" : "ImageBuffer");

  TRACE_FUNC_EXIT();

  return fullImgPool;
}

std::shared_ptr<IBufferPool> StreamingFeaturePipe::createImgPool(
    const char* name,
    MSize size,
    EImageFormat fmt) {
  TRACE_FUNC_ENTER();

  std::shared_ptr<IBufferPool> pool;
  if (mPipeUsage.supportGraphicBuffer()) {
    pool = GraphicBufferPool::create(BUFFER_CLIENT_NAME, name, size, fmt,
                                     GraphicBufferPool::USAGE_HW_TEXTURE);
  } else {
    pool = ImageBufferPool::create(BUFFER_CLIENT_NAME, name, size, fmt,
                                   ImageBufferPool::USAGE_HW);
  }

  TRACE_FUNC_EXIT();
  return pool;
}

std::shared_ptr<IBufferPool> StreamingFeaturePipe::createWarpOutputPool(
    const char* name, MSize size, const EImageFormat format) {
  TRACE_FUNC_ENTER();

  std::shared_ptr<IBufferPool> warpOutputPool;

  mcam::Dataspace color = mPipeUsage.getColorSpace();

  if (mPipeUsage.supportGraphicBuffer() && isGrallocFormat(format)) {
    EImageFormat gbFmt =
        (!mPipeUsage.supportWPE() && mForceGpuRGBA) ? eImgFmt_RGBA8888 : format;
    warpOutputPool =
        GraphicBufferPool::create(BUFFER_CLIENT_NAME, name, size, gbFmt,
                                  GraphicBufferPool::USAGE_HW_RENDER, color);
  } else {
    EImageFormat fmt = format;
    if (isHalUfbcFormat(fmt)) {
      fmt = stripUFBC(fmt);
    }
    warpOutputPool = ImageBufferPool::create(BUFFER_CLIENT_NAME, name, size,
                                      fmt, ImageBufferPool::USAGE_HW, color);
  }

  MY_LOGD("sensor(%d) %s size=(%dx%d) format(%d) %s", mSensorIndex,
          mPipeUsage.supportWPE() ? "WPE" : "GPU", size.w, size.h, format,
          mPipeUsage.supportGraphicBuffer() ? "GraphicBuffer" : "ImageBuffer");

  TRACE_FUNC_EXIT();

  return warpOutputPool;
}

MVOID StreamingFeaturePipe::releaseNodeSetting() {
  TRACE_FUNC_ENTER();
  this->disconnect();
  TRACE_FUNC_EXIT();
}

MVOID StreamingFeaturePipe::releaseSyncSetting() {
  TRACE_FUNC_ENTER();
  mSyncCtrlMediator.uninit();
  TRACE_FUNC_EXIT();
}

MVOID StreamingFeaturePipe::releaseIOCtrl() {
  TRACE_FUNC_ENTER();
  mIOCtrl.uninit();
  TRACE_FUNC_EXIT();
}

MVOID StreamingFeaturePipe::releaseBuffer() {
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  TRACE_FUNC_ENTER();

  mWarpP.setInputBufferPool(NULL);
  mWarpP.setOutputBufferPool(NULL);
  mWarpR.setInputBufferPool(NULL);
  mWarpR.setOutputBufferPool(NULL);

  IBufferPool::destroy(mBokehOutPool);
  IBufferPool::destroy(mWarpOutputPool);
  IBufferPool::destroy(mScaledWarpOutputPool);
  SharedBufferPool::destroy(mWarpInSharedBufferPool);
  SharedBufferPool::destroy(mEisScaleSharedPool);
  SharedBufferPool::destroy(mTPISharedBufferPool);
  SharedBufferPool::destroy(mPreTPISharedBufferPool);
  SharedBufferPool::destroy(mTPISharedBufferPool_r);
  IBufferPool::destroy(mEisFullImgPool);
  IBufferPool::destroy(mEisScaledDisplayPool);
  IBufferPool::destroy(mTPIBufferPool);
  IBufferPool::destroy(mPreTPIBufferPool);
  IBufferPool::destroy(mTPIBufferPool_r);
  IBufferPool::destroy(mTccsoBufferPool);
  IBufferPool::destroy(mTenBitVssBufferPool);
  IBufferPool::destroy(mTenBitThumbnailBufferPool);
  TRACE_FUNC_EXIT();
}

MVOID StreamingFeaturePipe::applyMaskOverride(const RequestPtr& request) {
  TRACE_FUNC_ENTER();
  request->mFeatureMask |= mForceOnMask;
  request->mFeatureMask &= mForceOffMask;
  request->setDumpProp(mDebugDump, mDebugDumpCount,
                       mDebugDumpByRecordNo, mDebugDumpScope,
                       mDebugDumpGroupMask);
  request->setForceIMG3O(mForceIMG3O);
  request->setForceWarpPass(mForceWarpPass);
  request->setForceGpuOut(mForceGpuOut);
  request->setForceGpuRGBA(mForceGpuRGBA);
  request->setForcePrintIO(mForcePrintIO);
  request->setForcePrintTimer(mForcePrintTimer);
  TRACE_FUNC_EXIT();
}

MVOID StreamingFeaturePipe::applyVarMapOverride(const RequestPtr& request) {
  TRACE_FUNC_ENTER();
  (void)(request);
  TRACE_FUNC_EXIT();
}

MVOID StreamingFeaturePipe::prepareFeatureRequest(
    const FeaturePipeParam& param) {
  ++mCounter;
  eAppMode appMode = param.mBasicData.mAppMode;
  if (appMode == APP_VIDEO_RECORD || appMode == APP_VIDEO_STOP) {
    ++mRecordCounter;
  } else if (mRecordCounter) {
    MY_LOGI("Set Record Counter %d=>0. AppMode=%d", mRecordCounter, appMode);
    mRecordCounter = 0;
  }
  this->prepareEISQControl(param);
  TRACE_FUNC("Request=%d, Record=%d, AppMode=%d", mCounter, mRecordCounter,
             appMode);
}

MVOID StreamingFeaturePipe::revertFeatureRequest(
    const FeaturePipeParam& param) {
  --mCounter;
  eAppMode appMode = param.mBasicData.mAppMode;
  if (appMode == APP_VIDEO_RECORD || appMode == APP_VIDEO_STOP) {
    --mRecordCounter;
  } else if (mRecordCounter) {
    MY_LOGI("Set Record Counter %d=>0. AppMode=%d", mRecordCounter, appMode);
    mRecordCounter = 0;
  }
  mEISQControl.revertToLastState();
  TRACE_FUNC("Request=%d, Record=%d, AppMode=%d", mCounter, mRecordCounter,
             appMode);
}

MVOID StreamingFeaturePipe::prepareEISQControl(const FeaturePipeParam& param) {
  EISQActionInfo info;
  info.mAppMode = param.mBasicData.mAppMode;
  info.mRecordCount = mRecordCounter;
  info.mIsAppEIS = HAS_EIS(param.mFeatureMask);
  info.mIsReady =
      existOutBuffer(param.mSFPIO.mGroupOut, IO_TYPE_RECORD);
  mEISQControl.update(info);

  TRACE_FUNC("AppMode=%d, Record=%d, AppEIS=%d, IsRecordBuffer=%d",
             info.mAppMode, info.mRecordCount, info.mIsAppEIS, info.mIsReady);
}

MVOID StreamingFeaturePipe::printRequest(const RequestPtr& request,
                                         const char* prefix) {
  TRACE_FUNC_ENTER();
  PPUtil::AutoLog log(MAKE_PRINTER_DC("prepareIORequest"));
  log.print(
    "%s %s master/slave/slave2(%d/%d/%d) ReqNo(%d), feature=0x%04x(%s), "
    "cycle(%d), fps(n/a)=(%d/%d), ZoomRoi(", (prefix ? prefix : ""),
    request->mLog.getLogStr(), request->getMasterID().u32(),
    request->mSlaveID.u32(), request->mSlaveID2.u32(),
    request->mRequestNo, request->mFeatureMask,
    request->getFeatureMaskName(), request->getNodeCycleTimeMs(),
    request->getNodeFPS(), request->getAppFPS());

  for (const auto& it : request->mSFPIO.mGroupOut) {
    GID gid = toGID(it.first);
    MRectF roi = request->getZoomROI(gid);
    log.print("%s[" MCropF_STR "], ", toStr(gid), MCropF_ARG(roi));
  }

  log.print(", vssFromRec(%d) SFPIO: ", request->isVssFromRecord());
  request->mSFPIO.print(log);
  TRACE_FUNC_EXIT();
}

MVOID StreamingFeaturePipe::printRequestTrace(const RequestPtr& request) {
  TRACE_FUNC_ENTER();
  P2_CAM_TRACE_FMT_BEGIN(TRACE_DEFAULT,
                         "TargetFPS ReqNo:%d cycle:%d NodeFPS:%d AppFPS:%d",
                         request->mRequestNo,
                         request->getNodeCycleTimeMs(),
                         request->getNodeFPS(), request->getAppFPS());
  P2_CAM_TRACE_END(TRACE_DEFAULT);
  TRACE_FUNC_EXIT();
}

MVOID StreamingFeaturePipe::printScenarioLog(const RequestPtr& request) {
  if ( mPipeUsage.useScenarioRecorder() ) {
    P2_CAM_TRACE_CALL(TRACE_ADVANCED);
    auto converter = MappinginfoConverter::createInstance();
    const char* tuningFeatureName =
     converter->factorToString(NSIspTuning::EDim_Feature,
                     request->mP2Pack.getSensorData().mStreamingFeatureHint);
    IMetadata* halMeta = request->getHalMeta(request->mMasterID);
    MINT32 mode = MTK_SENSOR_RGBW_OFF;
    if (halMeta) {
      IMetadata::IEntry entry = halMeta->entryFor(MTK_SENSOR_RGBW_MODE);
      if (!entry.isEmpty()) {
        mode = entry.itemAt(0, Type2Type<MINT32>());
      }
    }
    auto rgbwMode = [&mode]() -> const char* {
      switch (mode) {
        case MTK_SENSOR_RGBW_DUAL:
          return "2RAW";
        case MTK_SENSOR_RGBW_OFF:
        case MTK_SENSOR_RGBW_MERGED:
        default:
          return "OFF";
      }
    }();
    Feature::P2Util::RecorderWrapper::print(halMeta,
                                  request->mP2Pack,
                                  Utils::ULog::MOD_FPIPE_STREAMING,
                                  true,
                                  "trigger feature:%s, RGBW:%s, camera_act:%s",
                                  tuningFeatureName,
                                  rgbwMode,
                                  mRecordCounter ? "CamActRecord"
                                                   : "CamActPrv");
  }
}

MVOID StreamingFeaturePipe::prepareTPIReqInfo(RequestPtr& request) {
  if (mPipeUsage.supportTPIReqInfo()) {
    request->mTPIReqInfo = TPIReqInfo::createTPIRequInfo();
    if (request->mTPIReqInfo == NULL) {
      MY_LOGE("PrepareTPIReqInfo fail!");
    }
  }
}

MVOID StreamingFeaturePipe::prepareIORequest(const RequestPtr& request) {
  P2_CAM_TRACE_CALL(TRACE_ADVANCED);
  TRACE_FUNC_ENTER();

  request->mTimer.startPrepareIO();
  IOReqInfo reqInfo = prepareIOReqInfo(request);
  IOStreamOutMap streamOutMap = prepareStreamOutMap(request);
  request->mIOReqMap = mIOCtrl.prepareReqMap(reqInfo, streamOutMap);
  request->mTimer.stopPrepareIO();
  if (mDebugIOCtrl || request->needPrintIO()) {
    PPUtil::AutoLog log(MAKE_PRINTER_I());
    log.print("sensor(%d) Frame %d IOCtrl done in %d ms\n",
              mSensorIndex, request->mRequestNo,
              request->mTimer.getElapsedPrepareIO());
    streamOutMap.print(log, "StreamOutMap:\n");
    request->mIOReqMap.print(log);
  }

  TRACE_FUNC_EXIT();
}

MVOID StreamingFeaturePipe::prepareSyncCtrlMap(const RequestPtr& request) {
  TRACE_FUNC_ENTER();
  if (mSyncCtrlMediator.isReady() && request != nullptr) {
    MBOOL hasRecord = request->hasRecordOutput();
    mSyncCtrlMediator.genSyncCtrlMap(request->mSyncCtrlMap,
                                        hasRecord);
  }
  TRACE_FUNC_EXIT();
}

IOReqInfo StreamingFeaturePipe::prepareIOReqInfo(const RequestPtr& request) {
  TRACE_FUNC_ENTER();
  IOReqInfo reqInfo;

  const auto& master = request->mMasterID;
  const auto& slave = request->mSlaveID;
  const auto& slave2 = request->mSlaveID2;


  MBOOL divPR = mPipeUsage.supportP2GroupB();
  MBOOL divMS = mPipeUsage.supportMultiPhysical();

  reqInfo.mFrameNo = request->mRequestNo;
  reqInfo.mFeatureMask = request->mFeatureMask,
  reqInfo.mMasterF0Size = request->getGroupInMasterF0();
  reqInfo.mSensorIDs.mMaster = master;
  reqInfo.mSensorIDs.mAll = {master , slave , slave2};

  if (divPR && !divMS) {
    reqInfo.mGroupA = master;
    reqInfo.mGroupB = master;
  } else if (divMS) {
    for (const auto& it : request->mSFPIO.mGroupIn) {
      GID gid = toGID(it.first);
      const PPUtil::SENSOR_ID& sensorID = it.second.mSensor;
      if (gid == GID_A) {
        reqInfo.mGroupA = sensorID;
      } else {
        reqInfo.mGroupB = sensorID;
      }
    }
  }
  TRACE_FUNC_EXIT();
  return reqInfo;
}

size_t add(IOStreamOutMap& outMap, const IOStreamType& type,
           const PPIO& ppio, int idx) {
  size_t count = 0;
  if (ppio && (ppio.mBuffer || ppio.mAppCBHolder)) {
    NextIO next;
    next.mAttr.mOutAttr = ppio.mOutAttr;
    if (ppio.mAppCBHolder) {
      next.mAppCBHolder = ppio.mAppCBHolder;
      next.mBufIdx = idx;
    } else {
      next.mBuffer = makeIIBuffer(ppio.mBuffer);
    }
    outMap.add(type, next);
    ++count;
    TRACE_FUNC("PPIO-->NEXTIO : type(%s), count(%d)"
            "ppio.mAPPCBHolder(%p)[%d], ppio.mBuffer(%p),"
            "next.mAPPCBHolder(%p)[%d], next.mBuffer(%p)",
              type.c_str(), count,
              ppio.mAppCBHolder.get(), idx, ppio.mBuffer,
              next.mAppCBHolder.get(), next.mBufIdx, next.mBuffer.get());
  }
  return count;
}

size_t add(IOStreamOutMap& outMap, const IOStreamType& type,
           const SFPIO::Out sfpOut, MUINT32 sensorID) {
  size_t count = 0;
  int i = 0;
  for (const PPIO& ppio : sfpOut.toPPIOs(sensorID)) {
    count += add(outMap, type, ppio, i++);
  }
  return count;
}

size_t add(IOStreamOutMap& outMap, const IOStreamType& type,
           const std::vector<SFPIO::Out> sfpOuts, MUINT32 sensorID) {
  size_t count = 0;
  for (const SFPIO::Out& out : sfpOuts) {
    count += add(outMap, type, out, sensorID);
  }
  return count;
}

MVOID StreamingFeaturePipe::initTccsoBuf(IOStreamOutMap& outMap) {
  for (auto iter = outMap.begin(); iter != outMap.end(); iter++) {
    if (iter->first == IOStreamType::PREVIEW ||
        iter->first == IOStreamType::RECORD) {
      auto imageBuf = mTccsoBufferPool->requestIIBuffer();
      if (!imageBuf) break;
      auto tccsoImp = std::make_shared<PPUtil::PQDIPTccsoImp>(imageBuf);
      iter->second.front().mTccso = tccsoImp;
    } else if (iter->first == IOStreamType::RECORD_EXT ||
                iter->first == IOStreamType::PREVIEW_EXT) {
      for (auto& io : iter->second) {
        if (io.mAttr.mOutAttr.mOutType == PPUtil::OutType::VSS ||
            io.mAttr.mOutAttr.mOutType == PPUtil::OutType::THUMBNAIL ||
            io.mAttr.mOutAttr.mOutType == PPUtil::OutType::DUMMY_VSS ||
            io.mAttr.mOutAttr.mOutType == PPUtil::OutType::DUMMY_THUMBNAIL) {
          auto imageBuf = mTccsoBufferPool->requestIIBuffer();
          auto tccsoImp = std::make_shared<PPUtil::PQDIPTccsoImp>(imageBuf);
          io.mTccso = tccsoImp;
        }
      }
    }
  }
}

MVOID StreamingFeaturePipe::initTenBitVssBuf(IOStreamOutMap& outMap) {
  for (auto iter = outMap.begin(); iter != outMap.end(); iter++) {
    if (iter->first == IOStreamType::RECORD_EXT ||
                iter->first == IOStreamType::PREVIEW_EXT) {
      for (auto& io : iter->second) {
        if (io.mAttr.mOutAttr.mOutType == PPUtil::OutType::DUMMY_VSS) {
          io.mBuffer = mTenBitVssBufferPool->requestIIBuffer();
          io.mBuffer->setExtParam(io.mAttr.mOutAttr.mScale);
          continue;
        }
        if (io.mAttr.mOutAttr.mOutType == PPUtil::OutType::DUMMY_THUMBNAIL) {
          io.mBuffer = mTenBitThumbnailBufferPool->requestIIBuffer();
          io.mBuffer->setExtParam(io.mAttr.mOutAttr.mScale);
          continue;
        }
      }
    }
  }
}

IOStreamOutMap
StreamingFeaturePipe::prepareStreamOutMap(const RequestPtr& request) {
  TRACE_FUNC_ENTER();
  IOStreamOutMap outMap;
  MBOOL divPR = mPipeUsage.supportP2GroupB();
  MBOOL divMS = mPipeUsage.supportMultiPhysical();
  if (divPR) {
    for (const auto& it : request->mSFPIO.mGroupOut) {
      MUINT32 sensorID;
      const auto& out = it.second;
      MBOOL isGroupA = (it.first == SFPIO::GroupID::OUT_A);
      IOStreamType preview, record, extra, fd, phy, img3o;

      if (isGroupA || !divMS) {
        preview = IOStreamType::PREVIEW;
        record = IOStreamType::RECORD;
        extra = isGroupA ? IOStreamType::PREVIEW_EXT
                                    : IOStreamType::RECORD_EXT;
        fd = IOStreamType::FD;
        img3o = IOStreamType::IMG3O;
        phy = IOStreamType::PHYSICAL;
        sensorID = request->mMasterID.u32();
      } else {
        preview = IOStreamType::PREVIEW_2;
        record = IOStreamType::RECORD_2;
        extra = IOStreamType::PREVIEW_2_EXT;
        fd = IOStreamType::FD_2;
        img3o = IOStreamType::IMG3O_2;
        phy = IOStreamType::PHYSICAL_2;
        sensorID = request->mMasterID.u32();
      }
      auto inID = isGroupA ? SFPIO::GroupID::IN_A : SFPIO::GroupID::IN_B;
      sensorID = (divMS && request->mSFPIO.mGroupIn.count(inID)) ?
                  request->mSFPIO.mGroupIn.at(inID).mSensor.u32()
                  : request->mMasterID.u32();
      add(outMap, preview, out.mDisplay, sensorID);
      add(outMap, record, out.mRecord, sensorID);
      add(outMap, fd, out.mFD, sensorID);
      add(outMap, phy, out.mPhysical, sensorID);
      add(outMap, IOStreamType::APP_DEPTH, out.mAppDepth, sensorID);
      add(outMap, extra, out.mExtra, sensorID);

      if (mPipeUsage.supportHdr10() && mTccsoBufferPool) {
        if (mTenBitVssBufferPool && mPipeUsage.supportVssToneMapping()) {
          initTenBitVssBuf(outMap);
        }
        initTccsoBuf(outMap);
      }
    }
  } else {
    for (const auto& it : request->mSFPIO.mGroupOut) {
      MUINT32 sensorID = request->mMasterID.u32();
      const auto& out = it.second;
      MBOOL isGroupA = (it.first == SFPIO::GroupID::OUT_A);
      IOStreamType extra = isGroupA ? IOStreamType::PREVIEW_EXT
                                    : IOStreamType::RECORD_EXT;

      add(outMap, IOStreamType::PREVIEW, out.mDisplay, sensorID);
      add(outMap, IOStreamType::RECORD, out.mRecord, sensorID);
      add(outMap, IOStreamType::PHYSICAL, out.mPhysical, sensorID);
      if (request->isVssFromRecord() || mPipeUsage.supportEarlyVSS()) {
        auto vssStreamType = mPipeUsage.supportEarlyVSS() ?
                        IOStreamType::EARLY_VSS :
                        IOStreamType::RECORD_EXT;
        for (const auto& exOut : out.mExtra) {
          add(outMap, (exOut.getType(sensorID) == PPUtil::OutType::VSS
                      || exOut.getType(sensorID) == PPUtil::OutType::DUMMY_VSS)
                       ? vssStreamType : extra, exOut, sensorID);
        }
      } else {
        add(outMap, extra, out.mExtra, sensorID);
      }
      add(outMap, IOStreamType::FD, out.mFD, sensorID);
      add(outMap, IOStreamType::IMG3O, out.mImg3o, sensorID);
      add(outMap, IOStreamType::APP_DEPTH, out.mAppDepth, sensorID);

      if (mPipeUsage.supportHdr10() && mTccsoBufferPool) {
        if (mTenBitVssBufferPool && mPipeUsage.supportVssToneMapping()) {
          initTenBitVssBuf(outMap);
        }
        initTccsoBuf(outMap);
      }
    }
  }

  TRACE_FUNC_EXIT();
  return outMap;
}


MVOID StreamingFeaturePipe::fetchMetaAndBuffer(RequestPtr& request) {
  TRACE_FUNC_ENTER();
  #pragma push_macro("FETCHINPUT")
  #define FETCHINPUT(holder, str)                                 \
          holder->doAcquire();                                    \
          sfpin.fetchSuccess &= !holder->isFetchError();          \
          TRACE_FUNC("Parse Holder (%s,%p,%d)", str, holder.get(),   \
                                    holder->isFetchError());      \
  // ONLY DO Acquire here
  for (auto& it : request->mSFPIO.mSensorIn) {
    auto& sfpin = it.second;
    auto cbHalMetaHolder = sfpin.mHalIn;
    if (cbHalMetaHolder) {
      FETCHINPUT(cbHalMetaHolder, "mHalIn");
    } else {
      MY_LOGF("HalIn CBMetaHolder is nullptr!! sID(%d)", it.first.u32());
    }
    auto cbP1AppMetaHolder = sfpin.mP1App;
    if (cbP1AppMetaHolder) {
      FETCHINPUT(cbP1AppMetaHolder, "mP1App");
    } else {
      MY_LOGF("P1App CBMetaHolder is nullptr!! sID(%d)", it.first.u32());
    }

    if (sfpin.mYUV1.mCBHolder) {
      FETCHINPUT(sfpin.mYUV1.mCBHolder, "mYUV1");
    }

    if (sfpin.mYUV2.mCBHolder) {
      FETCHINPUT(sfpin.mYUV2.mCBHolder, "mYUV2");
    }

    if (sfpin.mYUV3.mCBHolder) {
      FETCHINPUT(sfpin.mYUV3.mCBHolder, "mYUV3");
    }

    if (sfpin.mYUV4.mCBHolder) {
      FETCHINPUT(sfpin.mYUV4.mCBHolder, "mYUV4");
    }

    if (sfpin.mExtME_curr.mCBHolder) {
      FETCHINPUT(sfpin.mExtME_curr.mCBHolder, "mExtME_curr");
    }

    if (sfpin.mExtME_prev.mCBHolder) {
      FETCHINPUT(sfpin.mExtME_prev.mCBHolder, "mExtME_prev");
    }

    if (sfpin.mP1STT.mCBHolder) {
      FETCHINPUT(sfpin.mP1STT.mCBHolder, "mP1STT");
    }

    if (sfpin.mME_curr.mCBHolder) {
      FETCHINPUT(sfpin.mME_curr.mCBHolder, "mME_curr");
    }

    if (sfpin.mME_prev.mCBHolder) {
      FETCHINPUT(sfpin.mME_prev.mCBHolder, "mME_prev");
    }

    if (sfpin.mFE.mCBHolder) {
      FETCHINPUT(sfpin.mFE.mCBHolder, "mFE");
    }

    if (sfpin.mDepth.mCBHolder) {
      FETCHINPUT(sfpin.mDepth.mCBHolder, "mDepth");
    }
  }
  #pragma pop_macro("FETCHINPUT")
  TRACE_FUNC_EXIT();
}

MVOID StreamingFeaturePipe::parseSFPIn(RequestPtr& request) {
  TRACE_FUNC_ENTER();
  auto& in = request->mSFPIn;
  for (const auto& it : request->mSFPIO.mGroupIn) {
    GID gid = toGID(it.first);
    const SFPIO::InGroup& sfpin = it.second;
    P2GIn& group = (it.first == SFPIO::GroupID::IN_A) ? in.mGroupA :
                  (it.first == SFPIO::GroupID::IN_B) ? in.mGroupB : in.mGroupC;
    const SFPIO::P1Data& p1Data = request->getP1Data(sfpin.mSensor);
    group.mP1TS = p1Data.mP1TSInfo.mTS;
    group.mP1FrameStartTS = p1Data.mP1TSInfo.mFrameStartTS;
    group.mISO = p1Data.mISO;
    const auto& sensorData =
        request->mP2Pack.getSensorData(sfpin.mSensor.u32());

    group.mSensorID = sfpin.mSensor;
    if (group.mSensorID == request->mMasterID) {
      request->mMasterGroupID = it.first;
    }
    group.mAppInMeta = sfpin.mAppIn;
    auto cbHalMetaHolder = sfpin.mHalIn;
    if (cbHalMetaHolder) {
      group.mHalInMeta = cbHalMetaHolder->mMetadataPtr;
    }

    if (sfpin.mF0.mCBHolder) {
      group.mInF0s = P2G::GImg::make(sfpin.mF0.mCBHolder->mImageBufferPtrs);
      group.mInF0Clip = sfpin.mF0.mTGClip.toMRect();
    }

    if (sfpin.mF1.mCBHolder) {
      group.mInF1s = P2G::GImg::make(sfpin.mF1.mCBHolder->mImageBufferPtrs);
      group.mInF1Clip = sfpin.mF1.mTGClip.toMRect();
    }

    if (sfpin.mExF0.mCBHolder) {
      if (sfpin.mExF0.mCBHolder->mImageBufferPtrs.size() > 0) {
        group.mInExF0 =
            P2G::GImg::make(sfpin.mExF0.mCBHolder->mImageBufferPtrs[0]);
        group.mInExF0Clip = sfpin.mExF0.mTGClip.toMRect();
      }
    }

    if (sfpin.mExF1.mCBHolder) {
      if (sfpin.mExF1.mCBHolder->mImageBufferPtrs.size() > 0) {
        group.mInExF1 =
            P2G::GImg::make(sfpin.mExF1.mCBHolder->mImageBufferPtrs[0]);
        group.mInExF1Clip = sfpin.mExF1.mTGClip.toMRect();
      }
    }

    if (sfpin.mExtME_curr.mCBHolder) {
      if (sfpin.mExtME_curr.mCBHolder->mImageBufferPtrs.size() > 0) {
        group.mInExME_CURR =
            P2G::GImg::make(sfpin.mExtME_curr.mCBHolder->mImageBufferPtrs[0]);
      }
    }

    if (sfpin.mExtME_prev.mCBHolder) {
      if (sfpin.mExtME_prev.mCBHolder->mImageBufferPtrs.size() > 0) {
        group.mInExME_PREV =
            P2G::GImg::make(sfpin.mExtME_prev.mCBHolder->mImageBufferPtrs[0]);
      }
    }

    if (sfpin.mP1STT.mCBHolder) {
      group.mInP1STTs =
            P2G::GImg::make(sfpin.mP1STT.mCBHolder->mImageBufferPtrs);
    }

    if (sfpin.mME_curr.mCBHolder) {
      group.mInME_CURRs =
            P2G::GImg::make(sfpin.mME_curr.mCBHolder->mImageBufferPtrs);
    }

    if (sfpin.mME_prev.mCBHolder) {
      group.mInME_PREVs =
            P2G::GImg::make(sfpin.mME_prev.mCBHolder->mImageBufferPtrs);
    }

    group.mValid = (group.mInF0s.size() || group.mInExF0);
    group.mTGClip = sfpin.mF0.mTGClip;
    group.mTGClipOut = sfpin.mF0.getSize();
  }
  for (const auto& it : request->mSFPIO.mGroupOut) {
    GID gid = toGID(it.first);
    const SFPIO::OutGroup& sfpout = it.second;
    P2GIn* group = nullptr;
    if (gid == GID_A && in.mGroupA.mValid) {
      group = &in.mGroupA;
    } else if (gid == GID_B && in.mGroupB.mValid) {
      group = &in.mGroupB;
    } else {
      group = in.mGroupA.mValid ? &in.mGroupA :
              in.mGroupB.mValid ? &in.mGroupB : &in.mGroupC;
    }
    if (sfpout.mAppOut && group) group->mAppOutMeta = sfpout.mAppOut;
    if (sfpout.mHalOut && group) group->mHalOutMeta = sfpout.mHalOut;
  }

  TRACE_FUNC_EXIT();
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
