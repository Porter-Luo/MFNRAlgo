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

#include "featurePipe/streaming/P2SMNode.h"

#include <memory>
#include <vector>
#include <algorithm>

#define PIPE_CLASS_TAG "P2SMNode"
#define PIPE_TRACE TRACE_P2SM_NODE
#include "featurePipe/core/include/PipeLog.h"
#include "mtkcam-core/feature/smvr/SMVRData.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_STREAMING_P2SM);

#define DRV_USR_NAME ::EIGHTCC((mGroupID == GID_A) ? "P2SM-A" : "P2SM-B")
#define MAX_INFLIGHT_REQUESTS 0

using NSCam::NSCamFeature::NSFeaturePipe::P2G::GImg;
using NSCam::Feature::SMVR::SMVRResult;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

P2SMNode::P2SMNode(const char* name, GID gid)
    : CamNodeULogHandler(Utils::ULog::MOD_STREAMING_P2SM),
      StreamingFeatureNode(name),
      mUser(gid == GID_A ? "P2SM-A" : "P2SM-B") {
  TRACE_FUNC_ENTER();
  initGroup(gid);
  TRACE_FUNC_EXIT();
}

P2SMNode::~P2SMNode() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

MVOID P2SMNode::flush() {
    TRACE_FUNC_ENTER();
    MY_LOGI("flush %zu data from SMVR queue", mSubQueue.size());
    while (mSubQueue.size()) {
        mSubQueue.pop();
    }
    TRACE_FUNC_EXIT();
}

MBOOL P2SMNode::onInit() {
  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "P2SM:onInit");
  TRACE_FUNC_ENTER();
  StreamingFeatureNode::onInit();
  this->addDataQueue(&mRequests);
  this->addDataQueue(&mWorkingDatas, IDataQueue::kWorkingDataQueue);
  MY_LOGD("smvrB: 111: p2gmgr(%p), oneNode(%d)", mP2GMgr.get(), mOneNodeMode);
  if (mPipeUsage.supportInlineEIS()) {
    this->addDataQueue(&mWarpDatas);
    mIsRecordGroup = (mGroupID == GID_B);
  }

  if (mP2GMgr) {
    mOneNodeMode = (mP2GMgr->getNumPhase() == 1);
    mMainLoopData = mP2GMgr->makeInitLoopData();
    mRecordLoopData = mP2GMgr->makeInitLoopData();
    MY_LOGD("smvrB: 222: p2gmgr(%p), oneNode(%d), numPhase(%d)",
        mP2GMgr.get(), mOneNodeMode, mP2GMgr->getNumPhase());
  }
  initImgStream();

  TRACE_FUNC_EXIT();
  P2_CAM_TRACE_END(TRACE_DEFAULT);
  return (mP2GMgr != NULL);
}

MBOOL P2SMNode::onUninit() {
  TRACE_FUNC_ENTER();
  MY_LOGI("SMVR Q=%zu", mSubQueue.size());
  mMainLoopData = NULL;
  mRecordLoopData = NULL;
  uninitImgStream();
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL P2SMNode::onNodeStart() {
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  TRACE_FUNC_ENTER();

  mP2GMgr->allocate(P2G::IP2GMgr::OUT_BUFFER);
  mP2GMgr->allocate(P2G::IP2GMgr::WORK_BUFFER);

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL P2SMNode::onNodeStop() {
  TRACE_FUNC_ENTER();
  this->waitImgStreamBaseDone();

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL P2SMNode::onData(DataID id, const RequestPtr& request) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC("Frame %d: %s arrived", data.mRequest->mRequestNo, ID2Name(id));
  MBOOL ret = MFALSE;

  if (id == ID_ROOT_TO_P2G) {
    mRequests.enque(request, request->mRequestNo);
    ret = MTRUE;
  }

  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL P2SMNode::onData(DataID id, const WarpData& warpData) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC("Frame %d: %s arrived", warpData.mRequest->mRequestNo,
    ID2Name(id));
  MBOOL ret = MFALSE;

  if (id == ID_EIS_TO_P2G) {
    mWarpDatas.enque(warpData, warpData.getID());
    ret = MTRUE;
  }

  TRACE_FUNC_EXIT();
  return ret;
}

IODemand P2SMNode::queryIODemand(const IOReqInfo& reqInfo,
                                const IODemandHint& hint) {
  (void)reqInfo;
  (void)hint;
  return IODemand(true);
}

MBOOL P2SMNode::queryHasHWAbility() const {
  return MTRUE;
}

void P2SMNode::processEnque(uint32_t index) {
  RequestPtr& request = mRequests[index];
  P2GIn& p2gIn = request->getP2gIn(mGroupID);

  request->mTimer.startP2SM();
  markNodeEnter(request);

  if (p2gIn.isValid()) {
    CTM_NODE_SERIAL_POST(processP2SM, index);
  } else {
    CTM_NODE_SERIAL_POST(handleBypass, index);
  }
}

MVOID P2SMNode::initImgStream() {
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  TRACE_FUNC_ENTER();
  MY_LOGI("+");
  mImgStream = NSImgStream::IImgStream::createInstance(DRV_USR_NAME);
  NSImgStream::ImgInitParam initParam;
  MSize streamingSize = mPipeUsage.getStreamingSize(mGroupID);
  initParam.mBatchNum = mPipeUsage.getSMVRSpeed();
  initParam.mMaxFps = mPipeUsage.getReqFPS();
  initParam.mMaxInOutWidth = streamingSize.w;
  initParam.mMaxInOutHeight = streamingSize.h;
  initParam.mPriority = NSImgStream::IMG_PRIORITY::IMG_PRIORITY_PREVIEW;
  initParam.mMaxNumOfInflightRequests = MAX_INFLIGHT_REQUESTS;
  mImgStream->init(initParam);
  MY_LOGI("-");
  TRACE_FUNC_EXIT();
}

MVOID P2SMNode::uninitImgStream() {
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  TRACE_FUNC_ENTER();
  if (mImgStream) {
    mImgStream->uninit();
    mImgStream = NULL;
  }
  TRACE_FUNC_EXIT();
}

MVOID P2SMNode::handleBypass(uint32_t index) {
  RequestPtr& request = mRequests[index];
  P2GIn& p2gIn = request->getP2gIn(mGroupID);

  P2GRes res, dipRes;
  EnqueData data(request);
  IOReq ioReq = request->popIOReq(this);

  NextIDList nextIDs = ioReq.popNextID();
  dipRes.mOut = std::make_shared<P2GOut>();
  prepareHandleDataInfo(nextIDs, dipRes.mOut->mHandleDataInfo);
  if (p2gIn.mGroupSync.mNotify) {
    p2gIn.mGroupSync.mNotify->notifyAll();
  }
  if (!mOneNodeMode) {
    handleData(ID_P2G_TO_ME, P2GResData(res, request));
    handleData(ID_P2G_TO_DS, P2GResData(res, request));
    handleData(ID_P2G_TO_DIP, P2GResData(dipRes, request));
  }
  data.mP2GRes = dipRes;
  initReqRefCnt(request->mRequestNo);
  handleResultData(request, data);
}

MVOID P2SMNode::setWorkingData(uint32_t index) {
  auto& workData = mWorkingDatas[index];
  auto& request = mRequests[index];

  workData.mEnqueData.mRequest = request;
  workData.mEnqueData.mP2GRes = P2GRes();
  workData.mEnqueData.mDumpInfo = createDumpInfo(request);
  workData.mRunCtrl = P2G::RunCtrl(mUser, workData.mEnqueData.mDumpInfo);
  workData.mRunCtrl.mTaskQueue = mSerialQ;
}

MBOOL P2SMNode::processP2SM(uint32_t index) {
  P2_CAM_TRACE_REQ(TRACE_DEFAULT, mRequests[index]);

  RequestPtr& request = mRequests[index];
  P2GIn& p2gIn = request->getP2gIn(mGroupID);

  WarpImgGroup warpImgGroup;
  if (mPipeUsage.supportInlineEIS()) {
    warpImgGroup = mWarpDatas[index].mData;
    prepareWarpmap(p2gIn, warpImgGroup);
  }
  setWorkingData(index);

  TRACE_FUNC_ENTER();
  std::shared_ptr<MainData> mainData = std::make_shared<MainData>();
  std::vector<P2G::IO> groupIO;
  NextInfos nextInfos;
  P2G::PathTable pathTable;
  P2GRes meRes, dsRes, dipRes;
  P2GRes& P2SMRes = mWorkingDatas[index].mEnqueData.mP2GRes;
  auto& data = mWorkingDatas[index].mEnqueData;
  InputInfo inInfo = extractInputInfo(request, p2gIn, warpImgGroup);

  IOReq ioReq = request->popIOReq(this);
  IPQInfo_const pqInfo = nullptr;

  LazyImg inF0 = getFirst(p2gIn.mInF0s);
  if (inF0) pqInfo = inF0->toPPIO().getPQInfo();

  nextInfos = requestNextInfos(request, ioReq, p2gIn, inInfo, pqInfo);
  P2SMOuts smOuts;
  getP2SMOuts(request, ioReq, smOuts);
  prepareMainData(request, p2gIn, mainData, data, smOuts);
  prepareGroupIO(request, p2gIn, inInfo, mainData, nextInfos, data, smOuts,
    pqInfo, groupIO);
  updateSMVRResult(request, data);
  MY_S_LOGD(request->mLog,
            "#req=%d, #out=%d isRec=%d #drop=%d #Q=%zu crop=(%fx%f)@(%f,%f)",
            mainData->mReqCount, data.mRecordRunCount, mainData->mIsRecord,
            data.mDropCount, mSubQueue.size(), mainData->mRecordCrop.s.w,
            mainData->mRecordCrop.s.h, mainData->mRecordCrop.p.x,
            mainData->mRecordCrop.p.y);

  {
    P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "P2SM-calcPath");
    pathTable = mP2GMgr->calcPath(groupIO);
    P2_CAM_TRACE_END(TRACE_DEFAULT);
  }

  if (request->needPrintIO()) {
    printQ(request->mLog, groupIO);
    printQ(request->mLog, pathTable);
  }

  size_t phase = pathTable.mPaths.size();
  if (mOneNodeMode && phase == 1) {
    P2SMRes.mPath = pathTable.mPaths[0];
    P2SMRes.mOut = std::make_shared<P2GOut>();
    P2SMRes.mOut->mFull = refineFull(request, inInfo, nextInfos.mFull);
    P2SMRes.mOut->mHandleDataInfo = nextInfos.mHandleDataInfo;
  } else if (phase == 4) {
    P2SMRes.mPath = pathTable.mPaths[0];
    meRes.mPath = pathTable.mPaths[1];
    dsRes.mPath = pathTable.mPaths[2];
    dipRes.mPath = pathTable.mPaths[3];
    dipRes.mOut = std::make_shared<P2GOut>();
    dipRes.mOut->mFull = refineFull(request, inInfo, nextInfos.mFull);
    dipRes.mOut->mHandleDataInfo = nextInfos.mHandleDataInfo;
  } else {
    MY_LOGF("invalid phase number(%zu) oneNodeMode(%d)", phase, mOneNodeMode);
  }

  if (!mOneNodeMode) {
    handleData(ID_P2G_TO_ME, P2GResData(meRes, request));
    handleData(ID_P2G_TO_DS, P2GResData(dsRes, request));
    handleData(ID_P2G_TO_DIP, P2GResData(dipRes, request));
  }

  runP2(index);

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL P2SMNode::prepareMainData(const RequestPtr& request,
               const P2GIn &p2gIn,
               const std::shared_ptr<P2SMNode::MainData>& mainData,
               P2SMEnqueData& data,
               P2SMOuts& smOuts) {
  TRACE_FUNC_ENTER();
  SENSOR_ID sensorID = request->mMasterID;
  mainData->mReqCount = request->getVar<MUINT32>(SFP_VAR::SMVR_REQ_COUNT, 0);
  mainData->mIsRecord = request->mP2Pack.getFrameData().mIsRecording;
  mainData->mRecordCrop = smOuts.getRecordCrop();
  mainData->mTimestampCode = mainData->mReqCount;

  prepareDrop(request, p2gIn, data, mainData, smOuts);

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID P2SMNode::prepareGroupIO(const RequestPtr& request,
                const P2GIn& p2gIn,
                const InputInfo& inInfo,
                const std::shared_ptr<MainData>& mainData,
                const NextInfos& nexts,
                P2SMEnqueData &data,
                P2SMOuts& smOuts,
                IPQInfo_const pqInfo,
                std::vector<P2G::IO>& groupIO) {
  TRACE_FUNC_ENTER();

  prepareMainRun(request, p2gIn, inInfo, mainData, nexts, smOuts,
    pqInfo, groupIO);
  prepareRecordRun(request, p2gIn, inInfo, mainData, data, smOuts,
    pqInfo, groupIO);

  TRACE_FUNC_EXIT();
}

MVOID P2SMNode::prepareMainRun(const RequestPtr& request,
                const P2GIn& p2gIn,
                const InputInfo& inInfo,
                const std::shared_ptr<MainData>& mainData,
                const NextInfos& nexts,
                P2SMOuts& smOuts,
                IPQInfo_const pqInfo,
                std::vector<P2G::IO>& groupIO) {
  TRACE_FUNC_ENTER();

  P2G::IO io = makeIO(request, p2gIn, inInfo, mainData, smOuts,
    pqInfo, mMainLoopData, 0);
  fillMainOut(request, inInfo, nexts, smOuts, pqInfo, io.mOut);
  groupIO.push_back(io);

  TRACE_FUNC_EXIT();
}

MVOID P2SMNode::prepareRecordRun(const RequestPtr& request,
                const P2GIn& p2gIn,
                const InputInfo& inInfo,
                const std::shared_ptr<MainData>& mainData,
                P2SMEnqueData& data,
                P2SMOuts &smOuts,
                IPQInfo_const pqInfo,
                std::vector<P2G::IO>& groupIO) {
  TRACE_FUNC_ENTER();

  size_t subRun = mPipeUsage.getSMVRSpeed();
  MBOOL optimize = MTRUE && mSubQueue.empty();

  for (unsigned i = 0; i < mainData->mReqCount; ++i) {
    mSubQueue.emplace(SubData(mainData,
          get(p2gIn.mInF0s, i), get(p2gIn.mInF1s, i),
          get(p2gIn.mInME_CURRs, i), get(p2gIn.mInP1STTs, i),
          get(p2gIn.mInME_PREVs, i)) );
  }
  subRun = std::min(
             std::min(smOuts.mRecord.size(), mSubQueue.size()),
             subRun);

  groupIO.reserve((optimize ? 0 : 1) + subRun);
  NextIOList::iterator it = smOuts.mRecord.begin();
  for (unsigned i = 0;
      (i < subRun) && (it != smOuts.mRecord.end()); ++i, ++it) {
    if (i == 0 && optimize) {
      fillRecordOut(request, inInfo, *it, pqInfo, groupIO[0].mOut);
      mRecordLoopData = mMainLoopData;
    } else {
      P2G::IO io = makeIO(request, p2gIn, inInfo, mainData, smOuts,
        pqInfo, mRecordLoopData, i);
      fillRecordOut(request, inInfo, *it, pqInfo, io.mOut);
      groupIO.push_back(io);
    }
    if (!mSubQueue.empty())
      mSubQueue.pop();
    ++data.mRecordRunCount;
  }

  if (subRun && mSubQueue.empty()) {
    mMainLoopData = mRecordLoopData;
  }
  TRACE_FUNC_EXIT();
}

MBOOL P2SMNode::prepareDrop(const RequestPtr& request,
                 const P2GIn& p2gIn,
                 P2SMEnqueData& data,
                 const std::shared_ptr<MainData>& mainData,
                 const P2SMOuts &smOuts) {
  TRACE_FUNC_ENTER();

  MBOOL isOutsMoreThanIns = smOuts.mRecord.size() > p2gIn.mInF0s.size();
  MBOOL isBatchCntMatched = (p2gIn.mInF0s.size() == p2gIn.mInF1s.size()) &&
                            (p2gIn.mInF0s.size() == p2gIn.mInME_CURRs.size());
  if (mainData != NULL && !isBatchCntMatched && isOutsMoreThanIns) {
    if (!mSubQueue.empty()) {
      data.mDropCount += mSubQueue.size();
      flush();
    }
    if (mainData->mReqCount != 0) {
      MY_S_LOGW(request->mLog,
                "SMVR mark drop but reqCount(%d) != 0, force drop",
                mainData->mReqCount);
      data.mDropCount += mainData->mReqCount;
      mainData->mReqCount = 0;
    }
  }
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID P2SMNode::runP2(uint32_t index) {
  TRACE_FUNC_ENTER();
  auto& request = mRequests[index];
  auto& data = mWorkingDatas[index].mEnqueData;
  auto& path = data.mP2GRes.mPath;
  auto& runCtrl = mWorkingDatas[index].mRunCtrl;

  runCtrl.mFunc_ImgStreamAsync =
    [&, this](const std::shared_ptr<NSImgStream::ImgParams>& params,
              const P2G::RunInfo& runInfo) {
    incReqRefCnt(request->mRequestNo);
    EnqueData enData = data;
    enData.mHwEnqPackCnt = runInfo.mEnqPackCnt.mImgStrm;
    enData.mIsLastPack = runInfo.mIsLastPack;
    this->enqueFeatureStream(params, data);
    runInfo.notifyEnque();
  };

  runCtrl.mFunc_ImgStreamBlocking =
    [&, this](const std::shared_ptr<NSImgStream::ImgParams>& params,
              const P2G::RunInfo& runInfo) {
    EnqueData enData = data;
    enData.mNotifyCB = std::make_shared<WaitNotifyCB>();
    enData.mHwEnqPackCnt = runInfo.mEnqPackCnt.mImgStrm;
    enData.mIsLastPack = runInfo.mIsLastPack;
    this->enqueFeatureStream(params, enData);
    enData.mNotifyCB->wait();
  };

  runCtrl.mFunc_OverrideISPHal = [&, this](const P2G::ISPParams& params,
                                           const P2G::RunInfo& runInfo) {
    request->mTimer.startP2SMTuning();
    mP2GMgr->callISPHal(params, runInfo);
    request->mTimer.stopP2SMTuning();
  };

  runCtrl.mFunc_OverrideFWMVP = [&, this](const P2G::FWMVPParams& params,
                                          const P2G::RunInfo& runInfo) {
    mP2GMgr->callFWMVP(params, runInfo);
  };

  runCtrl.mFunc_OverrideWMR = [&, this](const P2G::WMRParams& params,
                                        const P2G::RunInfo& runInfo) {
    mP2GMgr->callWMR(params, runInfo);
  };

  runCtrl.mFunc_OverrideGyro = [&, this](const P2G::GyroParams& params,
                                        const P2G::RunInfo& runInfo) {
    mP2GMgr->callGyro(params, runInfo);
  };

  runCtrl.mFunc_RequestInitRef =
    [&, this]() {
      initReqRefCnt(request->mRequestNo);
    };

  runCtrl.mFunc_RequestIncRef =
    [&, this]() {
      incReqRefCnt(request->mRequestNo);
    };

  runCtrl.mFunc_RequestDecRef =
    [&, this]() {
      handleResultData(request, data);
    };

  P2G::run(path, mP2GMgr, runCtrl);

  TRACE_FUNC_EXIT();
}

BasicImg P2SMNode::refineFull(const RequestPtr& request,
                             const InputInfo& inInfo,
                             const NextInfo& fullInfo) const {
  BasicImg img = fullInfo.mBasic;
  if (img.isValid() && fullInfo.mLazy
      && (P2G::getImgSize(fullInfo.mLazy) != inInfo.mP2Size)) {
    MSize newS = P2G::getImgSize(fullInfo.mLazy);
    MRectF newC = fullInfo.mLazy->getCrop();
    MY_LOGD_IF(request->mLog.getLogLevel(),
            "refine full, new lazy(" MSize_STR ") crop(" MCropF_STR
            " orig target(" MSize_STR ")",
            MSize_ARG(newS), MCropF_ARG(newC),
            MSize_ARG(inInfo.mP2Size));
    img.accumulate("P2SMFullRefine", request->mLog, inInfo.mP2Size, newC, newS);
  }
  return img;
}

MRectF P2SMNode::applyTrans(const char* name,
                           const RequestPtr& request,
                           const P2G::DomainTransform tran,
                           const MRectF& origCrop,
                           const MSize& inSize) const {
  MRectF out = origCrop;
  if (tran.hasAccumulation()) {
    out = tran.applyTo(origCrop);
    P2G::DomainTransform::refineBoundaryF(name, MSizeF(inSize), out,
                                          request->needPrintIO());
  }
  return out;
}

P2SMNode::InputInfo
P2SMNode::extractInputInfo(const RequestPtr& request,
                          const P2GIn& p2gIn,
                          const WarpImgGroup& warpImgGroup) const {
  InputInfo inInfo;
  LazyImg inF0 = getFirst(p2gIn.mInF0s);
  MSize inSize = inF0 ? inF0->getImgSize() : MSize();
  P2G::DomainTransform inTrans;  // TODO(MTK): preTPI may change it
  inInfo.mP2Size = mP2GMgr->getP2F0Size(p2gIn.mSensorID);
  inInfo.mWarpCrop = warpImgGroup.mWarpImgF0.mInputCrop;
  inInfo.mP2Trans =
      mP2GMgr->getP2F0Trans(p2gIn.mSensorID,
                            inSize,
                            inInfo.mWarpCrop,
                            inTrans,
                            MRectF(),
                            MRectF(),
                            request->mLog);
  inInfo.mSensorClip = SensorClipInfo(p2gIn.mSensorID, p2gIn.mTGClip);
  if (inInfo.mWarpCrop.s.size()) {
    inInfo.mSensorClip.accumulate("p2in", request->mLog,
                                  inSize, inInfo.mWarpCrop);
  }
  return inInfo;
}

P2SMNode::NextInfos P2SMNode::requestNextInfos(const RequestPtr& request,
                                             IOReq& ioReq,
                                             const P2GIn& p2gIn,
                                             const InputInfo& inInfo,
                                             IPQInfo_const pqInfo) {
  TRACE_FUNC_ENTER();
  NextInfos nextInfos;
  NextIOList nextIOList = ioReq.popNext();
  NextIDList nextIDs = ioReq.popNextID();
  prepareHandleDataInfo(nextIDs, nextInfos.mHandleDataInfo);
  for (const auto& nextIO : nextIOList) {
    MY_LOGD("NextIO: node(%s)/Stream(%s)/ID(%s)",
                  toName(nextIO.mUser), nextIO.mStream.c_str(),
                  toName(nextIO.mNextID));
    ImgBuffer fullBuffer, nextBuffer;
    NextInfo next;
    requestNextReq(request, ioReq, fullBuffer, nextBuffer, nextIO);
    if (!(nextInfos.mFull.mLazy)) {
      nextInfos.mFull = prepareFull(request, p2gIn, inInfo, fullBuffer, pqInfo);
    }
    next = prepareNext(request, p2gIn, inInfo, nextBuffer, nextIO, pqInfo);
    nextInfos.mHandleDataInfo.add(nextIO.mNextID, nextIO, next.mBasic);
    if (next.mLazy) {
      nextInfos.mNextLazys.emplace_back(next.mLazy);
    }
  }

  TRACE_FUNC_EXIT();
  return nextInfos;
}

MBOOL P2SMNode::canShare(const RequestPtr& request,
                        const NextIO& next) const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return next.mAttr.mReadOnly && !next.needCrop();
}

MVOID P2SMNode::requestNextReq(const RequestPtr& request,
                              IOReq &ioReq,
                              ImgBuffer& fullBuffer,
                              ImgBuffer& nextBuffer,
                              const NextIO& nextReq) {
  TRACE_FUNC_ENTER();

  if (nextReq) {
    if (canShare(request, nextReq)) {
      fullBuffer = nextReq.mBuffer;
    } else {
      nextBuffer = nextReq.mBuffer;
    }
  }

  if (!fullBuffer && request->isForceIMG3O()) {
    fullBuffer = mP2GMgr->requestFullImgBuffer();
  }
  TRACE_FUNC_EXIT();
}

P2SMNode::NextInfo P2SMNode::prepareFull(const RequestPtr& request,
                                       const P2GIn& p2gIn,
                                       const InputInfo& inInfo,
                                       const ImgBuffer& buffer,
                                       IPQInfo_const pqInfo) const {
  TRACE_FUNC_ENTER();
  NextInfo full;
  if (buffer) {
    MSize dstSize = inInfo.mP2Size;

    full.mBasic.mBuffer = buffer;
    full.mBasic.mSensorClipInfo = inInfo.mSensorClip;
    full.mBasic.mTransform = inInfo.mP2Trans;
    MY_LOGV("full.mBasic.mPQInfo = %s",
            PPUtil::PQInfo::toString(pqInfo.get()).c_str());
    full.mBasic.mPQInfo = pqInfo;
    full.mLazy = GImg::make(buffer, OutAttr(dstSize), pqInfo);
  }
  TRACE_FUNC_EXIT();
  return full;
}

P2SMNode::NextInfo P2SMNode::prepareNext(const RequestPtr& request,
                                       const P2GIn& p2gIn,
                                       const InputInfo& inInfo,
                                       const ImgBuffer& buffer,
                                       const NextIO& nextReq,
                                       IPQInfo_const pqInfo) const {
  TRACE_FUNC_ENTER();
  NextInfo next;
  if (buffer) {
    MSize srcSize = inInfo.mP2Size;
    MSize dstSize = srcSize;
    MRectF crop(MPoint(0, 0), dstSize);

    next.mBasic.mBuffer = buffer;
    next.mBasic.mSensorClipInfo = inInfo.mSensorClip;
    next.mBasic.mTransform = inInfo.mP2Trans;

    if (nextReq.mAttr.mOutAttr.mScale.size()) {
      dstSize = nextReq.mAttr.mOutAttr.mScale;
    }
    if (nextReq.mAttr.mRatioCrop) {
      crop = applyViewRatio(crop, dstSize);
    }
    if (mPipeUsage.isForceP2Zoom()) {
      crop = applyTrans("P2SMNextZoom", request, next.mBasic.mTransform,
                        request->getZoomROI(mGroupID), srcSize);
    }


    next.mBasic.accumulate("P2SMNFull", request->mLog, srcSize, crop, dstSize);
    MY_LOGV("next.mBasic.mPQInfo = %s",
            PPUtil::PQInfo::toString(pqInfo.get()).c_str());
    next.mBasic.mPQInfo = pqInfo;
    next.mLazy = GImg::make(buffer, OutAttr(crop, dstSize), pqInfo);
  }
  TRACE_FUNC_EXIT();
  return next;
}

MBOOL P2SMNode::prepareWarpmap(P2GIn& p2gIn, const WarpImgGroup& warpImgGroup) {
    p2gIn.mInWMP_F0 = P2G::GImg::make(warpImgGroup.mWarpImgF0.mBuffer);
    p2gIn.mInWMP_F1 = P2G::GImg::make(warpImgGroup.mWarpImgF1.mBuffer);
    p2gIn.mInWMP_ME = P2G::GImg::make(warpImgGroup.mWarpImgME.mBuffer);
    return true;
}

MBOOL P2SMNode::updateSMVRResult(const RequestPtr& request,
                                 const P2SMEnqueData& data) {
  TRACE_FUNC_ENTER();
  SMVRResult result;
  result.mRunCount = data.mRecordRunCount;
  result.mDropCount = data.mDropCount;
  result.mQueueCount = mSubQueue.size();
  request->setVar<SMVRResult>(SFP_VAR::SMVR_RESULT, result);
  TRACE_FUNC_EXIT();
  return MTRUE;
}

P2G::IO P2SMNode::makeIO(const RequestPtr& request,
                        const P2GIn& p2gIn,
                        const InputInfo& inInfo,
                        const std::shared_ptr<MainData>& mainData,
                        P2SMOuts &smOuts,
                        IPQInfo_const pqInfo,
                        P2G::IO::LoopData& loopData,
                        MUINT32 index) {
  TRACE_FUNC_ENTER();
  P2G::IO io;

  // mk_todo: for smvr
  LazyImg inF0 = get(p2gIn.mInF0s, index);
  LazyImg inF1 = get(p2gIn.mInF1s, index);
  LazyImg inME_CURR = get(p2gIn.mInME_CURRs, index);
  LazyImg inME_PREV = get(p2gIn.mInME_PREVs, index);
  LazyImg inP1_STT = get(p2gIn.mInP1STTs, index);

  P2G::PassData_write passData = P2G::makePassData();
  MUINT32 sID = p2gIn.mSensorID.u32();
  const Feature::P2Util::P2SensorData& sData =
                  request->mP2Pack.getSensorData(sID);
  passData->mTimestamp = p2gIn.mP1TS;
  passData->mP1FrameStartTS = p2gIn.mP1FrameStartTS;
  passData->mIsMaster = MTRUE;
  passData->mNeedDump = request->needRegDump();
  passData->mFPS = request->getNodeFPS();
  passData->mISO = p2gIn.mISO;
  passData->mLog = request->mLog;
  passData->mZoomROI = request->getZoomROI(mGroupID);
  passData->mZoomROIDomain = P2G::ZOOM_DOMAIN_P1F0;
  passData->mP1F0Desc.mTGClip = p2gIn.mTGClip;
  passData->mP1F0Desc.mTGClipOut = p2gIn.mTGClipOut;
  if (request->mP2Debug) {
    passData->mNDDData = request->mP2Debug->mP2NddMap[sID].mNDDData;
  }
  io.mFrameSetting.mGroupSync = p2gIn.mGroupSync;
  io.mFrameSetting.mPassData = passData;
  io.mFrameSetting.mInSize = inF0 ? inF0->getImgSize() : MSize();
  io.mFrameSetting.mSensorID = p2gIn.mSensorID;
  io.mFrameSetting.mResetTNR = mIsRecordGroup && request->mRecordNo == 1;
  io.mFrameSetting.mTNROff = sData.mForceTNROff;
  io.mFrameSetting.mResetTNC = io.mFrameSetting.mResetTNR;
  io.mFrameSetting.mTimestampCode = mainData->mTimestampCode;

  io.mLoopIn = loopData;
  io.mLoopOut = P2G::IO::makeLoopData();
  io.mLoopOut->mTNRFrameNo = io.mLoopIn->mTNRFrameNo;
  io.mLoopOut->mSensorID = p2gIn.mSensorID;
  io.mLoopOut->mInSize = inF0 ? inF0->getImgSize() : MSize();
  loopData = io.mLoopOut;

  io.mIn.mAppInMeta = p2gIn.mAppInMeta;
  io.mIn.mHalInMeta = p2gIn.mHalInMeta;
  io.mOut.mAppOutMeta = p2gIn.mAppOutMeta;
  io.mOut.mHalOutMeta = p2gIn.mHalOutMeta;

  io.mIn.mP1_F0 = inF0;
  io.mIn.mP1_F1 = inF1;
  io.mIn.mP1_ME = inME_CURR;
  io.mIn.mP1_STT = inP1_STT;
  io.mIn.mP1_ME_PREV = inME_PREV;

  TRACE_FUNC_EXIT();
  return io;
}

MVOID P2SMNode::getP2SMOuts(const RequestPtr& request,
                 IOReq& ioReq,
                 P2SMOuts &smOuts) {
  TRACE_FUNC_ENTER();
  smOuts.mFD = ioReq.popFD();
  smOuts.mDisp = ioReq.popDisplay();
  smOuts.mRecord = ioReq.popRecord();
  smOuts.mExtra = ioReq.popExtra();
  smOuts.mRemain = ioReq.popAll();

  MY_LOGD("P2SM:fd(%zu)/disp(%zu)/rec(%zu)/ext(%zu)/rem(%zu)",
          smOuts.mFD.size(), smOuts.mDisp.size(),
          smOuts.mRecord.size(), smOuts.mExtra.size(),
          smOuts.mRemain.size());
  TRACE_FUNC_EXIT();
}

MVOID P2SMNode::fillMainOut(const RequestPtr& request,
                       const InputInfo& inInfo,
                       const NextInfos& nexts,
                       P2SMOuts &smOuts,
                       IPQInfo_const pqInfo,
                       P2G::IO::OutData& out) const {
  TRACE_FUNC_ENTER();

  out.mIMG3O = nexts.mFull.mLazy;
  MSize src = inInfo.mP2Size;

  for (const auto& nextLazy : nexts.mNextLazys) {
    if (nextLazy) {
      out.mOut.push_back(nextLazy);
    }
  }
  if (!smOuts.mFD.empty()) {
      if (smOuts.mFD.size() > 2) {
      MY_LOGW("found more than 1 FD buffer request, skipped");
    }
    NextIO io = smOuts.mFD.front();
    io.mAttr.mOutAttr.mCrop = applyTrans("fd", request, inInfo.mP2Trans,
                                         io.mAttr.mOutAttr.mCrop, src);
    out.mIMG2O = GImg::make(io.mBuffer, io.mAttr.mOutAttr, pqInfo);
  }

  for (const auto& list : { smOuts.mDisp, smOuts.mExtra, smOuts.mRemain }) {
    for (NextIO io : list) {
      io.mAttr.mOutAttr.mCrop = applyTrans("p2a", request, inInfo.mP2Trans,
                                           io.mAttr.mOutAttr.mCrop, src);
      out.mOut.push_back(GImg::make(io.mBuffer, io.mAttr.mOutAttr, pqInfo));
    }
  }
  TRACE_FUNC_EXIT();
}

MVOID P2SMNode::fillRecordOut(const RequestPtr & request,
                       const InputInfo& inInfo,
                       NextIO &io,
                       IPQInfo_const pqInfo,
                       P2G::IO::OutData& out) const {
  TRACE_FUNC_ENTER();

  MSize src = inInfo.mP2Size;
  if (io.mBuffer) {
      io.mAttr.mOutAttr.mCrop = applyTrans("p2a", request, inInfo.mP2Trans,
                                           io.mAttr.mOutAttr.mCrop, src);
      // modify order for record(wdmao), display(wroto), vss, ...
      // 1. only wdmao & wroto have TimeStamp
      // 2. batch 1~N only use wdmao, change order to prevent pqdipa
      // will out FHD for batch 0 and 4K for batch 1~N
      out.mOut.insert(out.mOut.begin(),
                      GImg::make(io.mBuffer, io.mAttr.mOutAttr, pqInfo));
  }
  TRACE_FUNC_EXIT();
}

MVOID P2SMNode::onImgStreamBaseCB(
                const std::shared_ptr<const NSImgStream::ImgParams>& params,
                const EnqueData& data) {
  // This function is not thread safe,
  // avoid accessing P2SMNode class members
  (void)params;
  TRACE_FUNC_ENTER();
  data.setWatchDog(nullptr);
  MBOOL dequeSuccess = MTRUE;
  RequestPtr request = data.mRequest;

  CAM_ULOGM_ASSERT(request, "missing callback data");

  request->mTimer.stopEnqueP2SM(mTimerIndex);
  MY_S_LOGDC(data.mRequest->mLog,
          "(%s) sensor(%d) Frame %d pack(%u) enque done in %d ms, result = %d",
          mUser.c_str(), mSensorIndex, request->mRequestNo, data.mHwEnqPackCnt,
          request->mTimer.getElapsedEnqueP2SM(), dequeSuccess);
  CAM_ULOGM_ASSERT(dequeSuccess, "Frame %d pack(%u) enque result failed",
                   data.mHwEnqPackCnt, request->mRequestNo);

  if (data.mNotifyCB) {
    data.mNotifyCB->onNotify();
  } else {
    if (data.mIsLastPack) {
      handleResultData(request, data);
    }
  }

  TRACE_FUNC_EXIT();
}

MVOID P2SMNode::handleResultData(const RequestPtr& request,
                                const EnqueData& data) {
  if (decReqRefCnt(request->mRequestNo)) {
    return;
  }

  // P2Skip
  mP2GMgr->recycle(data.mP2GRes.mPath,
                   data.mRequest->mLog.getLogFrameID(),
                   "P2SM");

  // This function is not thread safe,
  // because it is called by onDIPParamsCB,
  // avoid accessing P2SMNode class members
  TRACE_FUNC_ENTER();
  if ((request->needDump() || request->needNddDump())
        && request->needGroupDump(mGroupID)) {
    const bool& useICGyroBuf = data.mDumpInfo.mpUseICGyroBuf ?
      *data.mDumpInfo.mpUseICGyroBuf : false;
    dumpDataPath(data.mP2GRes.mPath,
                 request->needNddDump(),
                 request->getDumpScope(),
                 P2G::CostPort(), useICGyroBuf);
  }
  markNodeExit(request);
  request->mTimer.stopP2SM();
  if (mOneNodeMode) {
    handleP2GOutData(request, data.mP2GRes.mOut);
  }
  // free the resource in the queue
  freeDataQueue(request->mRequestNo);
  TRACE_FUNC_EXIT();
}

MVOID P2SMNode::enqueFeatureStream(
                const std::shared_ptr<NSImgStream::ImgParams>& params,
                EnqueData& data) {
  TRACE_FUNC_ENTER();
  MY_S_LOGDC(data.mRequest->mLog,
             "(%s) sensor(%d) Frame %d pack(%u) enque start: appFps(%u)",
             mUser.c_str(), mSensorIndex, data.mRequest->mRequestNo,
             data.mHwEnqPackCnt, data.mRequest->getAppFPS());
  data.setWatchDog(makeWatchDog(data.mRequest, DISPATCH_KEY_P2));
  data.mRequest->mTimer.startEnqueP2SM();
  this->enqueImgStreamBase(mImgStream, params, data);
  TRACE_FUNC_EXIT();
}

void P2SMNode::initReqRefCnt(uint32_t requestNo) {
  std::lock_guard<std::mutex> lock(mLock);
  mReqRefCntMap.emplace(requestNo, 1);
}

uint32_t P2SMNode::incReqRefCnt(uint32_t requestNo) {
  std::lock_guard<std::mutex> lock(mLock);
  return (++mReqRefCntMap[requestNo]);
}

uint32_t P2SMNode::decReqRefCnt(uint32_t requestNo) {
  std::lock_guard<std::mutex> lock(mLock);
  auto it = mReqRefCntMap.find(requestNo);
  if (it != mReqRefCntMap.end()) {
    uint32_t v = (--it->second);
    if (v == 0) {
      mReqRefCntMap.erase(it);
    }
    return v;
  } else {
    MY_LOGF("mReqRefCntMap had no requestNo:%u", requestNo);
    return 0;
  }
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
