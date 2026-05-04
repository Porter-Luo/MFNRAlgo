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

#include "featurePipe/streaming/P2ANode.h"

#include <p2g/wrapper/WMRUtil.h>
#include <algorithm>
#include <memory>
#include <vector>

#define PIPE_CLASS_TAG "P2ANode"
#define PIPE_TRACE TRACE_P2A_NODE
#include "featurePipe/core/include/PipeLog.h"
#include "mtkcam-interfaces/feature/utils/FeatureCache.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_STREAMING_P2A);

#define DRV_USR_NAME ::EIGHTCC((mGroupID == GID_A) ? "S_P2A-A" : "S_P2A-B")

using NSCam::NSCamFeature::NSFeaturePipe::P2G::GImg;
using NSCam::Feature::EISCache;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

P2ANode::P2ANode(const char* name, GID gid)
    : CamNodeULogHandler(Utils::ULog::MOD_STREAMING_P2A),
      StreamingFeatureNode(name),
      mUser(gid == GID_A ? "S_P2A-A" : "S_P2A-B") {
  TRACE_FUNC_ENTER();
  initGroup(gid);
  TRACE_FUNC_EXIT();
}

P2ANode::~P2ANode() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

MBOOL P2ANode::onInit() {
  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "P2A:onInit");
  TRACE_FUNC_ENTER();
  StreamingFeatureNode::onInit();
  this->addDataQueue(&mRequests);
  this->addDataQueue(&mWorkingDatas, IDataQueue::kWorkingDataQueue);
  if (mPipeUsage.supportInlineEIS()) {
    this->addDataQueue(&mWarpDatas);
  }
  if (mPipeUsage.supportMCNRILBokeh()) {
    this->addDataQueue(&mDepthDatas);
  }

  mIsRecordGroup = mPipeUsage.supportInlineQueue() && (mGroupID == GID_B);

  if (mP2GMgr) {
    mOneNodeMode = (mP2GMgr->getNumPhase() == 1);
    mLoopData = mP2GMgr->makeInitLoopData();
  }
  initImgStream();

  TRACE_FUNC_EXIT();
  P2_CAM_TRACE_END(TRACE_DEFAULT);
  return (mP2GMgr != NULL);
}

MBOOL P2ANode::onUninit() {
  TRACE_FUNC_ENTER();
  mLoopData = NULL;
  uninitImgStream();
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL P2ANode::onNodeStart() {
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  TRACE_FUNC_ENTER();

  MY_LOGI("%s node start", getName());

  mP2GMgr->allocate(P2G::IP2GMgr::OUT_BUFFER);
  mP2GMgr->allocate(P2G::IP2GMgr::WORK_BUFFER);

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL P2ANode::onNodeStop() {
  TRACE_FUNC_ENTER();
  this->waitImgStreamBaseDone();

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL P2ANode::onData(DataID id, const RequestPtr& request) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC("Frame %d: %s arrived", request->mRequestNo, ID2Name(id));
  MBOOL ret = MFALSE;

  if (id == ID_ROOT_TO_P2G) {
    mRequests.enque(request, request->mRequestNo);
    ret = MTRUE;
  }

  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL P2ANode::onData(DataID id, const WarpData& data) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC("Frame %d: %s arrived", data.mRequest->mRequestNo, ID2Name(id));
  MBOOL ret = MFALSE;

  if (id == ID_EIS_TO_P2G) {
    mWarpDatas.enque(data, data.getID());
    ret = MTRUE;
  }

  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL P2ANode::onData(DataID id, const ImgBufferData& depthData) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC("Frame %d: %s blur arrived",
    depthData.mRequest->mRequestNo, ID2Name(id));
  MBOOL ret = MFALSE;

  if (id == ID_DEPTH_TO_P2G) {
    mDepthDatas.enque(depthData, depthData.getID());
    ret = MTRUE;
  }

  TRACE_FUNC_EXIT();
  return ret;
}

IODemand P2ANode::queryIODemand(const IOReqInfo& reqInfo,
                                const IODemandHint& hint) {
  (void)reqInfo;
  (void)hint;
  return IODemand(true);
}

MBOOL P2ANode::queryHasHWAbility() const {
  return MTRUE;
}

void P2ANode::processEnque(uint32_t index) {
  RequestPtr& request = mRequests[index];
  P2GIn& p2gIn = request->getP2gIn(mGroupID);

  request->mTimer.startP2A(mTimerIndex);
  markNodeEnter(request);

  if (p2gIn.isValid()) {
    CTM_NODE_SERIAL_POST(processP2A, index);
  } else {
    CTM_NODE_SERIAL_POST(handleBypass, index);
  }
}

MVOID P2ANode::initImgStream() {
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  TRACE_FUNC_ENTER();
  MY_LOGI("+");
  MCNR::InSizeMap MCNRInSizes = mPipeUsage.getMCNRInSizes(mGroupID);
  MCNR::Property MCNRProperty = mPipeUsage.getMCNRProp(MCNRInSizes);
  NSImgStream::ImgInitParam initParam;

  mImgStream = NSImgStream::IImgStream::createInstance(DRV_USR_NAME);
  bool needGenP1F1 =
    MCNR::needGenP1F1(MCNRProperty.mInMode, MCNRProperty.mOutMode);
  MUINT32 maxInflightReq = needGenP1F1 ? 1 : 0;
  initParam = toImgInitParam(mPipeUsage, mGroupID, maxInflightReq);
  mImgStream->init(initParam);
  MY_LOGI("-");
  TRACE_FUNC_EXIT();
}

MVOID P2ANode::uninitImgStream() {
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  TRACE_FUNC_ENTER();
  if (mImgStream) {
    mImgStream->uninit();
    mImgStream = NULL;
  }
  TRACE_FUNC_EXIT();
}

MVOID P2ANode::handleBypass(uint32_t index) {
  TRACE_FUNC_ENTER();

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
    handleData(ID_P2G_TO_DIP, P2GResData(dipRes, request));
    handleData(ID_P2G_TO_DS, P2GResData(res, request));
  }
  data.mP2GRes = dipRes;
  initReqRefCnt(request->mRequestNo);
  handleResultData(request, data);
  TRACE_FUNC_EXIT();
}

MVOID P2ANode::setWorkingData(uint32_t index) {
  auto& workData = mWorkingDatas[index];
  auto& request = mRequests[index];

  workData.mEnqueData.mRequest = request;
  workData.mEnqueData.mP2GRes = P2GRes();
  workData.mRunCtrl = P2G::RunCtrl(mUser, createDumpInfo(request));
  workData.mRunCtrl.mTaskQueue = mSerialQ;
}

MBOOL P2ANode::processP2A(uint32_t index) {
  P2_CAM_TRACE_REQ(TRACE_DEFAULT, mRequests[index]);

  RequestPtr& request = mRequests[index];
  P2GIn& p2gIn = request->getP2gIn(mGroupID);

  WarpImgGroup warpImgGroup;
  ImgBufferData depthData;
  if (mPipeUsage.supportInlineEIS()) {
    warpImgGroup = mWarpDatas[index].mData;
    prepareWarpmap(p2gIn, warpImgGroup);
    p2gIn.mGroupSync = warpImgGroup.mGroupSync;
  } else if (mPipeUsage.supportInlineTPI()) {
    prepareTPIWarpmap(p2gIn, warpImgGroup);
  } else if (mPipeUsage.supportMCNRILBokeh()) {
    depthData = mDepthDatas[index];
    prepareBlurmap(p2gIn, depthData.mData);
  }
  setWorkingData(index);

  TRACE_FUNC_ENTER();
  std::vector<P2G::IO> groupIO;
  std::vector<LazyImg> appTPIOut;
  NextInfos nextInfos;
  P2G::PathTable pathTable;
  P2GRes meRes, dsRes, dipRes;
  P2GRes& p2aRes = mWorkingDatas[index].mEnqueData.mP2GRes;
  InputInfo inInfo = extractInputInfo(request, p2gIn, warpImgGroup);
  updateEISCache(request, inInfo, warpImgGroup);

  IOReq ioReq = request->popIOReq(this);
  IPQInfo_const pqInfo = nullptr;

  LazyImg inF0 = getFirst(p2gIn.mInF0s);
  if (inF0) pqInfo = inF0->toPPIO().getPQInfo();

  BasicLazyPair full;
  WarpInCropData cropData(WarpInCrop(), request);
  nextInfos = requestNextInfos(request, ioReq, p2gIn, inInfo, pqInfo, full,
                               cropData.mData.rect);
  auto io = makeIO(request, p2gIn, inInfo, ioReq, nextInfos, pqInfo,
                   appTPIOut, warpImgGroup, full.mLazy);
  groupIO.emplace_back(io);
  pathTable = mP2GMgr->calcPath(groupIO);
  if (!mPipeUsage.supportInlineEIS() && mPipeUsage.supportPreviewEIS()) {
    handleData(ID_P2A_TO_EIS, cropData);
  }

  size_t phase = pathTable.mPaths.size();
  if (mOneNodeMode && phase == 1) {
    p2aRes.mPath = pathTable.mPaths[0];
    p2aRes.mOut = std::make_shared<P2GOut>();
    p2aRes.mOut->mFull = refineFull(request, inInfo, full);
    p2aRes.mOut->mHandleDataInfo = nextInfos.mHandleDataInfo;
  } else if (phase == 4) {
    p2aRes.mPath = pathTable.mPaths[0];
    meRes.mPath = pathTable.mPaths[1];
    dsRes.mPath = pathTable.mPaths[2];
    dipRes.mPath = pathTable.mPaths[3];
    dipRes.mOut = std::make_shared<P2GOut>();
    dipRes.mOut->mFull = refineFull(request, inInfo, full);
    dipRes.mOut->mHandleDataInfo = nextInfos.mHandleDataInfo;
    prepareTPIAPPImg(*dipRes.mOut, io, appTPIOut);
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

MVOID P2ANode::runP2(uint32_t index) {
  TRACE_FUNC_ENTER();

  auto& request = mRequests[index];
  auto& data = mWorkingDatas[index].mEnqueData;
  auto& path = data.mP2GRes.mPath;
  auto& runCtrl = mWorkingDatas[index].mRunCtrl;

  runCtrl.mFunc_ImgStreamAsync =
    [&, this](const std::shared_ptr<NSImgStream::ImgParams>& params,
              const P2G::RunInfo& runInfo) {
    P2_CAM_TRACE_ASYNC_BEGIN(TRACE_DEFAULT, mHwAsyncTag.c_str(),
                             data.mRequest->mMWFrameNo);
    EnqueData enData = data;
    enData.mHwEnqPackCnt = runInfo.mEnqPackCnt.mImgStrm;
    enData.mIsLastPack = runInfo.mIsLastPack;
    enData.mOnFrameDone = runInfo.mFrameDone;
    incReqRefCnt(request->mRequestNo);
    this->enqueFeatureStream(params, enData);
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
    runInfo.notifyEnque();
    enData.mNotifyCB->wait();
  };

  runCtrl.mFunc_OverrideISPHal = [&, this](const P2G::ISPParams& params,
                                           const P2G::RunInfo& runInfo) {
    request->mTimer.startP2ATuning(mTimerIndex);
    mP2GMgr->callISPHal(params, runInfo);
    request->mTimer.stopP2ATuning(mTimerIndex);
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

BasicImg P2ANode::refineFull(const RequestPtr& request,
                              const InputInfo& inInfo,
                              const BasicLazyPair& fullInfo) const {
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
    img.accumulate("p2aFullRefine", request->mLog, inInfo.mP2Size, newC, newS);
  }
  return img;
}

BasicImg P2ANode::extractOut(std::vector<LazyImg>& ioOut,
                             const PPUtil::OutType& type) const {
  BasicImg img;
  NextIO out;
  for (auto& out : ioOut) {
    MY_LOGD("type: %s, trans: %d, hdrProfile: %" PRId64,
            PPUtil::toName(out->toPPIO().mOutAttr.mOutType),
            out->toPPIO().getTransform(),
            out->toPPIO().mOutAttr.mStreamInfo.mDynamicRangeProfile);
    if (type == out->toPPIO().mOutAttr.mOutType) {
      img.mBuffer = makeIIBuffer(out->getBufferPtr());
      img.setTccso(out->getTccso());
      img.mRotate = out->toPPIO().getTransform();
      img.mStreamInfo = out->toPPIO().mOutAttr.mStreamInfo;

      auto buffer = img.mBuffer;
      auto tccso = img.getTccso();
      MY_LOGD("type: %d, buf: %p, tccso: %p",
              type,
              (buffer)? buffer->getBufPtr() : nullptr,
              (tccso)? tccso->getTccsoImgPtr(): nullptr);

      break;
    }
  }

  return img;
}

MVOID P2ANode::prepareTccso(LazyImg& img, NextIO& io) const {
  if (mPipeUsage.supportHdr10()) {
    auto tccso = acquireTccso(io, "p2anode");
    img->setTccso(tccso);
  }
}

MVOID P2ANode::prepareTPIAPPImg(P2GOut& out, P2G::IO& io,
                                std::vector<LazyImg>& appTPIOut) const {
  if (mPipeUsage.supportTPIAppNode()) {
    out.mDisplay = extractOut(io.mOut.mOut, PPUtil::OutType::PREVIEW);
    out.mRecord = extractOut(io.mOut.mOut, PPUtil::OutType::RECORD);
    if (mPipeUsage.supportVssToneMapping()) {
      out.mVSS = extractOut(appTPIOut, PPUtil::OutType::VSS);
      out.mThumbnail = extractOut(appTPIOut, PPUtil::OutType::THUMBNAIL);
      out.mDummyVSS = extractOut(io.mOut.mOut, PPUtil::OutType::DUMMY_VSS);
      out.mDummyThumbnail = extractOut(io.mOut.mOut,
                                       PPUtil::OutType::DUMMY_THUMBNAIL);
    } else {
      out.mVSS = extractOut(io.mOut.mOut, PPUtil::OutType::VSS);
      out.mThumbnail = extractOut(io.mOut.mOut, PPUtil::OutType::THUMBNAIL);
    }
  }
}

MRectF P2ANode::applyTrans(const char* name,
                           const RequestPtr& request,
                           const P2G::DomainTransform& tran,
                           const MRectF& origCrop,
                           const MSize& inSize) const {
  MRectF out = origCrop;
  if (tran.hasAccumulation()) {
    out = tran.applyTo(origCrop);
  }
  P2G::DomainTransform::refineBoundaryF(name, MSizeF(inSize), out,
                                        request->needPrintIO());
  return out;
}

P2ANode::InputInfo
P2ANode::extractInputInfo(const RequestPtr& request,
                          const P2GIn& p2gIn,
                          const WarpImgGroup& warpImgGroup) const {
  InputInfo inInfo;
  LazyImg inF0 = getFirst(p2gIn.mInF0s);
  const WarpImg& wmg = warpImgGroup.mWarpImgF0;
  MSize inSize = inF0 ? inF0->getImgSize() : MSize();
  P2G::DomainTransform inTrans = p2gIn.mInTrans;
  inInfo.mP2Size = mP2GMgr->getP2F0Size(p2gIn.mSensorID);
  inInfo.mInputSize = inSize;
  inInfo.mP1F0ZoomROI = inTrans.applyTo(
                        mPipeUsage.supportMultiPhysical() ?
                        request->getZoomROIBySensor(mGroupID, p2gIn.mSensorID) :
                        request->getZoomROI(mGroupID));
  inInfo.mWarpCrop = wmg.mInputCrop;
  inInfo.mWarpZoomRoi = wmg.mZoomCrop;
  inInfo.mP2Trans =
      mP2GMgr->getP2F0Trans(p2gIn.mSensorID,
                            inSize,
                            inInfo.mWarpCrop,
                            inTrans,
                            inInfo.mP1F0ZoomROI,
                            wmg.mZoomCrop,
                            request->mLog);
  inInfo.mSensorClip = SensorClipInfo(p2gIn.mSensorID, p2gIn.mTGClip);
  /*
  if (inInfo.mWarpCrop.s.size()) {
    inInfo.mSensorClip.accumulate("p2in", request->mLog,
                                  inSize, inInfo.mWarpCrop);
  }*/

  MY_S_LOGD_IF(request->mLog.getLogLevel(), request->mLog, "Transform p2gIn="
            MTransF_STR ", finalP2Tran=" MTransF_STR ", f0Z=" MCropF_STR
            ", dstZ=" MCropF_STR,
            MTransF_ARG(inTrans.mOffset, inTrans.mScale),
            MTransF_ARG(inInfo.mP2Trans.mOffset, inInfo.mP2Trans.mScale),
            MCropF_ARG(inInfo.mP1F0ZoomROI), MCropF_ARG(wmg.mZoomCrop));

  return inInfo;
}

P2ANode::NextInfos P2ANode::requestNextInfos(const RequestPtr& request,
                                             IOReq& ioReq,
                                             const P2GIn& p2gIn,
                                             const InputInfo& inInfo,
                                             IPQInfo_const pqInfo,
                                             BasicLazyPair& full,
                                             MRectF& warpinCrop) {
  TRACE_FUNC_ENTER();
  NextInfos nextInfos;
  NextIOList nextIOList = ioReq.popNext();
  NextIDList nextIDs = ioReq.popNextID();
  prepareHandleDataInfo(nextIDs, nextInfos.mHandleDataInfo);
  for (const auto& nextIO : nextIOList) {
    ImgBuffer fullBuffer, nextBuffer;
    BasicLazyPair next;
    requestNextReq(request, ioReq, fullBuffer, nextBuffer, nextIO);
    if (!full.mLazy) {
      full = prepareFull(request, p2gIn, inInfo, fullBuffer, pqInfo);
    }
    next = prepareNext(request, p2gIn, inInfo, nextBuffer, nextIO, pqInfo,
                       warpinCrop);
    nextInfos.mHandleDataInfo.add(nextIO.mNextID, nextIO, next.mBasic);
    categorizeLazyImgs(nextInfos.mPathEngineDataInfo, nextIO, next.mLazy);
  }

  TRACE_FUNC_EXIT();
  return nextInfos;
}

MBOOL P2ANode::canShare(const RequestPtr& request,
                        const NextIO& next) const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return next.mAttr.mReadOnly && !next.needCrop() &&
         !next.mAttr.mLoselessCrop;
}

MVOID P2ANode::requestNextReq(const RequestPtr& request,
                              IOReq &ioReq,
                              ImgBuffer& fullBuffer,
                              ImgBuffer& nextBuffer,
                              const NextIO& nextReq) {
  TRACE_FUNC_ENTER();
  MBOOL needFull = request->isForceIMG3O();
  if (nextReq) {
    if (canShare(request, nextReq)) {
      if (ioReq.hasApp(IOStreamType::IMG3O) ||
          ioReq.hasApp(IOStreamType::IMG3O_2)) {
        MY_LOGF("IMG3O has been occupied by APP Buffer");
      }
      fullBuffer = nextReq.mBuffer;
      needFull = true;
    } else {
      nextBuffer = nextReq.mBuffer;
      needFull = nextBuffer ? false : true;
    }
  }

  if (!fullBuffer && needFull) {
    fullBuffer = mP2GMgr->requestFullImgBuffer();
  }
  TRACE_FUNC_EXIT();
}

P2ANode::BasicLazyPair P2ANode::prepareFull(const RequestPtr& request,
                                            const P2GIn& p2gIn,
                                            const InputInfo& inInfo,
                                            const ImgBuffer& buffer,
                                            IPQInfo_const pqInfo) const {
  TRACE_FUNC_ENTER();
  BasicLazyPair full;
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

P2ANode::BasicLazyPair P2ANode::prepareNext(const RequestPtr& request,
                                            const P2GIn& p2gIn,
                                            const InputInfo& inInfo,
                                            const ImgBuffer& buffer,
                                            const NextIO& nextReq,
                                            IPQInfo_const pqInfo,
                                            MRectF& warpinCrop) const {
  TRACE_FUNC_ENTER();
  BasicLazyPair next;
  if (buffer) {
    MSize srcSize = inInfo.mP2Size;
    MSize dstSize = srcSize;
    MRectF crop(MPoint(0, 0), dstSize);

    next.mBasic.mBuffer = buffer;
    next.mBasic.mSensorClipInfo = inInfo.mSensorClip;
    next.mBasic.mTransform = inInfo.mP2Trans;
    if (nextReq.mAttr.mOutAttr.mScale.size()) {
      MY_LOGD_IF(request->needPrintIO(),
                  "receive next buffer size request on %s stream: %dx%d",
                  nextReq.mStream.c_str(),
                  nextReq.mAttr.mOutAttr.mScale.w,
                  nextReq.mAttr.mOutAttr.mScale.h);
      dstSize = nextReq.mAttr.mOutAttr.mScale;
    }

    if (mPipeUsage.isForceP2Zoom()) {
      crop = applyTrans("p2ANextZoom", request, next.mBasic.mTransform,
                        request->getZoomROI(mGroupID), srcSize);
    } else if (nextReq.mAttr.mLoselessCrop) {
      crop = warpinCrop = calcLoselessCrop(request, srcSize, dstSize,
                              next.mBasic.mTransform);
      MY_LOGD_IF(request->needPrintIO(),
                 "%s stream loselesscrop: (%.2f,%.2f)@(%.2f,%.2f)",
                 nextReq.mStream.c_str(),
                 crop.s.w, crop.s.h, crop.p.x, crop.p.y);
    }

    if (nextReq.mAttr.mRatioCrop) {
      crop = applyViewRatio(crop, dstSize);
    }

    next.mBasic.accumulate("p2aNFull", request->mLog, srcSize, crop, dstSize);
    next.mBasic.mPQInfo = pqInfo;
    next.mLazy = GImg::make(buffer, OutAttr(crop, dstSize), pqInfo);
  }
  TRACE_FUNC_EXIT();
  return next;
}

MBOOL P2ANode::prepareWarpmap(P2GIn& p2gIn, const WarpImgGroup& warpImgGroup) {
    p2gIn.mInWMP_F0 = P2G::GImg::make(warpImgGroup.mWarpImgF0.mBuffer);
    // p2gIn.mInWMP_F1 = P2G::GImg::make(warpImgGroup.mWarpImgF1.mBuffer);
    // p2gIn.mInWMP_ME = P2G::GImg::make(warpImgGroup.mWarpImgME.mBuffer);
    // p2gIn.mInWMPExt_F0 = warpImgGroup.mWarpImgExtF0;
    // p2gIn.mInWMPExt_F1 = warpImgGroup.mWarpImgExtF1;
    p2gIn.mInEISMV = P2G::GImg::make(warpImgGroup.mEISMV);
    p2gIn.mInEISMVSize = warpImgGroup.mEISMVSize;
    return true;
}

MBOOL P2ANode::prepareTPIWarpmap(const P2GIn& p2gIn,
                                 WarpImgGroup& warpImgGroup) {
  if (p2gIn.mInWMP_F0) {
    auto wsize = p2gIn.mInWMP_F0->getImgSize();
    TRACE_FUNC("mInWMP_F0(%p, %dx%d)",
                p2gIn.mInWMP_F0->getBufferPtr(), wsize.w, wsize.h);
    auto &warpImg = warpImgGroup.mWarpImgF0;
    warpImg.mInputSize = p2gIn.mWarpInputSize;
    warpImg.mInputCrop = p2gIn.mWarpInputCrop;
    warpImg.mClipInfo = p2gIn.mWarpClipInfo;
    warpImg.mZoomCrop = p2gIn.mWarpZoomROI;

    return true;
  }
  return false;
}
MBOOL P2ANode::prepareBlurmap(P2GIn& p2gIn,
                              const ImgBuffer& depthImg) {
  p2gIn.mBMP_F0 = P2G::GImg::make(depthImg);
  p2gIn.mBMP_F1 = P2G::GImg::make(depthImg);
  auto bsize = p2gIn.mBMP_F0->getImgSize();
  TRACE_FUNC("mInBMP(%p, %dx%d)",
              p2gIn.mBMP_F0->getBufferPtr(), bsize.w, bsize.h);
  return true;
}

P2G::IO P2ANode::makeIO(const RequestPtr& request,
                        const P2GIn& p2gIn,
                        const InputInfo& inInfo,
                        IOReq& ioReq,
                        const NextInfos& nexts,
                        IPQInfo_const pqInfo,
                        std::vector<LazyImg>& appTPIOut,
                        const WarpImgGroup& warpImgGroup,
                        const LazyImg& fullLazy) {
  TRACE_FUNC_ENTER();
  P2G::IO io;

  LazyImg inF0 = getFirst(p2gIn.mInF0s);
  LazyImg inF1 = getFirst(p2gIn.mInF1s);
  LazyImg inME_CURR = getFirst(p2gIn.mInME_CURRs);
  LazyImg inME_PREV = getFirst(p2gIn.mInME_PREVs);
  LazyImg inP1_STT = getFirst(p2gIn.mInP1STTs);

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
  passData->mZoomROI = inInfo.mP1F0ZoomROI;
  passData->mZoomROIDomain = P2G::ZOOM_DOMAIN_P1F0;
  passData->mP1F0Desc.mInlineTrans.mWarpCrop = inInfo.mWarpCrop;
  passData->mP1F0Desc.mInlineTrans.mWarpZoomRoi = inInfo.mWarpZoomRoi;
  passData->mP1F0Desc.mTGClip = p2gIn.mTGClip;
  passData->mP1F0Desc.mTGClipOut = p2gIn.mTGClipOut;
  passData->mEISMVSize = p2gIn.mInEISMVSize;
  passData->mSensorSize = sData.mSensorSize;

  if (request->mP2Debug) {
    passData->mNDDData = request->mP2Debug->mP2NddMap[sID].mNDDData;
  }
  io.mFrameSetting.mGroupSync = p2gIn.mGroupSync;
  io.mFrameSetting.mWaitBokA_Enque = request->mPrevBokSync;
  io.mFrameSetting.mWaitDepthBlurmap = request->mDepthBlurmapDoneSync;
  io.mFrameSetting.mNotifyEarlyWarpEnq_P = request->mEarlyWarpEnqFence_P;
  io.mFrameSetting.mNotifyEarlyWarpEnq_R = request->mEarlyWarpEnqFence_R;
  io.mFrameSetting.mPassData = passData;
  io.mFrameSetting.mInSize = p2gIn.getInImgSize();
  io.mFrameSetting.mSensorID = p2gIn.mSensorID;
  io.mFrameSetting.mResetTNR = mIsRecordGroup && request->mRecordNo == 1;
  io.mFrameSetting.mTNROff = sData.mForceTNROff;
  io.mFrameSetting.mResetTNC = io.mFrameSetting.mResetTNR;
  io.mFrameSetting.mRecordNo = request->mRecordNo;

  io.mLoopIn = mLoopData;
  io.mLoopOut = P2G::IO::makeLoopData();
  mLoopData = io.mLoopOut;

  io.mIn.mAppInMeta = p2gIn.mAppInMeta;
  io.mIn.mHalInMeta = p2gIn.mHalInMeta;
  io.mOut.mAppOutMeta = p2gIn.mAppOutMeta;
  io.mOut.mHalOutMeta = p2gIn.mHalOutMeta;

  io.mIn.mP1_F0 = inF0;
  io.mIn.mP1_F1 = inF1;
  io.mIn.mP1_ME = inME_CURR;
  io.mIn.mP1_STT = inP1_STT;
  io.mIn.mP1_ME_PREV = inME_PREV;
  io.mIn.mME_EIS_MV = p2gIn.mInEISMV;
  io.mIn.mWMP_F0 = p2gIn.mInWMP_F0;
  io.mIn.mBMP_F0 = p2gIn.mBMP_F0;
  io.mIn.mBMP_F1 = p2gIn.mBMP_F1;

  fillOut(request, inInfo, nexts, ioReq, pqInfo, io.mOut, appTPIOut, fullLazy);

  TRACE_FUNC_EXIT();
  return io;
}

MVOID P2ANode::fillOut(const RequestPtr& request,
                       const InputInfo& inInfo,
                       const NextInfos& nexts,
                       IOReq& ioReq,
                       IPQInfo_const pqInfo,
                       P2G::IO::OutData& out,
                       std::vector<LazyImg>& appTPIOut,
                       const LazyImg& fullLazy) const {
  TRACE_FUNC_ENTER();
  const auto& peData = nexts.mPathEngineDataInfo;
  PPIO io;
  std::vector<PPIO> ioList;

  MSize src = inInfo.mP2Size;
  out.mIMG3O = fullLazy;

  MY_LOGD_IF(request->needPrintIO(),
              "full: %d, IMG2O: %zu, IMG3O: %zu, rest: %zu",
              fullLazy? 1:0, peData.mIMG2OLazyImgs.size(),
              peData.mIMG3OLazyImgs.size(), peData.mRestLazyImgs.size());

  if (!peData.mIMG2OLazyImgs.empty()) {
    if (peData.mIMG2OLazyImgs.size() > 1) {
      MY_LOGW("found more than 1 IMG2O buffer request, transfer the rests");
      out.mOut.insert(out.mOut.end(),
                      peData.mIMG2OLazyImgs.begin()+1,
                      peData.mIMG2OLazyImgs.end());
    }
    out.mIMG2O = peData.mIMG2OLazyImgs[0];
  }

  if (!peData.mRestLazyImgs.empty()) {
    out.mOut.insert(out.mOut.end(),
                    peData.mRestLazyImgs.begin(),
                    peData.mRestLazyImgs.end());
  }

  NextIOList fd = ioReq.popFD();
  NextIOList img3o = ioReq.popImg3o();
  NextIOList display = ioReq.popDisplay();
  NextIOList physical = ioReq.popPhysical();
  NextIOList record = ioReq.popRecord();
  NextIOList extra = ioReq.popExtra();
  NextIOList remain = ioReq.popAll();

  MY_LOGD_IF(request->needPrintIO(),
              "fd: %zu, display: %zu, physical: %zu,"
              " record: %zu, extra: %zu, remain: %zu",
              fd.size(), display.size(), physical.size(),
              record.size(), extra.size(), remain.size());

  if (!fd.empty()) {
    if (fd.size() > 1) {
      MY_LOGW("found more than 1 FD buffer request, use the first one");
    }
    NextIO io = fd.front();
    io.mAttr.mOutAttr.mCrop = applyTrans("fd", request, inInfo.mP2Trans,
                                         io.mAttr.mOutAttr.mCrop, src);
    if (out.mIMG2O) {
      MY_LOGW("IMG2O port is occupied, transfer FD request");
      out.mOut.push_back(GImg::make(io.mBuffer, io.mAttr.mOutAttr, pqInfo));
    } else {
      out.mIMG2O = GImg::make(io.mBuffer, io.mAttr.mOutAttr, pqInfo);
    }
  }

  if (!img3o.empty()) {
    if (img3o.size() > 1) {
      MY_LOGW("found more than 1 3O buffer request, use the first one");
    }
    NextIO io = img3o.front();
    // force full crop in order to avoid img3o without resizer
    if (src != io.mBuffer->getImgSize()) {
      MY_LOGF_IF(!io.mBuffer->setExtParam(src), "app img3o buffer"
                    "setExtParam error!");
    }
    io.mAttr.mOutAttr.mCrop = MRectF(MPoint(0, 0), src);
    if (out.mIMG3O) {
      MY_LOGF("IMG3O port is occupied");
    } else {
      out.mIMG3O = GImg::make(io.mBuffer, io.mAttr.mOutAttr, pqInfo);
    }
  }

  for (const auto& list : { display, physical, record, extra, remain }) {
    for (NextIO io : list) {
      TRACE_FUNC("io.outAttr.mCrop p(%f,%f) s(%f,%f) +",
                  io.mAttr.mOutAttr.mCrop.p.x,
                  io.mAttr.mOutAttr.mCrop.p.y,
                  io.mAttr.mOutAttr.mCrop.s.w,
                  io.mAttr.mOutAttr.mCrop.s.h);
      io.mAttr.mOutAttr.mCrop = applyTrans("p2aOut", request, inInfo.mP2Trans,
                                           io.mAttr.mOutAttr.mCrop, src);
      TRACE_FUNC("io.outAttr.mCrop p(%f,%f) s(%f,%f) -",
                  io.mAttr.mOutAttr.mCrop.p.x,
                  io.mAttr.mOutAttr.mCrop.p.y,
                  io.mAttr.mOutAttr.mCrop.s.w,
                  io.mAttr.mOutAttr.mCrop.s.h);

      auto& ioType = io.mAttr.mOutAttr.mOutType;
      if (mPipeUsage.supportTPIAppNode() &&
          mPipeUsage.supportVssToneMapping() &&
          (ioType == PPUtil::OutType::VSS ||
           ioType == PPUtil::OutType::THUMBNAIL)) {
        appTPIOut.push_back(GImg::make(io.mBuffer, io.mAttr.mOutAttr, pqInfo));
        prepareTccso(appTPIOut.back(), io);
      } else {
        out.mOut.push_back(GImg::make(io.mBuffer, io.mAttr.mOutAttr, pqInfo));
        prepareTccso(out.mOut.back(), io);
      }
    }
  }

  MBOOL asyncNeed = request->needTPIAsync() &&
                    ((request->needEarlyAsync(out.mOut.size()) &&
                     (!display.empty() || !physical.empty())) ||
                    ((mGroupID == GID_A) && mPipeUsage.isAsyncImgFromP2G()));

  if (asyncNeed) {
    NextIO nextAsync = request->popAsync(this);
    MRectF asyncSrcCrop;
    MUINT32 asyncSrcTrans = 0;

    if (request->hasDisplayOutput()) {
      asyncSrcCrop = !display.empty() ?
                        display.front().mAttr.mOutAttr.mCrop :
                          request->getDisplayCrop(
                                    inInfo.mSensorClip.mSensorID.u32());
      asyncSrcTrans = !display.empty() ?
                        display.front().mAttr.mOutAttr.mTransform :
                          request->getDisplayTransform(
                                  inInfo.mSensorClip.mSensorID.u32());
    } else if (request->hasPhysicalOutput(SFPIO::GroupID::OUT_A)) {
      asyncSrcCrop = !physical.empty() ?
                        physical.front().mAttr.mOutAttr.mCrop :
                          request->getPhysicalCrop(SFPIO::GroupID::OUT_A,
                                    inInfo.mSensorClip.mSensorID.u32());
      asyncSrcTrans = !physical.empty() ?
                        physical.front().mAttr.mOutAttr.mTransform :
                          request->getPhysicalTransform(SFPIO::GroupID::OUT_A,
                                    inInfo.mSensorClip.mSensorID.u32());
    } else {
      asyncSrcCrop = MRectF(MPoint(0, 0), src);
      MY_LOGW("No disp or physical on Group A, incorrect TPI_ASYNC setting");
    }

    asyncSrcCrop = applyTrans("p2a", request, inInfo.mP2Trans,
                                          asyncSrcCrop, src);
    if (nextAsync && nextAsync.mBuffer) {
      nextAsync.mAttr.mOutAttr.setScale(nextAsync.mBuffer->getImgSize());
      nextAsync.mAttr.mOutAttr.setCrop(asyncSrcCrop);
      nextAsync.mAttr.mOutAttr.setTransform(asyncSrcTrans);
      out.mOut.push_back(GImg::make(nextAsync.mBuffer,
                        nextAsync.mAttr.mOutAttr, pqInfo));
    }
  }

  MY_LOGD_IF(request->needPrintIO(), "total mOut size: %zu", out.mOut.size());
  TRACE_FUNC_EXIT();
}

MVOID P2ANode::onImgStreamBaseCB(
               const std::shared_ptr<const NSImgStream::ImgParams>& params,
               const EnqueData& data) {
  // This function is not thread safe,
  // avoid accessing P2ANode class members
  (void)params;
  TRACE_FUNC_ENTER();
  data.setWatchDog(nullptr);
  MBOOL dequeSuccess = MTRUE;
  RequestPtr request = data.mRequest;

  CAM_ULOGM_ASSERT(request, "missing callback data");
  P2_CAM_TRACE_ASYNC_END(TRACE_DEFAULT, mHwAsyncTag.c_str(),
                         data.mRequest->mMWFrameNo);

  data.mTimer.stop();
  MUINT32 hwExeTime = data.mTimer.getElapsed();
  data.mRequest->mTimer.accumulateExecuteTime_EnqueP2A(mTimerIndex, hwExeTime);
  MY_S_LOGDC(data.mRequest->mLog,
            "(%s) sensor(%d) Frame %d pack(%u) callback in %d ms, result = %d",
            mUser.c_str(), mSensorIndex, request->mRequestNo,
            data.mHwEnqPackCnt, hwExeTime, dequeSuccess);
  CAM_ULOGM_ASSERT(dequeSuccess, "Frame %d pack(%u) result failed",
                   request->mRequestNo, data.mHwEnqPackCnt);
  data.mOnFrameDone.notify();

  if (data.mNotifyCB) {
    data.mNotifyCB->onNotify();
  } else {
    handleResultData(request, data);
  }

  TRACE_FUNC_EXIT();
}

MVOID P2ANode::handleResultData(const RequestPtr& request,
                                const EnqueData& data) {
  if (decReqRefCnt(request->mRequestNo)) {
    return;
  }

  // P2Skip
  mP2GMgr->recycle(data.mP2GRes.mPath,
                   data.mRequest->mLog.getLogFrameID(),
                   mUser.c_str());

  // This function is not thread safe,
  // because it is called by onDIPParamsCB,
  // avoid accessing P2ANode class members
  TRACE_FUNC_ENTER();
  markNodeExit(request);
  request->mTimer.stopP2A(mTimerIndex);
  if (mOneNodeMode) {
    handleP2GOutData(request, data.mP2GRes.mOut);
  }

  // free the resource in the queue
  freeWarpmap(request->getP2gIn(mGroupID));
  freeBlurmap(request->getP2gIn(mGroupID));
  freeDataQueue(request->mRequestNo);

  TRACE_FUNC_EXIT();
}

MVOID P2ANode::enqueFeatureStream(
               const std::shared_ptr<NSImgStream::ImgParams>& params,
               EnqueData& data) {
  TRACE_FUNC_ENTER();
  MY_S_LOGDC(data.mRequest->mLog,
             "(%s) sensor(%d) Frame %d pack(%u) start",
             mUser.c_str(), mSensorIndex, data.mRequest->mRequestNo,
             data.mHwEnqPackCnt);
  data.setWatchDog(makeWatchDog(data.mRequest, DISPATCH_KEY_P2));
  data.mTimer.start();
  this->enqueImgStreamBase(mImgStream, params, data);
  TRACE_FUNC_EXIT();
}

MVOID P2ANode::categorizeLazyImgs(PathEngineDataInfo& peData,
                                  const NextIO& nextIO,
                                  const LazyImg& lazy) const {
  if (lazy) {
    if (nextIO.mAttr.mLoselessCrop) {
      peData.mIMG2OLazyImgs.emplace_back(lazy);
    } else {
      peData.mRestLazyImgs.emplace_back(lazy);
    }
  }
}

MRectF P2ANode::calcLoselessCrop(const RequestPtr& request,
                                  const MSize& srcSize,
                                  const MSize& dstSize,
                                  const P2G::DomainTransform& tran) const {
  MSizeF srcSizeF(srcSize), dstSizeF(dstSize);
  MRectF roiCrop;
  if (!request->tryGetVar<MRectF>(SFP_VAR::LOSELESS_ROI, roiCrop)) {
    MY_LOGE("No LOSELESS_ROI set.");
    return MRectF(MPointF(), srcSizeF);
  }

  roiCrop = applyTrans("calcLoselessCrop", request, tran, roiCrop, srcSize);
  MBOOL doCrop = ((roiCrop.s.w <= dstSizeF.w) || (roiCrop.s.h <= dstSizeF.h));
  MRectF out;
  if (doCrop) {
    out = roiSizeToCrop(roiCrop, dstSizeF);
    P2G::DomainTransform::refineBoundarySizeAwareF(
                                          "calcLoselessCrop/crop", srcSizeF,
                                          out, request->needPrintIO());
  } else {
    out = roiSizeToCrop(roiCrop, roiCrop.s);
    P2G::DomainTransform::refineBoundarySizeAwareF(
                                          "calcLoselessCrop/resize", srcSizeF,
                                          out, request->needPrintIO());
  }
  MY_LOGD_IF(request->needPrintIO(), "after:(%fx%f)@(%f,%f)",
              out.s.w, out.s.h, out.p.x, out.p.y);
  return out;
}

MRectF P2ANode::roiSizeToCrop(const MRectF& roiCrop,
                              const MSizeF& outSize) const {
  MRectF out;
  out.s.w = outSize.w;
  out.s.h = outSize.h;
  out.p.x = roiCrop.p.x + (roiCrop.s.w - out.s.w) / 2.0;
  out.p.y = roiCrop.p.y + (roiCrop.s.h - out.s.h) / 2.0;
  return out;
}

void P2ANode::updateEISCache(const RequestPtr& request,
                                    const InputInfo& inInfo,
                                    const WarpImgGroup& warpImgGroup) {
  if ((mGroupID == GID_A) && mPipeUsage.supportInlineEIS() &&
      mPipeUsage.supportPreviewEIS() &&
      (warpImgGroup.mRefPrvMap != NULL) &&
      (warpImgGroup.mWarpImgF0.mBuffer != NULL)) {
    IImageBuffer* prvMap = warpImgGroup.mWarpImgF0.mBuffer->getBufPtr();
    IImageBuffer* refMap = warpImgGroup.mRefPrvMap->getBufPtr();
    EISCache::EISCrop cropData;
    PPUtil::ClipInfo clipInfo = P2G::WMRUtil::extractRawClipInfo(prvMap);
    MRectF warpOutCrop = request->getDisplayCrop(request->mMasterID.u32());
    warpOutCrop = applyTrans("P2ANode", request, inInfo.mP2Trans, warpOutCrop,
      inInfo.mP2Size);

    EISCache::getInstance()->setEISCrop(
                             clipInfo,
                             inInfo.mInputSize,
                             inInfo.mP2Size,
                             inInfo.mSensorClip.mTGClip.toMRect(),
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

MVOID P2ANode::freeWarpmap(P2GIn& p2gIn) {
  TRACE_FUNC_ENTER();
  p2gIn.mInWMP_F0.reset();
  // p2gIn.mInWMP_F1.reset();
  // p2gIn.mInWMP_ME.reset();
  p2gIn.mInEISMV.reset();
  TRACE_FUNC_EXIT();
}

MVOID P2ANode::freeBlurmap(P2GIn& p2gIn) {
  TRACE_FUNC_ENTER();
  p2gIn.mBMP_F0.reset();
  p2gIn.mBMP_F1.reset();
  TRACE_FUNC_EXIT();
}

void P2ANode::initReqRefCnt(uint32_t requestNo) {
  std::lock_guard<std::mutex> lock(mLock);
  mReqRefCntMap.emplace(requestNo, 1);
}

uint32_t P2ANode::incReqRefCnt(uint32_t requestNo) {
  std::lock_guard<std::mutex> lock(mLock);
  return (++mReqRefCntMap[requestNo]);
}

uint32_t P2ANode::decReqRefCnt(uint32_t requestNo) {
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

MVOID P2ANode::dumpAdditionalInfo(IPrinter &printer) const {
  mP2GMgr->dumpStatus(printer);
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
