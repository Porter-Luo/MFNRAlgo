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

#include "featurePipe/streaming/TPINode.h"

#include <semaphore.h>
#include <algorithm>
#include <map>
#include <memory>
#include <utility>
#include <vector>

#include "MDPWrapper.h"

#define PIPE_CLASS_TAG "TPINode"
#define PIPE_TRACE TRACE_TPI_NODE
#include "featurePipe/core/include/PipeLog.h"
#include "p2g/wrapper/WMRUtil.h"
#include "mtkcam-core/feature/pputil/AutoLog.h"

#include "tpi/TPIMgr_Util.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_STREAMING_TPI);
#define TPI_TIMEOUT_MS 3000
#define TPI_TIMEOUT_FLUSH_MS 1000
#define TPI_WARPMAP_WIDTH 32
#define TPI_WARPMAP_HEIGHT 24
#define TPI_RUN_SYNC_CACHE 0

#define CHECK_NULL_ASSERT(variable, fmt, arg...)                            \
  CAM_ULOGM_ASSERT(!!(variable),                                            \
      "[%s](Check): Var (%s) is NULL, message{" fmt "}",                    \
      __FUNCTION__, (#variable), ##arg)

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
enum DumpMaskIndex {
  MASK_SFP_INPUT,
  MASK_SFP_OUTPUT,
  MASK_TP_WORKING,
};

const std::vector<DumpFilter> sFilterTable = {
    DumpFilter(MASK_SFP_INPUT, "sfp_in", MTRUE),
    DumpFilter(MASK_SFP_OUTPUT, "sfp_out", MTRUE),
    DumpFilter(MASK_TP_WORKING, "tp_working", MFALSE)};

TPINode::TPINode(const char* name, GID gid, MUINT32 index, TPIOEntry tpioentry)
    : CamNodeULogHandler(Utils::ULog::MOD_STREAMING_TPI),
      StreamingFeatureNode(name),
      mGroupID(gid),
      mTPIOEntry(tpioentry),
      mTPINodeName(
          tpioentry == TPIOEntry::YUV ? "PostTPI" :
          tpioentry == TPIOEntry::YUV_R  ?  "PostTPI_R" :
          "PreTPI"),
      mTPINodeIndex(index),
      mPoolID(mTPINodeIndex + 1),
      mIsPreTPI(tpioentry == TPIOEntry::PRE_YUV),
      mForceErase(MFALSE) {
  TRACE_FUNC_ENTER();
  sem_init(&mEmptyMapFlag, 0, 1);
  TRACE_FUNC_EXIT();
}
TPINode::TPINode()
    : CamNodeULogHandler(Utils::ULog::MOD_STREAMING_TPI),
      StreamingFeatureNode("fpipe.tpi.anon"),
      mGroupID(GID_A),
      mTPINodeName("unknown"),
      mTPINodeIndex(0),
      mPoolID(mTPINodeIndex + 1),
      mForceErase(MFALSE) {
  TRACE_FUNC_ENTER();
  sem_init(&mEmptyMapFlag, 0, 1);
  TRACE_FUNC_EXIT();
}

TPINode::~TPINode() {
  TRACE_FUNC_ENTER();
  sem_destroy(&mEmptyMapFlag);
  TRACE_FUNC_EXIT();
}

MVOID TPINode::initTPI(const char* name,
                       GID gid,
                       MUINT32 index,
                       TPIOEntry tpioentry) {
  TRACE_FUNC_ENTER();
  StreamingFeatureNode::setName(name);
  mGroupID = gid;
  mTPIOEntry = tpioentry;
  mIsPreTPI = (tpioentry == TPIOEntry::PRE_YUV);
  mTPINodeName = tpioentry == TPIOEntry::YUV ? "PostTPI" :
                 tpioentry == TPIOEntry::YUV_R  ?  "PostTPI_R" :
                 "PreTPI";
  mTPINodeIndex = index;
  mPoolID = mTPINodeIndex + 1;
  MY_LOGD_IF(mIsTPILog, "Name: %s, GID(%d)/Idx(%d)/PoolID(%d)",
             this->getName(), mGroupID, mTPINodeIndex, mPoolID);
  TRACE_FUNC_EXIT();
}

MVOID TPINode::setTPIMgr(TPIMgr* tpiMgr) {
  TRACE_FUNC_ENTER();
  mTPIMgr = tpiMgr;
  TRACE_FUNC_EXIT();
}

MVOID TPINode::setSharedBufferPool(
    const std::shared_ptr<SharedBufferPool>& pool) {
  TRACE_FUNC_ENTER();
  mSharedBufferPool = pool;
  TRACE_FUNC_EXIT();
}

MVOID TPINode::setP2GMgr(GID gid, P2G::P2GMgrPtr p2gMgr) {
  TRACE_FUNC("GID(%d) p2gmgr(%p)", gid, p2gMgr.get());
  if (gid == GID_A) {
    mP2GMgr[0] = p2gMgr;
  } else {
    mP2GMgr[1] = p2gMgr;
  }
}

MVOID TPINode::setMCNRUsageMap(GID gid, const MCNR::P2UsageMap& mcnrUsageMap) {
  TRACE_FUNC_ENTER();
  auto idx = (gid == GID_A) ? 0 : 1;
  mMCNRUsageMap[idx] = mcnrUsageMap;
  for (auto& it : mcnrUsageMap) {
    (void)it;
    TRACE_FUNC(
        "GID(%d) mMCNRUsageMap[%d] Sensor(%d) F0Size(%d,%d) "
        "F1Size(%d,%d) mFnSizes[0](%d,%d) MESize(%d,%d)",
        gid, idx, it.first.i32(), it.second.mP1F0Size.w, it.second.mP1F0Size.h,
        it.second.mP1F1Size.w, it.second.mP1F1Size.h, it.second.mFnSizes[0].w,
        it.second.mFnSizes[0].h, it.second.mP1MESize.w, it.second.mP1MESize.h);
  }
  TRACE_FUNC_EXIT();
}

MBOOL TPINode::onData(DataID id, const BasicImgData& data) {
  TRACE_FUNC_ENTER();
  CHECK_NULL_ASSERT(data.mRequest, "DataId %s: %s, Index(%d)",
                    ID2Name(id), mTPINodeName, mTPINodeIndex);
  TRACE_FUNC("Frame %d: %s arrived %s[%d]", data.mRequest->mRequestNo,
             ID2Name(id), mTPINodeName, mTPINodeIndex);
  MBOOL ret = MFALSE;
  mIsTPILog = data.mRequest->needTPILog() || TRACE_TPI_NODE;
  if (id == ID_TO_NEXT_FULL || id == ID_BOKEH_TO_VENDOR_FULLIMG ||
      id == ID_TPI_TO_NEXT_P || id == ID_DEPTH_P2_TO_VENDOR) {
    MY_LOGD_IF(mIsTPILog, "TPI Receives master image");
    TPIRes TPIResult(data.mData);
    mData.enque(TPIData(TPIResult, data.mRequest), data.getID());
    ret = MTRUE;
  }
  if (id == ID_TO_NEXT_SLAVE) {
    MY_LOGD_IF(mIsTPILog, "TPI Receives slave image");
    mSlaveData.enque(BasicImgData(data.mData, data.mRequest), data.getID());
    ret = MTRUE;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL TPINode::onData(DataID id, const DualBasicImgData& data) {
  TRACE_FUNC_ENTER();
  CHECK_NULL_ASSERT(data.mRequest, "DataId %s: %s, Index(%d)",
                    ID2Name(id), mTPINodeName, mTPINodeIndex);
  TRACE_FUNC("Frame %d: %s arrived %s[%d]", data.mRequest->mRequestNo,
             ID2Name(id), mTPINodeName, mTPINodeIndex);
  MBOOL ret = MFALSE;
  if (id == ID_TO_NEXT_FULL || id == ID_TO_NEXT_SLAVE) {
    TPIRes TPIResult(data.mData);
    mData.enque(TPIData(TPIResult, data.mRequest), data.getID());
    ret = MTRUE;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL TPINode::onData(DataID id, const TPIData& data) {
  TRACE_FUNC_ENTER();
  CHECK_NULL_ASSERT(data.mRequest, "DataId %s: %s, Index(%d)",
                    ID2Name(id), mTPINodeName, mTPINodeIndex);
  TRACE_FUNC("Frame %d: %s arrived %s[%d]", data.mRequest->mRequestNo,
             ID2Name(id), mTPINodeName, mTPINodeIndex);
  MBOOL ret = MFALSE;
  mIsTPILog = data.mRequest->needTPILog() || TRACE_TPI_NODE;
  if (id == ID_TPI_TO_NEXT) {
    mData.enque(data, data.getID());
    ret = MTRUE;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL TPINode::onData(DataID id, const DepthImgData& data) {
  TRACE_FUNC_ENTER();
  CHECK_NULL_ASSERT(data.mRequest, "DataId %s: %s, Index(%d)",
                    ID2Name(id), mTPINodeName, mTPINodeIndex);
  TRACE_FUNC("Frame %d: %s arrived %s[%d]", data.mRequest->mRequestNo,
             ID2Name(id), mTPINodeName, mTPINodeIndex);
  MBOOL ret = MFALSE;
  if (id == ID_DEPTH_TO_VENDOR) {
    mDepthDatas.enque(data, data.getID());
    ret = MTRUE;
  } else if (id == ID_TOF_TO_NEXT) {
    mDepthDatas.enque(data, data.getID());
    ret = MTRUE;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL TPINode::onData(DataID id, const RequestPtr& request) {
  TRACE_FUNC_ENTER();
  CHECK_NULL_ASSERT(request, "DataId %s: %s, Index(%d)",
                    ID2Name(id), mTPINodeName, mTPINodeIndex);
  TRACE_FUNC("Frame %d: %s arrived %s[%d]", request->mRequestNo,
             ID2Name(id), mTPINodeName, mTPINodeIndex);
  MBOOL ret = MFALSE;
  mIsTPILog = request->needTPILog() || TRACE_TPI_NODE;
  if (id == ID_ROOT_TO_PRETPI) {
    TPIRes TPIResult(request->mSFPIn, request);
    mData.enque(TPIData(TPIResult, request), request->mRequestNo);
    ret = MTRUE;
  }
  TRACE_FUNC_EXIT();
  return ret;
}
IODemand TPINode::queryIODemand(const IOReqInfo& reqInfo,
                                const IODemandHint& hint) {
  IODemand demand;
  (void)hint;
  MBOOL checkHasMask = ((mGroupID == GID_A) && !mIsPreTPI)
                           ? HAS_TPI_YUV(reqInfo.mFeatureMask)
                           : HAS_TPI_YUV_R(reqInfo.mFeatureMask);
  if (checkHasMask) {
    demand.setRun(true);
    if (mWaitSlaveData) {
      IOStreamType stream;
      if (reqInfo.mGroupA) {
        stream = IOStreamType::PREVIEW;
        fillNextIO(demand, reqInfo.mGroupA, stream);
      }
      if (reqInfo.mGroupB) {
        stream = IOStreamType::PREVIEW_2;
        fillNextIO(demand, reqInfo.mGroupB, stream, mSlavePoolID);
      }
    } else {
      IOStreamType stream;
      fillNextIO(demand, reqInfo.mSensorIDs.mMaster, stream);
    }
  }
  return demand;
}

MVOID TPINode::fillNextIO(IODemand& demand,
                          const PPUtil::SENSOR_ID& sensorID,
                          const IOStreamType& stream,
                          const unsigned& poolID) {
  NextIO io(sensorID);
  io.mAttr.mReadOnly = mUseSharedInput;
  io.mAttr.mRatioCrop = mIsInputCrop;
  io.mAttr.mHighPriority = mUseSharedInput && (mQueueCount > 0);

  io.mPoolID = poolID;
  if (stream)
    io.mStream = stream;
  if (mSharedBufferPool != NULL) {
    io.mAttr.mOutAttr.setScale(mCustomSize);
    if (mPipeUsage.isScaledDispBuf() && (mGroupID == GID_A)
      && (mPipeUsage.isDivOnP2() || mPipeUsage.isDivOnVMDP())) {
      io.mAttr.mOutAttr.setScale(mPipeUsage.getScaledDisplaySize());
      io.mAttr.mLoselessCrop = true;
    }
  }
  demand.add(io, mSharedBufferPool);
}

MBOOL TPINode::onInit() {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  StreamingFeatureNode::onInit();
  this->addDataQueue(&mData);

  // remove due to support QUEUE this->setTimeoutMS(TPI_TIMEOUT_MS);
  enableDumpMask(sFilterTable, "fpipe.tpi");

  ret = mTPIMgr && (mSharedBufferPool != NULL) && initSettings();

  if (mWaitDepthData) {
    this->addDataQueue(&mDepthDatas);
  }
  if (mWaitSlaveData) {
    this->addDataQueue(&mSlaveData);
  }
  if (!ret) {
    MY_LOGE("TPIMgr=%p SharedPool=%p", mTPIMgr, mSharedBufferPool.get());
  }

  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL TPINode::onUninit() {
  TRACE_FUNC_ENTER();
  mTPIMgr = NULL;
  mSharedBufferPool = NULL;
  mWMapPool = NULL;
  mQueueExF0Pool = NULL;
  mQueueExF1Pool = NULL;
  mQueueExMEPool = NULL;
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL TPINode::onNodeStart() {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_STREAMING_TPI,
                            "TPI initPlugin timeout", 3000, 3000,
                            "TPI initPlugin");
  ret = initPlugin();
  prepareBufferPool();
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL TPINode::onNodeStop() {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  freeBufferPool();
  ret = uninitPlugin();
  TRACE_FUNC_EXIT();
  return ret;
}

void TPINode::onFlush() {
  CTM_NODE_SERIAL_POST_BLOCKING(_onFlush);
}

void TPINode::_onFlush() {
  TRACE_FUNC_ENTER();
  MUINT32 idleTime = mNodeSignal->getIdleTimeMS();
  MBOOL signalFlush = mNodeSignal->getStatus(NodeSignal::STATUS_IN_FLUSH);
  MBOOL needFlush = signalFlush || (idleTime > TPI_TIMEOUT_FLUSH_MS);
  if (needFlush) {
    mCurrQueueState = mPostEISQState = QueueState::FLUSH;
    flushQueue();
    mCurrQueueState = mPostEISQState = QueueState::NONE;
  }
  // wait MTKSAT N3D finish
  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "TPI : wait N3D finish");
  if (mPipeUsage.getTPMaskHasMtkSat() && mIsFirstTPI && mIsPreTPI) {
    MY_LOGD("wait MTKSAT flush +");
    if (mRequestMap.size() != 0) {
      sem_wait(&mEmptyMapFlag);
    }
    MY_LOGD("wait MTKSAT flush -");
    sem_post(&mEmptyMapFlag);
  }
  P2_CAM_TRACE_END(TRACE_DEFAULT);
  TRACE_FUNC_EXIT();
}

void TPINode::processEnque(uint32_t index) {
  CTM_NODE_SERIAL_POST(_processEnque, index);
}

void TPINode::_processEnque(uint32_t index) {
  TRACE_FUNC("Waitloop");
  TPIData& data = mData[index];

  BasicImgData slaveData;
  DepthImgData depthData;
  RequestPtr& request = data.mRequest;
  CHECK_NULL_ASSERT(request, "index %u", index);
  if (mWaitSlaveData) {
    slaveData = mSlaveData[index];
    data.mData.addSlave(slaveData.mData);
  }
  if (mWaitDepthData) {
    depthData = mDepthDatas[index];
    appendDepthMetaResult(data, depthData);
    data.mData.add(depthData.mData);
  }
  MBOOL need = MFALSE, bypass = MFALSE;
  TPIRes in, out;
  TPIQData recData;
  IOReq ioReq;
  NextIOList nextIOList;
  TRACE_FUNC_ENTER();
  P2_CAM_TRACE_REQ(TRACE_DEFAULT, request);
  in = data.mData;
  need = mIsPreTPI ? request->needTPIPreYuv()
                    : (mGroupID == GID_A) ? request->needTPIYuv()
                                          : request->needTPIYuv_R();
  bypass = request->needTPIBypass() || in.mIsFlush ||
           request->mIsFetchInputFailed;

  (mIsPreTPI) ? request->mTimer.startPreTPI(mTPINodeIndex)
              : request->mTimer.startTPI(mTPINodeIndex);

  markNodeEnter(request);
  TRACE_FUNC("Frame %d in Vendor", request->mRequestNo);
  TRACE_FUNC(
      "%s[%d][%d] sensor(%d) Frame %d process start need:%d div:%d inplace:%d"
      "bypass:%d isFlush:%d supportVMDPNode(P:%d R:%d)",
      mTPINodeName, mTPINodeIndex, mGroupID, mSensorIndex,
      request->mRequestNo, need, mIsDivNode, mIsInplace, bypass, in.mIsFlush,
      mPipeUsage.supportVMDPNode(SFN_HINT::PREVIEW),
      mPipeUsage.supportVMDPNode(SFN_HINT::RECORD));

  // TOOD(TPINode): add handle IOReq if need by next node
  if (mIsFirstTPI && !mIsPreTPI) {
    ioReq = request->popIOReq(this);
    parseNext(request, ioReq, nextIOList);
  }

  MBOOL result = MFALSE;
  initInRes(request, in);
  dumpInBuffer(request, in);
  if (need && !bypass) {
    prepareInRes(request, in);
    prepareOutRes(request, in, out);
    result = process(request, in, out, recData);
  }

  // post tpi queue (multithread): Flush after stop recording
  if (!need) {
    flushRecQueue();
  }

  MY_S_LOGD_IF(mIsTPILog, request->mLog,
      "%s[%d][%d] sensor(%d) Frame %d process done in %d ms, result:%d"
      "div:%d",
      mTPINodeName, mTPINodeIndex, mGroupID, mSensorIndex,
      request->mRequestNo,
      (mIsPreTPI) ? request->mTimer.getElapsedEnquePreTPI(mTPINodeIndex)
                  : request->mTimer.getElapsedEnqueTPI(mTPINodeIndex),
      result, mIsDivNode);
  if (!result) {
    handleBypass(request, in, out);
  }
  handleResultData(out, request, recData);
  dumpOutBuffer(request, out);
  (mIsPreTPI) ? request->mTimer.stopPreTPI(mTPINodeIndex)
              : request->mTimer.stopTPI(mTPINodeIndex);

  MUINT32 idleTime = mNodeSignal->getIdleTimeMS();
  MBOOL signalFlush = mNodeSignal->getStatus(NodeSignal::STATUS_IN_FLUSH);
  MBOOL needFlush = signalFlush || (idleTime > TPI_TIMEOUT_FLUSH_MS);
  if (needFlush) {
    mCurrQueueState = mPostEISQState = QueueState::FLUSH;
    flushQueue();
    mCurrQueueState = mPostEISQState = QueueState::NONE;
  }
  freeDataQueue(request->mRequestNo);
  TRACE_FUNC_EXIT();
}

MVOID TPINode::appendDepthMetaResult(TPIData& data,
                                     const DepthImgData& depthData) {
  // append DepthNode's output hal/app meta
  MY_S_LOGD_IF(data.mRequest->mLog.getLogLevel(), data.mRequest->mLog,
               "Frame %d, append depth result meta", data.mRequest->mRequestNo);
  data.mRequest->appendMetaResult(depthData.mData.mpCopyAppOut.get(),
                                  depthData.mData.mpCopyHalOut.get());
}

MBOOL TPINode::initSettings() {
  TRACE_FUNC_ENTER();
  mForceErase = mPipeUsage.supportVendorErase();
  mTPIUsage = mPipeUsage.getTPIUsage();
  mTPINodeIO = mTPIUsage.getTPIO(mTPIOEntry, mTPINodeIndex);
  mIsFirstTPI = (mTPINodeIndex == 0);
  mIsLastTPI = (mTPINodeIndex + 1) == mTPIUsage.getNodeCount(mTPIOEntry);
  mIsInplace = !!(mTPINodeIO.mNodeInfo.mNodeOption & TPI_NODE_OPT_INPLACE);
  mIsDivNode = !!(mTPINodeIO.mNodeInfo.mNodeOption & TPI_NODE_OPT_DIV);
  mIsDivPath = mTPIUsage.use(mTPIOEntry, TPIOUse::DIV);
  mUseDivDisplay = mTPIUsage.use(mTPIOEntry, TPIOUse::OUT_DISPLAY);
  mIsInputCrop = mTPIUsage.use(mTPIOEntry, TPIOUse::INPUT_CROP);
  mIsTPI_P_R = mTPIUsage.useEntry(TPIOEntry::YUV) &&
               mTPIUsage.useEntry(TPIOEntry::YUV_R);
  mIsPreTPI = mTPIOEntry == TPIOEntry::PRE_YUV;
  mQueueCount = mTPINodeIO.mNodeInfo.mQueueCount;
  mWaitDepthData =
      mIsFirstTPI &&
      (mPipeUsage.supportTOF() ||
       (mPipeUsage.supportDepth() && !mPipeUsage.supportBokeh()) ||
       (mPipeUsage.supportDepthP2() && !mPipeUsage.supportBokeh()));
  mWaitSlaveData = mIsFirstTPI && mPipeUsage.support3rdVSDoF();
  mInputInfo.mFormat = mSharedBufferPool->getImageFormat();
  mInputInfo.mSize = mSharedBufferPool->getImageSize();
  mInputInfo.mStride = mInputInfo.mSize.w;
  mCustomSize = mTPIUsage.getCustomSize(mTPIOEntry, MSize(0, 0));
  mUseSharedInput = mIsFirstTPI && mPipeUsage.supportSharedInput();
  mPostEISQState = mPrevQueueState = mCurrQueueState = QueueState::NONE;

  if (mQueueCount > 0) {
    mDelayCount = NSP2Util::property_get_int32(
        "vendor.debug.fpipe.tpi.delayCnt", TPI_RECORD_QUEUE_DELAY_CNT);
  }
  if (mWaitSlaveData) {
    mSlavePoolID = SLAVE_POOL_ID;
  }
  mUseOutXTRAW = property_get_int32("vendor.debug.tpi.outxtraw", 1);
  mIsFlusingDummy = property_get_bool("vendor.debug.tpi.flushdummy", 0) &&
                    !mPipeUsage.supportMultiTPI_EIS();
  TRACE_FUNC("mUseOutXTRAW %d", mUseOutXTRAW);

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL TPINode::initPlugin() {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "TPI:initPlugin");
  if (mTPIMgr) {
    ret = mTPIMgr->initNode(mTPINodeIO.mNodeInfo.mNodeID, getTPIConfig());
  }
  P2_CAM_TRACE_END(TRACE_DEFAULT);
  MY_LOGI("GID[%d]%s[%d]:initNode ret=%d", mGroupID, mTPINodeName,
          mTPINodeIndex, ret);
  TRACE_FUNC_EXIT();
  return ret;
}

TPI_ConfigInfo TPINode::getTPIConfig() const {
  TRACE_FUNC_ENTER();
  TPI_ConfigInfo config;
  config.mBufferInfo = mInputInfo;
  config.mIsFirstTPI = mIsFirstTPI;
  config.mIsLastTPI = mIsLastTPI;
  TRACE_FUNC_EXIT();
  return config;
}

MBOOL TPINode::prepareBufferPool() {
  TRACE_FUNC_ENTER();
  const MUINT32 BASE = 3;
  MBOOL ret = MFALSE;

  if (mSharedBufferPool != NULL) {
    MUINT32 maxSensorNum = mPipeUsage.supportMultiPhysical() ?
                          std::min<MUINT32>(mPipeUsage.getNumSensor(), 2) :
                          1;
    MUINT32 inCount = 0, outCount = 0;
    if (mIsPreTPI) {
      const auto& node = mTPINodeIO.mNodeInfo;

      // for input buffer count
      if (!mIsFirstTPI  // fist node reuse P1 Buffer
          && !(node.mPrevNodeOption & TPI_NODE_OPT_INPLACE) &&
          !mPipeUsage.supportPreTPINonInlineEIS()) {  // prev need out
        inCount += node.mTPIInCount * (1 + mQueueCount);
      }

      // for output buffer count * BASE(depth)
      if (!mIsInplace) {
        outCount += BASE * node.mTPIOutCount;
      }
    } else {  // Post TPI
      if (mIsFirstTPI) {
        MUINT32 count = BASE;
        allocate("fpipe.tpi.in", mSharedBufferPool, count);
        mSharedBufferPool->addQuota(0, count);
        if (mPipeUsage.supportMultiPhysical()) {
          mSharedBufferPool->addQuota(mSlavePoolID, count);
          allocate("fpipe.tpi.in.slave", mSharedBufferPool, count);
        }
      }
      inCount = maxSensorNum + mQueueCount;
      outCount = BASE + (mIsLastTPI ? 1 : 0);
      if (mIsLastTPI && mPipeUsage.supportBypassVMDP() &&
          !mIsDivNode && !mPipeUsage.supportMultiTPI_EIS()) {
        outCount = 1 + maxSensorNum;
      }
      outCount = outCount * mTPINodeIO.mNodeInfo.mTPIOutCount;
    }

    MY_LOGD(
        "inCount(%d) outCount(%d) maxSensorNum(%d) mQueueCount(%d) "
        "BASE(%d) mBufferInfoListCount(%zu) "
        "NodeInCount(%d) NodeOutCount(%d)",
        inCount, outCount, maxSensorNum, mQueueCount, BASE,
        mTPINodeIO.mNodeInfo.mBufferInfoListCount,
        mTPINodeIO.mNodeInfo.mTPIInCount, mTPINodeIO.mNodeInfo.mTPIOutCount);
    char str[256];
    int res = snprintf(str, sizeof(str), "fpipe.%s[%d].in", mTPINodeName,
                       mTPINodeIndex);
    MY_LOGE_IF((res < 0), "allocate buf snprintf FAIL!");
    allocate(str, mSharedBufferPool, inCount);
    res = snprintf(str, sizeof(str), "fpipe.%s[%d].out", mTPINodeName,
                   mTPINodeIndex);
    MY_LOGE_IF((res < 0), "allocate buf snprintf FAIL!");
    allocate(str, mSharedBufferPool, outCount);
    mSharedBufferPool->addQuota(mPoolID, inCount + outCount);
    ret = MTRUE;
  }

  // Prepare Warpmap pool
  if (mTPINodeIO.mNodeInfo.mNodeOption & TPI_NODE_OPT_NEED_WARP) {
    char bufname[32];
    int res = snprintf(bufname, sizeof(bufname), "%s.wmap%d", mTPINodeName,
                      mTPINodeIndex);
    MY_LOGE_IF((res < 0), "allocate buf snprintf FAIL!");

    PoolConfig config;
    MSize warpGridSize;
    MBOOL needCreatePool;
    if (mIsPreTPI) {
      const auto& cfg = mPipeUsage.getTPICustomConfig().mPreTPI;
      warpGridSize.w = cfg.mWarpWidth;
      warpGridSize.h = cfg.mWarpHeight;
      needCreatePool = mPipeUsage.supportPreTPIWarping() ?
                        MTRUE : MFALSE;
    } else {
      // TODO(TPI): Need to check WPE Size
      const auto& cfg = mPipeUsage.getTPICustomConfig().mPostTPI;
      warpGridSize.w = cfg.mWarpWidth;
      warpGridSize.h = cfg.mWarpHeight;
      needCreatePool = MTRUE;
    }
    if (needCreatePool) {
      if (warpGridSize.w < 2 || warpGridSize.w > 640 || warpGridSize.h < 2 ||
          warpGridSize.h > 480) {
        MY_LOGF(
            "plugin(%s) mWarpWidth(%d)/mWarpHEight(%d) "
            "must in 2x2 ~ 640x480 range! Change into default size",
            mTPINodeName, warpGridSize.w, warpGridSize.h);
      }
      config.size = warpGridSize;
      config.format = eImgFmt_WARP_2PLANE;
      config.usage = FatImageBufferPool::USAGE_HW_AND_SW;
      config.strideByteAlign = ByteAlign::ALIGN_16_Byte;
      mWMapPool = FatImageBufferPool::create(BUFFER_CLIENT_NAME,
                                                bufname, config);
      allocate(bufname, mWMapPool, 2 * (3 + 2));  // 2(warp1, warp2) x 4 depth
    }
  }

  // Prepare XTRAW output pool
  if (mIsPreTPI && mIsLastTPI && mQueueCount > 0 && mUseOutXTRAW) {
    const auto& cfg = mPipeUsage.getTPICustomConfig().mPreTPI;
    if (!cfg.mIsAccessImg) {
      TRACE_FUNC("pretpi prepare XTRAW pools");

      MSize f0Size, f1Size, meSize;
      for (int i = 0; i < 2; i++) {
        for (auto& it : mMCNRUsageMap[i]) {
          f0Size.w = std::max(f0Size.w, it.second.mP1F0Size.w);
          f0Size.h = std::max(f0Size.h, it.second.mP1F0Size.h);
          f1Size.w = std::max(f1Size.w, it.second.mP1F1Size.w);
          f1Size.h = std::max(f1Size.h, it.second.mP1F1Size.h);
          meSize.w = std::max(meSize.w, it.second.mP1MESize.w);
          meSize.h = std::max(meSize.h, it.second.mP1MESize.h);
          TRACE_FUNC("Sensor(%d) P1F0(%d,%d) P1F1(%d,%d) meSize(%d,%d)",
                     it.first.i32(), it.second.mP1F0Size.w,
                     it.second.mP1F0Size.h, it.second.mP1F1Size.w,
                     it.second.mP1F1Size.h, it.second.mP1MESize.w,
                     it.second.mP1MESize.h);
        }
      }
      PoolConfig config;
      if (mXTRAWFmtConv) {
        f0Size = align(f0Size, BUF_ALLOC_ALIGNMENT_BIT);
        config.size = f0Size;
        config.format = eImgFmt_MTK_YUV_P010;
        config.usage = ImageBufferPool::USAGE_HW_AND_SW;
        config.strideByteAlign = ByteAlign::ALIGN_16_Byte;
        mQueueExF0Pool = ImageBufferPool::create(BUFFER_CLIENT_NAME,
                                                 "fpipe.tpi.qf0", config);
        allocate("fpipe.tpi.qf0", mQueueExF0Pool, mQueueCount + 3);
      }

      f1Size = align(f1Size, BUF_ALLOC_ALIGNMENT_BIT);
      config.size = f1Size;
      config.format = eImgFmt_MTK_YUV_P012;
      config.usage = FatImageBufferPool::USAGE_HW_AND_SW;
      config.strideByteAlign = ByteAlign::ALIGN_16_Byte;
      mQueueExF1Pool = FatImageBufferPool::create(BUFFER_CLIENT_NAME,
                                                  "fpipe.tpi.qf1", config);
      allocate("fpipe.tpi.qf1", mQueueExF1Pool, mQueueCount + 3);

      config.size = meSize;
      config.format = eImgFmt_Y8;
      config.usage = FatImageBufferPool::USAGE_HW_AND_SW;
      config.strideByteAlign = ByteAlign::ALIGN_16_Byte;
      mQueueExMEPool = FatImageBufferPool::create(BUFFER_CLIENT_NAME,
                                                  "fpipe.tpi.qme", config);
      allocate("fpipe.tpi.qme", mQueueExMEPool, mQueueCount + 3);

      TRACE_FUNC("mQueueExF0Pool(%p) mQueueExF1Pool(%p) mQueueExMEPool(%p)",
                 mQueueExF0Pool.get(), mQueueExF1Pool.get(),
                 mQueueExMEPool.get());
    }
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MVOID TPINode::freeBufferPool() {
  if (mWMapPool) {
    mWMapPool->destroy(mWMapPool);
  }
  if (mQueueExF0Pool) {
    mQueueExF0Pool->destroy(mQueueExF0Pool);
  }
  if (mQueueExF1Pool) {
    mQueueExF1Pool->destroy(mQueueExF1Pool);
  }
  if (mQueueExMEPool) {
    mQueueExMEPool->destroy(mQueueExMEPool);
  }
}

MBOOL TPINode::uninitPlugin() {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "TPI:uninitPlugin");
  if (mTPIMgr) {
    ret = mTPIMgr->uninitNode(mTPINodeIO.mNodeID);
  }
  P2_CAM_TRACE_END(TRACE_DEFAULT);
  MY_LOGI("GID[%d]%s[%d]:uninitNode ret=%d mgr=%p", mGroupID, mTPINodeName,
          mTPINodeIndex, ret, mTPIMgr);
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL TPINode::initInRes(const RequestPtr& request, TPIRes& in) {
  TRACE_FUNC_ENTER();
  in.mRequestA = in.mRequestB = request;
  if (mIsFirstTPI) {
    auto setTP = [&](TPI_BUFFER_ID tpId, TPI_BUFFER_ID sfpId) {
      auto sfpImg = in.getSFP(sfpId);
      if (sfpImg) {
        auto pqInfo = sfpImg.getPQInfo();
        in.setTP(tpId, sfpImg, pqInfo);
        TRACE_FUNC("setTP(%s) = getSFP(%s) (%p) PQ=%s", toBufferName(tpId),
                   toBufferName(sfpId), sfpImg.getBufPtr(),
                   PPUtil::PQInfo::toString(pqInfo.get()).c_str());
      }
    };

    if (mIsPreTPI) {
      setTP(TPI_BUFFER_ID_MTK_OUT_YUV_SCALE, TPI_BUFFER_ID_MTK_YUV_SCALE);
      setTP(TPI_BUFFER_ID_MTK_OUT_YUV_SCALE_2, TPI_BUFFER_ID_MTK_YUV_SCALE_2);
      setTP(TPI_BUFFER_ID_MTK_YUV_EXT, TPI_BUFFER_ID_MTK_YUV_EXT);
      setTP(TPI_BUFFER_ID_MTK_YUV_EXT_SCALE, TPI_BUFFER_ID_MTK_YUV_EXT_SCALE);
      setTP(TPI_BUFFER_ID_MTK_YUV_EXT_2, TPI_BUFFER_ID_MTK_YUV_EXT_2);
      setTP(TPI_BUFFER_ID_MTK_YUV_EXT_SCALE_2,
            TPI_BUFFER_ID_MTK_YUV_EXT_SCALE_2);
      // for 3 in 2 out
      setTP(TPI_BUFFER_ID_MTK_YUV_3, TPI_BUFFER_ID_MTK_YUV_3);
      setTP(TPI_BUFFER_ID_MTK_YUV_SCALE_3, TPI_BUFFER_ID_MTK_YUV_SCALE_3);
      setTP(TPI_BUFFER_ID_MTK_YUV_EXT_3, TPI_BUFFER_ID_MTK_YUV_EXT_3);
      setTP(TPI_BUFFER_ID_MTK_YUV_EXT_SCALE_3,
            TPI_BUFFER_ID_MTK_YUV_EXT_SCALE_3);
      // set Full FOV buffer
      setTP(TPI_BUFFER_ID_MTK_FULL_FOV_1, TPI_BUFFER_ID_MTK_FULL_FOV_1);
      setTP(TPI_BUFFER_ID_MTK_FULL_FOV_2, TPI_BUFFER_ID_MTK_FULL_FOV_2);
      setTP(TPI_BUFFER_ID_MTK_FULL_FOV_3, TPI_BUFFER_ID_MTK_FULL_FOV_3);
      // set FE buffer
      setTP(TPI_BUFFER_ID_MTK_FE_1, TPI_BUFFER_ID_MTK_FE_1);
      setTP(TPI_BUFFER_ID_MTK_FE_2, TPI_BUFFER_ID_MTK_FE_2);
      setTP(TPI_BUFFER_ID_MTK_FE_3, TPI_BUFFER_ID_MTK_FE_3);
    }
    setTP(TPI_BUFFER_ID_MTK_OUT_YUV, TPI_BUFFER_ID_MTK_YUV);
    setTP(TPI_BUFFER_ID_MTK_OUT_YUV_2, TPI_BUFFER_ID_MTK_YUV_2);
    setTP(TPI_BUFFER_ID_MTK_OUT_DEPTH, TPI_BUFFER_ID_MTK_DEPTH);
    setTP(TPI_BUFFER_ID_MTK_OUT_DEPTH_INTENSITY,
          TPI_BUFFER_ID_MTK_DEPTH_INTENSITY);

    request->getTPIMeta(in);
  }
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL TPINode::prepareInRes(const RequestPtr& request, TPIRes& in) {
  TRACE_FUNC_ENTER();
#if TPI_RUN_SYNC_CACHE
  if (mIsFirstTPI) {
    auto sfpCacheInvalid = [&](TPI_BUFFER_ID id) {
      auto img = in.getSFP(id);
      if (img) {
        img.syncCache(mcam::eCACHECTRL_INVALID);
      }
    };

    if (mIsPreTPI) {
      sfpCacheInvalid(TPI_BUFFER_ID_MTK_YUV_3);    // S2F0

      sfpCacheInvalid(TPI_BUFFER_ID_MTK_YUV_SCALE);    // S0F1
      sfpCacheInvalid(TPI_BUFFER_ID_MTK_YUV_SCALE_2);  // S1F1
      sfpCacheInvalid(TPI_BUFFER_ID_MTK_YUV_SCALE_3);  // S2F1

      sfpCacheInvalid(TPI_BUFFER_ID_MTK_YUV_EXT);          // S0ExF0
      sfpCacheInvalid(TPI_BUFFER_ID_MTK_YUV_EXT_SCALE);    // S0ExF1
      sfpCacheInvalid(TPI_BUFFER_ID_MTK_YUV_EXT_2);        // S1ExF0
      sfpCacheInvalid(TPI_BUFFER_ID_MTK_YUV_EXT_SCALE_2);  // S1ExF1
      sfpCacheInvalid(TPI_BUFFER_ID_MTK_YUV_EXT_3);        // S2ExF0
      sfpCacheInvalid(TPI_BUFFER_ID_MTK_YUV_EXT_SCALE_3);  // S2ExF1
    }

    sfpCacheInvalid(TPI_BUFFER_ID_MTK_YUV);    // S0F0
    sfpCacheInvalid(TPI_BUFFER_ID_MTK_YUV_2);  // S1F0
  }
#endif
  updateBufferOwner(request, in.mSFP);
  updateBufferOwner(request, in.mTP);
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL TPINode::prepareOutRes(const RequestPtr& request,
                             const TPIRes& in,
                             TPIRes& out) {
  TRACE_FUNC_ENTER();

  if (mP2GMgr[0]) {
    setMCNRUsageMap(GID_A, mP2GMgr[0]->getMCNRUsageMap());
  }
  if (mP2GMgr[1]) {
    setMCNRUsageMap(GID_B, mP2GMgr[1]->getMCNRUsageMap());
  }

  out.mMeta = in.mMeta;
  out.mSFP = in.mSFP;
  out.mIsPreTPI = in.mIsPreTPI;
  out.mSFPIn = in.mSFPIn;
  for (auto& prev : mTPINodeIO.mPrevPortMap) {
    unsigned inID = prev.first;
    auto first = prev.second.begin();
    if (first != prev.second.end()) {
      unsigned outID = first->mPort;
      auto buf = in.getTP(outID);
      if (buf) {
        auto pqInfo = buf.getPQInfo();
        TRACE_FUNC("setTP(%s) = getTP(%s)(%p) PQ(%s)", toBufferName(inID),
                   toBufferName(outID), buf.getBufPtr(),
                   PPUtil::PQInfo::toString(pqInfo.get()).c_str());
        out.setTP(inID, buf, pqInfo);
      } else {
        TRACE_FUNC("getTP(%s) is nullptr", toBufferName(outID));
      }
    }
  }

  // prepare first preTPI
  if (mIsFirstTPI && mIsPreTPI) {
    auto expandExtraBuffer = [&](TPI_BUFFER_ID id) {
      auto buf = in.getTP(id);
      if (buf) {
        auto pqInfo = buf.getPQInfo();
        TRACE_FUNC("setTP(%s) = getTP(%s)(%p) PQ(%s)", toBufferName(id),
                toBufferName(id), buf.getBufPtr(),
                PPUtil::PQInfo::toString(pqInfo.get()).c_str());
        out.setTP(id, buf, pqInfo);
      } else {
        TRACE_FUNC("getTP(%s) is nullptr", toBufferName(id));
      }
    };

    expandExtraBuffer(TPI_BUFFER_ID_MTK_YUV_EXT);
    expandExtraBuffer(TPI_BUFFER_ID_MTK_YUV_EXT_SCALE);
    expandExtraBuffer(TPI_BUFFER_ID_MTK_YUV_EXT_2);
    expandExtraBuffer(TPI_BUFFER_ID_MTK_YUV_EXT_SCALE_2);
    expandExtraBuffer(TPI_BUFFER_ID_MTK_YUV_3);
    expandExtraBuffer(TPI_BUFFER_ID_MTK_YUV_SCALE_3);
    expandExtraBuffer(TPI_BUFFER_ID_MTK_YUV_EXT_3);
    expandExtraBuffer(TPI_BUFFER_ID_MTK_YUV_EXT_SCALE_3);
    expandExtraBuffer(TPI_BUFFER_ID_MTK_FULL_FOV_1);
    expandExtraBuffer(TPI_BUFFER_ID_MTK_FULL_FOV_2);
    expandExtraBuffer(TPI_BUFFER_ID_MTK_FULL_FOV_3);
    expandExtraBuffer(TPI_BUFFER_ID_MTK_FE_1);
    expandExtraBuffer(TPI_BUFFER_ID_MTK_FE_2);
    expandExtraBuffer(TPI_BUFFER_ID_MTK_FE_3);
  }

  // use main1 input as output buffer initialize
  BasicImg inYuv = out.getTP(TPI_BUFFER_ID_MTK_YUV);
  // pretpi use GID_A
  if (mIsPreTPI) {
    out.setZoomROI(inYuv.mTransform.applyTo(request->getZoomROI(GID_A)), GID_A);
    out.setZoomROI(inYuv.mTransform.applyTo(request->getZoomROI(GID_B)), GID_B);
  } else {
    GID srcGid = !mPipeUsage.supportP2GroupB() ? GID_A : mGroupID;
    out.setZoomROI(inYuv.mTransform.applyTo(request->getZoomROI(srcGid)));
  }

  for (unsigned i = 0; i < mTPINodeIO.mNodeInfo.mBufferInfoListCount; ++i) {
    BasicImg buffer;
    bool needWarpAlloc = false;
    bool needBufAlloc = false;
    unsigned srcId = TPI_BUFFER_ID_UNKNOWN;
    unsigned id = mTPINodeIO.mNodeInfo.mBufferInfoList[i].mBufferID;

    if (id == TPI_BUFFER_ID_MTK_OUT_YUV_SCALE) {
      srcId = TPI_BUFFER_ID_MTK_YUV_SCALE;
    } else if (id == TPI_BUFFER_ID_MTK_OUT_YUV_SCALE_2) {
      srcId = TPI_BUFFER_ID_MTK_YUV_SCALE_2;
    } else if (id == TPI_BUFFER_ID_MTK_OUT_YUV) {
      srcId = TPI_BUFFER_ID_MTK_YUV;
      needBufAlloc = mIsInplace && out.mIsSFPInBuf.count(out.getTP(srcId)) == 0
                         ? false
                         : true;
    } else if (id == TPI_BUFFER_ID_MTK_OUT_YUV_2) {
      srcId = TPI_BUFFER_ID_MTK_YUV_2;
      needBufAlloc = mIsInplace && out.mIsSFPInBuf.count(out.getTP(srcId)) == 0
                         ? false
                         : true;
    } else if ((id == TPI_BUFFER_ID_MTK_OUT_WARP ||
                id == TPI_BUFFER_ID_MTK_OUT_WARP_P) &&
               out.getTP(TPI_BUFFER_ID_MTK_YUV)) {
      needWarpAlloc = true;
    } else if ((id == TPI_BUFFER_ID_MTK_OUT_WARP_R ||
                id == TPI_BUFFER_ID_MTK_OUT_WARP_2) &&
               needOutputRecord(request)) {
      // if no rec, no need to acquire
      needWarpAlloc = true;
    } else if (id == TPI_BUFFER_ID_MTK_OUT_DISPLAY) {
      srcId = TPI_BUFFER_ID_MTK_YUV;
      needBufAlloc = mIsInplace ? false : true;
    } else if (id == TPI_BUFFER_ID_MTK_OUT_RECORD &&
               needOutputRecord(request)) {
      srcId = TPI_BUFFER_ID_MTK_YUV;
      needBufAlloc = mIsInplace ? false : true;
    } else {
      // TRACE_FUNC("ignore buffer(%s)", toBufferName(id));
      continue;
    }

    TRACE_FUNC("prepare buffer(%s) src(%s) needBufAlloc(%d) needWarpAlloc(%d)",
               toBufferName(id), toBufferName(srcId), needBufAlloc,
               needWarpAlloc);

    // for pretpi last queue node
    if (mIsPreTPI && mIsLastTPI &&
        (mPipeUsage.getSFPCfg().mOutGroupMode == SFPIO::GroupMode::BY_PV_VR ||
         mPipeUsage.supportPreTPINonInlineEIS()) &&
        id == TPI_BUFFER_ID_MTK_OUT_YUV_2 &&
        (mQueueCount + mPipeUsage.getEISQueueSize() > 0) &&
        !request->hasRecordOutput()) {
      MY_LOGD_IF(mIsTPILog,
                 "ignore create OUT_YUV_2 due to no record buffer in DivOut");
      continue;
    }

    if (needWarpAlloc) {
      buffer.mBuffer = mWMapPool->requestIIBuffer();
      TRACE_FUNC("request warpmap mWMapPool(%p) mBuffer(%p)", mWMapPool.get(),
                 buffer.mBuffer.get());
      out.setTP(id, buffer, nullptr);
    } else if (needBufAlloc) {
      buffer.mBuffer = mSharedBufferPool->requestIIBuffer(mPoolID);
      TRACE_FUNC("request mSharedBufferPool(%p), src(%s) mBuffer(%p)",
                 mSharedBufferPool.get(), toBufferName(srcId),
                 buffer.mBuffer.get());

      if (mForceErase) {
        buffer.mBuffer->erase();
      }

      if (srcId == TPI_BUFFER_ID_UNKNOWN || !out.getTP(srcId)) {
        srcId = TPI_BUFFER_ID_MTK_YUV;
        MY_LOGW_IF(mIsTPILog, "buffer(%s) change to use default src(%s)",
                toBufferName(id), toBufferName(srcId));
      }

      inYuv = out.getTP(srcId);
      if (inYuv) {
        TRACE_FUNC("setAllInfo(%s), src(%s), pqInfo=%s", toBufferName(id),
                   toBufferName(srcId),
                   PPUtil::PQInfo::toString(inYuv.getPQInfo().get()).c_str());
        buffer.setAllInfo(inYuv);
      } else {
        MY_LOGW("buffer(%s) didn't use src info", toBufferName(id));
      }
      out.setTP(id, buffer, buffer.getPQInfo());
    } else if (srcId != TPI_BUFFER_ID_UNKNOWN) {
      // Deal with inplace case
      prepareOutResInplace(out, id, srcId);
    } else {
      MY_LOGW("fail to prepare buffer(%s)", toBufferName(id));
    }
  }
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID TPINode::prepareOutResInplace(TPIRes& out, unsigned id, unsigned srcId) {
  MBOOL isRecordId = (id == TPI_BUFFER_ID_MTK_OUT_RECORD) ||
                     (id == TPI_BUFFER_ID_MTK_OUT_YUV_2) ||
                     ((id == TPI_BUFFER_ID_MTK_OUT_YUV) &&
                      (mTPIOEntry == TPIOEntry::YUV_R));
  auto src = out.getTP(srcId);
  if (!src) {
    MY_LOGW_IF(mIsTPILog, "buffer(%s) didn't have src info, switch to %s.",
            toBufferName(srcId), toBufferName(TPI_BUFFER_ID_MTK_YUV));
    srcId = TPI_BUFFER_ID_MTK_YUV;
    src = out.getTP(srcId);
  }
  TRACE_FUNC("setTP(%s) = %s", toBufferName(id), toBufferName(srcId));
  if (isRecordId && mTPIQueue.size() && mIsInplace && !mIsPreTPI) {
    auto qSrc = mTPIQueue.front();
    out.setTP(id, qSrc.mInput, qSrc.mInput.getPQInfo());
  } else {
    out.setTP(id, src, src.getPQInfo());
  }
}

MBOOL TPINode::prepareOutResWarpOnly(const RequestPtr& request,
                                     const TPIRes& in,
                                     TPIRes& out) {
  TRACE_FUNC_ENTER();
  for (unsigned i = 0; i < mTPINodeIO.mNodeInfo.mBufferInfoListCount; ++i) {
    BasicImg buffer;
    unsigned id = mTPINodeIO.mNodeInfo.mBufferInfoList[i].mBufferID;

    if ((id == TPI_BUFFER_ID_MTK_OUT_WARP_2 ||
         id == TPI_BUFFER_ID_MTK_OUT_WARP_R) &&
        needOutputRecord(request)) {
      buffer.mBuffer = mWMapPool->requestIIBuffer();
      TRACE_FUNC("request Rec warpmap mWMapPool(%p) mBuffer(%p)",
                 mWMapPool.get(), buffer.mBuffer.get());
      out.setTP(id, buffer, nullptr);
    } else {
      continue;
    }
  }
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL TPINode::updateBufferOwner(const RequestPtr& request,
                                 TPIRes::BasicImgMap& map) {
  (void)request;
  TRACE_FUNC_ENTER();
  if (mSharedBufferPool != NULL) {
    for (auto& it : map) {
      mSharedBufferPool->changeOwner(mPoolID, it.second.mBuffer);
    }
  }
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL TPINode::process(RequestPtr& request,
                       const TPIRes& in,
                       TPIRes& out,
                       TPIQData& outQData) {
  (void)request;
  TRACE_FUNC_ENTER();
  char traceName[80] = {0};
  int res = snprintf(traceName, sizeof(traceName), "%s %u",
                     mTPINodeName, mTPINodeIndex);
  MY_LOGE_IF((res < 0), "allocate buf snprintf FAIL!");
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, traceName);
  MBOOL ret = MFALSE;

  BasicImg inputYuv = out.getTP(TPI_BUFFER_ID_MTK_YUV);

  TPI_Meta meta[TPI_META_ID_MTK_MAX_NUM];
  TPI_Image img[TPI_BUFFER_ID_MTK_MAX_NUM];
  TPI_EnqueInfo enqueInfo;
  TPI_Data tpiData;
  RequestPtr req = (mIsFirstTPI && mIsPreTPI) ? request : nullptr;
  unsigned imgCount = out.getImgArray(img, TPI_BUFFER_ID_MTK_MAX_NUM, req);
  unsigned metaCount = out.getMetaArray(meta, TPI_META_ID_MTK_MAX_NUM);
  bool isBefore = true;
  PPUtil::AutoLog log(MAKE_PRINTER_D());
  dumpLog(log, request, isBefore, in, out, meta, metaCount, img, imgCount);

  (mIsPreTPI) ? request->mTimer.startEnquePreTPI(mTPINodeIndex)
              : request->mTimer.startEnqueTPI(mTPINodeIndex);
  if (!request->needTPIBypass(mTPINodeIO.mNodeInfo.mNodeID)) {
    prepareEnqueInfo(request, enqueInfo);
    processN3DQueue(request, out);
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_STREAMING_TPI,
                               "TPI enqueNode timeout", 2000, 2000,
                               "TPI enqueNode");
    ret = mTPIMgr->enqueNode(mTPINodeIO.mNodeInfo.mNodeID, enqueInfo, meta,
                             metaCount, img, imgCount, tpiData, traceName);
  }
  isBefore = false;

  (mIsPreTPI) ? request->mTimer.stopEnquePreTPI(mTPINodeIndex)
              : request->mTimer.stopEnqueTPI(mTPINodeIndex);

  setLoseLessVar(request, tpiData);
  filterResult(request, img, imgCount, tpiData);
  processEarlyRelease(request, img, imgCount);
  if (mIsPreTPI) {
    if (mPipeUsage.supportPreTPINonInlineEIS() && mIsLastTPI) {
      processNIRecData(request, tpiData, outQData, out);
    } else {
      processQueueData(request, img, imgCount, tpiData, out);
    }
  } else if (mIsDivNode) {  // post tpi queue
    processRecData(request, inputYuv, tpiData, outQData, out);
  } else if (mQueueCount > 0 && mTPIOEntry == TPIOEntry::YUV_R) {
    // post tpi queue (multithread)
    processRecQueueData(request, inputYuv, tpiData, outQData, out);
  }
  processImgSrc(request, img, imgCount, out);
  bool updateDstSize = true;
  if (mIsPreTPI) {
    updateDstSize = false;
    TRACE_FUNC(" PreTPI has margin so UpdateDstSize(%d) ", updateDstSize);
  }
  out.updateViewInfo(getName(), request->mLog, img, imgCount, updateDstSize);

  dumpLog(log, request, isBefore, in, out, meta, metaCount, img, imgCount);

  TRACE_FUNC_EXIT();
  return ret;
}

MVOID TPINode::prepareEnqueInfo(const RequestPtr& request,
                                TPI_EnqueInfo& enqueInfo) {
  auto& log = request->mLog;
  // Bring some info that plugin can receive from TPINode
  enqueInfo.frame = request->mRequestNo;
  enqueInfo.mMWRequestNo = log.getLogMWRequestID();
  enqueInfo.mMWFrameNo = request->mMWFrameNo;
  enqueInfo.masterID = request->getMasterID().i32();
  enqueInfo.mTimestamp = request->getMasterTimestamp();
  enqueInfo.mWarpOutSizeA = getWarpOutSize(GID_A);
  enqueInfo.mWarpOutSizeB = getWarpOutSize(GID_B);
  enqueInfo.mTPIReqInfo = request->mTPIReqInfo;
  enqueInfo.mIsFlushing = mIsPreTPI ? (mCurrQueueState == QueueState::FLUSH)
                                    : (mPostEISQState == QueueState::FLUSH);
  enqueInfo.mCB = onPipeCB;
  enqueInfo.mParent = this;
}

std::map<MINT32, MSize> TPINode::getWarpOutSize(GID gid) {
  std::map<MINT32, MSize> warpOutSize;
  int group = (gid == GID_A) ? 0 : 1;

  for (auto& it : mMCNRUsageMap[group]) {
    MINT32 sid = it.first.i32();
    warpOutSize[sid] = it.second.mFnSizes[0];
    TRACE_FUNC("GID(%d) warpOutSize[sid %d] = (%d,%d)", gid, sid,
               it.second.mFnSizes[0].w, it.second.mFnSizes[0].h);
  }
  return warpOutSize;
}

MVOID TPINode::setLoseLessVar(RequestPtr& request,
                              const TPI_Data& data) {
  TRACE_FUNC_ENTER();
  if (mPipeUsage.isScaledDispBuf() &&
      (mPipeUsage.supportPreTPINonInlineEIS() ||
       mPipeUsage.supportNonInlineEIS() ||
       mPipeUsage.supportMultiTPI_EIS()) &&
      !mPipeUsage.supportTPI_EIS() &&
      mIsPreTPI && mIsLastTPI && mCurrQueueState != QueueState::FLUSH) {
    MSize dstSize = mPipeUsage.getScaledDisplaySize();
    if (isValid(data.mLoseLessCrop.s)) {
      if (data.mLoseLessCrop.s.h >= dstSize.h &&
          data.mLoseLessCrop.s.w >= dstSize.w) {
        request->setVar<MRectF>(SFP_VAR::LOSELESS_ROI, data.mLoseLessCrop);
      } else {
        MY_LOGF("PreTPI 4K Noninline eis needs to set loselesscrop and size"
                "should be bigger than dstsize!");
      }
    }
  }
  TRACE_FUNC_EXIT();
}

MVOID TPINode::filterResult(const RequestPtr& request,
                            TPI_Image img[],
                            unsigned imgCount,
                            TPI_Data& result) {
  TRACE_FUNC_ENTER();
  (void)request;
  (void)img;
  (void)imgCount;
  if (mIsPreTPI) {
    MY_LOGD_IF(mIsTPILog, "mQueueCmd=%s mLoseLessCrop(" MCropF_STR ")",
               toStr(result.mQueueCmd), MCropF_ARG(result.mLoseLessCrop));
  } else {
    MBOOL useQueueCmd = (mIsDivNode ||
                         (mQueueCount > 0 && mTPIOEntry == TPIOEntry::YUV_R));
    if (!useQueueCmd) {
      result.mQueueCmd = TPI_DATA_QUEUE_CMD_NONE;
    }
  }
  TRACE_FUNC_EXIT();
}

MVOID TPINode::processN3DQueue(const RequestPtr& request, TPIRes& out) {
  if (mPipeUsage.getTPMaskHasMtkSat() && mIsFirstTPI && mIsPreTPI) {
    const uint32_t requestNo = request->mRequestNo;
    const uint32_t frameNo = request->mMWFrameNo;
    // Need to check all FE is null or not to prevent leak
    auto bufFE1 = out.getTP(TPI_BUFFER_ID_MTK_FE_1);
    auto bufFE2 = out.getTP(TPI_BUFFER_ID_MTK_FE_2);
    auto bufFE3 = out.getTP(TPI_BUFFER_ID_MTK_FE_3);
    if (bufFE1 || bufFE2 || bufFE3) {
      {  // lock for prevent race condition
        std::lock_guard<std::mutex> __l(mRequestLock);
        MY_LOGD_IF(mIsTPILog, "MTKSAT Hold R:%u F:%u", requestNo, frameNo);
        mRequestMap.emplace(std::make_pair(requestNo, request));
        // try to lay down empty flag
        sem_trywait(&mEmptyMapFlag);
      }  // end lock
    } else {
      MY_LOGW("No FE buffer! MTKSAT no need to queue R:%u", requestNo);
    }
  }
}

MVOID TPINode::restoreResIn(const TPIQData& flushedData, TPIRes& in) {
  auto inYuv = flushedData.mInput;
  auto pqInfo = inYuv.getPQInfo();
  in.setSFP(TPI_BUFFER_ID_MTK_YUV, inYuv);
  in.setTP(TPI_BUFFER_ID_MTK_OUT_YUV, inYuv, pqInfo);
  flushedData.mRequest->getTPIMeta(in);
}

MVOID TPINode::processFlushedData(const TPIQData& flushedData) {
  const auto& inputImg = flushedData.mInput;
  RequestPtr recReq = flushedData.mRequest;
  MY_LOGD_IF(mIsTPILog, "Process flushed frame(%d)",
             flushedData.mRequest->mRequestNo);
  TPIRes in, out;
  TPIQData qData;
  MBOOL result = MFALSE;
  restoreResIn(flushedData, in);
  prepareOutRes(recReq, in, out);
  result = process(recReq, in, out, qData);
  if (!result) {
    handleBypass(recReq, in, out);
  }
  handleFlushQueueData(recReq, out);
}

MVOID TPINode::processNonInlineFlushedData(const TPIQData& flushedData) {
  RequestPtr recReq = flushedData.mRequest;
  MY_LOGD_IF(mIsTPILog, "Process NonInline flushed frame(%d)",
          flushedData.mRequest->mRequestNo);
  TPIRes in, out;
  TPIQData qData;
  MBOOL result = MFALSE;
  prepareOutResWarpOnly(recReq, in, out);
  result = process(recReq, in, out, qData);
  if (!result) {
    handleBypass(recReq, in, out);
  }
  handleFlushNonInlineQueueData(recReq, out);
}

MVOID TPINode::processRecData(const RequestPtr& request,
                              const BasicImg& input,
                              const TPI_Data& tpiData,
                              TPIQData& recQData,
                              TPIRes& out) {
  TRACE_FUNC_ENTER();
  const Feature::ILog& log = request->mLog;
  if (tpiData.mQueueCmd == TPI_DATA_QUEUE_CMD_PUSH ||
      tpiData.mQueueCmd == TPI_DATA_QUEUE_CMD_PUSH_POP) {
    auto pqInfo = input.getPQInfo();
    MY_LOGV("%s", PPUtil::PQInfo::toString(pqInfo.get()).c_str());

    if (!request->hasRecordOutput()) {
      MY_S_LOGE(log, "QueueCmd=%d(%s) but record buffer not exist",
                tpiData.mQueueCmd, toStr(tpiData.mQueueCmd));
    }
    TPIQData qData(mPipeUsage.supportTPI_RQQ() ? request : NULL, input);
    mTPIQueue.push(qData);

    if (tpiData.mQueueCmd == TPI_DATA_QUEUE_CMD_PUSH) {
      qData.mPushOnly = MTRUE;
      mPostEISQState = QueueState::PUSH;
    } else if (tpiData.mQueueCmd == TPI_DATA_QUEUE_CMD_PUSH_POP) {
      qData = mTPIQueue.front();
      mTPIQueue.pop();
      BasicImg recOut = out.getTP(TPI_BUFFER_ID_MTK_OUT_RECORD);
      recOut.setAllInfo(qData.mInput);
      out.setTP(TPI_BUFFER_ID_MTK_OUT_RECORD, recOut, pqInfo);
      // update zooomROI on ROI2
      BasicImg inYuv = out.getTP(TPI_BUFFER_ID_MTK_YUV);
      out.setZoomROI(
              qData.mInput.mTransform.applyTo(
              qData.mRequest->getZoomROI(mGroupID)), GID_B);
      mPostEISQState = QueueState::PUSH_POP;
    }
    out.setTP(TPI_BUFFER_ID_MTK_Q_RECORD_IN, qData.mInput, pqInfo);
    recQData = qData;
  } else if (tpiData.mQueueCmd == TPI_DATA_QUEUE_CMD_FLUSH) {
    auto pqInfo = input.getPQInfo();
    auto flushYUV = input;
    BasicImg recOut = out.getTP(TPI_BUFFER_ID_MTK_OUT_RECORD);
    recOut.setAllInfo(input);
    out.setTP(TPI_BUFFER_ID_MTK_OUT_RECORD, recOut, pqInfo);
    out.setTP(TPI_BUFFER_ID_MTK_Q_RECORD_IN, flushYUV, pqInfo);
    // update zooomROI from queue
    out.setZoomROI(input.mTransform.applyTo(
                  request->getZoomROI(mGroupID)), GID_B);
    mPostEISQState = QueueState::FLUSH;
  } else {  // TPI_DATA_QUEUE_CMD_NONE || TPI_DATA_QUEUE_CMD_POP_ALL
    // stopRecording
    mPostEISQState = QueueState::FLUSH;
    flushQueue();
    mPostEISQState = QueueState::NONE;
  }

  MY_LOGW_IF(mTPIQueue.size() > mQueueCount,
             "QueueSize(%zu) exceeds mQueueCount(%d)", mTPIQueue.size(),
             mQueueCount);
  MY_S_LOGI_IF(log.getLogLevel(), log, "Req=%d QueueCmd=%d(%s) QueueSize=%zu",
               request->mRequestNo, tpiData.mQueueCmd, toStr(tpiData.mQueueCmd),
               mTPIQueue.size());
  TRACE_FUNC("Post EIS QState: [%d]", mPostEISQState);
  TRACE_FUNC_EXIT();
}

// post tpi queue (multithread)
MVOID TPINode::processRecQueueData(const RequestPtr& request,
                                   const BasicImg& input,
                                   const TPI_Data& tpiData,
                                   TPIQData& recQData,
                                   TPIRes& out) {
  TRACE_FUNC_ENTER();
  const Feature::ILog& log = request->mLog;
  GID srcGid = mGroupID;
  if (!mPipeUsage.supportP2GroupB()) {
    srcGid = GID_A;
  }

  if (tpiData.mQueueCmd == TPI_DATA_QUEUE_CMD_PUSH ||
      tpiData.mQueueCmd == TPI_DATA_QUEUE_CMD_PUSH_POP) {
    auto pqInfo = input.getPQInfo();
    MY_LOGV("%s", PPUtil::PQInfo::toString(pqInfo.get()).c_str());

    if (!request->hasRecordOutput()) {
      MY_S_LOGE(log, "QueueCmd=%d(%s) but record buffer not exist",
                tpiData.mQueueCmd, toStr(tpiData.mQueueCmd));
    }
    TPIQData qData(mPipeUsage.supportTPI_RQQ() ? request : NULL, input);
    mTPIQueue.push(qData);

    if (tpiData.mQueueCmd == TPI_DATA_QUEUE_CMD_PUSH) {
      qData.mPushOnly = MTRUE;
      mPostEISQState = QueueState::PUSH;
    } else if (tpiData.mQueueCmd == TPI_DATA_QUEUE_CMD_PUSH_POP) {
      qData = mTPIQueue.front();
      mTPIQueue.pop();
      BasicImg recOut = out.getTP(TPI_BUFFER_ID_MTK_OUT_YUV);
      recOut.setAllInfo(qData.mInput);
      out.setTP(TPI_BUFFER_ID_MTK_OUT_YUV, recOut, pqInfo);
      // update zooomROI
      out.setZoomROI(
          qData.mInput.mTransform.applyTo(qData.mRequest->getZoomROI(srcGid)));
      mPostEISQState = QueueState::PUSH_POP;
    }
    out.setTP(TPI_BUFFER_ID_MTK_YUV, qData.mInput, pqInfo);
    recQData = qData;
  } else if (tpiData.mQueueCmd == TPI_DATA_QUEUE_CMD_FLUSH) {
    auto pqInfo = input.getPQInfo();
    auto flushYUV = input;
    BasicImg recOut = out.getTP(TPI_BUFFER_ID_MTK_OUT_YUV);
    recOut.setAllInfo(input);
    out.setTP(TPI_BUFFER_ID_MTK_OUT_YUV, recOut, pqInfo);
    out.setTP(TPI_BUFFER_ID_MTK_YUV, flushYUV, pqInfo);
    // update zooomROI
    out.setZoomROI(input.mTransform.applyTo(request->getZoomROI(srcGid)));
    mPostEISQState = QueueState::FLUSH;
  }

  MY_LOGW_IF(mTPIQueue.size() > mQueueCount,
             "QueueSize(%zu) exceeds mQueueCount(%d)", mTPIQueue.size(),
             mQueueCount);
  MY_S_LOGI_IF(log.getLogLevel(), log, "Req=%d QueueCmd=%d(%s) QueueSize=%zu",
               request->mRequestNo, tpiData.mQueueCmd, toStr(tpiData.mQueueCmd),
               mTPIQueue.size());
  TRACE_FUNC("Post EIS QState: [%d]", mPostEISQState);
  TRACE_FUNC_EXIT();
}

MVOID TPINode::processNIRecData(const RequestPtr& request,
                                const TPI_Data& tpiData,
                                TPIQData& recQData,
                                TPIRes& out) {
  TRACE_FUNC_ENTER();
  const Feature::ILog& log = request->mLog;
  // Non queue , use current request
  out.mRequestA = request;
  out.mRequestB = nullptr;
  if (tpiData.mQueueCmd == TPI_DATA_QUEUE_CMD_PUSH ||
      tpiData.mQueueCmd == TPI_DATA_QUEUE_CMD_PUSH_POP) {
    if (!request->hasRecordOutput()) {
      MY_S_LOGE(log, "QueueCmd=%d(%s) but record buffer not exist",
                tpiData.mQueueCmd, toStr(tpiData.mQueueCmd));
    }
    TPIQData qData(mPipeUsage.supportTPI_RQQ() ? request : NULL);
    mPreTPIWQueue.push(qData);
    if (tpiData.mQueueCmd == TPI_DATA_QUEUE_CMD_PUSH) {
      qData.mPushOnly = MTRUE;
      mCurrQueueState = QueueState::PUSH;
    } else if (tpiData.mQueueCmd == TPI_DATA_QUEUE_CMD_PUSH_POP) {
      qData = mPreTPIWQueue.front();
      mPreTPIWQueue.pop();
      mCurrQueueState = QueueState::PUSH_POP;
      TRACE_FUNC("pop preOut(%p)", qData.mRequest.get());
    }
    recQData = qData;
  } else if (tpiData.mQueueCmd == TPI_DATA_QUEUE_CMD_FLUSH) {
    TRACE_FUNC("flush cmd");
    mCurrQueueState = QueueState::FLUSH;
  } else {  // TPI_DATA_QUEUE_CMD_NONE || TPI_DATA_QUEUE_CMD_POP_ALL
    mCurrQueueState = QueueState::FLUSH;
    flushQueue();
    mCurrQueueState = QueueState::NONE;
  }
  MY_LOGW_IF(mPreTPIWQueue.size() > mQueueCount,
             "QueueSize(%zu) exceeds mPreTPIWQueueCount(%d)",
             mPreTPIWQueue.size(), mQueueCount);
  MY_LOGD_IF(mIsTPILog, "Req=%d QueueCmd=%d(%s) QueueSize=%zu"
  "final noninline req(%p,%p) mCurrQueueState(%d)",
  request->mRequestNo, tpiData.mQueueCmd, toStr(tpiData.mQueueCmd),
  mPreTPIWQueue.size(), out.mRequestA.get(), out.mRequestB.get(),
  mCurrQueueState);
  TRACE_FUNC_EXIT();
}

MVOID TPINode::restorePreTPIRes(const PreTPIQueueItem& item, TPIRes& in) {
  for (auto group = 0; group < 2; group++) {
    if (!item.mRequest[group]) {
      continue;
    }

    TRACE_FUNC("reuse queue mRequest[%d](%p)", group,
               item.mRequest[group].get());

    auto& inRequest = (group == 0) ? in.mRequestA : in.mRequestB;
    auto& inGroup = (group == 0) ? in.mSFPIn.mGroupA : in.mSFPIn.mGroupB;

    inRequest = item.mRequest[group];
    inGroup = item.mP2GIn[group];

    TRACE_FUNC(
        "in.setTP(%s) = %p , pqInfo=%s", toBufferName(item.mQueueId[group]),
        item.mF0[group].mBuffer->getBufPtr(),
        PPUtil::PQInfo::toString(item.mF0[group].getPQInfo().get()).c_str());
    auto inYUV1 = item.mF0[group];
    auto inId1 = item.mQueueId[group];
    if (inId1 == TPI_BUFFER_ID_MTK_YUV_QUEUE) {
      inId1 = TPI_BUFFER_ID_MTK_OUT_YUV;
    } else if (inId1 == TPI_BUFFER_ID_MTK_YUV_QUEUE_2) {
      inId1 = TPI_BUFFER_ID_MTK_OUT_YUV_2;
    } else if (inId1 == TPI_BUFFER_ID_MTK_YUV_QUEUE_3) {
      inId1 = TPI_BUFFER_ID_MTK_YUV_3;
    }
    in.setTP(inId1, inYUV1, item.mF0[group].getPQInfo());

    if (item.mF1[group]) {
      TRACE_FUNC(
          "in.setTP(%s) = %p , pqInfo=%s",
          toBufferName(toScaleID(item.mQueueId[group])),
          item.mF1[group].mBuffer->getBufPtr(),
          PPUtil::PQInfo::toString(item.mF1[group].getPQInfo().get()).c_str());
      auto inYUV2 = item.mF1[group];
      auto inId2 = toScaleID(item.mQueueId[group]);
      if (inId2 == TPI_BUFFER_ID_MTK_YUV_SCALE_QUEUE) {
        inId2 = TPI_BUFFER_ID_MTK_OUT_YUV_SCALE;
      } else if (inId2 == TPI_BUFFER_ID_MTK_YUV_SCALE_QUEUE_2) {
        inId2 = TPI_BUFFER_ID_MTK_OUT_YUV_SCALE_2;
      } else if (inId2 == TPI_BUFFER_ID_MTK_YUV_SCALE_QUEUE_3) {
        inId2 = TPI_BUFFER_ID_MTK_YUV_SCALE_3;
      }
      in.setTP(inId2, inYUV2, item.mF1[group].getPQInfo());
    }
  }
}

MVOID TPINode::processPreTPIFlushedData(const PreTPIQueueItem& item) {
  RequestPtr recReq = item.mRequest[1] ? item.mRequest[1] : item.mRequest[0];
  MY_LOGD_IF(mIsTPILog, "Process flushed frame(%d)", recReq->mRequestNo);
  TPIRes in, out;
  TPIQData qData;
  MBOOL result = MFALSE;
  restorePreTPIRes(item, in);
  prepareOutRes(recReq, in, out);
  out.mRequestA = item.mRequest[0] ? item.mRequest[0] : nullptr;
  out.mRequestB = item.mRequest[1] ? item.mRequest[1] : nullptr;
  out.mIsFlush = MTRUE;
  result = process(recReq, in, out, qData);
  if (!result) {
    handleBypass(recReq, in, out);
  }
  handleResultData(out, recReq, qData);
}

MVOID TPINode::processQueueData(const RequestPtr& request,
                            TPI_Image img[],
                            unsigned imgCount,
                            const TPI_Data& tpiData,
                            TPIRes& out) {
  TRACE_FUNC_ENTER();

  mPrevQueueState = mCurrQueueState;
  mCurrQueueState = QueueState::NONE;
  if (tpiData.mQueueCmd == TPI_DATA_QUEUE_CMD_PUSH ||
      tpiData.mQueueCmd == TPI_DATA_QUEUE_CMD_PUSH_POP) {
    PreTPIQueueItem item;
    for (auto idx = 0; idx < imgCount; idx++) {
      if (!img[idx].mIsQueued) {
        continue;
      }
      auto id = img[idx].mBufferID;
      bool isPreviewId = (id == TPI_BUFFER_ID_MTK_OUT_YUV ||
                          id == TPI_BUFFER_ID_MTK_OUT_DISPLAY);
      bool isRecordId = (id == TPI_BUFFER_ID_MTK_OUT_YUV_2 ||
                         id == TPI_BUFFER_ID_MTK_OUT_RECORD);
      int group = isPreviewId ? 0 : isRecordId ? 1 : -1;
      if (group == -1) {
        MY_LOGF("Not support img(%s) use mIsQueued", toBufferName(id));
      }
      item.mRequest[group] = request;

      auto srcId = img[idx].mViewInfo.mSrcImageID;
      // change src id to queue
      if (srcId == TPI_BUFFER_ID_UNKNOWN) {
        srcId = TPI_BUFFER_ID_MTK_YUV;
      }
      img[idx].mViewInfo.mSrcImageID = toQueueID(srcId);
      item.mQueueId[group] = toQueueID(srcId);
      item.mF0[group] = out.getTP(srcId);
      item.mF1[group] = out.getTP(toScaleID(srcId));

      auto imgSensor = item.mF0[group].mSensorClipInfo.mSensorID;
      TRACE_FUNC("Queued mF0[%d] sensor(%d) mapping P2GIn sensor(%d,%d)", group,
                 imgSensor.i32(), out.mSFPIn.mGroupA.mSensorID.i32(),
                 out.mSFPIn.mGroupB.mSensorID.i32());
      if (imgSensor == out.mSFPIn.mGroupA.mSensorID) {
        item.mP2GIn[group] = out.mSFPIn.mGroupA;
        TRACE_FUNC("Queue mP2GIn[%d] with mGroupA", group);
      } else if (imgSensor == out.mSFPIn.mGroupB.mSensorID) {
        item.mP2GIn[group] = out.mSFPIn.mGroupB;
        if (group == 1) {
          // Means preview is also use Group B
          out.mSFPIn.mGroupA = out.mSFPIn.mGroupB;
        }
        TRACE_FUNC("Queue mP2GIn[%d] with mGroupB", group);
      } else if (imgSensor == out.mSFPIn.mGroupC.mSensorID) {
        item.mP2GIn[group] = out.mSFPIn.mGroupC;
        if (group == 1) {
          // Means preview is also use Group C
          out.mSFPIn.mGroupA = out.mSFPIn.mGroupC;
        }
        TRACE_FUNC("Queue mP2GIn[%d] with mGroupC", group);
      } else {
        MY_LOGE("Can't find mF0[%d] sensor(%d) mapping P2GIn sensor(%d,%d,%d)",
                group, imgSensor.i32(), out.mSFPIn.mGroupA.mSensorID.i32(),
                out.mSFPIn.mGroupB.mSensorID.i32(),
                out.mSFPIn.mGroupC.mSensorID.i32());
      }
    }

    TRACE_FUNC("push(%p,%p)", item.mRequest[0].get(), item.mRequest[1].get());

    // Disable out.mRequestA(B) if this group be queued
    // It should be inversed
    out.mRequestA = item.mRequest[0] ? nullptr : request;
    out.mRequestB = item.mRequest[1] ? nullptr : request;

    // push queue item
    mPreTPIQueue.push(std::move(item));
    mCurrQueueState = QueueState::PUSH;

    if (tpiData.mQueueCmd == TPI_DATA_QUEUE_CMD_PUSH_POP) {
      // pop the front
      item = mPreTPIQueue.front();
      mPreTPIQueue.pop();
      mCurrQueueState = QueueState::PUSH_POP;

      TRACE_FUNC("pop preOut(%p,%p)", item.mRequest[0].get(),
                 item.mRequest[1].get());

      // update TPI img
      for (auto idx = 0; idx < imgCount; idx++) {
        if (!img[idx].mIsQueued) {
          continue;
        }
        auto id = img[idx].mBufferID;
        bool isPreviewId = (id == TPI_BUFFER_ID_MTK_OUT_YUV ||
                            id == TPI_BUFFER_ID_MTK_OUT_DISPLAY);
        bool isRecordId = (id == TPI_BUFFER_ID_MTK_OUT_YUV_2 ||
                           id == TPI_BUFFER_ID_MTK_OUT_RECORD);
        int group = isPreviewId ? 0 : isRecordId ? 1 : -1;
        if (group == -1) {
          MY_LOGF("Not support img(%s) use mIsQueued", toBufferName(id));
        }
        img[idx].mViewInfo.mSrcImageID = item.mQueueId[group];
      }

      for (auto group = 0; group < 2; group++) {
        if (!item.mRequest[group]) {
          continue;
        }

        TRACE_FUNC("reuse queue mRequest[%d](%p)", group,
                   item.mRequest[group].get());

        auto& outRequest = (group == 0) ? out.mRequestA : out.mRequestB;
        auto& outGroup = (group == 0) ? out.mSFPIn.mGroupA : out.mSFPIn.mGroupB;

        outRequest = item.mRequest[group];
        outGroup = item.mP2GIn[group];

        // update zooomROI
        GID gid = (group == 0) ? GID_A : GID_B;
        auto outROI = out.getZoomROI(gid);
        TRACE_FUNC("old zooomROI in PUSH_POP zoomroi(%fx%f)@(%f,%f)",
                   outROI.s.w, outROI.s.h, outROI.p.x, outROI.p.y);
        BasicImg inYuv = out.getTP(TPI_BUFFER_ID_MTK_YUV);
        out.setZoomROI(inYuv.mTransform.applyTo(outRequest->getZoomROI(gid)),
                       gid);
        outROI = out.getZoomROI(gid);
        TRACE_FUNC("update zooomROI in PUSH_POP zoomroi(%fx%f)@(%f,%f)",
                   outROI.s.w, outROI.s.h, outROI.p.x, outROI.p.y);

        auto outId = (group == 0) ? TPI_BUFFER_ID_MTK_OUT_YUV
                                  : TPI_BUFFER_ID_MTK_OUT_YUV_2;
        auto outImg = out.getTP(outId);
        if (!outImg) {
          // Use other ID
          outId = (group == 0) ? TPI_BUFFER_ID_MTK_OUT_DISPLAY
                               : TPI_BUFFER_ID_MTK_OUT_RECORD;
          outImg = out.getTP(outId);
          TRACE_FUNC("change ID(%s)", toBufferName(outId));
        }
        outImg.setAllInfo(item.mF0[group]);

        TRACE_FUNC("out.setTP(%s) = %p , pqInfo=%s", toBufferName(outId),
                   outImg.mBuffer->getBufPtr(),
                   PPUtil::PQInfo::toString(item.mF0[group].getPQInfo().get())
                       .c_str());
        out.setTP(outId, outImg, item.mF0[group].getPQInfo());

        TRACE_FUNC("out.setTP(%s) = %p , pqInfo=%s",
                   toBufferName(item.mQueueId[group]),
                   item.mF0[group].mBuffer->getBufPtr(),
                   PPUtil::PQInfo::toString(item.mF0[group].getPQInfo().get())
                       .c_str());
        out.setTP(item.mQueueId[group], item.mF0[group],
                  item.mF0[group].getPQInfo());

        if (item.mF1[group]) {
          TRACE_FUNC("out.setTP(%s) = %p , pqInfo=%s",
                     toBufferName(toScaleID(item.mQueueId[group])),
                     item.mF1[group].mBuffer->getBufPtr(),
                     PPUtil::PQInfo::toString(item.mF1[group].getPQInfo().get())
                         .c_str());
          out.setTP(toScaleID(item.mQueueId[group]), item.mF1[group],
                    item.mF1[group].getPQInfo());
        }
      }
    }
  } else if (tpiData.mQueueCmd == TPI_DATA_QUEUE_CMD_FLUSH) {
    PreTPIQueueItem item;
    auto id_flag =
        out.mRequestB ? TPI_BUFFER_ID_MTK_OUT_YUV_2 : TPI_BUFFER_ID_MTK_OUT_YUV;
    for (auto idx = 0; idx < imgCount; idx++) {
      auto id = img[idx].mBufferID;

      if (id != id_flag) {
        TRACE_FUNC("Not support img(%s)", toBufferName(id));
        continue;
      }
      int group = (id_flag == TPI_BUFFER_ID_MTK_OUT_YUV_2) ? 1 : 0;
      item.mRequest[group] = request;

      auto srcId = img[idx].mViewInfo.mSrcImageID;
      item.mQueueId[group] = srcId;
      if (srcId == TPI_BUFFER_ID_MTK_YUV) {
        item.mF0[group] = out.getTP(TPI_BUFFER_ID_MTK_YUV);
        item.mF1[group] = out.getTP(TPI_BUFFER_ID_MTK_YUV_SCALE);
      } else if (srcId == TPI_BUFFER_ID_MTK_YUV_2) {
        item.mF0[group] = out.getTP(TPI_BUFFER_ID_MTK_YUV_2);
        item.mF1[group] = out.getTP(TPI_BUFFER_ID_MTK_YUV_SCALE_2);
      } else if (srcId == TPI_BUFFER_ID_MTK_YUV_3) {
        item.mF0[group] = out.getTP(TPI_BUFFER_ID_MTK_YUV_3);
        item.mF1[group] = out.getTP(TPI_BUFFER_ID_MTK_YUV_SCALE_3);
      }

      auto imgSensor = item.mF0[group].mSensorClipInfo.mSensorID;
      TRACE_FUNC("Flush mF0[%d] sensor(%d) mapping P2GIn sensor(%d,%d)", group,
                 imgSensor.i32(), out.mSFPIn.mGroupA.mSensorID.i32(),
                 out.mSFPIn.mGroupB.mSensorID.i32());
      if (imgSensor == out.mSFPIn.mGroupA.mSensorID) {
        item.mP2GIn[group] = out.mSFPIn.mGroupA;
        TRACE_FUNC("Flush mP2GIn[%d] with mGroupA", group);
      } else if (imgSensor == out.mSFPIn.mGroupB.mSensorID) {
        item.mP2GIn[group] = out.mSFPIn.mGroupB;
        TRACE_FUNC("Flush mP2GIn[%d] with mGroupB", group);
      } else if (imgSensor == out.mSFPIn.mGroupC.mSensorID) {
        item.mP2GIn[group] = out.mSFPIn.mGroupC;
        TRACE_FUNC("Flush mP2GIn[%d] with mGroupC", group);
      } else {
        MY_LOGE("Can't find mF0[%d] sensor(%d) mapping P2GIn sensor(%d,%d,%d)",
                group, imgSensor.i32(), out.mSFPIn.mGroupA.mSensorID.i32(),
                out.mSFPIn.mGroupB.mSensorID.i32(),
                out.mSFPIn.mGroupC.mSensorID.i32());
      }
    }

    for (auto group = 0; group < 2; group++) {
      if (!item.mRequest[group]) {
        continue;
      }

      TRACE_FUNC("reuse queue mRequest[%d](%p)", group,
                 item.mRequest[group].get());

      auto& outRequest = (group == 0) ? out.mRequestA : out.mRequestB;
      auto& outGroup = (group == 0) ? out.mSFPIn.mGroupA : out.mSFPIn.mGroupB;

      outRequest = item.mRequest[group];
      outGroup = item.mP2GIn[group];

      // update zooomROI
      GID gid = (group == 0) ? GID_A : GID_B;
      auto outROI = out.getZoomROI(gid);
      TRACE_FUNC("old zooomROI in FLUSH zoomroi(%fx%f)@(%f,%f)", outROI.s.w,
                 outROI.s.h, outROI.p.x, outROI.p.y);
      BasicImg inYuv = out.getTP(TPI_BUFFER_ID_MTK_YUV);
      out.setZoomROI(inYuv.mTransform.applyTo(outRequest->getZoomROI(gid)),
                     gid);
      outROI = out.getZoomROI(gid);
      TRACE_FUNC("update zooomROI in FLUSH zoomroi(%fx%f)@(%f,%f)", outROI.s.w,
                 outROI.s.h, outROI.p.x, outROI.p.y);

      auto outId = (group == 0) ? TPI_BUFFER_ID_MTK_OUT_YUV
                                : TPI_BUFFER_ID_MTK_OUT_YUV_2;
      auto outImg = out.getTP(outId);
      outImg.setAllInfo(item.mF0[group]);

      TRACE_FUNC(
          "out.setTP(%s) = %p , pqInfo=%s", toBufferName(outId),
          outImg.mBuffer->getBufPtr(),
          PPUtil::PQInfo::toString(item.mF0[group].getPQInfo().get()).c_str());
      out.setTP(outId, outImg, item.mF0[group].getPQInfo());

      TRACE_FUNC(
          "out.setTP(%s) = %p , pqInfo=%s", toBufferName(item.mQueueId[group]),
          item.mF0[group].mBuffer->getBufPtr(),
          PPUtil::PQInfo::toString(item.mF0[group].getPQInfo().get()).c_str());
      auto inYUV1 = item.mF0[group];
      out.setTP(item.mQueueId[group], inYUV1, item.mF0[group].getPQInfo());

      if (item.mF1[group]) {
        TRACE_FUNC("out.setTP(%s) = %p , pqInfo=%s",
                   toBufferName(toScaleID(item.mQueueId[group])),
                   item.mF1[group].mBuffer->getBufPtr(),
                   PPUtil::PQInfo::toString(item.mF1[group].getPQInfo().get())
                       .c_str());
        auto inYUV2 = item.mF1[group];
        out.setTP(toScaleID(item.mQueueId[group]), inYUV2,
                  item.mF1[group].getPQInfo());
      }
    }
    mCurrQueueState = QueueState::FLUSH;
  } else {  // TPI_DATA_QUEUE_CMD_NONE || TPI_DATA_QUEUE_CMD_POP_ALL
    // Non queue , use current request
    TRACE_FUNC("flush queue");
    out.mRequestA = out.mRequestB = request;
    mCurrQueueState = QueueState::FLUSH;
    flushQueue();
    mCurrQueueState = QueueState::NONE;
  }
  TRACE_FUNC("final req(%p,%p) mPrevQueueState(%d) mCurrQueueState(%d)",
             out.mRequestA.get(), out.mRequestB.get(), mPrevQueueState,
             mCurrQueueState);

  MY_LOGW_IF(mPreTPIQueue.size() > mQueueCount,
             "pretpi QueueSize(%zu) exceeds mQueueCount(%d)",
             mPreTPIQueue.size(), mQueueCount);
  TRACE_FUNC_EXIT();
}

MBOOL TPINode::needOutputRecord(const RequestPtr& request) {
  MBOOL isPreDivNode = mIsPreTPI && mIsLastTPI &&
                       (mQueueCount > 0 ||
                        mPipeUsage.supportPreTPINonInlineEIS());
  MBOOL ret = (mIsDivNode || isPreDivNode) && request->hasRecordOutput();
  if (ret) {
    MUINT32 delayRecNo = mDelayCount * request->getAppFPS() / 30;
    ret = request->mRecordNo > delayRecNo;
    MY_S_LOGD_IF(request->mLog.getLogLevel(), request->mLog,
                 "canRec(%d), recNo(%d), delayNo(%d), fps(%d)", ret,
                 request->mRecordNo, delayRecNo, request->getAppFPS());
  }
  return ret;
}

MVOID TPINode::processImgSrc(const RequestPtr& request,
                             TPI_Image img[],
                             unsigned imgCount,
                             TPIRes& out) {
  for (unsigned i = 0; i < imgCount; ++i) {
    unsigned id = img[i].mBufferID;
    unsigned srcId = img[i].mViewInfo.mSrcImageID;
    auto& info = img[i].mViewInfo;

    if (srcId == TPI_BUFFER_ID_UNKNOWN) {
      if (mIsPreTPI &&
          (id == TPI_BUFFER_ID_MTK_OUT_YUV ||
           id == TPI_BUFFER_ID_MTK_OUT_YUV_2) &&
          (isValid(info.mSrcImageClip.s) ||
           isValid(info.mDstImageClip.s))) {
        MY_LOGW(
            "img(%s) can't modify mOSrcImageClip & mODstImageClip "
            "without set mSrcImageID",
            toBufferName(id));
        info.mSrcImageClip.clear();
        info.mDstImageClip.clear();
      }
      continue;
    }
    // Post TPI Queue inplace
    if (mIsDivNode && img[i].mIsQueued && srcId != TPI_BUFFER_ID_UNKNOWN) {
      srcId = TPI_BUFFER_ID_MTK_Q_RECORD_IN;
    }
    BasicImg src = out.getTP(srcId);
    if (!src.isValid()) {
      MY_LOGW("Buffer(%s) reference to Src(%s), src is INVALID!!!",
              toBufferName(id), toBufferName(srcId));
      continue;
    }

    if (img[i].mUseSrcImageBuffer) {
      TRACE_FUNC("mapping out.setTP(%s) = %s", toBufferName(id),
                 toBufferName(srcId));
      TRACE_FUNC("mapping out.setTP(%s) = %s", toBufferName(toScaleID(id)),
                 toBufferName(toScaleID(srcId)));

      auto pqInfo = src.getPQInfo();
      if (srcId == TPI_BUFFER_ID_MTK_FULL_FOV_1 ||
          srcId == TPI_BUFFER_ID_MTK_FULL_FOV_2 ||
          srcId == TPI_BUFFER_ID_MTK_FULL_FOV_3) {
        auto sensorID = src.mSensorClipInfo.mSensorID;
        BasicImg main1 = out.getTP(TPI_BUFFER_ID_MTK_YUV);
        BasicImg main2 = out.getTP(TPI_BUFFER_ID_MTK_YUV_2);
        BasicImg main3 = out.getTP(TPI_BUFFER_ID_MTK_YUV_3);
        if (main1.isValid() && sensorID == main1.mSensorClipInfo.mSensorID)
          pqInfo = main1.getPQInfo();
        else if (main2.isValid() && sensorID == main2.mSensorClipInfo.mSensorID)
          pqInfo = main2.getPQInfo();
        else if (main3.isValid() && sensorID == main3.mSensorClipInfo.mSensorID)
          pqInfo = main3.getPQInfo();
      }
      out.setTP(id, src, pqInfo);

      if (!mIsPreTPI) {
        info.mSrcImageClip =
            MRectF(MPoint(), src.mBuffer->getImgSize());
      }
    } else {
      auto pqInfo = src.getPQInfo();
      TRACE_FUNC("dst setAllInfo PQ %s",
                 PPUtil::PQInfo::toString(pqInfo.get()).c_str());

      BasicImg dst = out.getTP(id);
      dst.setAllInfo(src);
      out.setTP(id, dst, pqInfo);
      MY_S_LOGW_IF(!isValid(info.mDstZoomROI.s), request->mLog,
                   "Buffer(%s) use Src(%s), but DstZoomRoi not valid!",
                   toBufferName(id), toBufferName(srcId));
    }
    // FOV problem fix, only apply on :
    // 1. first plugin
    // 2. plugin doesn't set DstZoomROI
    if (mIsFirstTPI && mIsPreTPI) {
      BasicImg yuv = out.getTP(id);
      TPI_BUFFER_ID masterid = TPI_BUFFER_ID_MTK_YUV;
      GID gid = GID_A;
      if (out.mSFPIn.mGroupB.mSensorID == request->getMasterID()) {
        masterid = TPI_BUFFER_ID_MTK_YUV_2;
      } else if (out.mSFPIn.mGroupC.mSensorID == request->getMasterID()) {
        masterid = TPI_BUFFER_ID_MTK_YUV_3;
      }
      if (srcId == TPI_BUFFER_ID_MTK_YUV_EXT ||
          srcId == TPI_BUFFER_ID_MTK_YUV_EXT_2 ||
          srcId == TPI_BUFFER_ID_MTK_YUV_EXT_3) {
        gid = GID_B;
        masterid = (masterid == TPI_BUFFER_ID_MTK_YUV)
                       ? TPI_BUFFER_ID_MTK_YUV_EXT
                  : (masterid == TPI_BUFFER_ID_MTK_YUV_2)
                       ? TPI_BUFFER_ID_MTK_YUV_EXT_2
                       : TPI_BUFFER_ID_MTK_YUV_EXT_3;
      }
      if (request->getMasterID() != yuv.mSensorClipInfo.mSensorID &&
          !isValid(info.mDstZoomROI.s)) {
        MY_LOGD("MW master %d is not same with SAT master %d",
                request->getMasterID().i32(),
                yuv.mSensorClipInfo.mSensorID.i32());
        BasicImg oriMasterSrc = out.getTP(masterid);
        yuv.accumulate(
            getName(), request->mLog,
            MSizeF(oriMasterSrc.mBuffer->getImgSize()),
            oriMasterSrc.mSensorClipInfo.mTGClip.toMRectF(),
            request->getZoomROI(gid),
            request->getZoomROIBySensor(gid, yuv.mSensorClipInfo.mSensorID),
            MSizeF(yuv.mBuffer->getImgSize()));
        out.setTP(id, yuv, yuv.getPQInfo());
      }
    }
    // copy scale
    auto scale = out.getTP(toScaleID(srcId));
    if (scale.isValid()) {
      out.setTP(toScaleID(id), scale, scale.getPQInfo());
    }
  }
}

MVOID TPINode::processEarlyRelease(RequestPtr& request,
                                   TPI_Image img[],
                                   unsigned imgCount) {
  if (!mIsPreTPI || !mIsFirstTPI ||
      (mPipeUsage.getTPIEISQueueSize(TPIOEntry::PRE_YUV) +
       mPipeUsage.getEISQueueSize() == 0)) {
    TRACE_FUNC("No Need to do early release");
    return;
  }

  int sID1 = -1, sID2 = -1, sID3 = -1;
  unsigned srcID = TPI_BUFFER_ID_MTK_YUV;
  for (unsigned i = 0; i < imgCount; ++i) {
    unsigned id = img[i].mBufferID;
    switch (id) {
      case TPI_BUFFER_ID_MTK_YUV:
        sID1 = img[i].mViewInfo.mSensorID;
        break;
      case TPI_BUFFER_ID_MTK_YUV_2:
        sID2 = img[i].mViewInfo.mSensorID;
        break;
      case TPI_BUFFER_ID_MTK_YUV_3:
        sID3 = img[i].mViewInfo.mSensorID;
        break;
      case TPI_BUFFER_ID_MTK_OUT_YUV:
      case TPI_BUFFER_ID_MTK_OUT_DISPLAY:
        srcID = img[i].mViewInfo.mSrcImageID;
        break;
      default:
        break;
    }
  }
  if (sID1 != -1 && sID2 != -1 && sID1 != sID2) {
    // invalid : srcID == TPI_BUFFER_ID_MTK_YUV_EXT
    if (srcID == TPI_BUFFER_ID_MTK_YUV_EXT ||
        srcID == TPI_BUFFER_ID_MTK_YUV_EXT_2 ||
        srcID == TPI_BUFFER_ID_MTK_YUV_EXT_3) {
      MY_LOGF("Display cannot select EXT");
    }

    if (srcID != TPI_BUFFER_ID_MTK_YUV)
      request->pushEarlyReleaseSensor(sID1);
    if (srcID != TPI_BUFFER_ID_MTK_YUV_2)
      request->pushEarlyReleaseSensor(sID2);
    if (srcID != TPI_BUFFER_ID_MTK_YUV_3 && sID3 != -1)
      request->pushEarlyReleaseSensor(sID3);
  }
  TRACE_FUNC("sID1(%d), sID2(%d), sID3(%d), srcID(%x)",
              sID1, sID2, sID3, srcID);
}

MVOID TPINode::parseNext(const RequestPtr& request,
                         IOReq& ioReq,
                         NextIOList& nextIOList) {
  TRACE_FUNC_ENTER();
  (void)request;
  /* possibly pop buffer from warpnode but
     just in case of bypassing TPI.
  */
  nextIOList = ioReq.popNext();
  TRACE_FUNC("TPI next req size(%zu)", nextIOList.size());
  TRACE_FUNC_EXIT();
}

MVOID TPINode::handleBypass(const RequestPtr& request,
                            const TPIRes& in,
                            TPIRes& out) {
  TRACE_FUNC_ENTER();
  out = in;
  // PreTPI will make sure Group A always valid
  // remove this condition if bypass
  if (request->needTPIBypass(mTPINodeIO.mNodeInfo.mNodeID)
      && mIsFirstTPI && mIsPreTPI) {
    out.mSFPIn = request->mSFPIn;
  }
  TRACE_FUNC_EXIT();
}
template <typename Log>
MVOID TPINode::dumpLog(Log& log,
              const RequestPtr& request,
              bool isBeforePlugin,
              const TPIRes& in,
              const TPIRes& out,
              TPI_Meta meta[],
              unsigned metaCount,
              TPI_Image img[],
              unsigned imgCount) {
  TRACE_FUNC_ENTER();
  (void)in;
  (void)out;

  if (mIsTPILog) {
    auto stage = isBeforePlugin ? "Bef" : "Aft";
    log.print(
        "%s-%s[%d]=%x Req(%d,%d,%d) isFirst=%d isLast=%d prev=%zu next=%zu "
        "enque imgCount = %d, metaCount = %d \n",
        stage, mTPINodeName, mTPINodeIndex, mTPINodeIO.mNodeInfo.mNodeID,
        request ? request->mRequestNo : -1,
        out.mRequestA ? out.mRequestA->mRequestNo : -1,
        out.mRequestB ? out.mRequestB->mRequestNo : -1, mIsFirstTPI, mIsLastTPI,
        mTPINodeIO.mPrevPortMap.size(), mTPINodeIO.mNextPortMap.size(),
        imgCount, metaCount);
    for (unsigned i = 0; i < imgCount; ++i) {
      unsigned stride = 0, bytes = 0, colorSpace = 0;
      MSize size(0, 0);
      mcam::IImageBuffer* ptr = img[i].mBufferPtr;
      const TPI_ViewInfo& info = img[i].mViewInfo;
      EImageFormat fmt = eImgFmt_UNKNOWN;
      MINT64 timestamp = 0;
      if (ptr) {
        stride = ptr->getBufStridesInBytes(0);
        bytes = ptr->getBufSizeInBytes(0);
        size = ptr->getImgSize();
        colorSpace = ptr->getColorSpace();
        fmt = (EImageFormat)ptr->getImgFormat();
        timestamp = ptr->getTimestamp();
      }
      log.print(
          "%s[%d] img[%d] id:0x%x(%s) buffer:%p (%dx%d) fmt=%d(%s) "
          "colorSpace=%d(%s) stride=%d "
          "bytes=%d time=%" PRId64 " viewIn: sID(%d)/sCrop(" MCropF_STR
          ")/size(" MSize_STR ")/srcROI(" MCropF_STR
          "), viewOut: srcID(0x%x)/srcCrp"
          "(" MCropF_STR ")/dstCrp(" MCropF_STR ")/dstROI(" MCropF_STR ")"
          "/warpOutSize(" MSizeF_STR ")\n",
          mTPINodeName, mTPINodeIndex, i, img[i].mBufferID,
          toBufferName(img[i].mBufferID), ptr, size.w, size.h,
          fmt, toName(fmt), colorSpace,
          mcam::queryDataspaceName(colorSpace).c_str(),
          stride, bytes, (int64_t)timestamp, info.mSensorID,
          MCropF_ARG(info.mSensorClip), MSize_ARG(info.mSensorSize),
          MCropF_ARG(info.mSrcZoomROI), info.mSrcImageID,
          MCropF_ARG(info.mSrcImageClip), MCropF_ARG(info.mDstImageClip),
          MCropF_ARG(info.mDstZoomROI), MSizeF_ARG(info.mWarpOutSize));
    }
    for (unsigned i = 0; i < metaCount; ++i) {
      log.print("%s[%d] meta[%d] id:0x%x sID(%u) meta:%p\n",
                mTPINodeName, mTPINodeIndex, i,
                meta[i].mMetaID, meta[i].mSensorID, meta[i].mMetaPtr);
    }
  }
  TRACE_FUNC_EXIT();
}

MVOID TPINode::dumpInBuffer(const RequestPtr& request, const TPIRes& in) {
  TRACE_FUNC_ENTER();
  int dump_scale = property_get_int32("vendor.debug.tpi.s.dump.scale", 0);
  int dump_ext = property_get_int32("vendor.debug.tpi.s.dump.ext", 0);
  if (request->needTPIDump() || request->needDump()) {
    if (mIsFirstTPI && allowDump(MASK_SFP_INPUT)) {
      dumpData(request, in.getSFP(TPI_BUFFER_ID_MTK_YUV),
               "%s.in", mTPINodeName);
      dumpData(request, in.getSFP(TPI_BUFFER_ID_MTK_YUV_2),
               "%s.in2", mTPINodeName);
      dumpData(request, in.getSFP(TPI_BUFFER_ID_MTK_YUV_3),
               "%s.in3", mTPINodeName);
      if (dump_ext) {
        dumpData(request, in.getSFP(TPI_BUFFER_ID_MTK_YUV_EXT),
               "%s.ext", mTPINodeName);
        dumpData(request, in.getSFP(TPI_BUFFER_ID_MTK_YUV_EXT_2),
               "%s.ext2", mTPINodeName);
        dumpData(request, in.getSFP(TPI_BUFFER_ID_MTK_YUV_EXT_3),
               "%s.ext3", mTPINodeName);
      }
      if (dump_scale) {
        dumpData(request, in.getSFP(TPI_BUFFER_ID_MTK_YUV_SCALE),
               "%s.scale", mTPINodeName);
        dumpData(request, in.getSFP(TPI_BUFFER_ID_MTK_YUV_EXT_SCALE),
               "%s.ext_scale", mTPINodeName);
        dumpData(request, in.getSFP(TPI_BUFFER_ID_MTK_YUV_SCALE_2),
               "%s.scale2", mTPINodeName);
        dumpData(request, in.getSFP(TPI_BUFFER_ID_MTK_YUV_EXT_SCALE_2),
               "%s.ext_scale2", mTPINodeName);
        dumpData(request, in.getSFP(TPI_BUFFER_ID_MTK_YUV_SCALE_3),
               "%s.scale3", mTPINodeName);
        dumpData(request, in.getSFP(TPI_BUFFER_ID_MTK_YUV_EXT_SCALE_3),
               "%s.ext_scale3", mTPINodeName);
      }
      dumpData(request, in.getSFP(TPI_BUFFER_ID_MTK_DEPTH),
               "%s.inDepth", mTPINodeName);
      dumpData(request, in.getSFP(TPI_BUFFER_ID_MTK_DEPTH_INTENSITY),
               "%s.inDepthInt", mTPINodeName);
    }
  }
  TRACE_FUNC_EXIT();
}

MVOID TPINode::dumpOutBuffer(const RequestPtr& request, const TPIRes& out) {
  TRACE_FUNC_ENTER();
  if (request->needTPIDump() || request->needDump()) {
    if (mIsLastTPI && allowDump(MASK_SFP_INPUT)) {
      dumpData(request, out.getTP(TPI_BUFFER_ID_MTK_OUT_YUV),
               "%s.out", mTPINodeName);
      dumpData(request, out.getTP(TPI_BUFFER_ID_MTK_OUT_YUV_2),
               "%s.out2", mTPINodeName);
      if (mIsDivNode) {
        dumpData(request, out.getTP(TPI_BUFFER_ID_MTK_OUT_DISPLAY),
                 "%s.out.disp", mTPINodeName);
        dumpData(request, out.getTP(TPI_BUFFER_ID_MTK_OUT_RECORD),
                 "%s.out.rec", mTPINodeName);
      }
      // dump warp map
      if (mTPINodeIO.mNodeInfo.mNodeOption & TPI_NODE_OPT_NEED_WARP) {
        dumpData(request, out.getTP(TPI_BUFFER_ID_MTK_OUT_WARP),
                 "%s.out.warp", mTPINodeName);
        dumpData(request, out.getTP(TPI_BUFFER_ID_MTK_OUT_WARP_2),
                 "%s.out2.warp", mTPINodeName);
        dumpData(request, out.getTP(TPI_BUFFER_ID_MTK_OUT_WARP_P),
                 "%s.out.warpP", mTPINodeName);
        dumpData(request, out.getTP(TPI_BUFFER_ID_MTK_OUT_WARP_R),
                 "%s.out.warpR", mTPINodeName);
      }
    }
    if (allowDump(MASK_TP_WORKING)) {
      TPI_Image img[TPI_BUFFER_ID_MTK_MAX_NUM];
      unsigned bufferCount = out.getImgArray(img, TPI_BUFFER_ID_MTK_MAX_NUM);
      for (unsigned i = 0; i < bufferCount; ++i) {
        dumpData(request, img[i].mBufferPtr, "%s_%d_id_0x%x_%s", mTPINodeName,
                 mTPINodeIndex, img[i].mBufferID,
                 toBufferName(img[i].mBufferID));
      }
    }
  }

  TRACE_FUNC_EXIT();
}

MVOID TPINode::flushQueue() {
  TRACE_FUNC_ENTER();
  MBOOL needHandleRecReq = mPipeUsage.supportTPI_RQQ();
  while (!mTPIQueue.empty()) {
    if (needHandleRecReq) {
      TPIQData recData = mTPIQueue.front();
      if (mIsFlusingDummy) {
        // flush type 1 : Dummy flush
        // PostSplitTPIEIS (multi) not support flush dummy
        handleFlushDummyData(recData.mRequest);
      } else {
        // flush type 2 : Process flush
        // reprocess queue image and send back to plugin
        MY_LOGF_IF(!recData.mInput.isValid() || recData.mRequest == NULL,
                   "Req/Image in TPI queue must be valid");
        processFlushedData(recData);
      }
    }
    MY_LOGI("%s[%d] flush queue : Queue size=%zu, State=%d", mTPINodeName,
            mTPINodeIndex, mTPIQueue.size(), mPostEISQState);
    mTPIQueue.pop();
  }

  while (!mPreTPIQueue.empty()) {
    const TPIQData dummy;
    TPIRes out;
    auto item = mPreTPIQueue.front();
    MY_LOGI("%s[%d] flush queue : Queue size =%zu, reqNo=%d/%d", mTPINodeName,
            mTPINodeIndex, mPreTPIQueue.size(),
            item.mRequest[0] ? item.mRequest[0]->mRequestNo : -1,
            item.mRequest[1] ? item.mRequest[1]->mRequestNo : -1);

    if (mIsFlusingDummy) {
      if (item.mRequest[0]) {
        TRACE_FUNC("reuse queue request A");
        out.mRequestA = item.mRequest[0];
        out.mSFPIn.mGroupA = item.mP2GIn[0];
      } else if (item.mRequest[1]) {
        TRACE_FUNC("reuse queue request B");
        out.mRequestB = item.mRequest[1];
        out.mSFPIn.mGroupB = item.mP2GIn[1];
      }
      out.mIsFlush = MTRUE;  // mark as flush mode
      auto request = item.mRequest[1] ? item.mRequest[1] : item.mRequest[0];
      if (request) {
        handleResultData(out, request, dummy);
      }
    } else {
      processPreTPIFlushedData(item);
    }
    mPreTPIQueue.pop();
  }
  while (!mPreTPIWQueue.empty()) {
    if (needHandleRecReq) {
      TPIQData recData = mPreTPIWQueue.front();
      if (mIsFlusingDummy) {
        // flush type 1 : Dummy flush
        CHECK_NULL_ASSERT(recData.mRequest, "preTPI Dummy Flush req is Null");
        handleFlushDummyWarpPassData(recData.mRequest);
      } else {
        // flush type 2 : Process flush
        // reprocess queue image and send back to plugin
        MY_LOGF_IF(recData.mRequest == NULL,
                   "Req in preTPI warp Queue must be valid");
        processNonInlineFlushedData(recData);
      }
    }
    MY_LOGI("%s[%d] flush Wqueue : Queue size=%zu, State=%d", mTPINodeName,
            mTPINodeIndex, mPreTPIWQueue.size(), mCurrQueueState);
    mPreTPIWQueue.pop();
  }
  TRACE_FUNC_EXIT();
}

MVOID TPINode::flushRecQueue() {
  if (mQueueCount > 0 &&
      mTPIOEntry == TPIOEntry::YUV_R &&
      mPostEISQState != QueueState::NONE &&
      !mIsDivNode) {
    mCurrQueueState = mPostEISQState = QueueState::FLUSH;
    flushQueue();
    mCurrQueueState = mPostEISQState = QueueState::NONE;
  }
}

MVOID TPINode::handleFlushDummyData(const RequestPtr& recReq) {
  TRACE_FUNC_ENTER();
  CHECK_NULL_ASSERT(recReq, "ID %s", ID2Name(ID_TO_NEXT_RECORD));
  VMDPReq outRecReq;
  recReq->setSyncCtrlData(this, IOStreamType::RECORD,
                              SyncOrder::NO_SYNC, 0);
  if (mPipeUsage.supportVMDPNode(SFN_HINT::RECORD)) {
    MY_LOGD_IF(mIsTPILog, "Record handleFlushDummyData %s recReq(%d)",
            ID2Name(ID_TO_NEXT_RECORD), recReq->mRequestNo);
    handleData(ID_TO_NEXT_RECORD, VMDPReqData(outRecReq, recReq));
  }
  TRACE_FUNC_EXIT();
}

MVOID TPINode::handleFlushDummyWarpPassData(const RequestPtr& recReq) {
  TRACE_FUNC_ENTER();
  WarpImgGroup warpImgGroup;
  WarpImg warpImg;
  recReq->setSyncCtrlData(this, IOStreamType::RECORD,
                              SyncOrder::NO_SYNC, 0);
  // Fill in WarpImg
  warpImgGroup.mWarpImgF0 = warpImg;

  if (mPipeUsage.supportPreTPINonInlineEIS()) {
    MY_LOGD_IF(mIsTPILog, "Record handleFlushDummyWarpPassData %s recReq(%d)",
            ID2Name(ID_PRETPI_TO_WARP_R), recReq->mRequestNo);
    handleData(ID_PRETPI_TO_WARP_R, WarpData(warpImgGroup, recReq));
  }
  TRACE_FUNC_EXIT();
}

MVOID TPINode::handleFlushQueueData(const RequestPtr& request,
                                    const TPIRes& out) {
  TRACE_FUNC_ENTER();
  // Should handle TPIRes:out
  BasicImg inYuv = out.getTP(TPI_BUFFER_ID_MTK_YUV);
  BasicImg outYuv = out.getTP(TPI_BUFFER_ID_MTK_OUT_YUV);
  BasicImg display = out.getTP(TPI_BUFFER_ID_MTK_OUT_DISPLAY);
  BasicImg record = out.getTP(TPI_BUFFER_ID_MTK_OUT_RECORD);
  BasicImg recImg = !mIsDivNode ?
                    outYuv : record.isValid() ?
                    record : display.isValid() ? display : inYuv;
  MBOOL need = request->needTPIYuv();
#if TPI_RUN_SYNC_CACHE
  if (need) {
    recImg.syncCache(mcam::eCACHECTRL_FLUSH);
  }
#endif
  if (mIsDivNode) {
    VMDPReq outRecReq(recImg);
    request->setSyncCtrlData(this, IOStreamType::RECORD, SyncOrder::NO_SYNC, 0);
    prepareWarpImgGroup(outRecReq, out, TPI_BUFFER_ID_MTK_OUT_WARP_R);
    if (mPipeUsage.supportVMDPNode(SFN_HINT::RECORD)) {
      MY_LOGD_IF(mIsTPILog, "Record handleFlushQueueData %s request(%d)",
              ID2Name(ID_TO_NEXT_RECORD), request->mRequestNo);
      handleData(ID_TO_NEXT_RECORD, VMDPReqData(outRecReq, request));
    }
  } else {  // post tpi queue (multithread)
    VMDPReq outRecReq(recImg);
    request->setSyncCtrlData(this, IOStreamType::RECORD, SyncOrder::NO_SYNC, 0);
    prepareWarpImgGroup(outRecReq, out, TPI_BUFFER_ID_MTK_OUT_WARP);
    if (mPipeUsage.supportVMDPNode(SFN_HINT::RECORD)) {
      MY_LOGD_IF(mIsTPILog, "Record handleFlushQueueData %s request(%d)",
              ID2Name(ID_TO_NEXT_FULL), request->mRequestNo);
      handleData(ID_TO_NEXT_FULL, VMDPReqData(outRecReq, request));
    }
  }
  MY_LOGD_IF(mIsTPILog, "Process flushed frame(%d) done", request->mRequestNo);
  TRACE_FUNC_EXIT();
}

MVOID TPINode::handleFlushNonInlineQueueData(const RequestPtr& request,
                                             const TPIRes& out) {
  TRACE_FUNC_ENTER();
  // Should handle TPIRes:out
  BasicImg inYuv = out.getTP(TPI_BUFFER_ID_MTK_YUV);
  BasicImg display = out.getTP(TPI_BUFFER_ID_MTK_OUT_YUV);
  BasicImg record = out.getTP(TPI_BUFFER_ID_MTK_OUT_YUV_2);
  BasicImg recImg =
      record.isValid() ? record : display.isValid() ? display : inYuv;
  MBOOL need = request->needTPIYuv();
#if TPI_RUN_SYNC_CACHE
  if (need) {
    recImg.syncCache(mcam::eCACHECTRL_FLUSH);
  }
#endif
  WarpData recWarpData;
  WarpImgGroup warpImgGroup;
  WarpImg warpImg;
  request->setSyncCtrlData(this, IOStreamType::RECORD, SyncOrder::NO_SYNC, 0);
  // Fill in WarpImg
  warpImgGroup.mWarpImgF0 = warpImg;
  prepareWarpImgGroup(recWarpData, out, true);
  if (mPipeUsage.supportPreTPINonInlineEIS()) {
    MY_LOGD_IF(mIsTPILog, "Record handleFlushNonInlineQueueData %s request(%d)",
            ID2Name(ID_PRETPI_TO_WARP_R), request->mRequestNo);
    handleData(ID_PRETPI_TO_WARP_R, WarpData(warpImgGroup, request));
  }
  MY_LOGD_IF(mIsTPILog, "Process flushed frame(%d) done", request->mRequestNo);
  TRACE_FUNC_EXIT();
}

MVOID TPINode::rebuildP2GInDump(P2GIn p2gIns[],
                                const RequestPtr& request,
                                const TPIRes& out,
                                const char* prefix) {
  (void)request;
  (void)prefix;
  if (mIsTPILog) {
    PPUtil::AutoLog p2gLog(MAKE_PRINTER_D());
    if (out.mRequestA) {
      p2gLog.print(
          "%s req(%p) mRequestA(%p) mPrevSync(%p, %p) mCurrSync(%p, %p)\n",
          prefix, request.get(), out.mRequestA.get(),
          out.mRequestA->mPrevSync.mP.get(), out.mRequestA->mPrevSync.mR.get(),
          out.mRequestA->mCurrSync.mP.get(), out.mRequestA->mCurrSync.mR.get());
    }
    if (out.mRequestB) {
      p2gLog.print("%s mRequestB(%p) mPrevSync(%p, %p) mCurrSync(%p, %p)\n",
              prefix, out.mRequestB.get(), out.mRequestB->mPrevSync.mP.get(),
              out.mRequestB->mPrevSync.mR.get(),
              out.mRequestB->mCurrSync.mP.get(),
              out.mRequestB->mCurrSync.mR.get());
    }

    for (int group = 0; group < 2; group++) {
      auto& p2g = p2gIns[group];

      p2gLog.print("%s P2GIn[%d] mValid(%d) mP1TS(%" PRId64
              ") mSensorID(%d) "
              "mInTrans Off(%f,%f) Scale(%f,%f) "
              "mTGClip=(%.2fx%.2f)@(%.2f,%.2f) full(%dx%d) out(%dx%d)\n",
              prefix, group, p2g.mValid, p2g.mP1TS, p2g.mSensorID.i32(),
              p2g.mInTrans.mOffset.x, p2g.mInTrans.mOffset.y,
              p2g.mInTrans.mScale.w, p2g.mInTrans.mScale.h,
              p2g.mTGClip.mX1Y0.x - p2g.mTGClip.mX0Y0.x,
              p2g.mTGClip.mX1Y1.y - p2g.mTGClip.mX1Y0.y, p2g.mTGClip.mX0Y0.x,
              p2g.mTGClip.mX0Y0.y, p2g.mTGClip.mFullSize.w,
              p2g.mTGClip.mFullSize.h, p2g.mTGClipOut.w, p2g.mTGClipOut.h);
      p2gLog.print(
          "%s P2GIn[%d] mAppInMeta(%p,%d) mHalInMeta(%p,%d) "
          "mAppOutMeta(%p,%d) mHalOutMeta(%p,%d)\n",
          prefix, group, p2g.mAppInMeta,
          (p2g.mAppInMeta) ? p2g.mAppInMeta->count() : -1, p2g.mHalInMeta,
          (p2g.mHalInMeta) ? p2g.mHalInMeta->count() : -1, p2g.mAppOutMeta,
          (p2g.mAppOutMeta) ? p2g.mAppOutMeta->count() : -1, p2g.mHalOutMeta,
          (p2g.mHalOutMeta) ? p2g.mHalOutMeta->count() : -1);

      if (p2g.mInF0s.size() > 0) {
        auto ptr = p2g.mInF0s[0];
        auto size = ptr->getImgSize();
        (void)size;
        p2gLog.print(
            "%s P2GIn[%d].mInF0s(%p,%dx%d) F0Clip(%d,%d,%d,%d) PQ(%s)\n",
            prefix, group, ptr.get(), size.w, size.h, p2g.mInF0Clip.p.x,
            p2g.mInF0Clip.p.y, p2g.mInF0Clip.s.w, p2g.mInF0Clip.s.h,
            PPUtil::PQInfo::toString(ptr->toPPIO().getPQInfo().get()).c_str());
      }

      if (p2g.mInF1s.size() > 0) {
        auto ptr = p2g.mInF1s[0];
        auto size = ptr->getImgSize();
        (void)size;
        p2gLog.print(
            "%s P2GIn[%d].mInF1s(%p,%dx%d) F1Clip(%d,%d,%d,%d) PQ(%s)\n",
            prefix, group, ptr.get(), size.w, size.h, p2g.mInF1Clip.p.x,
            p2g.mInF1Clip.p.y, p2g.mInF1Clip.s.w, p2g.mInF1Clip.s.h,
            PPUtil::PQInfo::toString(ptr->toPPIO().getPQInfo().get()).c_str());
      }

      if (p2g.mInXTRAW_F0) {
        auto ptr = p2g.mInXTRAW_F0;
        auto size = ptr->getImgSize();
        (void)size;
        p2gLog.print(
            "%s P2GIn[%d].mInXTRAW_F0(%p,%dx%d) PQ(%s)\n", prefix, group,
            ptr.get(), size.w, size.h,
            PPUtil::PQInfo::toString(ptr->toPPIO().getPQInfo().get()).c_str());
      }
      if (p2g.mOutXTRAW_F0) {
        auto ptr = p2g.mOutXTRAW_F0;
        auto size = ptr->getImgSize();
        (void)size;
        p2gLog.print(
            "%s P2GIn[%d].mOutXTRAW_F0(%p,%dx%d) PQ(%s)\n", prefix, group,
            ptr.get(), size.w, size.h,
            PPUtil::PQInfo::toString(ptr->toPPIO().getPQInfo().get()).c_str());
      }
      if (p2g.mOutXTRAW_F1) {
        auto ptr = p2g.mOutXTRAW_F1;
        auto size = ptr->getImgSize();
        p2gLog.print(
            "%s P2GIn[%d].mOutXTRAW_F1(%p,%dx%d) PQ(%s)\n", prefix, group,
            ptr.get(), size.w, size.h,
            PPUtil::PQInfo::toString(ptr->toPPIO().getPQInfo().get()).c_str());
      }
      if (p2g.mOutXTRAW_ME) {
        auto ptr = p2g.mOutXTRAW_ME;
        auto size = ptr->getImgSize();
        p2gLog.print("%s P2GIn[%d].mOutXTRAW_ME(%p,%dx%d)\n",
                     prefix, group, ptr.get(), size.w, size.h);
      }
      p2gLog.print(
              "%s P2GIn[%d].mInME_CURRs(%zu) mInP1STTs(%zu) mInME_PREVs(%zu)\n",
              prefix, group, p2g.mInME_CURRs.size(), p2g.mInP1STTs.size(),
              p2g.mInME_PREVs.size());
      for (int i = 0; i < p2g.mInME_CURRs.size(); i++) {
        p2gLog.print("mInME_CURRs[%d](%p)", i, p2g.mInME_CURRs[0].get());
      }
      for (int i = 0; i < p2g.mInME_PREVs.size(); i++) {
        p2gLog.print("mInME_PREVs[%d](%p)", i, p2g.mInME_PREVs[0].get());
      }
      p2gLog.print(
              "%s P2GIn[%d].mGroupSync(mWait %p, mNotify %p)\n", prefix, group,
              p2g.mGroupSync.mWait.get(), p2g.mGroupSync.mNotify.get());
    }
  }
}

MVOID TPINode::rebuildP2GInSrcInit(const TPIRes& out,
                                   P2GIn src[],
                                   SFPIO::GroupMode groupIn,
                                   SFPIO::GroupMode groupOut) {
  // set default value
  src[0] = out.mSFPIn.mGroupA;
  src[1] = out.mSFPIn.mGroupB;  // will change by processQueueData if DIV mode
  src[2] = out.mSFPIn.mGroupC;  // for 3 streams

  // multi cam but use single cam as source
  if (groupIn == SFPIO::GroupMode::BY_SENSOR) {
    if (groupOut == SFPIO::GroupMode::ONE) {
      // use main1 output to select sensor input
      BasicImg yuv = out.getTP(TPI_BUFFER_ID_MTK_OUT_YUV);
      MY_LOGF_IF(!yuv.isValid(), "TPI_BUFFER_ID_MTK_OUT_YUV must valid");

      if (out.mSFPIn.mGroupB.mSensorID == yuv.mSensorClipInfo.mSensorID) {
        TRACE_FUNC("Change select mSFPIn.mGroupB as src[0], groupOutMode(%s)",
                   toName(groupOut));
        src[0] = out.mSFPIn.mGroupB;
      } else if (out.mSFPIn.mGroupC.mSensorID ==
                 yuv.mSensorClipInfo.mSensorID) {
        TRACE_FUNC("Change select mSFPIn.mGroupC as src[0], groupOutMode(%s)",
                   toName(groupOut));
        src[0] = out.mSFPIn.mGroupC;
      }
      src[1].mValid = false;
    } else {  // div & sensor mode
      TRACE_FUNC("keep use src[0],src[1] groupOutMode(%s)", toName(groupOut));
    }
  }

  // DIV case, record should use the same preview cam source
  if (groupOut == SFPIO::GroupMode::BY_PV_VR) {
    if ((out.getTP(TPI_BUFFER_ID_MTK_OUT_YUV_2).isValid() ||
         out.getTP(TPI_BUFFER_ID_MTK_OUT_RECORD).isValid()) &&
        out.mRequestB) {
      if (!src[1].mValid && !out.mIsFlush) {
        src[1] = src[0];
        TRACE_FUNC("DIV mode: use src[0] as src[1]");
      } else {
        TRACE_FUNC("DIV mode: keep use src[1]");
      }
    } else {
      TRACE_FUNC("DIV mode: mark src[1] as invalid");
      src[1].mValid = false;
    }
    // clear mF0s if queue record path because
    // only queue Ext when Ext buffer is valid
    auto requestNoA = out.mRequestA ? out.mRequestA->mRequestNo : -1;
    auto requestNoB = out.mRequestB ? out.mRequestB->mRequestNo : -1;
    if ((requestNoB < requestNoA || out.mIsFlush)) {
      src[1].mAppOutMeta = nullptr;
      src[1].mHalOutMeta = nullptr;
      TRACE_FUNC("inline EIS: remove invalid metaptr");
      if (src[1].mInExF0) {
        src[1].mInF0s.clear();
        src[1].mInF1s.clear();
        src[1].mInME_CURRs.clear();
        src[1].mInME_PREVs.clear();
        TRACE_FUNC("inline EIS: remove invalid buffer");
      }
    }
  }
}

MVOID TPINode::rebuildP2GInInF0F1(P2GIn& p2g,
                                  TPIRes& out,
                                  const RequestPtr& request,
                                  const RequestPtr src_request[],
                                  const P2GIn p2g_src[],
                                  const int group) {
  (void)request;
  BasicImg outImg;
  BasicImg inYuv = out.getTP(TPI_BUFFER_ID_MTK_YUV);
  if (group == 0) {  // PreTPI Preview buffer
    BasicImg display = out.getTP(TPI_BUFFER_ID_MTK_OUT_DISPLAY);
    BasicImg outYuv = out.getTP(TPI_BUFFER_ID_MTK_OUT_YUV);
    outImg = display.isValid() ? display : outYuv.isValid() ? outYuv : inYuv;
    TRACE_FUNC("group 0(D/O/I-->%d/%d/%d)", display.isValid(), outYuv.isValid(),
               inYuv.isValid());
  } else {  // PreTPI Record buffer
    BasicImg record = out.getTP(TPI_BUFFER_ID_MTK_OUT_RECORD);
    BasicImg outYuv2 = out.getTP(TPI_BUFFER_ID_MTK_OUT_YUV_2);
    outImg = record.isValid() ? record : outYuv2.isValid() ? outYuv2 : inYuv;
    TRACE_FUNC("group 1(R/O/I-->%d/%d/%d)", record.isValid(), outYuv2.isValid(),
               inYuv.isValid());
  }

  if (!outImg.isValid()) {
    MY_LOGW("in/out buffer is not valid!");
    return;
  }

  bool isSameF0 = false;
  bool isSameExF0 = false;
  bool isChange = false;
  auto src = p2g_src[0];
  // find the source which output used
  for (int g = 0; g < 3; g++) {
    auto oldF0 = p2g_src[g].mInF0s.size() > 0
                     ? p2g_src[g].mInF0s[0]->getBufferPtr()
                     : nullptr;
    auto oldExF0 =
        p2g_src[g].mInExF0 ? p2g_src[g].mInExF0->getBufferPtr() : nullptr;
    src = p2g_src[g];
    if (outImg.mBuffer->getBufPtr() == oldF0) {
      isSameF0 = true;
      if (group != g) {
        isChange = true;
      }
      break;
    } else if (outImg.mBuffer->getBufPtr() == oldExF0) {
      isSameExF0 = true;
      if (group != g) {
        isChange = true;
      }
      break;
    }
  }
  if (isChange) {
    p2g = src;
    p2g.mValid = true;
    auto& outRequest = group ? out.mRequestB : out.mRequestA;
    outRequest = group ? src_request[0] : src_request[1];
  }

  p2g.mInTrans = outImg.mTransform;

  if (isSameF0) {
    TRACE_FUNC("reuse P2GIn[%d].mInF0 & mInF1", group);
  } else if (isSameExF0) {
    TRACE_FUNC("reuse P2GIn[%d].mInExF0(%p) F1(%p) ME_CURR(%p) ME_PREV(%p)",
               group, src.mInExF0.get(), src.mInExF1.get(),
               src.mInExME_CURR.get(), src.mInExME_PREV.get());
    p2g.mInF0s.clear();
    p2g.mInF0s.push_back(src.mInExF0);

    p2g.mInF0Clip = src.mInExF0Clip;
    p2g.mInF1Clip = src.mInExF1Clip;
    p2g.mTGClip.updateCrop(p2g.mInF0Clip);
    p2g.mTGClipOut = p2g.getInImgSize();

    p2g.mInF1s.clear();
    if (src.mInExF1) {
      p2g.mInF1s.push_back(src.mInExF1);
    }

    p2g.mInME_CURRs.clear();
    if (src.mInExME_CURR) {
      p2g.mInME_CURRs.push_back(src.mInExME_CURR);
    }

    p2g.mInME_PREVs.clear();
    if (src.mInExME_PREV) {
      p2g.mInME_PREVs.push_back(src.mInExME_PREV);
    }

    p2g.mInP1STTs.clear();  // no used
  } else {
#if TPI_RUN_SYNC_CACHE
    outImg.syncCache(mcam::eCACHECTRL_FLUSH);
#endif
    auto pqInfo = outImg.mPQInfo;
    p2g.mInF0s.clear();
    p2g.mInF0s.push_back(P2G::GImg::make(outImg.mBuffer));
    p2g.mInF0s[0]->setPQInfo(pqInfo);

    p2g.mInF0Clip = p2g.mTGClip.toMRect();
    p2g.mInF1Clip = p2g.mTGClip.toMRect();

    TRACE_FUNC("P2GIn[%d] clear mInF1s", group);
    p2g.mInF1s.clear();

    TRACE_FUNC("P2GIn[%d] clear ME_CURRs/P1STTs/ME_PREVs", group);
    p2g.mInME_CURRs.clear();
    p2g.mInME_PREVs.clear();
    p2g.mInP1STTs.clear();  // no used
  }
}


MVOID TPINode::buildDefaultWMP(P2GIn& p2g, const TPIRes& out, const int group) {
  auto ptr = p2g.mInF0s[0];
  auto size = ptr->getImgSize();
  MY_LOGW("P2G group(%d) IN, Default Plugin's warp p2g.mInF0s Size(%dx%d) "
      "mODstImageClip(%d,%d,%d,%d) ",
      group, size.w, size.h, p2g.mInF0Clip.p.x, p2g.mInF0Clip.p.y,
      p2g.mInF0Clip.s.w, p2g.mInF0Clip.s.h);
  BasicImg warpDefault;
  warpDefault.mBuffer = mWMapPool->requestIIBuffer();
  MY_LOGW("request Rec warpmap mWMapPool(%p) mBuffer(%p)",
                mWMapPool.get(), warpDefault.mBuffer.get());
  auto *GridX = reinterpret_cast<MINT32*>(warpDefault.mBuffer->getBufVA(0));
  auto *GridY = reinterpret_cast<MINT32*>(warpDefault.mBuffer->getBufVA(1));
  MINT32 iWidth = size.w;
  MINT32 iHeight = size.h;
  auto warpOutSizes = getWarpOutSize(GID_A).empty() ?
                    getWarpOutSize(GID_B) : getWarpOutSize(GID_A);
  auto previewZoomROI = out.mRequestA->getZoomROI(GID_A);
  MINT32 sid = 0;

  if ( group >= 0 && group <= 1 &&
    mMCNRUsageMap[group].begin() != mMCNRUsageMap[group].end()) {
    sid = mMCNRUsageMap[group].begin()->first.i32();
  }
  MINT32 oWidth = warpOutSizes[sid].w == 0 ? iWidth : warpOutSizes[sid].w;
  MINT32 oHeight = warpOutSizes[sid].h == 0 ? iHeight : warpOutSizes[sid].h;
  MINT32 wWidth = warpDefault.mBuffer->getImgSize().w;
  MINT32 wHeight = warpDefault.mBuffer->getImgSize().h;
  MINT32 wStride = warpDefault.mBuffer->getBufPtr()->getBufStridesInPixel(0);
  MINT32 t, s;
  for (t = 0; t < wHeight; t++) {
    for (s = 0; s < wWidth; s++) {
      float indx_x = static_cast<float>((oWidth - 1) * s / (wWidth - 1)) +
                      (iWidth - oWidth) / 2;
      float indx_y = static_cast<float>((oHeight - 1) * t / (wHeight - 1)) +
                      (iHeight - oHeight) / 2;
      GridX[t * wStride + s] = static_cast<MINT32>(indx_x * 32);
      GridY[t * wStride + s] = static_cast<MINT32>(indx_y * 32);
    }
  }
  warpDefault.syncCache(mcam::eCACHECTRL_FLUSH);
  MY_LOGW("DefaultWarp warpmap (%dx %d): in(%dx%d) out(%dx%d)"
          "X0Y0(%d,%d) X1Y1(%d,%d) previewZoomROI (%f,%f,%fx%f)",
        wWidth, wHeight, iWidth, iHeight, oWidth, oHeight,
        GridX[0]/32, GridY[0]/32,
        GridX[wHeight*wStride-1]/32,
        GridY[wHeight*wStride-1]/32,
        previewZoomROI.p.x, previewZoomROI.p.y,
        previewZoomROI.s.w, previewZoomROI.s.h);

  p2g.mInWMP_F0 = P2G::GImg::make(warpDefault.mBuffer);
  p2g.mWarpZoomROI = previewZoomROI;
}

MVOID TPINode::rebuildP2GInWMP(P2GIn& p2g, const TPIRes& out, const int group) {
  p2g.mInWMP_F1 = p2g.mInWMP_ME = nullptr;
  auto warpId =
      (group == 0) ? TPI_BUFFER_ID_MTK_OUT_WARP : TPI_BUFFER_ID_MTK_OUT_WARP_2;
  auto warp = out.getTP(warpId);
  if (!warp) {
    MY_LOGD_IF(mIsTPILog, "Warp_pr Use another ID");
    warpId = (group == 0) ? TPI_BUFFER_ID_MTK_OUT_WARP_P
                          : TPI_BUFFER_ID_MTK_OUT_WARP_R;
    warp = out.getTP(warpId);
  }
  if (warp) {
    warp.syncCache(mcam::eCACHECTRL_FLUSH);
    auto& warpInfo = out.mWarpInfo[group];
    if (!mPipeUsage.supportPreTPINonInlineEIS()) {
      p2g.mInWMP_F0 = P2G::GImg::make(warp.mBuffer);
      p2g.mWarpInputSize = warpInfo.mInputSize;
      p2g.mWarpInputCrop = warpInfo.mInputCrop;
      p2g.mWarpClipInfo = warpInfo.mClipInfo;
      p2g.mWarpZoomROI = warpInfo.mZoomCrop;
      MY_LOGF_IF(
        (!isValid(warpInfo.mInputSize) || !isValid(warpInfo.mInputCrop.s)),
        "P2G group(%d) warpInfo InputSize or InputCrop Illegal, "
        "Please Check Plugin's warp mOSrcImageClip(%f,%f) "
        "mODstImageClip(%f,%f)@(%f,%f) mODstZoomROI(%f,%f)@(%f,%f)",
        group, warpInfo.mInputSize.w, warpInfo.mInputSize.h,
        warpInfo.mInputCrop.s.w, warpInfo.mInputCrop.s.h,
        warpInfo.mInputCrop.p.x, warpInfo.mInputCrop.p.y,
        warpInfo.mZoomCrop.s.w, warpInfo.mZoomCrop.s.h,
        warpInfo.mZoomCrop.p.x, warpInfo.mZoomCrop.p.y);
    } else {
      TRACE_FUNC(
          "Only Update out.mWarpInfo[group:%d] with warpId(%d) Size(%fx%f)",
          group, warpId, warpInfo.mInputSize.w, warpInfo.mInputSize.h);
    }
  } else {
    if (mTPINodeIO.mNodeInfo.mNodeOption & TPI_NODE_OPT_NEED_WARP &&
      mPipeUsage.supportInlineTPI()) {
      MY_LOGW("Topology need WMP but plugin not ready"
              ", build Default Warp Instead");
      buildDefaultWMP(p2g, out, group);
    } else {
      p2g.mInWMP_F0 = nullptr;
    }
  }
}

MVOID TPINode::rebuildP2GInGroupSync(P2GIn p2gIns[2], const TPIRes& out) {
  LazySyncHub aPP, aPR, aCP, aCR;
  if (out.mRequestA) {
    aPP = out.mRequestA->mPrevSync.mP;
    aPR = out.mRequestA->mPrevSync.mR;
    aCP = out.mRequestA->mCurrSync.mP;
    aCR = out.mRequestA->mCurrSync.mR;
  }

  p2gIns[0].mGroupSync = GroupSync();
  p2gIns[1].mGroupSync = GroupSync();

  if (mCurrQueueState == QueueState::PUSH) {
    TRACE_FUNC("Push [0] aPR(%p)->aCP(%p)", aPR.get(), aCP.get());
    if (aPR) aPR->setBypass(true);
    if (aCP) aCP->setBypass(true);
    p2gIns[0].mGroupSync = GroupSync(aPR, aCP);
  } else if (mPrevQueueState == QueueState::PUSH
           &&mCurrQueueState == QueueState::PUSH_POP) {
    TRACE_FUNC("Push->PushPop [0] aPR(%p)->aCP(%p)", aPR.get(), aCP.get());
    TRACE_FUNC("Push->PushPop [1] aCP(%p)->aCR(%p)", aCP.get(), aCR.get());
    if (aPR) aPR->setBypass(true);
    p2gIns[0].mGroupSync = GroupSync(aPR, aCP);
    p2gIns[1].mGroupSync = GroupSync(aCP, aCR);
  } else if (mCurrQueueState == QueueState::PUSH_POP) {
    TRACE_FUNC("PushPop [0] aPR(%p)->aCP(%p)", aPR.get(), aCP.get());
    TRACE_FUNC("PushPop [1] aCP(%p)->aCR(%p)", aCP.get(), aCR.get());
    p2gIns[0].mGroupSync = GroupSync(aPR, aCP);
    p2gIns[1].mGroupSync = GroupSync(aCP, aCR);
  } else if (mCurrQueueState == QueueState::FLUSH) {
    TRACE_FUNC("Flush [1] aCP(%p)->aCR(%p)", aCP.get(), aCR.get());
    if (aPP) aPP->setBypass(true);
    if (aPR) aPR->setBypass(true);
    if (aCP) aCP->setBypass(true);
    if (aCR) aCR->setBypass(true);
    p2gIns[1].mGroupSync = GroupSync(aCP, aCR);
  } else if ((mPrevQueueState == QueueState::FLUSH
            ||mPrevQueueState == QueueState::PUSH_POP)
           &&mCurrQueueState == QueueState::NONE) {
    TRACE_FUNC("Flush->None [0] aPR(%p)->aCP(%p)", aPR.get(), aCP.get());
    TRACE_FUNC("Flush->None [1] aCP(%p)->aCR(%p)", aCP.get(), aCR.get());
    if (aPR) aPR->setBypass(false);
    if (aCP) aCP->setBypass(true);
    if (aCR) aCR->setBypass(true);
    p2gIns[0].mGroupSync = GroupSync(aPR, aCP);
    p2gIns[1].mGroupSync = GroupSync(aCP, aCR);
  } else {  // default
    TRACE_FUNC("None [0] aPR(%p)->aCP(%p)", aPR.get(), aCP.get());
    TRACE_FUNC("None [1] aCP(%p)->aCR(%p)", aCP.get(), aCR.get());
    if (aPR) aPR->setBypass(true);
    if (aCP) aCP->setBypass(true);
    if (aCR) aCR->setBypass(true);
    p2gIns[0].mGroupSync = GroupSync(aPR, aCP);
    p2gIns[1].mGroupSync = GroupSync(aCP, aCR);
  }
  TRACE_FUNC("mPrevQueueState(%d) mCurrQueueState(%d)",
             mPrevQueueState, mCurrQueueState);
}

MVOID TPINode::rebuildP2GInXTRAW(P2GIn p2gIns[2], const RequestPtr& request) {
  p2gIns[0].mXtrSyncWait = false;
  p2gIns[0].mXtrSyncNotify = false;
  p2gIns[1].mXtrSyncWait = false;
  p2gIns[1].mXtrSyncNotify = false;
  // Only push & push_pop stage need use XTRAW to generate P2A(B) input
  if (mCurrQueueState == QueueState::NONE ||
      mCurrQueueState == QueueState::FLUSH ||
      mQueueCount == 0     // not queue mode
      || !mUseOutXTRAW) {  // not use XTRAW
    return;
  }
  if (mTPINodeIO.mNodeInfo.mNodeOption & TPI_NODE_OPT_ACCESS_IMG) {
    TRACE_FUNC("disable XTRAW due to plugin will modify image");
    return;
  }

  auto& p2ginA = p2gIns[0];
  if (p2ginA.mInF0s.size() > 0 && p2ginA.mInF1s.size() > 0) {
    TRACE_FUNC("disable XTRAW due to sensor already generate F1");
    return;
  }

  if (mMCNRUsageMap[1].count(p2ginA.mSensorID) == 0) {
    MY_LOGW("mMCNRUsageMap[1] didn't have sensor(%d)!", p2ginA.mSensorID.i32());
    return;
  }
  auto inSize = mMCNRUsageMap[1][p2ginA.mSensorID];

  auto inF0 = p2ginA.mInF0s[0];
  auto inF0Size = inF0->getImgSize();
  auto pqInfo = inF0->toPPIO().getPQInfo();

  p2ginA.mInXTRAW_F0 = inF0;
  p2ginA.mInXTRAW_F0->setPQInfo(pqInfo);
  p2ginA.mInF0s.clear();
  (void)inF0Size;
  TRACE_FUNC("mInXTRAW_F0(%p,%dx%d) PQ(%s)", inF0->getBufferPtr(), inF0Size.w,
             inF0Size.h, PPUtil::PQInfo::toString(pqInfo.get()).c_str());

  if (mXTRAWFmtConv) {
    auto exF0Buf = mQueueExF0Pool->requestIIBuffer();
    exF0Buf->setExtParam(inSize.mP1F0Size);
    p2ginA.mOutXTRAW_F0 = P2G::GImg::make(exF0Buf);
    p2ginA.mOutXTRAW_F0->setPQInfo(pqInfo);
    TRACE_FUNC(
        "mOutXTRAW_F0(%p,%dx%d)",
        p2ginA.mOutXTRAW_F0 ? p2ginA.mOutXTRAW_F0->getBufferPtr() : nullptr,
        p2ginA.mOutXTRAW_F0->getImgSize().w,
        p2ginA.mOutXTRAW_F0->getImgSize().h);
  } else {
    p2ginA.mOutXTRAW_F0 = nullptr;
  }

  auto exF1Buf = mQueueExF1Pool->requestIIBuffer();
  exF1Buf->setExtParam(inSize.mP1F1Size);
  p2ginA.mOutXTRAW_F1 = P2G::GImg::make(exF1Buf);
  p2ginA.mOutXTRAW_F1->setPQInfo(pqInfo);
  MY_LOGD_IF(p2ginA.mOutXTRAW_F1 && mIsTPILog, "mOutXTRAW_F1(%p,%dx%d)",
      p2ginA.mOutXTRAW_F1->getBufferPtr(), p2ginA.mOutXTRAW_F1->getImgSize().w,
      p2ginA.mOutXTRAW_F1->getImgSize().h);

  auto meBuf = mQueueExMEPool->requestIIBuffer();
  meBuf->setExtParam(inSize.mP1MESize);
  p2ginA.mOutXTRAW_ME = P2G::GImg::make(meBuf);
  MY_LOGD_IF(p2ginA.mOutXTRAW_ME && mIsTPILog, "mOutXTRAW_ME(%p,%dx%d)",
      p2ginA.mOutXTRAW_ME->getBufferPtr(), p2ginA.mOutXTRAW_ME->getImgSize().w,
      p2ginA.mOutXTRAW_ME->getImgSize().h);

  PreTPIXTRAWItem xtrawItem;
  xtrawItem.mReqNo = request->mRequestNo;
  xtrawItem.mOutF0 = p2ginA.mOutXTRAW_F0;
  xtrawItem.mOutF1 = p2ginA.mOutXTRAW_F1;
  xtrawItem.mOutME = p2ginA.mOutXTRAW_ME;
  mPreTPIXTREWQueue.push(std::move(xtrawItem));
  TRACE_FUNC("Push XTRAW item(Req %d)", xtrawItem.mReqNo);

  if (mCurrQueueState == QueueState::PUSH) {
    TRACE_FUNC("Push stage not need update P2GIn[1]");
    return;
  }

  xtrawItem = mPreTPIXTREWQueue.front();
  mPreTPIXTREWQueue.pop();
  TRACE_FUNC("pop XTRAW item(Req %d)", xtrawItem.mReqNo);

  auto& p2ginB = p2gIns[1];

  if (mXTRAWFmtConv && xtrawItem.mOutF0) {
    p2ginB.mInF0s.clear();
    p2ginB.mInF0s.push_back(xtrawItem.mOutF0);
    TRACE_FUNC("replace p2gin[1].mInF0s");
  }
  p2ginB.mInF1s.clear();
  p2ginB.mInF1s.push_back(xtrawItem.mOutF1);
  TRACE_FUNC("replace p2gin[1].mInF1s");
  p2ginB.mInME_CURRs.clear();
  p2ginB.mInME_CURRs.push_back(xtrawItem.mOutME);
  TRACE_FUNC("replace p2gin[1].InME_CURRs");
  p2ginB.mInME_PREVs.clear();
  TRACE_FUNC("clear p2gin[1].InME_PREVs");

  p2gIns[0].mXtrSyncNotify = true;
  p2gIns[1].mXtrSyncWait = true;
}

MVOID TPINode::rebuildP2GInMeta(P2GIn& p2g,
                                const RequestPtr& request,
                                const int group) {
  TRACE_FUNC_ENTER();
  SFPIO::OutGroup dummyOut;
  const auto& gOutA = request->mSFPIO.mGroupOut.count(SFPIO::GroupID::OUT_A) ?
      request->mSFPIO.mGroupOut.at(SFPIO::GroupID::OUT_A) : dummyOut;
  const auto& gOutB = request->mSFPIO.mGroupOut.count(SFPIO::GroupID::OUT_B) ?
      request->mSFPIO.mGroupOut.at(SFPIO::GroupID::OUT_B) : dummyOut;
  auto srcAppMeta = group ? gOutB.mAppOut : gOutA.mAppOut;
  auto srcPhyAppMeta = group ? gOutB.mPhyAppOut : gOutA.mPhyAppOut;
  auto srcHalMeta = group ? gOutB.mHalOut : gOutA.mHalOut;

  p2g.mAppOutMeta = srcAppMeta ? srcAppMeta : srcPhyAppMeta;
  p2g.mHalOutMeta = srcHalMeta;
  TRACE_FUNC("group(%d) srcAppMeta(%p) srcPhyAppMeta(%p) srcHalMeta(%p)",
              group, srcAppMeta, srcPhyAppMeta, srcHalMeta);
  TRACE_FUNC_EXIT();
}

MVOID TPINode::rebuildP2GIn(P2GIn p2gIns[2],
                            TPIRes& out,
                            const RequestPtr& request) {
  TRACE_FUNC_ENTER();

  const auto sfpCfg = mPipeUsage.getSFPCfg();
  P2GIn src[3];
  RequestPtr src_request[2];
  src_request[0] = out.mRequestA;
  src_request[1] = out.mRequestB;
  rebuildP2GInSrcInit(out, src, sfpCfg.mInGroupMode, sfpCfg.mOutGroupMode);
  rebuildP2GInDump(src, request, out, "Old");
  // rebuild p2gIns[0] & p2gIns[1]
  for (int group = 0; group < 2; group++) {
    auto& p2g = p2gIns[group];
    p2g.mValid = src[group].mValid;
    if (p2g.mValid) {
      p2g = src[group];  // default copy all member values
      rebuildP2GInInF0F1(p2g, out, request, src_request, src, group);

      p2g.mInExF0 = nullptr;       // mInExF0 only use for TPI internal
      p2g.mInExF1 = nullptr;       // mInExF1 only use for TPI internal
      p2g.mInExME_CURR = nullptr;  // mInExME_CURR only use for TPI internal
      p2g.mInExME_PREV = nullptr;  // mInExME_PREV only use for TPI internal
      rebuildP2GInWMP(p2g, out, group);
      rebuildP2GInMeta(p2g, request, group);
    }
  }
  rebuildP2GInXTRAW(p2gIns, request);
  // only use inline warp can do group sync
  if (mPipeUsage.supportInlineTPI()) {
    TRACE_FUNC("inline warp, use GroupSync");
    rebuildP2GInGroupSync(p2gIns, out);
  }

  rebuildP2GInDump(p2gIns, request, out, "New");

  TRACE_FUNC_EXIT();
}

MVOID TPINode::handleWarpData(TPIRes& out,
                              const RequestPtr& request,
                              const TPIQData& recData) {
  if (mPipeUsage.supportPreTPINonInlineEIS()) {
    WarpData dispWarpData, recWarpData;
    RequestPtr recRequest = recData.mRequest ? recData.mRequest : request;
    MINT32 frameGap = request->mRequestNo - recRequest->mRequestNo;
    SyncOrder order = (recData.mPushOnly || !request->hasRecordOutput()) ?
                      SyncOrder::NO_SYNC : SyncOrder::A;

    prepareWarpImgGroup(dispWarpData, out, false);
    request->setSyncCtrlData(this, IOStreamType::PREVIEW, order, frameGap);
    dispWarpData.mRequest = request;
    handleData(ID_PRETPI_TO_WARP_P, dispWarpData);
    if (mPipeUsage.supportWarpNode(SFN_HINT::RECORD) &&
        toWarpRecReq(recWarpData, recRequest, recData, request)) {
      prepareWarpImgGroup(recWarpData, out, true);
      handleData(ID_PRETPI_TO_WARP_R, recWarpData);
    }
  }
}

MVOID TPINode::handleResultData(TPIRes& out,
                                const RequestPtr& request,
                                const TPIQData& recData) {
  TRACE_FUNC_ENTER();
  markNodeExit(request);

  TRACE_FUNC("request no (%d/%d/%d)", request ? request->mRequestNo : -1,
             out.mRequestA ? out.mRequestA->mRequestNo : -1,
             out.mRequestB ? out.mRequestB->mRequestNo : -1);
  if (mIsLastTPI) {
    if (mIsPreTPI) {
      MBOOL useGroupB = mPipeUsage.supportP2GroupB();
      P2GIn p2gIns[2];
      rebuildP2GIn(p2gIns, out, request);
      TRACE_FUNC(
          "%s[%d] handleData reqNo(%d,%d) useGroupB(%d) flush(%d) "
          "p2g.isValid(%d,%d)",
          mTPINodeName, mTPINodeIndex,
          out.mRequestA ? out.mRequestA->mRequestNo : -1,
          out.mRequestB ? out.mRequestB->mRequestNo : -1, useGroupB,
          out.mIsFlush, p2gIns[0].isValid(), p2gIns[1].isValid());
      if (useGroupB && out.mRequestB) {
        out.mRequestB->mSFPIn.mGroupB = p2gIns[1];
        handleData(ID_ROOT_TO_P2G_B, out.mRequestB);
      }
      if (out.mRequestA) {
        out.mRequestA->mSFPIn.mGroupA = p2gIns[0];
        handleData(ID_ROOT_TO_P2G_A, out.mRequestA);
        handleWarpData(out, request, recData);

        // just for reference, remove me later
        if (mPipeUsage.supportEISNode() && mPipeUsage.getTPMaskHasMtkSat()) {
          SatToEisParam satParam;
          MY_LOGD("ID_PRETPI_TO_EIS (satParam)");
          if (request->mTPIReqInfo) {
            if (request->mTPIReqInfo->mSatToEisData) {
              auto &satToEisData = request->mTPIReqInfo->mSatToEisData;
              satParam.initParam = satToEisData->initParams;
              satParam.realtimeParam = satToEisData->realtimeParams;
            } else {
              CAM_ULOGM_ASSERT(false,
                "fail to get SatToEisData, please check MTKSAT PreTPI!");
            }
          } else {
            CAM_ULOGM_ASSERT(false,
              "fail to get TPIReqInfo, please check mPreTPIWarpRule!");
          }
          handleData(ID_PRETPI_TO_EIS, SatToEisData(satParam, out.mRequestA));
        }
      }
    } else {  // POST-TPI to VMDP
      VMDPReqData recReqData;
      RequestPtr recReq = request;
      BasicImg display = out.getTP(TPI_BUFFER_ID_MTK_OUT_DISPLAY);
      BasicImg record = out.getTP(TPI_BUFFER_ID_MTK_OUT_RECORD);
      BasicImg inYuv = out.getTP(TPI_BUFFER_ID_MTK_YUV);
      BasicImg outYuv = out.getTP(TPI_BUFFER_ID_MTK_OUT_YUV);
      BasicImg outImg =
          !mIsDivNode ? outYuv : display.isValid() ? display : inYuv;
      BasicImg recImg = record.isValid() ? record : outImg;
#if TPI_RUN_SYNC_CACHE
      MBOOL need =
          (mGroupID == GID_A) ? request->needTPIYuv() : request->needTPIYuv_R();
      if (need) {
        outImg.syncCache(mcam::eCACHECTRL_FLUSH);
        if (outImg != recImg) {
          recImg.syncCache(mcam::eCACHECTRL_FLUSH);
        }
      }
#endif
      RequestPtr recRequest = recData.mRequest ? recData.mRequest : request;
      MINT32 frameGap = request->mRequestNo - recRequest->mRequestNo;
      SyncOrder order = (recData.mPushOnly || !request->hasRecordOutput())
                        ? SyncOrder::NO_SYNC : SyncOrder::A;
      TRACE_FUNC(
          "handleData request(%d) recReq(%d) tpiDiv(%d) recValid(%d)"
          "TPI_P_R(%d)",
          request->mRequestNo, recRequest->mRequestNo, mIsDivNode,
          record.isValid(), mIsTPI_P_R);
      if (mIsDivNode) {
        VMDPReq dispVMDPReq(outImg);
        request->setSyncCtrlData(this, IOStreamType::PREVIEW, order, frameGap);
        prepareWarpImgGroup(dispVMDPReq, out, TPI_BUFFER_ID_MTK_OUT_WARP_P);
        handleData(ID_TO_NEXT_PREVIEW, VMDPReqData(dispVMDPReq, request));
        if (mPipeUsage.supportVMDPNode(SFN_HINT::RECORD) &&
            toRecReq(recReqData, recReq, recImg, recData, request)) {
          prepareWarpImgGroup(recReqData.mData, out,
                              TPI_BUFFER_ID_MTK_OUT_WARP_R);
          handleData(ID_TO_NEXT_RECORD, recReqData);
        }
      } else if (mQueueCount > 0 && mTPIOEntry == TPIOEntry::YUV_R) {
      // post tpi queue (multithread)
        request->setSyncCtrlData(this, IOStreamType::PREVIEW, order, frameGap);
        if (mPipeUsage.supportVMDPNode(SFN_HINT::RECORD) &&
            toRecReq(recReqData, recReq, outImg, recData, request)) {
          prepareWarpImgGroup(recReqData.mData, out,
                              TPI_BUFFER_ID_MTK_OUT_WARP);
          handleData(ID_TO_NEXT_FULL, recReqData);
        }
      } else if (mIsTPI_P_R) {
        VMDPReq vmdpReq(outImg);
        if (!mPipeUsage.supportMultiTPI_EIS()) {
          order = mTPIOEntry == TPIOEntry::YUV ? SyncOrder::A : SyncOrder::B;
          request->setSyncCtrlData(this,
                  mTPIOEntry == TPIOEntry::YUV ?
                  IOStreamType::PREVIEW :
                  IOStreamType::RECORD, order, frameGap);
        }
        prepareWarpImgGroup(vmdpReq, out, TPI_BUFFER_ID_MTK_OUT_WARP);
        handleData(ID_TO_NEXT_FULL, VMDPReqData(vmdpReq, request));
      } else {
        VMDPReq vmdpReq(outImg);
        prepareWarpImgGroup(vmdpReq, out, TPI_BUFFER_ID_MTK_OUT_WARP);
        handleData(ID_TO_NEXT_FULL, VMDPReqData(vmdpReq, request));
      }
    }
  } else {
    if (mIsPreTPI) {
      if (out.mRequestA) {
        handleData(ID_TPI_TO_NEXT, TPIData(out, out.mRequestA));
      }
    } else {
      handleData(ID_TPI_TO_NEXT, TPIData(out, request));
    }
  }

  TRACE_FUNC_EXIT();
}

MBOOL TPINode::toRecReq(VMDPReqData& outRecReq,
                        RequestPtr& recReq,
                        const BasicImg& img,
                        const TPIQData& recData,
                        const RequestPtr& request) {
  MBOOL ret = MFALSE;
  VMDPReq vmdpReq;
  if (recData.mIsValid) {
    if (mPipeUsage.supportTPI_TSQ()) {
      updateTSQInfo(vmdpReq.mTSQRecInfo, recData);
    } else if (mPipeUsage.supportTPI_RQQ()) {
      updateRQQInfo(recReq, recData);
    }
  }

  if (recReq) {
    MINT32 frameGap = request->mRequestNo - recReq->mRequestNo;
    DualBasicImg dualBasicImg(img);
    vmdpReq.mInputImg = dualBasicImg;
    recReq->setSyncCtrlData(this, IOStreamType::RECORD,
                                SyncOrder::B, frameGap);
    outRecReq = VMDPReqData(vmdpReq, recReq);
    ret = MTRUE;
  }
  return ret;
}

MBOOL TPINode::toWarpRecReq(WarpData& warpData,
                            RequestPtr& recReq,
                            const TPIQData& recData,
                            const RequestPtr& request) {
  MBOOL ret = MFALSE;
  if (recData.mIsValid) {
    if (mPipeUsage.supportTPI_RQQ()) {
      updateRQQInfo(recReq, recData);
    }
  }
  // only need prepare syncCtrl and requestPtr
  if (recReq) {
    MINT32 frameGap = request->mRequestNo - recReq->mRequestNo;
    recReq->setSyncCtrlData(this, IOStreamType::RECORD,
                                SyncOrder::B, frameGap);
    warpData.mRequest = recReq;
    ret = MTRUE;
  }
  return ret;
}

MVOID TPINode::prepareWarpImgGroup(VMDPReq& vmdpReq,
                                   const TPIRes& out,
                                   unsigned warpId) {
  auto warp = out.getTP(warpId);
  auto twinHint = ((mGroupID == GID_A) && !mIsPreTPI) ? SFN_HINT::PREVIEW
                                                      : SFN_HINT::RECORD;
  if (warp && mPipeUsage.supportBypassVMDP(twinHint)) {
    warp.syncCache(mcam::eCACHECTRL_FLUSH);
    const auto& warpInfo = (warpId == TPI_BUFFER_ID_MTK_OUT_WARP ||
                            warpId == TPI_BUFFER_ID_MTK_OUT_WARP_P)
                               ? out.mWarpInfo[0]
                               : out.mWarpInfo[1];
    WarpImg warpImg;
    warpImg.mBuffer = warp.mBuffer;
    warpImg.mInputSize = warpInfo.mInputSize;
    warpImg.mInputCrop = warpInfo.mInputCrop;
    warpImg.mWarpOutSize = warpInfo.mWarpOutSize;
    warpImg.mClipInfo = warpInfo.mClipInfo;
    warpImg.mZoomCrop = warpInfo.mZoomCrop;
    if (!isValid(warpImg.mWarpOutSize)) {
      warpImg.mWarpOutSize = warpInfo.mInputCrop.s;
    }
    // Fill in WarpImg
    vmdpReq.mWarpImgGroup.mWarpImgF0 = warpImg;
    TRACE_FUNC("mBuffer(%p) mInputSize(%f,%f) mInputCrop(%f,%f)@(%f,%f)",
               warpInfo.mBuffer.get(), warpInfo.mInputSize.w,
               warpInfo.mInputSize.h, warpInfo.mInputCrop.s.w,
               warpInfo.mInputCrop.s.h, warpInfo.mInputCrop.p.x,
               warpInfo.mInputCrop.p.y);
  }
}

MVOID TPINode::prepareWarpImgGroup(WarpData& warpData,
                                   const TPIRes& out,
                                   bool isRecord) {
  BasicImg warp;
  // ID Check
  if (isRecord) {
    auto warp_2 = out.getTP(TPI_BUFFER_ID_MTK_OUT_WARP_2);
    auto warp_r = out.getTP(TPI_BUFFER_ID_MTK_OUT_WARP_R);
    warp = warp_2.isValid() ? warp_2 : warp_r;
  } else {
    auto warp_1 = out.getTP(TPI_BUFFER_ID_MTK_OUT_WARP);
    auto warp_p = out.getTP(TPI_BUFFER_ID_MTK_OUT_WARP_P);
    warp = warp_1.isValid() ? warp_1 : warp_p;
  }

  if (warp) {
    warp.syncCache(mcam::eCACHECTRL_FLUSH);
    const auto& warpInfo = !isRecord ? out.mWarpInfo[0] : out.mWarpInfo[1];

    warpData.mData.mWarpImgF0.mBuffer = warp.mBuffer;
    warpData.mData.mWarpImgF0.mInputSize = warpInfo.mInputSize;
    warpData.mData.mWarpImgF0.mWarpOutSize = warpInfo.mWarpOutSize;
    warpData.mData.mWarpImgF0.mInputCrop = warpInfo.mInputCrop;
    warpData.mData.mWarpImgF0.mZoomCrop = warpInfo.mZoomCrop;
    warpData.mData.mWarpImgF0.mClipInfo = warpInfo.mClipInfo;
    if (!isValid(warpData.mData.mWarpImgF0.mWarpOutSize)) {
      warpData.mData.mWarpImgF0.mWarpOutSize = warpInfo.mInputCrop.s;
    }
    TRACE_FUNC(
        "isRecord %d mImgBuffer(%p)Size(%dx%d) mInputSize(%f,%f) "
        "mInputCrop(%f,%f)@(%f,%f)",
        isRecord, warp.mBuffer.get(), warp.mBuffer->getImgSize().w,
        warp.mBuffer->getImgSize().h, warpInfo.mInputSize.w,
        warpInfo.mInputSize.h, warpInfo.mInputCrop.s.w, warpInfo.mInputCrop.s.h,
        warpInfo.mInputCrop.p.x, warpInfo.mInputCrop.p.y);
  }
}

MVOID TPINode::updateTSQInfo(TSQRecInfo& recInfo, const TPIQData& recData) {
  TRACE_FUNC_ENTER();
  if (recData.mPushOnly) {
    recInfo.mNeedDrop = MTRUE;
  } else {
    MY_LOGF("NOT support TSQ (no record crop) in TPINode, need remove");
    recInfo.mOverride = MTRUE;
  }
  TRACE_FUNC_EXIT();
}

MVOID TPINode::updateRQQInfo(RequestPtr& recReq, const TPIQData& recData) {
  TRACE_FUNC_ENTER();
  if (recData.mPushOnly) {
    recReq = NULL;
  } else {
    recReq = recData.mRequest;
  }
  TRACE_FUNC_EXIT();
}

TPI_BUFFER_ID TPINode::toScaleID(TPI_BUFFER_ID id) {
  switch (id) {
    case TPI_BUFFER_ID_MTK_YUV:
      return TPI_BUFFER_ID_MTK_YUV_SCALE;
    case TPI_BUFFER_ID_MTK_YUV_EXT:
      return TPI_BUFFER_ID_MTK_YUV_EXT_SCALE;
    case TPI_BUFFER_ID_MTK_YUV_2:
      return TPI_BUFFER_ID_MTK_YUV_SCALE_2;
    case TPI_BUFFER_ID_MTK_YUV_EXT_2:
      return TPI_BUFFER_ID_MTK_YUV_EXT_SCALE_2;
    case TPI_BUFFER_ID_MTK_YUV_3:
      return TPI_BUFFER_ID_MTK_YUV_SCALE_3;
    case TPI_BUFFER_ID_MTK_YUV_EXT_3:
      return TPI_BUFFER_ID_MTK_YUV_EXT_SCALE_3;
    case TPI_BUFFER_ID_MTK_OUT_YUV:
      return TPI_BUFFER_ID_MTK_OUT_YUV_SCALE;
    case TPI_BUFFER_ID_MTK_OUT_YUV_2:
      return TPI_BUFFER_ID_MTK_OUT_YUV_SCALE_2;
    case TPI_BUFFER_ID_MTK_YUV_QUEUE:
      return TPI_BUFFER_ID_MTK_YUV_SCALE_QUEUE;
    case TPI_BUFFER_ID_MTK_YUV_QUEUE_2:
      return TPI_BUFFER_ID_MTK_YUV_SCALE_QUEUE_2;
    case TPI_BUFFER_ID_MTK_YUV_QUEUE_3:
      return TPI_BUFFER_ID_MTK_YUV_SCALE_QUEUE_3;
  }
  return TPI_BUFFER_ID_UNKNOWN;
}

TPI_BUFFER_ID TPINode::toQueueID(TPI_BUFFER_ID id) {
  switch (id) {
    case TPI_BUFFER_ID_MTK_YUV:
    case TPI_BUFFER_ID_MTK_YUV_EXT:
      return TPI_BUFFER_ID_MTK_YUV_QUEUE;
    case TPI_BUFFER_ID_MTK_YUV_2:
    case TPI_BUFFER_ID_MTK_YUV_EXT_2:
      return TPI_BUFFER_ID_MTK_YUV_QUEUE_2;
    case TPI_BUFFER_ID_MTK_YUV_3:
    case TPI_BUFFER_ID_MTK_YUV_EXT_3:
      return TPI_BUFFER_ID_MTK_YUV_QUEUE_3;
  }
  return TPI_BUFFER_ID_UNKNOWN;
}

MVOID TPINode::onPipeCB(const TPI_NodePackPtr pPack) {
  if (!pPack) {
    MY_LOGW("TPI Node pack is Null!!");
    return;
  }
  TPINode* pTPINode = reinterpret_cast<TPINode*>(pPack->mParent);
  {
    std::lock_guard<std::mutex> __l(pTPINode->mRequestLock);
    auto search = pTPINode->mRequestMap.find(pPack->mReqNo);
    if (search == pTPINode->mRequestMap.end()) {
      MY_LOGW("reqID=%u is missing, might released!! mapSize(%zu)",
              pPack->mReqNo, pTPINode->mRequestMap.size());
      return;
    }
    RequestPtr request = search->second;
    pTPINode->handleData(
          ID_PRETPI_TO_HELPER,
          HelperData(HelpReq(FeaturePipeParam::MSG_SATUSAGE_DONE),
                     request));
    // remove the package
    pTPINode->mRequestMap.erase(pPack->mReqNo);
    MY_LOGD_IF(pTPINode->mIsTPILog, "MTKSAT Release R:%u mapSize(%zu)",
               pPack->mReqNo, pTPINode->mRequestMap.size());
    // try to rise empty flag
    if (pTPINode->mRequestMap.size() == 0)
      sem_post(&pTPINode->mEmptyMapFlag);
  }  // end lock
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
