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

#include "featurePipe/streaming/VendorMDPNode.h"

#include <algorithm>
#include <memory>
#include <vector>

#define PIPE_CLASS_TAG "VMDPNode"
#define VMDP_P_NAME "SF_PQ0"
#define VMDP_R_NAME "SF_PQ1"
#define VMDP_NAME "SF_PQ"
#define PIPE_TRACE TRACE_VMDP_NODE
#include "featurePipe/core/include/PipeLog.h"
#include "mtkcam-interfaces/feature/eis/eis_ext.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_STREAMING_VENDOR_MDP);

#define CHECK_NULL_ASSERT(variable, fmt, arg...)                            \
  CAM_ULOGM_ASSERT(!!(variable),                                            \
      "[%s](Check): Var (%s) is NULL, message{" fmt "}",                    \
      __FUNCTION__, (#variable), ##arg)

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

enum DumpMaskIndex {
  MASK_ALL,
};

const std::vector<DumpFilter> sFilterTable = {
    DumpFilter(MASK_ALL, "all", MFALSE)};

VendorMDPNode::VendorMDPNode(const char* name, SFN_HINT typeHint)
    : CamNodeULogHandler(Utils::ULog::MOD_STREAMING_VENDOR_MDP),
      StreamingFeatureNode(name),
      mSFNHint(typeHint),
      mMDP(typeHint == SFN_HINT::PREVIEW
           ? VMDP_P_NAME
           : typeHint == SFN_HINT::RECORD ? VMDP_R_NAME : VMDP_NAME,
           typeHint == SFN_HINT::RECORD? MTRUE : MFALSE),
      mLog(name) {
  TRACE_N_FUNC_ENTER(mLog);
  mForceExpectMS = getPropertyValue("vendor.debug.fpipe.vmdp.expect", 0);
  setTimerIndex();
  TRACE_N_FUNC_EXIT(mLog);
}

VendorMDPNode::~VendorMDPNode() {
  TRACE_N_FUNC_ENTER(mLog);
  TRACE_N_FUNC_EXIT(mLog);
}

MBOOL VendorMDPNode::onData(DataID id, const VMDPReqData& data) {
  TRACE_N_FUNC(mLog, "Frame %d: %s arrived +", data.mRequest->mRequestNo,
               ID2Name(id));
  MBOOL ret = MFALSE;
  if (id == ID_TO_NEXT_FULL) {
    mData.enque(data, data.getID());
    ret = MTRUE;
  }
  TRACE_N_FUNC_EXIT(mLog);
  return ret;
}

MBOOL VendorMDPNode::onData(DataID id, const DualBasicImgData& data) {
  TRACE_N_FUNC(mLog, "Frame %d: %s arrived +", data.mRequest->mRequestNo,
               ID2Name(id));
  MBOOL ret = MFALSE;
  TRACE_N_FUNC_EXIT(mLog);
  return ret;
}

IODemand VendorMDPNode::queryIODemand(const IOReqInfo& reqInfo,
                                      const IODemandHint& hint) {
  (void)hint;
  IODemand demand;
  MBOOL hasTPIRun = (mSFNHint == SFN_HINT::PREVIEW) ?
                    HAS_TPI_YUV(reqInfo.mFeatureMask) :
                    HAS_TPI_YUV_R(reqInfo.mFeatureMask);
  MBOOL needBypassVMDPRun = mPipeUsage.supportBypassVMDP(mSFNHint);
  if (mPipeUsage.supportTPI_EIS() && HAS_TPI_YUV(reqInfo.mFeatureMask)) {
    // P/R should change together based on YUV
    demand.setRun(!needBypassVMDPRun ? true : false);
  } else {
    demand.setRun(hasTPIRun && !needBypassVMDPRun ? true : false);
  }

  return demand;
}

MBOOL VendorMDPNode::queryHasHWAbility() const {
  return MTRUE;
}

MVOID VendorMDPNode::setSyncCtrlWait(
    const std::shared_ptr<ISyncCtrl>& syncCtrl) {
  TRACE_N_FUNC_ENTER(mLog);
  mSyncCtrlWait = syncCtrl;
  mSyncCtrlWait->registerObserver(this);
  TRACE_N_FUNC_EXIT(mLog);
}

MVOID VendorMDPNode::setSyncCtrlSignal(
    const std::shared_ptr<ISyncCtrl>& syncCtrl) {
  TRACE_N_FUNC_ENTER(mLog);
  mSyncCtrlSignal = syncCtrl;
  TRACE_N_FUNC_EXIT(mLog);
}

MVOID VendorMDPNode::setTimerIndex() {
  if (mSFNHint == SFN_HINT::PREVIEW)
    mTimerIndex = 0;
  else if (mSFNHint == SFN_HINT::RECORD)
    mTimerIndex = 1;
  else
    mTimerIndex = 0;
  CAM_ULOGM_ASSERT(mTimerIndex < MAX_VMDP_NODE_COUNT, "TimerIndex(%d) error",
                   mTimerIndex);
}

SFN_TYPE::SFN_VALUE VendorMDPNode::getSFNType() {
  SFN_TYPE::SFN_VALUE type = SFN_TYPE::BAD;
  MBOOL twinWarp = mPipeUsage.supportWarpNode(SFN_HINT::TWIN);
  MBOOL twinVmdp = mPipeUsage.supportVMDPNode(SFN_HINT::TWIN);
  MBOOL isDivBeforeP2 = mPipeUsage.isDivOnP2() || mPipeUsage.isDivBeforeP2_PR();
  if (!twinWarp && !twinVmdp && !isDivBeforeP2)
    type = SFN_TYPE::UNI;
  else if (mPipeUsage.isDivOnVMDP())
    type = SFN_TYPE::DIV;
  else if (mSFNHint == SFN_HINT::RECORD)
    type = SFN_TYPE::TWIN_R;
  else if (mSFNHint == SFN_HINT::PREVIEW)
    type = SFN_TYPE::TWIN_P;
  else
    type = SFN_TYPE::BAD;
  return type;
}

MBOOL VendorMDPNode::onInit() {
  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "VMDP:onInit");
  TRACE_N_FUNC_ENTER(mLog);
  MBOOL ret = MTRUE;
  StreamingFeatureNode::onInit();
  this->addDataQueue(&mData);
  this->addDataQueue(&mSyncCtrlDatas, IDataQueue::kWorkingDataQueue);
  enableDumpMask(sFilterTable);
  mSFNType = SFN_TYPE(getSFNType());
  mLog = mSFNType.Type2Name();
  mDoneMsg =
      (mSFNType.isTwinP() && mPipeUsage.supportVMDPNode(SFN_HINT::RECORD)) ||
      (mSFNHint == SFN_HINT::PREVIEW && mPipeUsage.isPRSplit())
          ? FeaturePipeParam::MSG_DISPLAY_DONE
          : FeaturePipeParam::MSG_FRAME_DONE;
  if (!mSFNType.isValid()) {
    MY_N_LOGE(mLog, "Invalid node type %s", mSFNType.Type2Name());
    ret = MFALSE;
  }

  mMDP.init(mPipeUsage.getReqFPS(), mPipeUsage.getStreamingSize(GID_A).w,
            mPipeUsage.getStreamingSize(GID_A).h);
  mNumMDPPort = std::max<MUINT32>(1, mMDP.getNumOutPort());

  TRACE_N_FUNC_EXIT(mLog);
  P2_CAM_TRACE_END(TRACE_DEFAULT);
  return ret;
}

MBOOL VendorMDPNode::onUninit() {
  TRACE_N_FUNC_ENTER(mLog);
  TRACE_N_FUNC_EXIT(mLog);
  return MTRUE;
}

MBOOL VendorMDPNode::onNodeStart() {
  TRACE_N_FUNC_ENTER(mLog);
  TRACE_N_FUNC_EXIT(mLog);
  return MTRUE;
}

MBOOL VendorMDPNode::onNodeStop() {
  TRACE_N_FUNC_ENTER(mLog);
  TRACE_N_FUNC_EXIT(mLog);
  return MTRUE;
}

void VendorMDPNode::syncCtrlUpdate() {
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

void VendorMDPNode::processEnque(uint32_t index) {
  TRACE_N_FUNC_ENTER(mLog);
  RequestPtr& request = mData[index].mRequest;
  SyncCtrlData& syncCtrlData = mSyncCtrlDatas[index];
  MUINT32 reqNo = request->mRequestNo;
  MBOOL bypassVMDP = mPipeUsage.supportBypassVMDP(mSFNHint);

  if (!bypassVMDP) {
    syncCtrlData = request->popSyncCtrlData(this);
  }

  {
    // Lock here is to protect mPendingRequestNum & ensure SERIAL_POST order
    std::lock_guard<std::mutex> lock(mLock);
    if (bypassVMDP ||
        (!mSyncCtrlWait || mSyncCtrlWait->isReady(syncCtrlData, reqNo))) {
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

void VendorMDPNode::_processEnque(uint32_t index) {
  TRACE_N_FUNC_ENTER(mLog);
  VMDPReqData& data = mData[index];
  RequestPtr& request = data.mRequest;
  P2_CAM_TRACE_REQ(TRACE_DEFAULT, request);
  CHECK_NULL_ASSERT(request, "index(%u)", index);
  request->mTimer.startVmdp(mTimerIndex);
  markNodeEnter(request);
  MY_SN_LOGD(request->mLog, mLog, "Frame %d process VendorMDP start",
             request->mRequestNo);
  processVendorMDP(request, data.mData, index);
  request->mTimer.stopVmdp(mTimerIndex);
  MY_SN_LOGD(request->mLog, mLog, "Frame %d process VendorMDP done in %d ms,"
              "BypassP/R(%d/%d)", request->mRequestNo,
              request->mTimer.getElapsedVmdp(mTimerIndex),
              mPipeUsage.supportBypassVMDP(SFN_HINT::PREVIEW),
              mPipeUsage.supportBypassVMDP(SFN_HINT::RECORD));
  freeDataQueue(request->mRequestNo);
  TRACE_N_FUNC_EXIT(mLog);
}

MBOOL VendorMDPNode::processVendorMDP(const RequestPtr& request,
                                      const VMDPReq& mdpReq,
                                      uint32_t index) {
  TRACE_N_FUNC_ENTER(mLog);

  BasicImg nextFullImg;
  BasicImg displayImg;
  BasicImg recordImg;
  BasicImg vssImg;
  BasicImg thumbnailImg;
  BasicImg dummyVssImg;
  BasicImg dummyThumbnailImg;
  ImgBuffer asyncImg;
  MBOOL result = MTRUE;
  TRACE_N_FUNC(mLog,
               "mdp input img=%p buffer=%p slaveImg=%p slaveBuf=%p "
               "supportTPI(RQQ:%d, TSQ:%d)",
               mdpReq.mInputImg.mMaster.mBuffer.get(),
               mdpReq.mInputImg.mMaster.getBufPtr(),
               mdpReq.mInputImg.mSlave.mBuffer.get(),
               mdpReq.mInputImg.mSlave.getBufPtr(),
               mPipeUsage.supportTPI_RQQ(), mPipeUsage.supportTPI_TSQ());
  IOReq ioReq = request->popIOReq(this);
  TPIAPPRes tpiAppRes(displayImg, recordImg, vssImg, thumbnailImg,
                        dummyVssImg, dummyThumbnailImg);
  if (mdpReq.mTSQRecInfo.mNeedDrop ||
     (ioReq.hasApp(IOStreamType::RECORD) && !mdpReq.mInputImg)) {
    dropRecord(request);
    MY_S_LOGD_IF(request->mLog.getLogLevel(), request->mLog, "record drop");
  } else {
    if (!mPipeUsage.supportBypassVMDP(mSFNHint)) {
      SyncCtrlData& syncCtrlData = mSyncCtrlDatas[index];
      result = processGeneralMDP(request, mdpReq.mInputImg, nextFullImg,
                                 tpiAppRes, asyncImg, ioReq,
                                 mdpReq.mTSQRecInfo);
      syncCtrlData.notify(mSyncCtrlSignal, request->mRequestNo);
    }
  }
  request->updateResult(result);

  markNodeExit(request);
  handleResultData(request, mdpReq, nextFullImg, tpiAppRes);

  TRACE_N_FUNC_EXIT(mLog);
  return MTRUE;
}

MBOOL VendorMDPNode::processGeneralMDP(const RequestPtr& request,
                                       const DualBasicImg& dualImg,
                                       BasicImg& nextFullImg,
                                       TPIAPPRes& tpiAppRes,
                                       ImgBuffer& asyncImg,
                                       IOReq& ioReq,
                                       const TSQRecInfo& tsqRecInfo) {
  TRACE_N_FUNC_ENTER(mLog);

  MDPWrapper::PPIO_OUTPUT_ARRAY masterOuts = prepareMasterMDPOut(
      request, dualImg.mMaster, nextFullImg, tpiAppRes,
      asyncImg, ioReq, tsqRecInfo);
  MDPWrapper::PPIO_OUTPUT_ARRAY slaveOuts =
      prepareSlaveMDPOut(request, dualImg.mSlave, ioReq);
  MUINT32 mdpCycleTimeMs =
      getMaxMDPCycleTimeMs(request, masterOuts.size(), slaveOuts.size());
  MY_S_LOGD_IF(request->mLog.getLogLevel(), request->mLog,
               "out(m/s)=(%zu/%zu), input(m/s)=(%d/%d) cycle=%d",
               masterOuts.size(), slaveOuts.size(), dualImg.mMaster.isValid(),
               dualImg.mSlave.isValid(), mdpCycleTimeMs);
  MBOOL result = MTRUE;
  if (masterOuts.size() || slaveOuts.size()) {
    MBOOL resultM = masterOuts.size()
                        ? processMDP("master", request, dualImg.mMaster,
                                     masterOuts, mdpCycleTimeMs)
                        : MTRUE;
    MBOOL resultS = slaveOuts.size()
                        ? processMDP("slave", request, dualImg.mSlave,
                                     slaveOuts, mdpCycleTimeMs)
                        : MTRUE;
    result = resultM && resultS;
  }
  TRACE_N_FUNC_EXIT(mLog);
  return result;
}

MBOOL VendorMDPNode::processMDP(const char* name,
                                const RequestPtr& request,
                                const BasicImg& fullImg,
                                MDPWrapper::PPIO_OUTPUT_ARRAY& outputs,
                                MUINT32 cycleMs) {
  TRACE_N_FUNC_ENTER(mLog);
  MBOOL result = MFALSE;
  if (fullImg.mBuffer == NULL) {
    MY_SN_LOGW(request->mLog, mLog,
               "sensor(%d) Frame %d fullImg is NULL in %s MDP run",
               mSensorIndex, request->mRequestNo, name);
  } else if (outputs.empty()) {
    MY_SN_LOGW(request->mLog, mLog,
               "sensor(%d) Frame %d has no Output in %s MDP run", mSensorIndex,
               request->mRequestNo, name);
  } else {
    auto pqInfo = fullImg.getPQInfo();
    MY_LOGV("all outputs setPQInfo %s",
            PPUtil::PQInfo::toString(pqInfo.get()).c_str());
    for (auto& ppio : outputs) {
      ppio.setPQInfo(pqInfo);
    }

    result =
        mMDP.process(request->getAppFPS(), fullImg.mBuffer->getBufPtr(),
                     outputs, request->needPrintIO(), cycleMs);

    if (request->needDump() && allowDump(MASK_ALL)) {
      for (unsigned i = 0; i < outputs.size(); ++i) {
        dumpData(request, outputs[i].mBuffer, "vmdp_%s_%s_%d", name,
                 mSFNType.getDumpPostfix(), i);
      }
    }
  }
  TRACE_N_FUNC_EXIT(mLog);
  return result;
}

MVOID VendorMDPNode::handleResultData(const RequestPtr& request,
                                      const VMDPReq& mdpReq,
                                      const BasicImg& nextFullImg,
                                      const TPIAPPRes& tpiAppRes) {
  TRACE_N_FUNC_ENTER(mLog);
  TRACE_N_FUNC(mLog, "handleData frame %d doneMsg=%d needEarlyDisplay=%d",
               request->mRequestNo, mDoneMsg, request->needEarlyDisplay());
  if (mPipeUsage.supportWarpNode()) {
    if (mSFNType.isDiv()) {  // MTK EIS
      handleData(ID_TO_NEXT_PREVIEW, BasicImgData(nextFullImg.mBuffer != NULL
                                                     ? nextFullImg
                                                     : mdpReq.mInputImg.mMaster,
                                                 request));
      handleData(ID_TO_NEXT_RECORD, BasicImgData(nextFullImg.mBuffer != NULL
                                                     ? nextFullImg
                                                     : mdpReq.mInputImg.mMaster,
                                                 request));
    } else if (mPipeUsage.supportBypassVMDP()) {  // Warp map mode
      if (mPipeUsage.supportBypassVMDP(mSFNHint)) {
        handleData(ID_TO_NEXT_FULL, VMDPReqData(mdpReq, request));
      } else {
        handleData(ID_VMDP_TO_HELPER, HelperData(HelpReq(mDoneMsg), request));
      }
    } else {
      handleData(ID_TO_NEXT_FULL, BasicImgData(nextFullImg.mBuffer != NULL
                                                  ? nextFullImg
                                                  : mdpReq.mInputImg.mMaster,
                                              request));

      if (request->needEarlyDisplay()) {
        handleData(
            ID_VMDP_TO_HELPER,
            HelperData(HelpReq(FeaturePipeParam::MSG_DISPLAY_DONE), request));
      }
    }
  } else if (mPipeUsage.supportTPIAppNode()) {
    MBOOL is_PR_DIV = mPipeUsage.supportP2GroupB()
                    && !mPipeUsage.supportMultiPhysical();
    bool isSupportVMDP_P = mPipeUsage.supportVMDPNode(SFN_HINT::PREVIEW);
    bool isSupportVMDP_R = mPipeUsage.supportVMDPNode(SFN_HINT::RECORD);

    if ((is_PR_DIV && (isSupportVMDP_P || isSupportVMDP_R)) ||
        (!is_PR_DIV && isSupportVMDP_R)) {
      handleData(ID_TO_NEXT_FULL,
                 TPIAPPData(tpiAppRes, request));
    } else {
      handleData(ID_TO_NEXT_PREVIEW, TPIAPPData(tpiAppRes, request));
      handleData(ID_TO_NEXT_RECORD, TPIAPPData(TPIAPPRes(tpiAppRes.displayImg,
                                                         tpiAppRes.recordImg)
                                              , request));
    }

  } else {  // last node
    handleData(ID_VMDP_TO_HELPER, HelperData(HelpReq(mDoneMsg), request));
  }
  TRACE_N_FUNC_EXIT(mLog);
}

MVOID VendorMDPNode::dumpAdditionalInfo(IPrinter& printer) const {
  TRACE_N_FUNC_ENTER(mLog);
  if (mSyncCtrlWait) {
    printer.printFormatLine("[FPipeStatus] %s syncCtrl waitFrame=%u", mLog,
                            mWaitFrame);
  }
  TRACE_N_FUNC_EXIT(mLog);
}

MVOID VendorMDPNode::dropRecord(const RequestPtr& request) {
  TRACE_N_FUNC_ENTER(mLog);
  MY_N_LOGD(mLog, "frame %d need drop record", request->mRequestNo);
  request->setVar<MBOOL>(SFP_VAR::EIS_SKIP_RECORD, MTRUE);
  TRACE_N_FUNC_EXIT(mLog);
}

MDPWrapper::PPIO_OUTPUT_ARRAY VendorMDPNode::prepareMasterMDPOut(
    const RequestPtr& request,
    const BasicImg& fullImg,
    BasicImg& nextFullImg,
    TPIAPPRes& tpiAppRes,
    ImgBuffer& asyncImg,
    IOReq& ioReq,
    const TSQRecInfo& tsqRecInfo) {
  TRACE_N_FUNC_ENTER(mLog);
  MDPWrapper::PPIO_OUTPUT_ARRAY outputs;
  PPIO out;
  PPUtil::IPQInfo_const pqInfo = fullImg.getPQInfo();
  MUINT32 hwUsedCount = 0;
  MRectF displayCrop;
  MUINT32 asyncSrcTrans = 0;
  // display
  NextIOList disp = ioReq.popDisplay();
  if (toPPIO(disp, out)) {
    refineCrop(request, fullImg, out);
    out.setPQInfo(pqInfo);
    displayCrop = out.getCrop();
    asyncSrcTrans = out.getTransform();
    hwUsedCount++;
    prepareTccso(out, disp);
    prepareTPIAPPImg(tpiAppRes.displayImg, out);
    outputs.push_back(out);
  }

  // record
  NextIOList record = ioReq.popRecord();
  if (toPPIO(record, out)) {
    overrideTSQRecInfo(fullImg, tsqRecInfo, out);
    refineCrop(request, fullImg, out);
    out.setPQInfo(pqInfo);
    hwUsedCount++;
    prepareTccso(out, record);
    prepareTPIAPPImg(tpiAppRes.recordImg, out);
    outputs.push_back(out);
  }

  // physical
  NextIOList physical = ioReq.popPhysical();
  if (toPPIO(physical, out)) {
    refineCrop(request, fullImg, out);
    out.setPQInfo(pqInfo);
    if (disp.empty()) {
      displayCrop = out.getCrop();
      asyncSrcTrans = out.getTransform();
    }
    outputs.push_back(out);
    hwUsedCount++;
  }

  // Extra data
  NextIOList extra = ioReq.popExtra();
  for (NextIO& io : extra) {
    if (toPPIO(io, out)) {
      refineCrop(request, fullImg, out);
      out.setPQInfo(pqInfo);
      prepareTccso(out, io);
      if (mPipeUsage.supportTPIAppNode()) {
        PPUtil::OutType type = io.mAttr.mOutAttr.mOutType;
        if (type == PPUtil::OutType::VSS) {
          prepareTPIAPPImg(tpiAppRes.vssImg, out);
          if (mPipeUsage.supportVssToneMapping())
            continue;
        } else if (type == PPUtil::OutType::THUMBNAIL) {
          prepareTPIAPPImg(tpiAppRes.thumbnailImg, out);
          if (mPipeUsage.supportVssToneMapping())
            continue;
        } else if (type == PPUtil::OutType::DUMMY_VSS) {
          prepareTPIAPPImg(tpiAppRes.dummyVssImg, out);
        } else if (type == PPUtil::OutType::DUMMY_THUMBNAIL) {
          prepareTPIAPPImg(tpiAppRes.dummyThumbnailImg, out);
        }
      }
      outputs.push_back(out);
    }
  }

  // next FullImg
  NextIO next = ioReq.popOneNext();
  if (next && next.mBuffer) {
    MSize inSize = fullImg.mBuffer->getImgSize();
    MSize outSize = inSize;

    nextFullImg.mBuffer = next.mBuffer;
    if (nextFullImg.mBuffer != NULL) {
      nextFullImg.setAllInfo(fullImg);
      if (next.mAttr.mOutAttr.mScale.size()) {
        outSize = next.mAttr.mOutAttr.mScale;
      }

      PPIO out;
      out.mBuffer = nextFullImg.mBuffer->getBufPtr();
      out.mBuffer->setExtParam(outSize);
      out.setCrop(
          MRect(MPoint(0, 0), fullImg.mBuffer->getImgSize()));
      out.setScale(outSize);
      out.setPQInfo(pqInfo);
      outputs.push_back(out);

      nextFullImg.accumulate("vmdpNFull", request->mLog, inSize, out.getCrop(),
                             outSize);
    } else {
      MY_N_LOGW(mLog,
                "sensor(%d) Frame %d need next full but cannot get buffer",
                mSensorIndex, request->mRequestNo);
    }
    hwUsedCount++;
  }
  // asyncImg
  MBOOL asyncNeed = (request->needTPIAsync() &&
                     request->needEarlyAsync(hwUsedCount) &&
                     (!disp.empty() || !physical.empty()));
  if (asyncNeed) {
    NextIO nextAsync = request->popAsync(this);
    PPIO async;
    if (toPPIO(nextAsync, async)) {
      async.setScale(nextAsync.mBuffer->getImgSize());
      async.setCrop(displayCrop);
      async.setTransform(asyncSrcTrans);
      outputs.push_back(async);
    }
  }

  for (const NextIO& remain : ioReq.popNext()) {
    if (!remain.isShareable(next)) {
      MY_N_LOGW(mLog, "nextio ignored: user=%s", toName(remain.mUser));
    }
  }

  TRACE_N_FUNC(mLog, "outputs.size:%u -", outputs.size());
  return outputs;
}

MDPWrapper::PPIO_OUTPUT_ARRAY VendorMDPNode::prepareSlaveMDPOut(
    const RequestPtr& request,
    const BasicImg& fullImg,
    IOReq& req) {
  TRACE_N_FUNC_ENTER(mLog);
  MDPWrapper::PPIO_OUTPUT_ARRAY outputs;  // TODO(P2G): remove this later
  return outputs;
}

MVOID VendorMDPNode::refineCrop(const RequestPtr& request,
                                const BasicImg& fullImg,
                                PPIO& out) {
  (void)request;
  MRectF cropRect = fullImg.mTransform.applyTo(out.getCrop());

  TRACE_N_FUNC(
      mLog, "No(%d)," MTransF_STR ",source=" MCropF_STR "->result=" MCropF_STR,
      request->mRequestNo,
      MTransF_ARG(fullImg.mTransform.mOffset, fullImg.mTransform.mScale),
      MCropF_ARG(out.mOutAttr.mCrop), MCropF_ARG(cropRect));

  MSizeF sourceSize(fullImg.mBuffer->getImgSize());
  P2G::DomainTransform::refineBoundaryF("VendorMDPNode", sourceSize, cropRect,
                                        request->needPrintIO());
  out.setCrop(cropRect);
}

MVOID VendorMDPNode::overrideTSQRecInfo(const BasicImg& fullImg,
                                        const TSQRecInfo& tsqRecInfo,
                                        PPIO& out) {
  TRACE_N_FUNC(mLog, "tsqRecInfo.mOverride=%d", tsqRecInfo.mOverride);
  if (mPipeUsage.supportTPI_TSQ() && tsqRecInfo.mOverride) {
    out.setCrop(tsqRecInfo.mOverrideCrop);
  }
  out.mBuffer->setTimestamp(fullImg.mBuffer->getTimestamp());
}

MUINT32 VendorMDPNode::getMaxMDPCycleTimeMs(const RequestPtr& request,
                                            MUINT32 masterOuts,
                                            MUINT32 slaveOuts) {
  MUINT32 cycle = (masterOuts + mNumMDPPort - 1) / mNumMDPPort;

  if (slaveOuts)
    cycle += 1;
  MUINT32 expectMs =
      (mForceExpectMS > 0) ? mForceExpectMS : request->getNodeCycleTimeMs();
  MUINT32 maxTimeMs = expectMs / std::max<MUINT32>(1, cycle);
  MY_S_LOGD_IF(
      request->mLog.getLogLevel(), request->mLog,
      "mNumPort(%d) expect(%d) runOut M/S(%d/%d) cycle(%d) cycleMs(%d)",
      mNumMDPPort, expectMs, masterOuts, slaveOuts, cycle, maxTimeMs);
  return maxTimeMs;
}

void VendorMDPNode::prepareTccso(PPIO& ppio, NextIOList& list) {
  if (mPipeUsage.supportHdr10()) {
    auto tccso = acquireTccso(list, getName());
    ppio.setTccso(tccso);
  }
}

void VendorMDPNode::prepareTccso(PPIO& ppio, NextIO& io) {
  if (mPipeUsage.supportHdr10()) {
    auto tccso = acquireTccso(io, getName());
    ppio.setTccso(tccso);
  }
}

void VendorMDPNode::prepareTPIAPPImg(BasicImg& img, const PPIO& ppio) {
  if (mPipeUsage.supportTPIAppNode()) {
    img.mBuffer = makeIIBuffer(ppio.mBuffer);
    img.setTccso(ppio.getTccso());
    img.mRotate = ppio.getTransform();
    img.mStreamInfo = ppio.getStreamInfo();
  }
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
