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

#include "featurePipe/streaming/P2Group.h"

#include <memory>

#include "DebugControl.h"
#define PIPE_CLASS_TAG "P2Group"
#define PIPE_TRACE TRACE_P2GROUP
#include "fpipe/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_STREAMING);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

using P2G::IP2GMgr;

bool isRecordGroup(const StreamingFeaturePipeUsage& usage, GID gid) {
  return (usage.supportInlineEIS() || usage.supportQueueTPI())
            && (gid == GID_B);
}

IP2GMgr::Config toP2GConfig(const StreamingFeaturePipeUsage& usage, GID gid) {
  TRACE_FUNC_ENTER();
  IP2GMgr::Config config;

  config.mMCNRInSizes = usage.getMCNRInSizes(gid);
  config.mMCNRConfigs = usage.getMCNRCfgs(gid);
  config.mMCNRProperty = usage.getMCNRProp(config.mMCNRInSizes);
  config.mFPS = usage.getReqFPS();
  config.mPrevFps = usage.getPrevFps();
  config.mMaxInSize = usage.getStreamingSize(gid);
  config.mMasterID = usage.getSensorID();
  config.mSensorIDs = usage.getAllSensorIDs();

  config.mPhase = config.mMCNRProperty.mIsEarlyEnque
                      ? P2G::PhaseProfile::ONE_NODE
                      : P2G::PhaseProfile::DEFAULT;

  config.mUseInXtrF0 = usage.useInXtrF0();
  config.mType = isRecordGroup(usage, gid)
                 ? IP2GMgr::Config::TYPE_RECORD
                 : IP2GMgr::Config::TYPE_PREVIEW;
  config.mMaxOutNum = usage.getNumP2GMaxOut();
  config.mNeedFull = usage.isForceIMG3O() || usage.supportBokeh();
  config.mFullNoRT = !!usage.getVideoSize().size();

  IP2GMgr::Config::MECliGroup group = { .mPack = 0 };
  group.mFlags.supportAISS = usage.supportAISS();
  group.mFlags.supportDepth = usage.supportDepth();
  group.mFlags.supportAISeg = usage.supportAISeg();
  config.mProvideME = group.mPack;

  config.mProvideStt = usage.supportProvideStt();
  config.mIsSecure = usage.isSecureP2();
  config.mSecType = usage.getSecureType();

  config.mEnableUFBCYUV = usage.useUFBCYUV();
  config.mP1F0Format = usage.getP1F0Format(gid);
  config.mP1F1Format = usage.getP1F1Format();
  config.mImg3oFormat = usage.getDIPF0Format();

  config.mColorSpace = usage.getColorSpace();

  config.mHas4K2K = usage.has4K2K();
  config.mCamInfoMap = usage.getCameraInfos();

  TRACE_FUNC_EXIT();
  return config;
}

NSImgStream::ImgInitParam
toImgInitParam(const SFPUsage& pipeUsage, GID gid, MUINT32 maxInflightReq) {
  TRACE_FUNC_ENTER();
  NSImgStream::ImgInitParam param;
  MSize size = pipeUsage.getStreamingSize(gid);
  param.mMaxNumOfInflightRequests = maxInflightReq;
  param.mMaxFps = pipeUsage.getReqFPS();
  param.mMaxInOutWidth = size.w;
  param.mMaxInOutHeight = size.h;
  param.mPriority = isRecordGroup(pipeUsage, gid)
                    ? NSImgStream::IMG_PRIORITY_RECORD
                    : NSImgStream::IMG_PRIORITY_PREVIEW;
  param.mBatchNum = pipeUsage.getSMVRSpeed();
  param.mSecTag = pipeUsage.isSecureP2();
  TRACE_FUNC_EXIT();
  return param;
}

SyncHubPair makeSyncHubPair(unsigned reqNo, bool needGpFence) {
  constexpr PPUtil::UserID ID_PREVIEW = makeUserID("P_DONE");
  constexpr PPUtil::UserID ID_RECORD = makeUserID("R_DONE");
  SyncHubPair pair;
  pair.mP = P2G::GSyncHub::make(ID_PREVIEW, reqNo, needGpFence);
  pair.mR = P2G::GSyncHub::make(ID_RECORD, reqNo, needGpFence);
  return pair;
}

MVOID G_NodeBase::setP2GMgr(const std::shared_ptr<IP2GMgr>& mgr) {
  TRACE_FUNC_ENTER();
  mP2GMgr = mgr;
  TRACE_FUNC_EXIT();
}

MVOID G_NodeBase::initGroup(const GID& gid) {
  TRACE_FUNC_ENTER();
  mGroupID = gid;
  mTimerIndex = (gid == GID_A) ? 0 : 1;
  TRACE_FUNC_EXIT();
}

P2G::DumpInfo G_NodeBase::createDumpInfo(const RequestPtr& request) const {
  P2G::DumpInfo out;
  out.mNeedDump = (request->needDump() || request->needNddDump())
                  && request->needGroupDump(mGroupID);
  if (out.mNeedDump) {
    out.mIsNdd = request->needNddDump();
    out.mDumpScope = request->getDumpScope();
    out.mpCostPort = std::make_shared<P2G::CostPort>();
    out.mpUseICGyroBuf = std::make_shared<bool>();
  }
  return out;
}

MVOID G_NodeBase::handleP2GOutData(const RequestPtr& request,
                                   const std::shared_ptr<P2GOut>& p2gOut) {
  TRACE_FUNC_ENTER();
  MBOOL isSupportTPI_R = mPipeUsage.supportTPI(TPIOEntry::YUV_R);
  MBOOL is_PR_DIV = mPipeUsage.supportP2GroupB()
                    && !mPipeUsage.supportMultiPhysical();
  MBOOL needDisplayDone = (is_PR_DIV || isSupportTPI_R);
  MBOOL to_TPIAPP_P = !mPipeUsage.supportVMDPNode(SFN_HINT::PREVIEW)
                      && !mPipeUsage.supportWarpNode(SFN_HINT::PREVIEW)
                      && mPipeUsage.supportTPIAppNode(SFN_HINT::PREVIEW);
  MBOOL to_TPIAPP_R = !mPipeUsage.supportVMDPNode(SFN_HINT::RECORD)
                      && !mPipeUsage.supportWarpNode(SFN_HINT::RECORD)
                      && mPipeUsage.supportTPIAppNode(SFN_HINT::RECORD);
  for (const auto& id : p2gOut->mHandleDataInfo.mHelperNextIDs) {
    FeaturePipeParam::MSG_TYPE msg =
        (needDisplayDone && mGroupID == GID_A)
        ? FeaturePipeParam::MSG_DISPLAY_DONE
        : (mPipeUsage.supportMultiPhysical() && mGroupID == GID_A)
        ? FeaturePipeParam::MSG_PHYA_DONE
        : FeaturePipeParam::MSG_FRAME_DONE;
    handleData(id, HelperData(HelpReq(msg), request));
  }

  for (const auto& nextEntry : p2gOut->mHandleDataInfo.mNextEntrys) {
    const auto& id = nextEntry.first;
    const auto& entry = nextEntry.second;
    MY_LOGF_IF(entry.mNextIOPairs.size() > 1,
          "Currently not support nextIOs!!");
    BasicImg full, next;
    full = p2gOut->mFull;
    if (entry.mNextIOPairs.size() == 1) {
      next = entry.mNextIOPairs.front().second;
      full = next ? next : full;
    }

    if ((is_PR_DIV && (mGroupID == GID_A && to_TPIAPP_P)) ||
        (is_PR_DIV && (mGroupID == GID_B && to_TPIAPP_R)) ||
        (!is_PR_DIV && (id == ID_TO_NEXT_PREVIEW && to_TPIAPP_P))) {
      MY_LOGD("id: %d, disp: %p, vss: %p",
        id, p2gOut->mDisplay.getBufPtr(), p2gOut->mVSS.getBufPtr());
      handleData(id, TPIAPPData(TPIAPPRes(p2gOut->mDisplay, p2gOut->mRecord,
                                          p2gOut->mVSS, p2gOut->mThumbnail,
                                          p2gOut->mDummyVSS,
                                          p2gOut->mDummyThumbnail)
                                , request));
    } else if ((!is_PR_DIV && (id == ID_TO_NEXT_RECORD && to_TPIAPP_R))) {
      MY_LOGD("id: %d, disp: %p, rec: %p",
        id, p2gOut->mDisplay.getBufPtr(), p2gOut->mRecord.getBufPtr());
      handleData(id, TPIAPPData(TPIAPPRes(p2gOut->mDisplay, p2gOut->mRecord)
                                , request));
    } else {
      handleData(id, BasicImgData(full, request));
    }
  }


  TRACE_FUNC_EXIT();
}

void P2Group::init(const SFPUsage& usage, const PPUtil::UserID& name,
                   const GID& gid, GNode* p2a, GNode* me, GNode* ds,
                   GNode* dip) {
  TRACE_FUNC_ENTER();
  P2G::IP2GMgr::Config config;
  mName = name;
  mGID = gid;
  mP2A = p2a;
  mME = me;
  mDS = ds;
  mDIP = dip;

  config = toP2GConfig(usage, gid);
  mP2GMgr = P2G::IP2GMgr::createInstance(name);
  mP2GMgr->init(config);

  mP2A->setP2GMgr(mP2GMgr);
  mME->setP2GMgr(mP2GMgr);
  mDS->setP2GMgr(mP2GMgr);
  mDIP->setP2GMgr(mP2GMgr);

  mValid = MTRUE;
  TRACE_FUNC_EXIT();
}

void P2Group::uninit() {
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "P2Group::uninit()");
  if (mValid) {
    mP2A->setP2GMgr(NULL);
    mME->setP2GMgr(NULL);
    mDS->setP2GMgr(NULL);
    mDIP->setP2GMgr(NULL);

    if (mP2GMgr) {
      mP2GMgr->uninit();
      mP2GMgr = NULL;
    }
    mValid = MFALSE;
  }
}

P2G::P2GMgrPtr P2Group::getP2GMgr() const {
  return mP2GMgr;
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
