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

#include "featurePipe/streaming/RootNode.h"

#include <memory>

#define PIPE_CLASS_TAG "RootNode"
#define PIPE_TRACE TRACE_ROOT_NODE
#include "featurePipe/core/include/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_STREAMING);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

RootNode::RootNode(const char* name)
    : CamNodeULogHandler(Utils::ULog::MOD_STREAMING_ROOT),
      StreamingFeatureNode(name) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

RootNode::~RootNode() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

MBOOL RootNode::onData(DataID id, const RequestPtr& request) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC("Frame %d: %s arrived", request->mRequestNo, ID2Name(id));
  MBOOL ret = MFALSE;

  if (mPipeUsage.isEarlyDispatch()) {
    P2_CAM_TRACE_ASYNC_BEGIN(TRACE_DEFAULT, "P2Disp",
    request->mMWFrameNo);
  }

  if (id == ID_ROOT_ENQUE) {
    auto& groupA = request->mSFPIn.mGroupA;
    auto& groupB = request->mSFPIn.mGroupB;
    auto& groupC = request->mSFPIn.mGroupC;

    if (mPipeUsage.supportEISNode() && !mPipeUsage.getTPMaskHasMtkSat()) {
      handleToEIS(request);
    }

    if (mPipeUsage.supportDepth()) {
      handleData(ID_ROOT_TO_DEPTH, request);
    }

    MBOOL useB = mPipeUsage.supportP2GroupB();
    MBOOL runPreTPI = mPipeUsage.supportTPI(TPIOEntry::PRE_YUV);
    SyncHubPair prev = request->mPrevSync;
    SyncHubPair curr = request->mCurrSync;

    auto applyPQInfo = [&](const char* name, const P2GIn& p2gIn) -> void {
      PPUtil::IPQInfo_const pqInfo = std::make_shared<const PPUtil::PQInfo>(
        p2gIn.mSensorID.u32(), p2gIn.mHalInMeta, p2gIn.mAppInMeta);
      TRACE_FUNC("applyPQInfo %s %s", name,
        PPUtil::PQInfo::toString(pqInfo.get()).c_str());

      for (auto &it : p2gIn.mInF0s)
        if (it) it->setPQInfo(pqInfo);
    };


    struct Table {
      MBOOL need;
      P2GIn& gIn;
      DataID  id;
      const char* name;
    } table[] {
      { MTRUE, groupA, ID_ROOT_TO_P2G_A, "GroupA"},
      { useB, groupB, ID_ROOT_TO_P2G_B, "GroupB"},
      { (groupC.mValid && runPreTPI), groupC, ID_INVALID, "GroupC"},
    };
    for (Table t : table) {
      applyPQInfo(t.name, t.gIn);
    }

    if (runPreTPI) {
      handleData(ID_ROOT_TO_PRETPI, request);
    } else {
      for (Table t : table) {
        if (t.need) {
          handleToP2A(request, t.id, t.name);
        }
      }
    }
    ret = MTRUE;
  }

  TRACE_FUNC_EXIT();
  return ret;
}

MVOID RootNode::handleToP2A(const RequestPtr& request,
                            DataID id, const char* name) {
  handleData(id, request);
}

MVOID RootNode::handleToEIS(const RequestPtr& request) {
  handleData(ID_ROOT_TO_EIS, request);
}

MBOOL RootNode::onInit() {
  TRACE_FUNC_ENTER();
  StreamingFeatureNode::onInit();
  TRACE_FUNC_EXIT();
  return MTRUE;
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
