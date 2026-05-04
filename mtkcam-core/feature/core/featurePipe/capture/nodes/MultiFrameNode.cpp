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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#include "featurePipe/capture/nodes/MultiFrameNode.h"
//
#include <iomanip>
#include <ios>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>
//
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
//
#include "../CaptureFeaturePlugin.h"
#define PIPE_CLASS_TAG "MultiFrameNode"
#define PIPE_TRACE TRACE_MULTIFRAME_NODE
#include "featurePipe/core/include/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_FPIPE);

using NSCam::NSPipelinePlugin::MultiFrame;
using NSCam::NSPipelinePlugin::MultiFramePlugin;
using NSCam::NSPipelinePlugin::PipelinePlugin;
using NSCam::NSPipelinePlugin::PluginRegister;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

/******************************************************************************
*
******************************************************************************/
class MultiFrameInterface : public MultiFramePlugin::IInterface {
 public:
  virtual void offer(MultiFramePlugin::Selection& sel) {
    sel.mRequestCount = 0;
    sel.mFrontDummy = 0;
    sel.mPostDummy = 0;

    sel.mIBufferFull.addSupportFormat(eImgFmt_NV12)
        .addSupportFormat(eImgFmt_YV12)
        .addSupportFormat(eImgFmt_YUY2)
        .addSupportFormat(eImgFmt_NV21)
        .addSupportFormat(eImgFmt_I420)
        .addSupportFormat(eImgFmt_I422)
        .addSupportFormat(eImgFmt_BAYER10)
        .addSupportFormat(eImgFmt_BAYER12)
        .addSupportFormat(eImgFmt_BAYER14)
        .addSupportFormat(eImgFmt_BAYER10_UNPAK)
        .addSupportFormat(eImgFmt_BAYER12_UNPAK)
        .addSupportFormat(eImgFmt_UFBC_BAYER8)
        .addSupportFormat(eImgFmt_UFBC_BAYER10)
        .addSupportFormat(eImgFmt_UFBC_BAYER12)
        .addSupportFormat(eImgFmt_UFBC_BAYER14)
        .addSupportFormat(eImgFmt_RAW16)
        .addSupportFormat(eImgFmt_MTK_YUV_P010)
        .addSupportFormat(eImgFmt_MTK_YUV_P012)
        .addSupportSize(NSPipelinePlugin::eImgSize_Full)
        .addSupportSize(NSPipelinePlugin::eImgSize_Specified);

    sel.mIBufferFullME.addSupportFormat(eImgFmt_NV12)
        .addSupportFormat(eImgFmt_YV12)
        .addSupportFormat(eImgFmt_YUY2)
        .addSupportFormat(eImgFmt_NV21)
        .addSupportFormat(eImgFmt_I420)
        .addSupportFormat(eImgFmt_I422)
        .addSupportFormat(eImgFmt_BAYER10)
        .addSupportFormat(eImgFmt_BAYER12)
        .addSupportFormat(eImgFmt_BAYER14)
        .addSupportFormat(eImgFmt_BAYER10_UNPAK)
        .addSupportFormat(eImgFmt_UFBC_BAYER8)
        .addSupportFormat(eImgFmt_UFBC_BAYER10)
        .addSupportFormat(eImgFmt_UFBC_BAYER12)
        .addSupportFormat(eImgFmt_UFBC_BAYER14)
        .addSupportFormat(eImgFmt_RAW16)
        .addSupportFormat(eImgFmt_MTK_YUV_P010)
        .addSupportFormat(eImgFmt_MTK_YUV_P012)
        .addSupportSize(NSPipelinePlugin::eImgSize_Full)
        .addSupportSize(NSPipelinePlugin::eImgSize_Specified);

    sel.mIBufferFullSE.addSupportFormat(eImgFmt_NV12)
        .addSupportFormat(eImgFmt_YV12)
        .addSupportFormat(eImgFmt_YUY2)
        .addSupportFormat(eImgFmt_NV21)
        .addSupportFormat(eImgFmt_I420)
        .addSupportFormat(eImgFmt_I422)
        .addSupportFormat(eImgFmt_BAYER10)
        .addSupportFormat(eImgFmt_BAYER12)
        .addSupportFormat(eImgFmt_BAYER14)
        .addSupportFormat(eImgFmt_BAYER10_UNPAK)
        .addSupportFormat(eImgFmt_UFBC_BAYER8)
        .addSupportFormat(eImgFmt_UFBC_BAYER10)
        .addSupportFormat(eImgFmt_UFBC_BAYER12)
        .addSupportFormat(eImgFmt_UFBC_BAYER14)
        .addSupportFormat(eImgFmt_RAW16)
        .addSupportFormat(eImgFmt_MTK_YUV_P010)
        .addSupportFormat(eImgFmt_MTK_YUV_P012)
        .addSupportSize(NSPipelinePlugin::eImgSize_Full)
        .addSupportSize(NSPipelinePlugin::eImgSize_Specified);

    sel.mIBufferSpecified.addSupportFormat(eImgFmt_NV12)
        .addSupportFormat(eImgFmt_YV12)
        .addSupportFormat(eImgFmt_YUY2)
        .addSupportFormat(eImgFmt_NV21)
        .addSupportFormat(eImgFmt_I420)
        .addSupportFormat(eImgFmt_I422)
        .addSupportFormat(eImgFmt_MTK_YUV_P010)
        .addSupportFormat(eImgFmt_MTK_YUV_P012)
        .addSupportFormat(eImgFmt_Y8)
        .addSupportSize(NSPipelinePlugin::eImgSize_Specified)
        .addSupportSize(NSPipelinePlugin::eImgSize_Quarter);

    sel.mIBufferCamsvQBinRAW.addSupportFormat(eImgFmt_BAYER10)
        .addSupportSize(NSPipelinePlugin::eImgSize_Resized);

    if (PlatformCapability::isSupport(PlatformCapability::HWCap_P1RRZO)) {
      MY_LOGD("MultiFrameNode: support P1RRZO");
      sel.mIBufferResized.addSupportFormat(eImgFmt_FG_BAYER10)
          .addSupportSize(NSPipelinePlugin::eImgSize_Resized);
    } else {
      MY_LOGD("MultiFrameNode: not support P1RRZO");
      sel.mIBufferResized.addSupportFormat(eImgFmt_NV12)
          .addSupportFormat(eImgFmt_YV12)
          .addSupportFormat(eImgFmt_YUY2)
          .addSupportFormat(eImgFmt_NV21)
          .addSupportFormat(eImgFmt_I420)
          .addSupportFormat(eImgFmt_I422)
          .addSupportFormat(eImgFmt_MTK_YUV_P010)
          .addSupportFormat(eImgFmt_MTK_YUV_P012)
          .addSupportFormat(eImgFmt_Y8)
          .addSupportSize(NSPipelinePlugin::eImgSize_Specified)
          .addSupportSize(NSPipelinePlugin::eImgSize_Quarter);
    }

    if (sel.mRequestIndex == 0) {
      sel.mOBufferFull.addSupportFormat(eImgFmt_NV12)
          .addSupportFormat(eImgFmt_YV12)
          .addSupportFormat(eImgFmt_YUY2)
          .addSupportFormat(eImgFmt_NV21)
          .addSupportFormat(eImgFmt_I420)
          .addSupportFormat(eImgFmt_I422)
          .addSupportFormat(eImgFmt_Y8)
          .addSupportFormat(eImgFmt_BAYER10)
          .addSupportFormat(eImgFmt_BAYER12)
          .addSupportFormat(eImgFmt_BAYER14)
          .addSupportFormat(eImgFmt_BAYER16_UNPAK)
          .addSupportFormat(eImgFmt_BAYER14_UNPAK)
          .addSupportFormat(eImgFmt_BAYER12_UNPAK)
          .addSupportFormat(eImgFmt_BAYER10_UNPAK)
          .addSupportFormat(eImgFmt_UFBC_BAYER8)
          .addSupportFormat(eImgFmt_UFBC_BAYER10)
          .addSupportFormat(eImgFmt_UFBC_BAYER12)
          .addSupportFormat(eImgFmt_UFBC_BAYER14)
          .addSupportFormat(eImgFmt_RAW16)
          .addSupportFormat(eImgFmt_MTK_YUV_P010)
          .addSupportSize(NSPipelinePlugin::eImgSize_Full);

      sel.mOBufferFullME.addSupportFormat(eImgFmt_NV12)
          .addSupportFormat(eImgFmt_YV12)
          .addSupportFormat(eImgFmt_YUY2)
          .addSupportFormat(eImgFmt_NV21)
          .addSupportFormat(eImgFmt_I420)
          .addSupportFormat(eImgFmt_I422)
          .addSupportFormat(eImgFmt_Y8)
          .addSupportFormat(eImgFmt_BAYER10)
          .addSupportFormat(eImgFmt_BAYER12)
          .addSupportFormat(eImgFmt_BAYER14)
          .addSupportFormat(eImgFmt_BAYER16_UNPAK)
          .addSupportFormat(eImgFmt_BAYER14_UNPAK)
          .addSupportFormat(eImgFmt_BAYER12_UNPAK)
          .addSupportFormat(eImgFmt_BAYER10_UNPAK)
          .addSupportFormat(eImgFmt_UFBC_BAYER8)
          .addSupportFormat(eImgFmt_UFBC_BAYER10)
          .addSupportFormat(eImgFmt_UFBC_BAYER12)
          .addSupportFormat(eImgFmt_UFBC_BAYER14)
          .addSupportFormat(eImgFmt_RAW16)
          .addSupportFormat(eImgFmt_MTK_YUV_P010)
          .addSupportSize(NSPipelinePlugin::eImgSize_Full);

      sel.mOBufferFullSE.addSupportFormat(eImgFmt_NV12)
          .addSupportFormat(eImgFmt_YV12)
          .addSupportFormat(eImgFmt_YUY2)
          .addSupportFormat(eImgFmt_NV21)
          .addSupportFormat(eImgFmt_I420)
          .addSupportFormat(eImgFmt_I422)
          .addSupportFormat(eImgFmt_Y8)
          .addSupportFormat(eImgFmt_BAYER10)
          .addSupportFormat(eImgFmt_BAYER12)
          .addSupportFormat(eImgFmt_BAYER14)
          .addSupportFormat(eImgFmt_BAYER16_UNPAK)
          .addSupportFormat(eImgFmt_BAYER14_UNPAK)
          .addSupportFormat(eImgFmt_BAYER12_UNPAK)
          .addSupportFormat(eImgFmt_BAYER10_UNPAK)
          .addSupportFormat(eImgFmt_UFBC_BAYER8)
          .addSupportFormat(eImgFmt_UFBC_BAYER10)
          .addSupportFormat(eImgFmt_UFBC_BAYER12)
          .addSupportFormat(eImgFmt_UFBC_BAYER14)
          .addSupportFormat(eImgFmt_RAW16)
          .addSupportFormat(eImgFmt_MTK_YUV_P010)
          .addSupportSize(NSPipelinePlugin::eImgSize_Full);

      sel.mOBufferFull2.addSupportFormat(eImgFmt_NV12)
          .addSupportFormat(eImgFmt_YV12)
          .addSupportFormat(eImgFmt_YUY2)
          .addSupportFormat(eImgFmt_NV21)
          .addSupportFormat(eImgFmt_I420)
          .addSupportFormat(eImgFmt_I422)
          .addSupportFormat(eImgFmt_Y8)
          .addSupportFormat(eImgFmt_MTK_YUV_P010)
          .addSupportSize(NSPipelinePlugin::eImgSize_Full);

      sel.mOBufferThumbnail.addSupportFormat(eImgFmt_NV12)
          .addSupportFormat(eImgFmt_YV12)
          .addSupportFormat(eImgFmt_YUY2)
          .addSupportFormat(eImgFmt_NV21)
          .addSupportSize(NSPipelinePlugin::eImgSize_Arbitrary);
    }
    return;
  }

  virtual ~MultiFrameInterface() {}
};

REGISTER_PLUGIN_INTERFACE(MultiFrame, MultiFrameInterface);

/******************************************************************************
*
******************************************************************************/
class MultiFrameCallback : public MultiFramePlugin::RequestCallback {
 public:
  explicit MultiFrameCallback(MultiFrameNode* pNode) : mpNode(pNode) {}

  virtual void onAborted(MultiFramePlugin::Request::Ptr pPlgRequest) {
    MY_LOGD("onAborted request: %p", pPlgRequest.get());
    onCompleted(pPlgRequest, false);
  }

  virtual void onCompleted(MultiFramePlugin::Request::Ptr pPlgRequest,
                           bool result) {
    RequestPtr pRequest = mpNode->findRequest(pPlgRequest);

    if (pRequest == NULL) {
      MY_LOGE("unknown request happened: %p, result %s", pPlgRequest.get(),
              (result ? "OK" : "FAILED"));
      return;
    }

    *pPlgRequest = MultiFramePlugin::Request();
    MY_LOGD("onCompleted request: %p, result %s", pPlgRequest.get(),
            (result ? "OK" : "FAILED"));
    mpNode->onRequestFinish(pRequest);
  }

  virtual void onNextCapture(MultiFramePlugin::Request::Ptr pPlgRequest) {
    if (pPlgRequest == NULL) {
      MY_LOGE("unknown request happened: %p", pPlgRequest.get());
      return;
    }

    mpNode->onNextCapture(pPlgRequest);
  }

  virtual bool onConfigMainFrame(MultiFramePlugin::Request::Ptr pPlgRequest) {
    if (pPlgRequest == NULL) {
      MY_LOGE("unknown request happened: %p", pPlgRequest.get());
      return false;
    }
    return mpNode->onConfigMainFrame(pPlgRequest);
  }

  virtual ~MultiFrameCallback() {}

 private:
  MultiFrameNode* mpNode;
};

/******************************************************************************
*
******************************************************************************/
MultiFrameNode::MultiFrameNode(NodeID_T nid,
                               const char* name,
                               MINT32 policy,
                               MINT32 priority)
    : CamNodeULogHandler(Utils::ULog::MOD_P2_CAPTURE_FPIPE),
      CaptureFeatureNode(nid, name, 0, policy, priority),
      mAbortingRequestNo(-1) {
  TRACE_FUNC_ENTER();
  MY_LOGI("(%p) ctor", this);
  this->addWaitQueue(&mRequests);
  TRACE_FUNC_EXIT();
}

MultiFrameNode::~MultiFrameNode() {
  TRACE_FUNC_ENTER();
  MY_LOGI("(%p) dtor", this);
  TRACE_FUNC_EXIT();
}

MBOOL MultiFrameNode::onData(DataID id, const RequestPtr& pRequest) {
  TRACE_FUNC_ENTER();
  MY_LOGD_IF(mLogLevel, "R/F/S:%d/%d/%d I/C:%d/%d %s arrived",
             pRequest->getRequestNo(), pRequest->getFrameNo(),
             pRequest->getMainSensorIndex(), pRequest->getActiveFrameIndex(),
             pRequest->getActiveFrameCount(), PathID2Name(id));

  NodeID_T srcNodeId;
  NodeID_T dstNodeId;
  MBOOL ret = GetPath(id, srcNodeId, dstNodeId);
  if (!ret) {
    MY_LOGD("Can not find the path: %d", id);
    return ret;
  }

  if (dstNodeId == NID_MULTIRAW)
    pRequest->addParameter(PID_MULTIFRAME_TYPE, 0);
  else if (dstNodeId == NID_MULTIYUV)
    pRequest->addParameter(PID_MULTIFRAME_TYPE, 1);

  if (pRequest->isReadyFor(dstNodeId))
    mRequests.enque(pRequest);

  TRACE_FUNC_EXIT();
  return ret;
}

MVOID MultiFrameNode::abortRequest(RequestPtr& pRequest,
                                   ProviderPtr pPlgProvider) {
  // pick a pProvider
  ProviderPtr pProvider = pPlgProvider;
  if (pProvider == NULL) {
    for (auto& provider : mProviderMap) {
      FeatureID_T featId = provider.first;
      if (pRequest->hasFeature(featId)) {
        pProvider = provider.second;
        break;
      }
    }
  }

  // Clear the selection repository
  if (mAbortingRequestNo != pRequest->getRequestNo()) {
    do {
      // The rest requests will not queue to capture pipe, while abort() happend
      // Remove the rest selections.
      auto pFrontSel = mPlugin->frontSelection(pProvider);
      if (pFrontSel == NULL || pFrontSel->mRequestIndex == 0) {
        break;
      }
      auto pPopSel = mPlugin->popSelection(pProvider);
      MY_LOGW("Erase Selection C/I: %u/%d", pPopSel->mRequestCount,
              pPopSel->mRequestIndex);
    } while (true);
  }
  mAbortingRequestNo = pRequest->getRequestNo();
}

MBOOL MultiFrameNode::onAbort(RequestPtr& pRequest) {
  std::lock_guard<std::mutex> _l(mOperLock);
  MBOOL found = MFALSE;

  if (!pRequest->isCancelled())
    return MTRUE;

  RequestPair p;
  {
    std::lock_guard<std::mutex> _l(mPairLock);
    auto it = mRequestPairs.begin();
    for (; it != mRequestPairs.end(); it++) {
      RequestPair& rPair = *it;
      if (rPair.mpCapRequest == pRequest) {
        p = rPair;
        found = MTRUE;
        break;
      }
    }
  }

  auto pProvider = p.mpPlgProvider;

  abortRequest(pRequest, (found ? pProvider : NULL));

  if (found) {
    MY_LOGI("+, R/F/S Num: %d/%d/%d", pRequest->getRequestNo(),
            pRequest->getFrameNo(), pRequest->getMainSensorIndex());
    std::vector<PluginRequestPtr> vpPlgRequests;
    vpPlgRequests.push_back(p.mpPlgRequest);

    pProvider->abort(vpPlgRequests);

    MY_LOGI("-, R/F/S Num: %d/%d/%d", pRequest->getRequestNo(),
            pRequest->getFrameNo(), pRequest->getMainSensorIndex());
  }

  return MTRUE;
}

MBOOL MultiFrameNode::onInit() {
  TRACE_FUNC_ENTER();
  CaptureFeatureNode::onInit();
  MY_LOGI("(%p) uniqueKey:%d", this, mUsageHint.mPluginUniqueKey);

  mPlugin = MultiFramePlugin::getInstance(mUsageHint.mPluginUniqueKey);

  FeatureID_T featId;
  auto& pProviders = mPlugin->getProviders();

  for (auto& pProvider : pProviders) {
    const MultiFramePlugin::Property& rProperty = pProvider->property();
    featId = NULL_FEATURE;

    if (rProperty.mFeatures & NSPipelinePlugin::MTK_FEATURE_MFNR)
      featId = FID_MFNR;
    else if (rProperty.mFeatures & NSPipelinePlugin::MTK_FEATURE_AINR)
      featId = FID_AINR;
    else if (rProperty.mFeatures & NSPipelinePlugin::MTK_FEATURE_HDR)
      featId = FID_HDR;
    else if (rProperty.mFeatures & NSPipelinePlugin::TP_FEATURE_MFNR)
      featId = FID_MFNR_3RD_PARTY;
    else if (rProperty.mFeatures & NSPipelinePlugin::TP_FEATURE_HDR)
      featId = FID_HDR_3RD_PARTY;
    else if (rProperty.mFeatures & NSPipelinePlugin::TP_FEATURE_HDR_DC)
      featId = FID_HDR2_3RD_PARTY;
    else if (rProperty.mFeatures & NSPipelinePlugin::MTK_FEATURE_AIHDR)
      featId = FID_AIHDR;
    else if (rProperty.mFeatures & NSPipelinePlugin::TP_FEATURE_ZSDHDR)
      featId = FID_ZSDHDR_3RD_PARTY;
    else if (rProperty.mFeatures & NSPipelinePlugin::MTK_FEATURE_AISHUTTER2)
      featId = FID_AISHUTTER2;

    if (featId != NULL_FEATURE) {
      MY_LOGD_IF(mLogLevel, "Find plugin: %s", FeatID2Name(featId));
      mProviderMap.insert(std::make_pair(featId, pProvider));

      if (rProperty.mInitPhase == NSPipelinePlugin::ePhase_OnPipeInit &&
          mInitMap.count(featId) <= 0) {
        std::function<void()> func = [featId, pProvider]() {
          MY_LOGD("Init Plugin: %s on init phase +", FeatID2Name(featId));
          pProvider->init();
          MY_LOGD("Init Plugin: %s on init phase -", FeatID2Name(featId));
        };

        mInitMap[featId] = mpTaskQueue->addFutureTask(func);
      }
    }
  }

  mpCallback = std::make_shared<MultiFrameCallback>(this);

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL MultiFrameNode::onUninit() {
  TRACE_FUNC_ENTER();
  MY_LOGI("(%p) uniqueKey:%d", this, mUsageHint.mPluginUniqueKey);

  for (auto& provider : mProviderMap) {
    ProviderPtr pProvider = provider.second;
    FeatureID_T featId = provider.first;

    if (mInitMap.count(featId) > 0) {
      if (!mInitFeatures.test(featId)) {
        MY_LOGD("Wait for initilizing + Feature: %s", FeatID2Name(featId));
        mInitMap[featId].wait();
        MY_LOGD("Wait for initilizing - Feature: %s", FeatID2Name(featId));
        mInitFeatures.set(featId);
      }
    }
  }

  mProviderMap.clear();
  mInitMap.clear();
  mInitFeatures.reset();
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL MultiFrameNode::onThreadStart() {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL MultiFrameNode::onThreadStop() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL MultiFrameNode::onThreadLoop() {
  TRACE_FUNC_ENTER();
  if (!waitAllQueue()) {
    TRACE_FUNC("Wait all queue exit");
    return MFALSE;
  }

  RequestPtr pRequest;
  if (!mRequests.deque(pRequest)) {
    MY_LOGE("Request deque out of sync");
    return MFALSE;
  } else if (pRequest == NULL) {
    MY_LOGE("Request out of sync");
    return MFALSE;
  }

  onRequestProcess(pRequest);

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID MultiFrameNode::onFlush() {
  TRACE_FUNC_ENTER();
  CaptureFeatureNode::onFlush();
  TRACE_FUNC_EXIT();
}

MBOOL MultiFrameNode::onRequestProcess(RequestPtr& pRequest) {
  std::lock_guard<std::mutex> _l(mOperLock);
  incExtThreadDependency();

  MINT32 frameType = pRequest->getParameter(PID_MULTIFRAME_TYPE);
  NodeID_T nodeId = frameType == 0 ? NID_MULTIRAW : NID_MULTIYUV;

  MINT32 requestNo = pRequest->getRequestNo();
  MINT32 frameNo = pRequest->getFrameNo();
  MINT32 sensorId = pRequest->getMainSensorIndex();
  if (pRequest->isCancelled() || mAbortingRequestNo == requestNo) {
    MY_LOGD("Cancel, R/F/S/A Num: %d/%d/%d/%d", requestNo, frameNo, sensorId,
            mAbortingRequestNo);

    // onRequestProcess may execute before onAbort
    if (mAbortingRequestNo != requestNo &&
        pRequest->hasParameter(PID_ABORTED)) {
      abortRequest(pRequest, NULL);
    }

    pRequest->decNodeReference(nodeId);
    onRequestFinish(pRequest);
    return MTRUE;
  }

  FeatureID_T featureId = NULL_FEATURE;
  CAM_TRACE_FMT_BEGIN("mf:process|r%df%ds%d", requestNo, frameNo, sensorId);

  std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq =
      pRequest->getNodeRequest(nodeId);

  if (pNodeReq == NULL) {
    MY_LOGE("should not be here if no node request, type:%d", frameType);
    pRequest->addParameter(PID_FAILURE, 1);
    onRequestFinish(pRequest);
    return MFALSE;
  }
  TypeID_T uFullType = frameType == 0 ? TID_MAN_FULL_RAW : TID_MAN_FULL_YUV;
  TypeID_T uFullMEType =
      frameType == 0 ? TID_MAN_FULL_RAW_ME : TID_MAN_FULL_YUV_ME;
  TypeID_T uFullSEType =
      frameType == 0 ? TID_MAN_FULL_RAW_SE : TID_MAN_FULL_YUV_SE;

  MBOOL hasInRszRaw =
      pNodeReq->mapBufferID(TID_MAN_RSZ_RAW, INPUT) != NULL_BUFFER;
  MY_LOGI("(%p)+, R/F/S Num: %d/%d/%d "
      "fulltype=%d fullMEtype=%d fullSEtype=%d hasInRszRaw:%d", this,
      requestNo, frameNo, sensorId,
      uFullType, uFullMEType, uFullSEType, hasInRszRaw);

  auto pPlgRequest = mPlugin->createRequest();

  pPlgRequest->mSensorId = sensorId;

  pPlgRequest->mIBufferFull =
      PluginHelper::CreateBuffer(pNodeReq, uFullType, INPUT);
  pPlgRequest->mIBufferFullME =
      PluginHelper::CreateBuffer(pNodeReq, uFullMEType, INPUT);
  pPlgRequest->mIBufferFullSE =
      PluginHelper::CreateBuffer(pNodeReq, uFullSEType, INPUT);

  // ISP 3.0: For R2Y MFNR
  if (nodeId == NID_MULTIYUV && pPlgRequest->mIBufferFull == NULL)
    pPlgRequest->mIBufferFull =
        PluginHelper::CreateBuffer(pNodeReq, TID_MAN_FULL_RAW, INPUT);

  // add for aicapture
  pPlgRequest->mIBufferFullFovYUV =
    PluginHelper::CreateBuffer(pNodeReq, TID_MAN_CAP_YUV, INPUT);

  pPlgRequest->mIBufferCamsvQBinRAW =
    PluginHelper::CreateBuffer(pNodeReq, TID_MAN_CAMSV_QBIN_RAW, INPUT);

  pPlgRequest->mIBufferSpecified =
      PluginHelper::CreateBuffer(pNodeReq, TID_MAN_SPEC_YUV, INPUT);
  if (nodeId == NID_MULTIRAW) {
    if (hasInRszRaw)
      pPlgRequest->mIBufferResized =
          PluginHelper::CreateBuffer(pNodeReq, TID_MAN_RSZ_RAW, INPUT);
    else
      pPlgRequest->mIBufferResized =
          PluginHelper::CreateBuffer(pNodeReq, TID_MAN_RSZ_YUV, INPUT);
  } else if (nodeId == NID_MULTIYUV) {
    pPlgRequest->mIBufferResized =
        PluginHelper::CreateBuffer(pNodeReq, TID_MAN_RSZ_YUV, INPUT);
  }
  pPlgRequest->mIBufferTNCS =
      PluginHelper::CreateBuffer(pNodeReq, TID_MAN_TNCS, INPUT);

  if (nodeId == NID_MULTIYUV) {
    if (pNodeReq->mapBufferID(TID_JPEG, OUTPUT) != NULL_BUFFER) {
      pPlgRequest->mOBufferFull =
          PluginHelper::CreateBuffer(pNodeReq, TID_JPEG, OUTPUT,
                                     getBufCropRegion(pRequest, TID_JPEG));
      pPlgRequest->mOBufferFull2 =
          PluginHelper::CreateBuffer(pNodeReq, TID_MAN_CROP1_YUV, OUTPUT,
                                 getBufCropRegion(pRequest, TID_MAN_CROP1_YUV));
    } else if (pNodeReq->mapBufferID(TID_MAN_CROP1_YUV, OUTPUT) !=
               NULL_BUFFER) {
      pPlgRequest->mOBufferFull =
          PluginHelper::CreateBuffer(pNodeReq, TID_MAN_CROP1_YUV, OUTPUT,
                                 getBufCropRegion(pRequest, TID_MAN_CROP1_YUV));
      pPlgRequest->mOBufferFull2 =
          PluginHelper::CreateBuffer(pNodeReq, TID_MAN_CROP2_YUV, OUTPUT,
                                 getBufCropRegion(pRequest, TID_MAN_CROP2_YUV));
    } else {
      pPlgRequest->mOBufferFull =
          PluginHelper::CreateBuffer(pNodeReq, uFullType, OUTPUT,
                                     getBufCropRegion(pRequest, uFullType));
      pPlgRequest->mOBufferFullME =
          PluginHelper::CreateBuffer(pNodeReq, uFullMEType, OUTPUT,
                                     getBufCropRegion(pRequest, uFullMEType));
      pPlgRequest->mOBufferFullSE =
          PluginHelper::CreateBuffer(pNodeReq, uFullSEType, OUTPUT,
                                     getBufCropRegion(pRequest, uFullSEType));
    }
    pPlgRequest->mOBufferThumbnail =
        PluginHelper::CreateBuffer(pNodeReq, TID_THUMBNAIL, OUTPUT,
                                   getBufCropRegion(pRequest, TID_THUMBNAIL));
    pPlgRequest->mOBufferSemanticMap =
        PluginHelper::CreateBuffer(pNodeReq, TID_AISEG_MAP_YUV, OUTPUT);
  } else {
    pPlgRequest->mOBufferFull =
        PluginHelper::CreateBuffer(pNodeReq, uFullType, OUTPUT);
    pPlgRequest->mOBufferFullME =
        PluginHelper::CreateBuffer(pNodeReq, uFullMEType, OUTPUT);
    pPlgRequest->mOBufferFullSE =
        PluginHelper::CreateBuffer(pNodeReq, uFullSEType, OUTPUT);
  }

  pPlgRequest->mIMetadataDynamic =
      PluginHelper::CreateMetadata(pNodeReq, MID_MAN_IN_P1_DYNAMIC);
  pPlgRequest->mIMetadataApp =
      PluginHelper::CreateMetadata(pNodeReq, MID_MAN_IN_APP);
  pPlgRequest->mIMetadataHal =
      PluginHelper::CreateMetadata(pNodeReq, MID_MAN_IN_HAL);
  pPlgRequest->mOMetadataApp =
      PluginHelper::CreateMetadata(pNodeReq, MID_MAN_OUT_APP);
  pPlgRequest->mOMetadataHal =
      PluginHelper::CreateMetadata(pNodeReq, MID_MAN_OUT_HAL);
  // set PQ user id into meta for plugin use
  MINT64 userId = generatePQUserID(requestNo, pRequest->getMainSensorIndex(),
                                   pRequest->isPhysicalStream());
  trySetMetadata<MINT64>(pRequest->getMetadata(MID_MAN_IN_HAL)->native(),
                         MTK_FEATURE_CAP_PQ_USERID, userId);
  // update frame info
  pPlgRequest->mRequestIndex = pRequest->getPipelineFrameIndex();
  pPlgRequest->mRequestCount = pRequest->getPipelineFrameCount();
  pPlgRequest->mRequestBSSIndex = pRequest->getBSSFrameIndex();
  pPlgRequest->mRequestBSSCount = pRequest->getBSSFrameCount();

  // pick a pProvider
  ProviderPtr pProvider = NULL;
  for (auto& provider : mProviderMap) {
    FeatureID_T featId = provider.first;
    if (pRequest->hasFeature(featId)) {
      pProvider = provider.second;
      featureId = featId;
      break;
    }
  }

  MBOOL ret = MFALSE;
  if (pProvider != NULL) {
    if (!mInitFeatures.test(featureId) && (mInitMap.count(featureId) > 0)) {
      MY_LOGD("Wait for initilizing + Feature: %s", FeatID2Name(featureId));
      mInitMap[featureId].wait();
      MY_LOGD("Wait for initilizing - Feature: %s", FeatID2Name(featureId));
      mInitFeatures.set(featureId);
    }

    {
      std::lock_guard<std::mutex> _l(mPairLock);
      RequestPair rPair;
      rPair.mpCapRequest = pRequest;
      rPair.mpPlgRequest = pPlgRequest;
      rPair.mpPlgProvider = pProvider;
      mRequestPairs.emplace_back(std::move(rPair));
    }
    pProvider->process(pPlgRequest, mpCallback);
    ret = MTRUE;
  } else {
    MY_LOGE("do not execute a plugin");
    pRequest->addParameter(PID_FAILURE, 1);
    onRequestFinish(pRequest);
  }

  MY_LOGI("(%p)-, R/F/S Num: %d/%d/%d", this, requestNo, frameNo, sensorId);
  CAM_TRACE_FMT_END();
  return MTRUE;
}

RequestPtr MultiFrameNode::findRequest(PluginRequestPtr& pPlgRequest) {
  std::lock_guard<std::mutex> _l(mPairLock);
  for (const auto& rPair : mRequestPairs) {
    if (pPlgRequest == rPair.mpPlgRequest) {
      return rPair.mpCapRequest;
    }
  }

  return NULL;
}

RequestPtr MultiFrameNode::findRequest(MINT32 iReqNo, MINT32 iFrameIdx) {
  std::lock_guard<std::mutex> _l(mPairLock);
  for (const auto& rPair : mRequestPairs) {
    if (rPair.mpCapRequest->getRequestNo() == iReqNo &&
        rPair.mpCapRequest->getPipelineFrameIndex() == iFrameIdx)
      return rPair.mpCapRequest;
  }
  return NULL;
}

MVOID MultiFrameNode::onRequestFinish(RequestPtr& pRequest) {
  MINT32 requestNo = pRequest->getRequestNo();
  MINT32 frameNo = pRequest->getFrameNo();
  MINT32 sensorId = pRequest->getMainSensorIndex();
  CAM_TRACE_FMT_BEGIN("mf:finish|r%df%ds%d", requestNo, frameNo, sensorId);
  MY_LOGI("(%p)R/F/S Num: %d/%d/%d", this, requestNo, frameNo, sensorId);

  {
    std::lock_guard<std::mutex> _l(mPairLock);
    auto it = mRequestPairs.begin();
    for (; it != mRequestPairs.end(); it++) {
      if ((*it).mpCapRequest == pRequest) {
        mRequestPairs.erase(it);
        break;
      }
    }
  }

  if (pRequest->getParameter(PID_ENABLE_NEXT_CAPTURE) > 0) {
    if (pRequest->getParameter(PID_THUMBNAIL_TIMING) ==
        NSPipelinePlugin::eTiming_MultiFrame) {
      MUINT32 frameCount = pRequest->getActiveFrameCount();
      MUINT32 frameIndex = pRequest->getActiveFrameIndex();

      if (frameCount == frameIndex + 1) {
        if (pRequest->mpCallback != NULL) {
          MY_LOGD("Notify next capture at (%dI%d)", frameIndex, frameCount);
          pRequest->mpCallback->onContinue(pRequest);
        } else {
          MY_LOGW("have no request callback instance!");
        }
      }
    }
  }
  MINT32 frameType = pRequest->getParameter(PID_MULTIFRAME_TYPE);
  NodeID_T nodeId = frameType == 0 ? NID_MULTIRAW : NID_MULTIYUV;
  // decrease reference
  pRequest->decNodeReference(nodeId);
  dispatch(pRequest, nodeId);

  decExtThreadDependency();
  CAM_TRACE_FMT_END();
  return;
}

MVOID MultiFrameNode::onNextCapture(PluginRequestPtr& pPlgRequest) {
  auto findRequestPair = [this](const PluginRequestPtr& pPlgRequest,
                                RequestPair& rPair) -> MBOOL {
    std::lock_guard<std::mutex> _l(mPairLock);
    for (const auto& item : mRequestPairs) {
      if (pPlgRequest == item.mpPlgRequest) {
        rPair = item;
        return MTRUE;
      }
    }
    return MFALSE;
  };

  RequestPair reqPair;
  if (!findRequestPair(pPlgRequest, reqPair)) {
    MY_LOGE("cannot find the corresponding requestPair: %p", pPlgRequest.get());
  }

  const RequestPtr& pRequest = reqPair.mpCapRequest;
  const MultiFramePlugin::Property& rProperty =
      reqPair.mpPlgProvider->property();
  const MBOOL isEnableNextCapture =
      (pRequest->getParameter(PID_ENABLE_NEXT_CAPTURE) > 0);
  const MBOOL hasTiming = pRequest->hasParameter(PID_THUMBNAIL_TIMING);
  if (!isEnableNextCapture || !hasTiming) {
    MY_LOGD(
        "failed to processor next capure, isEnableNextCapture:%d, hasTiming:%d",
        isEnableNextCapture, hasTiming);
    return;
  }

  const MBOOL timing = pRequest->getParameter(PID_THUMBNAIL_TIMING);
  if (rProperty.mThumbnailTiming == timing) {
    if (pRequest->mpCallback != NULL) {
      MY_LOGD(
          "Notify next capture at (%dI%d), R/F/S Num: %d/%d/%d, "
          "feature:%#012" PRIx64,
          pRequest->getActiveFrameIndex(), pRequest->getActiveFrameCount(),
          pRequest->getRequestNo(), pRequest->getFrameNo(),
          pRequest->getMainSensorIndex(), rProperty.mFeatures);
      pRequest->mpCallback->onContinue(pRequest);
    } else {
      MY_LOGW("have no request callback instance!");
    }
  }
}

bool MultiFrameNode::onConfigMainFrame(PluginRequestPtr& pPlgRequest) {
  RequestPtr pToBeMainRequest = this->findRequest(pPlgRequest);
  if (pToBeMainRequest == NULL) {
    MY_LOGE(
        "Cannot find the request(I/C:%d/%d, BI/BC:%d/%d) in on-going request "
        "map, maybe already dispatch.",
        pPlgRequest->mRequestIndex, pPlgRequest->mRequestCount,
        pPlgRequest->mRequestBSSIndex, pPlgRequest->mRequestBSSIndex);
    return false;
  }

  MINT32 frameType = pToBeMainRequest->getParameter(PID_MULTIFRAME_TYPE);
  NodeID_T nodeId = frameType == 0 ? NID_MULTIRAW : NID_MULTIYUV;
  if (nodeId == NID_MULTIYUV) {
    MY_LOGE("Cannot support Multi-yuv node to configure main frame");
    return false;
  }

  // find the FrameNo=0 request
  RequestPtr pCurMainFrame =
      this->findRequest(pToBeMainRequest->getRequestNo(), 0);

  if (pCurMainFrame == NULL) {
    MY_LOGE("Cannot find the main request, R/F:%d/0, maybe already dispatch.",
            pToBeMainRequest->getRequestNo());
    return false;
  } else if (pCurMainFrame->getFrameNo() == pToBeMainRequest->getFrameNo()) {
    MY_LOGW(
        "Current MainFrame is already the input one, no need to do anything.");
    return true;
  } else if (pCurMainFrame->isUnderBSS() && !pCurMainFrame->isBSSFirstFrame()) {
    MY_LOGE(
        "Request no:%d already had bss main-frame from BSSCore, cannot "
        "configure another main-frame",
        pCurMainFrame->getRequestNo());
    return false;
  }
  MY_LOGD("R:%d config main frame to F:%d from Frame:%d",
          pToBeMainRequest->getRequestNo(), pToBeMainRequest->getFrameNo(),
          pCurMainFrame->getFrameNo());
  // swap the bss order
  auto cur_bss = pCurMainFrame->getParameter(PID_BSS_ORDER);
  auto to_be_bss = pToBeMainRequest->getParameter(PID_BSS_ORDER);
  pCurMainFrame->addParameter(PID_BSS_ORDER, to_be_bss);
  pToBeMainRequest->addParameter(PID_BSS_ORDER, cur_bss);
  // set cross request
  pCurMainFrame->setCrossRequest(pToBeMainRequest);
  pToBeMainRequest->setCrossRequest(pCurMainFrame);
  return true;
}

MVOID MultiFrameNode::updateSelInfo(Selection& sel,
                                    CaptureFeatureInferenceData& rInfer) {
    auto additionHalMeta = sel.mIMetadataHal.getAddtional();
    auto inferHalMeta = rInfer.mpIMetadataHal;

    if (additionHalMeta && inferHalMeta) {
      (*additionHalMeta.get()) += (*inferHalMeta.get());
    } else {
      MY_LOGD("cannot set inferHalMeta into additionHalMeta");
    }
}

MRect MultiFrameNode::getBufCropRegion(RequestPtr& pRequest, TypeID_T typeId) {
  std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq =
      pRequest->getNodeRequest(mNodeId);
  BufferID_T iBufId = pNodeReq->mapBufferID(TID_MAN_FULL_YUV, INPUT);
  BufferID_T oBufId = pNodeReq->mapBufferID(typeId, OUTPUT);
  if ((iBufId == NULL_BUFFER) || (oBufId == NULL_BUFFER))
    return MRect();

  mcam::IImageBuffer* pSrcBuffer = pNodeReq->acquireBuffer(iBufId);
  mcam::IImageBuffer* pDstBuffer = pNodeReq->acquireBuffer(oBufId);
  if ((pDstBuffer == nullptr) || (pSrcBuffer == nullptr))
    return MRect();

  if (typeId == TID_MAN_FULL_YUV) {
    return MRect(pSrcBuffer->getImgSize().w, pSrcBuffer->getImgSize().h);
  }

  const IMetadata* pInHalMeta = pNodeReq->acquireMetadata(MID_MAN_IN_HAL);
  const IMetadata* pInAppMeta = pNodeReq->acquireMetadata(MID_MAN_IN_APP);
  const MINT32 sensorId = pRequest->getMainSensorIndex();
  std::shared_ptr<CropCalculator::Factor> pFactor =
    mpCropCalculator->getFactor(pInAppMeta, pInHalMeta, sensorId);

  const MBOOL isReproc = (pRequest->hasParameter(PID_REPROCESSING)
                       ? (pRequest->getParameter(PID_REPROCESSING) > 0)
                       : MFALSE);
  const MBOOL isIgnoreCrop =
      (pRequest->hasParameter(PID_IGNORE_CROP)
          ? (pRequest->getParameter(PID_IGNORE_CROP) > 0)
          : MFALSE);
  const MBOOL isCroppedFSYUV =
      (pRequest->hasParameter(PID_CROPPED_FSYUV)
          ? (pRequest->getParameter(PID_CROPPED_FSYUV) > 0)
          : MFALSE);
  const MBOOL disableCrop = (isIgnoreCrop || isCroppedFSYUV);

  const MUINT32 trans = pNodeReq->getImageTransform(oBufId);
  MSize dstSize = pDstBuffer->getImgSize();

  if (trans & eTransform_ROT_90)
    dstSize = MSize(dstSize.h, dstSize.w);

  MRect crop;
  MRect srcCropRegion(MPoint(0, 0), MSize(0, 0));
  bool isSourceCropped = false;
  if (pInAppMeta != NULL) {
    IMetadata::IEntry entry =
      pInAppMeta->entryFor(MTK_CONTROL_CAPTURE_REPROCESS_CROP);

    if (!entry.isEmpty()) {
      srcCropRegion.p.x = entry.itemAt(0, Type2Type<int32_t>());
      srcCropRegion.p.y = entry.itemAt(1, Type2Type<int32_t>());
      srcCropRegion.s.w = entry.itemAt(2, Type2Type<int32_t>());
      srcCropRegion.s.h = entry.itemAt(3, Type2Type<int32_t>());
      isSourceCropped = true;
      MY_LOGD_IF(mLogLevel, "set cropRegion from srcCrop tag");
    } else {
      MY_LOGW("cannot get cropRegion from srcCrop tag");
    }
  }
  if (disableCrop) {  // disable cropping
    CropCalculator::evaluate(pSrcBuffer->getImgSize(), dstSize, crop);
  } else if (isReproc || isSourceCropped) {  // reproc with cropping
    MSize inFullSize = pSrcBuffer->getImgSize();
    srcCropRegion =
        isSourceCropped ? srcCropRegion : MRect(inFullSize.w, inFullSize.h);
    CropCalculator::evaluate(pSrcBuffer->getImgSize(), dstSize,
                             srcCropRegion, crop);
  } else {
    mpCropCalculator->evaluate(pFactor, dstSize, crop);
  }

  MY_LOGD("output typeId %s crop region (%d, %d, %d x %d)",
    TypeID2Name(typeId), crop.p.x, crop.p.y, crop.s.w, crop.s.h);

  return crop;
}

MERROR MultiFrameNode::evaluate(NodeID_T nodeId,
                                CaptureFeatureInferenceData& rInfer) {
  auto& rSrcData = rInfer.getSharedSrcData();
  auto& rDstData = rInfer.getSharedDstData();
  auto& rFeatures = rInfer.getSharedFeatures();
  auto& rMetadatas = rInfer.getSharedMetadatas();

  MINT32 iRequestNum = rInfer.getRequestNum();
  MUINT8 uRequestCount = rInfer.getRequestCount();
  MINT8 uRequestIndex = rInfer.getRequestIndex();
  MUINT8 uDroppedCount = rInfer.getDroppedCount();
  MUINT8 uBSSBypassCount = rInfer.getBSSBypassCount();
  MINT32 sensorId = rInfer.mSensorIndex;
  MBOOL isPhysical = rInfer.mIsPhysical;

  MBOOL isEvaluated = MFALSE;
  MBOOL isValid;
  MERROR status = CAP_OK;

  // Foreach all loaded plugin
  for (auto& provider : mProviderMap) {
    FeatureID_T featId = provider.first;
    if (!rInfer.hasFeature(featId)) {
      if ((uDroppedCount != 0) && (uRequestCount < 2)) {
        ProviderPtr pProvider = provider.second;
        auto token =
            Selection::createToken(mUsageHint.mPluginUniqueKey, iRequestNum,
                                   uRequestIndex, sensorId, isPhysical);
        auto pPopSel = mPlugin->popSelection(pProvider, token);
        MY_LOGW_IF((pPopSel != nullptr), "DropToOne Erase Selection C/I: %u/%d",
                    pPopSel->mRequestCount, pPopSel->mRequestIndex);
      }
      continue;
    } else if (isEvaluated) {
      MY_LOGE("has duplicated feature: %s", FeatID2Name(featId));
      continue;
    }

    MY_LOGD_IF(mLogLevel, "I/C: %d/%d dropCount=%d BSSBypass=%d isUnderBSS=%d",
               uRequestIndex, uRequestCount, uDroppedCount, uBSSBypassCount,
               rInfer.isUnderBSS());

    isValid = MTRUE;

    ProviderPtr pProvider = provider.second;

    if (pProvider->property().mInitPhase == NSPipelinePlugin::ePhase_OnRequest
        && mInitMap.count(featId) <= 0) {
      std::function<void()> func = [featId, pProvider]() {
        MY_LOGD("Init Plugin: %s on evaluate phase +", FeatID2Name(featId));
        pProvider->init();
        MY_LOGD("Init Plugin: %s on evaluate phase -", FeatID2Name(featId));
      };

      mInitMap[featId] = mpTaskQueue->addFutureTask(func);
    }

    // Gate the evaluate for RAW-Domain or YUV-Domain
    {
      auto token =
          Selection::createToken(mUsageHint.mPluginUniqueKey, iRequestNum,
                                 uRequestIndex, sensorId, isPhysical);
      auto pFrontSel = mPlugin->frontSelection(pProvider, token);
      if (pFrontSel == NULL) {
        MY_LOGW(
            "Have no a selection, feature:%s, count:%u, index:%u, could be "
            "used in another domain. nodeID=%s",
            FeatID2Name(featId), uRequestCount, uRequestIndex,
            NodeID2Name(nodeId));
        return CAP_OK;
      }
      const Selection& rFrontSel = *pFrontSel;

      auto const hasFull = (rFrontSel.mIBufferFull.getRequired() &&
          rFrontSel.mIBufferFull.isValid());
      auto const hasFullME = (rFrontSel.mIBufferFullME.getRequired() &&
          rFrontSel.mIBufferFullME.isValid());
      auto const hasFullSE = (rFrontSel.mIBufferFullSE.getRequired() &&
          rFrontSel.mIBufferFullSE.isValid());
      if (hasFull || hasFullME || hasFullSE) {
        MINT fmt = hasFull ? rFrontSel.mIBufferFull.getFormats()[0] :
            hasFullME ? rFrontSel.mIBufferFullME.getFormats()[0] :
            rFrontSel.mIBufferFullSE.getFormats()[0];

        // To determine RAW or YUV domain algo should consider the specified
        // buffer format
        if (rFrontSel.mIBufferSpecified.getRequired() &&
            rFrontSel.mIBufferSpecified.isValid()) {
          fmt = rFrontSel.mIBufferSpecified.getFormats()[0];
        }

        if ((fmt & eImgFmt_RAW_START) == eImgFmt_RAW_START ||
            (fmt & eImgFmt_UFBC_START) == eImgFmt_UFBC_START) {
          rInfer.mMultiframeType = MULTIFRAME_TYPE_MULTIRAW;
          if (nodeId != NID_MULTIRAW) {
            MY_LOGD("ignore YUV-domain request in evaluation, nodeId:%d",
                    nodeId);
            return CAP_OK;
          }
        } else {
          rInfer.mMultiframeType = MULTIFRAME_TYPE_MULTIYUV;
          if (nodeId != NID_MULTIYUV) {
            MY_LOGD("ignore RAW-domain request in evaluation, nodeId:%d",
                    nodeId);
            return CAP_OK;
          }
        }
      }
    }

    // Align the lastest set of selection while the first request
    if (uRequestIndex == 0) {
      auto token =
          Selection::createToken(mUsageHint.mPluginUniqueKey, iRequestNum,
                                 uRequestIndex, sensorId, isPhysical);
      auto pFrontSel = mPlugin->frontSelection(pProvider, token);
      if (pFrontSel == NULL)
        break;

      // check the starting selection index should start at 0, if not, there
      // might exist last capture(abort) selection
      if (pFrontSel->mRequestIndex != 0) {
        size_t num = mPlugin->numOfSelection(pProvider);
        if (num < uRequestCount) {
          MY_LOGE(
              "Error! Should not happen! I/C: %d/%d dropCount=%d BSSBypass=%d "
              "isUnderBSS=%d",
              uRequestIndex, uRequestCount, uDroppedCount, uBSSBypassCount,
              rInfer.isUnderBSS());
          return CAP_BAD_VALUE;
        }
        // pop selection
        do {
          auto pPopSel = mPlugin->popSelection(pProvider);
          MY_LOGW("align selection queue: erased selection C/I: %u/%d num:%zu",
                  pPopSel->mRequestCount, pPopSel->mRequestIndex, num);
          pFrontSel = mPlugin->frontSelection(pProvider);
          num = mPlugin->numOfSelection(pProvider);
          MY_LOGW("current front selection: C/I: %u/%d num:%zu",
                  pFrontSel->mRequestCount, pFrontSel->mRequestIndex, num);
        } while (pFrontSel->mRequestIndex != 0 && num > uRequestCount);
      }
    } else {
      auto token =
          Selection::createToken(mUsageHint.mPluginUniqueKey, iRequestNum,
                                 uRequestIndex, sensorId, isPhysical);
      auto pFrontSel = mPlugin->frontSelection(pProvider, token);
      if (pFrontSel == NULL) {
        MY_LOGE("have no selection to pop. C/I: %d/%d", uRequestCount,
                uRequestIndex);
        return CAP_OK;
      } else if (!rInfer.isBypassBSS() && !rInfer.isDropFrame() &&
                 pFrontSel->mRequestIndex != uRequestIndex) {
        MY_LOGE("Not Match Selection C/I: %u/%d; Request C/I :%u/%d",
                pFrontSel->mRequestCount, pFrontSel->mRequestIndex,
                uRequestCount, uRequestIndex);
        return CAP_OK;
      }
    }

    auto token =
        Selection::createToken(mUsageHint.mPluginUniqueKey, iRequestNum,
                               uRequestIndex, sensorId, isPhysical);
    auto pPopSel = mPlugin->popSelection(pProvider, token);
    if (pPopSel == NULL) {
      MY_LOGE("have no selection to pop. C/I: %d/%d", uRequestCount,
              uRequestIndex);
      return CAP_OK;
    }

    /*
     * Do re-negotiate to update output buffer fmt, MTK_FEATURE_CAPTURE_SUB
     * This is designed for AI capture because we need to determine fmt and
     * sub feature after exposure.
     */
    updateSelInfo(*pPopSel, rInfer);
    pProvider->negotiateUpdate(*pPopSel);
    {
      // fill back MTK_FEATURE_CAPTURE_SUB
      auto additionHalMeta = pPopSel->mIMetadataHal.getAddtional();
      auto inferHalMeta = rInfer.mpIMetadataHal;
      if (additionHalMeta && inferHalMeta) {
        MINT64 new_value = -1, old_value = -1;
        IMetadata::getEntry<MINT64>(inferHalMeta.get(),
                MTK_FEATURE_CAPTURE_SUB, old_value);
        IMetadata::getEntry<MINT64>(additionHalMeta.get(),
                MTK_FEATURE_CAPTURE_SUB, new_value);
        if (new_value != -1) {
          IMetadata::setEntry<MINT64>(inferHalMeta.get(),
                  MTK_FEATURE_CAPTURE_SUB, new_value);
          MY_LOGD("overwrite MTK_FEATURE_CAPTURE_SUB %lld to %lld",
                  old_value, new_value);
        }
      }
    }

    {
      bool byPassFeature = false;
      // Bypass BSS -> bypass Multiframe node
      if (rInfer.isBypassBSS() || rInfer.isDropFrame()) {
        MY_LOGD(
            "I/C: %d/%d , bypass MultiframeNode, BSS bypassed:%d dropFrame:%d",
            uRequestIndex, uRequestCount, rInfer.isBypassBSS(),
            rInfer.isDropFrame());
        byPassFeature = true;
      } else if (uRequestCount < 2) {
        MY_LOGD(
            "I/C: %d/%d , Have not enough frames to blending. count: %d, "
            "dropped: %d",
            uRequestIndex, uRequestCount, uRequestCount, uDroppedCount);
        if (pProvider->property().mFeatures &
            NSPipelinePlugin::MTK_FEATURE_AINR) {
          MY_LOGD("Special case for 1 frame AINR, do not bypass feature!");
        } else {
          byPassFeature = true;
        }
      }
      if (byPassFeature) {
        rInfer.clearFeature(featId);
        updateRemovedFeatureToMeta(rInfer.mpIMetadataHal.get(),
                                   pProvider->property().mFeatures,
                                   rInfer.mIsPhysical);
        updateRemovedFeatureToMeta(rInfer.mpIMetadataHal2.get(),
                                   pProvider->property().mFeatures,
                                   rInfer.mIsPhysical);
        return CAP_OK;
      }
    }

    // slave no need multiframe feature
    updateRemovedFeatureToMeta(rInfer.mpIMetadataHal2.get(),
                               pProvider->property().mFeatures,
                               rInfer.mIsPhysical);

    const Selection& rSel = *pPopSel;
    // should issue AEE if popped selection is not equal to request
    MY_LOGD("Pop Selection C/I: %u/%d; Request C/I :%u/%d", rSel.mRequestCount,
            rSel.mRequestIndex, uRequestCount, uRequestIndex);

    // full size input
    auto evaluateIBufferFull = [&](
        const NSCam::NSPipelinePlugin::BufferSelection& bufferSel,
        const TypeID_T& rawTypeId,
        const TypeID_T& yuvTypeId,
        const char* bufferName = "") -> void {
      if (bufferSel.getRequired()) {
        if (bufferSel.isValid()) {
          CaptureFeatureInferenceData::SrcData src_0;

          // Directly select the first format, using lazy strategy
          MINT fmt = bufferSel.getFormats()[0];
          // Check either RAW-Domain or YUV-Domain
          if ((fmt & eImgFmt_RAW_START) == eImgFmt_RAW_START ||
              (fmt & eImgFmt_UFBC_START) == eImgFmt_UFBC_START) {
            src_0.mTypeId = rawTypeId;
            if (!rInfer.hasType(rawTypeId))
              isValid = MFALSE;
          } else {
            src_0.mTypeId = yuvTypeId;
            if (!rInfer.hasType(yuvTypeId))
              isValid = MFALSE;
          }

          if (isValid) {
            src_0.mSizeId = bufferSel.getSizes()[0];
            src_0.setFormat(fmt);
            src_0.addSupportFormats(bufferSel.getFormats());

            if (src_0.mSizeId == SID_SPECIFIED) {
              src_0.mSize = bufferSel.getSpecifiedSize();
            } else {
              if ((fmt & eImgFmt_RAW_START) == eImgFmt_RAW_START ||
                  (fmt & eImgFmt_UFBC_START) == eImgFmt_UFBC_START)
                src_0.mSize = rInfer.getSize(rawTypeId);
              else
                src_0.mSize = rInfer.getSize(yuvTypeId);
            }

            // alignment for MFNR
            bufferSel.getAlignment(src_0.mAlign);
            if (src_0.mAlign.w | src_0.mAlign.h)
              MY_LOGD("full buffer(%s): align(%d,%d) size(%dx%d)",
                  bufferName, src_0.mAlign.w, src_0.mAlign.h,
                  src_0.mSize.w, src_0.mSize.h);
          }

          rSrcData.emplace_back(std::move(src_0));
        } else {
          MY_LOGE("%s not valid", bufferName);
          isValid = MFALSE;
        }
      }
    };

    evaluateIBufferFull(rSel.mIBufferFull,
        TID_MAN_FULL_RAW, TID_MAN_FULL_YUV, "mIBufferFull");
    evaluateIBufferFull(rSel.mIBufferFullME,
        TID_MAN_FULL_RAW_ME, TID_MAN_FULL_YUV_ME, "mIBufferFullME");
    evaluateIBufferFull(rSel.mIBufferFullSE,
        TID_MAN_FULL_RAW_SE, TID_MAN_FULL_YUV_SE, "mIBufferFullSE");

    // specified size input
    if (isValid && rSel.mIBufferSpecified.getRequired()) {
      if (!rInfer.hasType(TID_MAN_SPEC_YUV))
        isValid = MFALSE;

      if (rSel.mIBufferSpecified.isValid()) {
        CaptureFeatureInferenceData::SrcData src_1;
        src_1.mTypeId = TID_MAN_SPEC_YUV;
        src_1.mSizeId = rSel.mIBufferSpecified.getSizes()[0];
        src_1.addSupportFormats(rSel.mIBufferSpecified.getFormats());
        if (src_1.mSizeId == SID_SPECIFIED) {
          src_1.mSize = rSel.mIBufferSpecified.getSpecifiedSize();
        } else if (src_1.mSizeId == SID_QUARTER) {
          MSize full = rInfer.getSize(TID_MAN_FULL_RAW);
          src_1.mSize = MSize(full.w / 2, full.h / 2);
        }

        // alignment for MFNR
        rSel.mIBufferSpecified.getAlignment(src_1.mAlign);
        if (src_1.mAlign.w | src_1.mAlign.h)
          MY_LOGD("specified buffer: align(%d,%d) size(%dx%d)", src_1.mAlign.w,
                  src_1.mAlign.h, src_1.mSize.w, src_1.mSize.h);

        rSrcData.emplace_back(std::move(src_1));
      } else {
        MY_LOGE("mIBufferSpecified not valid");
        isValid = MFALSE;
      }
    }

    // CAP FULL FOV YUV
    if (isValid && rSel.mIBufferFullFovYUV.getRequired()) {
      if (rInfer.hasType(TID_MAN_CAP_YUV) == 0 &&
          !rSel.mIBufferFullFovYUV.getOptional()) {
        MY_LOGE("no TID_MAN_CAP_YUV");
        isValid = MFALSE;
      } else {
        CaptureFeatureInferenceData::SrcData src;
        src.mTypeId = TID_MAN_CAP_YUV;
        rSrcData.emplace_back(std::move(src));
      }
    }

    // CAMSV QBIN RAW
    if (isValid && rSel.mIBufferCamsvQBinRAW.getRequired()) {
      if (rInfer.hasType(TID_MAN_CAMSV_QBIN_RAW) == 0) {
        MY_LOGE("no TID_MAN_CAMSV_QBIN_RAW");
        isValid = MFALSE;
      } else {
        CaptureFeatureInferenceData::SrcData src;
        src.mTypeId = TID_MAN_CAMSV_QBIN_RAW;
        rSrcData.emplace_back(std::move(src));
      }
    }

    // resized raw or yuv by platform
    if (isValid && rSel.mIBufferResized.getRequired()) {
      if (rSel.mIBufferResized.isValid()) {
        // find the buffer format
        MBOOL needRawFmt = MFALSE;
        auto fmtVec = rSel.mIBufferResized.getFormats();
        if (isHalRawFormat((EImageFormat)fmtVec[0]))
          needRawFmt = MTRUE;
        else
          needRawFmt = MFALSE;

        if (needRawFmt && !rInfer.hasType(TID_MAN_RSZ_RAW)) {
          MY_LOGE(
              "mIBufferResized does not support TID_MAN_RSZ_RAW in this "
              "platform.");
          isValid = MFALSE;
        } else if (!needRawFmt && (!rInfer.hasType(TID_MAN_RSZ_YUV))) {
          MY_LOGE("mIBufferResized does not support"
                  "TID_MAN_RSZ_YUV in this platform.");
          isValid = MFALSE;
        } else {
          CaptureFeatureInferenceData::SrcData src_3;
          if (needRawFmt)
            src_3.mTypeId = TID_MAN_RSZ_RAW;
          else
            src_3.mTypeId = TID_MAN_RSZ_YUV;

          src_3.mSizeId = rSel.mIBufferResized.getSizes()[0];
          src_3.addSupportFormats(rSel.mIBufferResized.getFormats());
          if (src_3.mSizeId == SID_SPECIFIED)
            src_3.mSize = rSel.mIBufferResized.getSpecifiedSize();

          rSel.mIBufferResized.getAlignment(src_3.mAlign);
          if (src_3.mAlign.w | src_3.mAlign.h)
            MY_LOGD("resize buffer: align(%d,%d) size(%dx%d)", src_3.mAlign.w,
                    src_3.mAlign.h, src_3.mSize.w, src_3.mSize.h);
          rSrcData.emplace_back(std::move(src_3));
        }
      } else {
        MY_LOGE("mIBufferResized not valid");
        isValid = MFALSE;
      }
    }
    // TNCS
    if (isValid && rSel.mIBufferTNCS.getRequired()) {
      if (!rInfer.hasType(TID_MAN_TNCS)) {
        MY_LOGE("no TNCS type, not valid");
        isValid = MFALSE;
      }
      CaptureFeatureInferenceData::SrcData src;
      src.mTypeId = TID_MAN_TNCS;
      rSrcData.emplace_back(std::move(src));
    }
    // face data
    const MultiFramePlugin::Property& rProperty = pProvider->property();
    if (rProperty.mFaceData == NSPipelinePlugin::eFD_Current) {
      CaptureFeatureInferenceData::SrcData src_1;
      src_1.mTypeId = TID_MAN_FD;
      src_1.mSizeId = NULL_SIZE;
      rInfer.markFaceData(NSPipelinePlugin::eFD_Current);
    } else if (rProperty.mFaceData == NSPipelinePlugin::eFD_Cache) {
      rInfer.markFaceData(NSPipelinePlugin::eFD_Cache);
    } else if (rProperty.mFaceData == NSPipelinePlugin::eFD_None) {
      rInfer.markFaceData(NSPipelinePlugin::eFD_None);
    } else {
      MY_LOGW("Unknow faceDateType: %s",
              rInfer.mFaceDateType.to_string().c_str());
    }

    // full size output
    auto evaluateOBufferFull = [&](
        const NSCam::NSPipelinePlugin::BufferSelection& bufferSel,
        const TypeID_T& rawTypeId,
        const TypeID_T& yuvTypeId,
        const char* bufferName = "") -> void {
      if (isValid && bufferSel.getRequired()) {
        if (bufferSel.isValid()) {
          CaptureFeatureInferenceData::DstData dst_0;
          dst_0.mSizeId = bufferSel.getSizes()[0];
          dst_0.addSupportFormats(bufferSel.getFormats());
          if ((dst_0.getFormat() & eImgFmt_RAW_START) == eImgFmt_RAW_START ||
              (dst_0.getFormat() & eImgFmt_UFBC_START) == eImgFmt_UFBC_START) {
            dst_0.mSize = rInfer.getSize(rawTypeId);
            dst_0.mTypeId = rawTypeId;
          } else {
            dst_0.mSize = rInfer.getSize(yuvTypeId);
            dst_0.mTypeId = yuvTypeId;
          }

          bufferSel.getAlignment(dst_0.mAlign);
          if (dst_0.mAlign.w | dst_0.mAlign.h) {
            MY_LOGD("%s: align(%d, %d) size(%d, %d)",
                bufferName, dst_0.mAlign.w, dst_0.mAlign.h,
                dst_0.mSize.w, dst_0.mSize.h);
          }

          rDstData.emplace_back(std::move(dst_0));
        } else {
          MY_LOGE("%s not valid", bufferName);
          isValid = MFALSE;
        }
      }
    };

    evaluateOBufferFull(rSel.mOBufferFull,
        TID_MAN_FULL_RAW, TID_MAN_FULL_YUV, "mOBufferFull");
    evaluateOBufferFull(rSel.mOBufferFullME,
        TID_MAN_FULL_RAW_ME, TID_MAN_FULL_YUV_ME, "mOBufferFullME");
    evaluateOBufferFull(rSel.mOBufferFullSE,
        TID_MAN_FULL_RAW_SE, TID_MAN_FULL_YUV_SE, "mOBufferFullSE");

    // can support most 2 outputs by feature nodes
    if (rInfer.canOutputByFeatureNode()) {
      // can support jpeg + thumbnail output
      if (isValid && rSel.mOBufferThumbnail.getRequired()) {
        if (rInfer.hasThumbnail()) {
          CaptureFeatureInferenceData::DstData dst_1;
          dst_1.mTypeId = TID_THUMBNAIL;
          rDstData.emplace_back(std::move(dst_1));
        }
        if (rInfer.hasJpegOut()) {
          CaptureFeatureInferenceData::DstData dst_2;
          dst_2.mTypeId = TID_JPEG;
          rDstData.emplace_back(std::move(dst_2));
        } else {
          CaptureFeatureInferenceData::DstData dst_1;
          dst_1.mTypeId = TID_MAN_CROP1_YUV;
          rDstData.emplace_back(std::move(dst_1));
        }
      }
      // can support two yuv output
      if (isValid && rSel.mOBufferFull2.getRequired()) {
        if (rInfer.hasJpegOut()) {
          CaptureFeatureInferenceData::DstData dst_3;
          dst_3.mTypeId = TID_MAN_CROP1_YUV;
          rDstData.emplace_back(std::move(dst_3));
        } else {
          CaptureFeatureInferenceData::DstData dst_2;
          dst_2.mTypeId = TID_MAN_CROP2_YUV;
          rDstData.emplace_back(std::move(dst_2));
        }
      }
      // can support semantic output
      if (isValid && rSel.mOBufferSemanticMap.getRequired()) {
        CaptureFeatureInferenceData::DstData dst_4;
        dst_4.mTypeId = TID_AISEG_MAP_YUV;
        rDstData.emplace_back(std::move(dst_4));
      }
    }

    if (isValid) {
      const MultiFramePlugin::Property& rProperty = pProvider->property();
      rInfer.markThumbnailTiming(rProperty.mThumbnailTiming);
      rInfer.setThumbnailDelay(rProperty.mThumbnailDelay);

      if (rSel.mIMetadataDynamic.getRequired())
        rMetadatas.push_back(MID_MAN_IN_P1_DYNAMIC);

      if (rSel.mIMetadataApp.getRequired())
        rMetadatas.push_back(MID_MAN_IN_APP);

      if (rSel.mIMetadataHal.getRequired())
        rMetadatas.push_back(MID_MAN_IN_HAL);

      if (uRequestIndex == 0 && rSel.mOMetadataApp.getRequired())
        rMetadatas.push_back(MID_MAN_OUT_APP);

      if (uRequestIndex == 0 && rSel.mOMetadataHal.getRequired())
        rMetadatas.push_back(MID_MAN_OUT_HAL);
    }

    if (isValid) {
      isEvaluated = MTRUE;
      rFeatures.push_back(featId);
      if (!rInfer.addNodeIO(nodeId, rSrcData, rDstData, rMetadatas, rFeatures,
                            MTRUE)) {
        status = CAP_BAD_VALUE;
      }
    } else {
      MY_LOGW("%s has an invalid evaluation: %s", NodeID2Name(nodeId),
              FeatID2Name(featId));
    }
  }

  return status;
}

std::string MultiFrameNode::getStatus(std::string& strDispatch) {
  std::lock_guard<std::mutex> _l(mPairLock);
  std::ostringstream oss;
  if (mRequestPairs.size() > 0) {
    const MultiFramePlugin::Property& rProperty =
        mRequestPairs[0].mpPlgProvider->property();
    oss << "(name:" << rProperty.mName << "/algo:" << std::hex << std::showbase
        << rProperty.mFeatures << ")";
    if (strDispatch.size() == 0) {
      strDispatch += " NOT Finish Provider: ";
    }
  }
  return oss.str();
}

}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
