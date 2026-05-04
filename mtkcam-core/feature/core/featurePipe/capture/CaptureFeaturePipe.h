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

#ifndef FEATURE_CORE_FEATUREPIPE_CAPTURE_CAPTUREFEATUREPIPE_H_
#define FEATURE_CORE_FEATUREPIPE_CAPTURE_CAPTUREFEATUREPIPE_H_

#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <sstream>
#include <utility>
#include <vector>

#include "mtkcam-core/feature/featurePipe/ICaptureFeaturePipe.h"
#include "mtkcam-core/feature/AIColor/ICaptureAIColor.h"
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePlugin.h"
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h"
#include "mtkcam-interfaces/utils/debug/debug.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "featurePipe/core/include/CamPipe.h"
#include "featurePipe/core/include/CamNodeULog.h"
#include "CaptureFeatureNode.h"
#include "CaptureFeatureInference.h"
#include "buffer/CaptureBufferPool.h"
#include "nodes/RootNode.h"
#include "nodes/CustomNode.h"
#include "nodes/RAWNode.h"
#include "nodes/FDNode.h"
#include "nodes/FusionNode.h"
#include "nodes/MultiFrameNode.h"
#include "nodes/DepthNode.h"
#include "nodes/BokehNode.h"
#include "nodes/YUVNode.h"
#include "nodes/MDPNode.h"
// platform code
#if MTKCAM_OPT_ISP_VER == 76
#include "nodes/isp7sp/P2ANode.h"
#elif MTKCAM_OPT_ISP_VER == 75
#include "nodes/isp7s/P2ANode.h"
#else
#include "nodes/isp7/P2ANode.h"
#endif

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

class CaptureFeaturePipe : public virtual CamPipe<CaptureFeatureNode>,
                           public virtual CaptureFeatureNode::Handler_T,
                           public virtual ICaptureFeaturePipe,
                           public virtual CamNodeULogHandler {
  friend class ICaptureFeaturePipe;

 public:
  CaptureFeaturePipe(const UsageHint& usageHint,
                     const std::vector<MUINT32>& sensorList,
                     const CameraInfoMapT& cameraInfoMap);
  virtual ~CaptureFeaturePipe();

  struct MyDebuggee : public IDebuggee {
    static const char *mName;
    std::shared_ptr<IDebuggeeCookie> mCookie = nullptr;
    std::weak_ptr<CaptureFeaturePipe> mContext =
        std::weak_ptr<CaptureFeaturePipe>();

    explicit MyDebuggee(std::shared_ptr<CaptureFeaturePipe> p) : mContext(p) {}

    virtual ~MyDebuggee() {}
    virtual auto debuggeeName() const -> std::string { return mName; }
    virtual auto debug(IPrinter* printer,
                       const std::vector<std::string>& options) -> void;
  };

 public:
  virtual MVOID init();
  virtual MVOID uninit();
  virtual MERROR enque(std::shared_ptr<ICaptureFeatureRequest> request);
  virtual MVOID abort(std::shared_ptr<ICaptureFeatureRequest> request);
  virtual MVOID setCallback(std::shared_ptr<RequestCallback>);
  virtual MBOOL flush();
  virtual std::string getStatus();

  virtual std::shared_ptr<ICaptureFeatureRequest> acquireRequest();
  virtual MVOID releaseRequest(std::shared_ptr<ICaptureFeatureRequest> request);

  virtual MVOID dumpPlugin(IPrinter& printer);
  virtual MVOID dumpRequest(IPrinter& printer);

 protected:
  typedef CamPipe<CaptureFeatureNode> PARENT_PIPE;
  virtual MBOOL onInit();
  virtual MVOID onUninit();
  virtual MBOOL onData(DataID id, const RequestPtr&);

 private:
  MERROR prepareNodeSetting();
  MERROR prepareNodeConnection();
  MVOID releaseNodeSetting();

  MUINT32 mLogLevel;
  MBOOL mIsVSDOF;
  MBOOL mIsZoom;
  std::vector<MINT32> mSensorList;

  RootNode* mpRootNode;
  CustomNode* mpCustomNode;
  RAWNode* mpRAWNode;
  P2ANode* mpP2Node;
  FDNode* mpFDNode;
  DepthNode* mpDepthNode;
  BokehNode* mpBokehNode;
  FusionNode* mpFusionVsdofNode;
  FusionNode* mpFusionZoomNode;
  MultiFrameNode* mpMultiFrameNode;
  YUVNode* mpYUVNode;
  YUVNode* mpYUV2Node;
  MDPNode* mpMDPNode;

  mutable std::mutex mRequestLock;
  std::vector<RequestPtr> mRunningRequests;
  std::shared_ptr<CropCalculator> mpCropCalculator;
  std::shared_ptr<CaptureBufferPool> mpBufferPool;
  ICaptureFeaturePipe::UsageHint mUsageHint;
  std::shared_ptr<CaptureTaskQueue> mpTaskQueue;

  typedef std::list<CaptureFeatureNode*> NODE_LIST;
  NODE_LIST mpNodes;

  std::shared_ptr<RequestCallback> mpCallback;
  CaptureFeatureInference mInference;

  std::shared_ptr<MyDebuggee> mDebuggee = nullptr;

  typedef std::pair<int, bool> Key;
  std::map<int, Key> requestHasBss;

  std::unique_ptr<CaptureAIColor::ICaptureAIColor::AIColorCookie>
    mAIColorCookie = nullptr;

  typedef std::list<std::shared_ptr<CaptureFeatureRequest>>
      FINISH_CROSS_REQUEST_LIST;
  mutable std::mutex mFinishRequestLock;
  FINISH_CROSS_REQUEST_LIST mFinishCrossRequests;
};

class PipeBufferHandle : public BufferHandle {
 public:
  PipeBufferHandle(std::shared_ptr<CaptureBufferPool> pBufferPool,
                   std::shared_ptr<CaptureTaskQueue> pTaskQueue,
                   const Format_T& format,
                   const MSize& size,
                   const MSize& align,
                   const mcam::Dataspace& colorspace);
  virtual ~PipeBufferHandle();

  virtual MERROR acquire(MINT usage = mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE |
                                      mcam::eBUFFER_USAGE_SW_READ_OFTEN);

  virtual mcam::IImageBuffer* native();
  virtual std::vector<mcam::IImageBuffer*> nativeMulti();
  virtual MBOOL isMulti();
  virtual MUINT32 getTransform();
  virtual MVOID release(MBOOL bStatus);
  virtual MVOID dump(std::ostream& os) const;

 private:
  std::future<void> mFuture;
  std::shared_ptr<IIBuffer> mpSmartBuffer;
  Format_T mFormat;
  MSize mSize;
  MSize mAlign;
  mcam::Dataspace mColorSpace;
};

}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_CAPTURE_CAPTUREFEATUREPIPE_H_
