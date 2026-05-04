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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_STREAMINGFEATUREPIPE_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_STREAMINGFEATUREPIPE_H_

#include <list>
#include <memory>
#include <vector>
#include <set>

#include "featurePipe/core/include/CamPipe.h"
#include "featurePipe/core/include/IOUtil.h"
#include "mtkcam-core/feature/featurePipe/util/FeaturePipeDebugee.h"
#include "ImgBufferStore.h"
#include "StreamingFeatureNode.h"
#include "StreamingFeaturePipeUsage.h"
#include "NextIO.h"

// #include "DepthNode.h"
#include "EISNode.h"
#include "FrameControl.h"
#include "P2ANode.h"
#include "P2SMNode.h"
#include "G_MENode.h"
#include "G_DSNode.h"
#include "G_DIPNode.h"
#include "HelperNode.h"
#include "RootNode.h"
#include "TPINode.h"
#include "TPI_AsyncNode.h"
#include "TPI_DispNode.h"
#include "TPI_APPNode.h"
#include "VendorMDPNode.h"
#include "WarpNode.h"
#include "DepthNode.h"
#include "BokehNode.h"
#include "DepthPostNode.h"
#include "PQDIPTccso.h"

#include "P2Group.h"
#include "SFP_Topology.h"
#include "SyncCtrlMediator.h"
// #include "BokehNode.h"

#pragma push_macro("_implicit")
#define _implicit

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class StreamingFeaturePipe : public CamPipe<StreamingFeatureNode>,
                             public StreamingFeatureNode::Handler_T,
                             public IStreamingFeaturePipe {
 private:
  static constexpr ConnectionType SEQ = CONNECTION_SEQUENTIAL;
  class NODE_REF {
   public:
    NODE_REF() {}
    _implicit NODE_REF(StreamingFeatureNode* ptr) : mPtr(ptr) {}
    _implicit NODE_REF(StreamingFeatureNode& ref) : mPtr(&ref) {}
    explicit operator bool() const { return mPtr; }

   public:
    StreamingFeatureNode* mPtr = NULL;
  };

 public:
  StreamingFeaturePipe(MUINT32 sensorIndex, const UsageHint& usageHint);
  virtual ~StreamingFeaturePipe();

 public:
  // IStreamingFeaturePipe Members
  virtual void setSensorIndex(MUINT32 sensorIndex);
  virtual MVOID setExtraPipeUsageHint();
  virtual MBOOL init(const char* name = NULL);
  virtual MBOOL uninit(const char* name = NULL);
  virtual MBOOL enque(const std::shared_ptr<FeaturePipeParam>& param);
  virtual MVOID notifyFlush();
  virtual MBOOL flush();
  virtual MBOOL addMultiSensorID(MUINT32 sensorID);

 public:
  virtual MVOID sync();

 protected:
  typedef CamPipe<StreamingFeatureNode> PARENT_PIPE;
  virtual MBOOL onInit();
  virtual MVOID onUninit();

 protected:
  virtual MBOOL onData(DataID id, const RequestPtr& data);

 private:
  MBOOL earlyInit();
  MVOID lateUninit();
  MBOOL initTopology();
  MVOID checkPipeUsage();
  MVOID initSyncCtrl();
  MBOOL initNodes();
  MBOOL uninitNodes();
  MVOID initP2Group();
  MVOID uninitP2Group();
  MVOID initTPIGroup();
  MVOID uninitTPIGroup();

  MBOOL prepareDebugSetting();
  MBOOL prepareNodeSetting();
  MBOOL prepareNodeConnection();
  MBOOL conn(DataID sID, DataID dID, const NODE_REF& src, const NODE_REF& dst,
             ConnectionType conn = CONNECTION_DIRECT);
  MBOOL conn(DataID id, const NODE_REF& src, const NODE_REF& dst,
             ConnectionType conn = CONNECTION_DIRECT);
  MBOOL prepareIOCtrl();
  MBOOL prepareBuffer();
  MBOOL prepareSyncCtrl();
  MVOID prepareTPISessionInfo(TPI_SessionInfo& tpiSessionInfo);
  MVOID prepareTPIGroupBuffer();
  MVOID prepareFeatureRequest(const FeaturePipeParam& param);
  MVOID revertFeatureRequest(const FeaturePipeParam& param);
  MVOID prepareEISQControl(const FeaturePipeParam& param);
  MVOID printRequest(const RequestPtr& request, const char* prefix);
  MVOID printRequestTrace(const RequestPtr& request);
  MVOID printScenarioLog(const RequestPtr& request);
  MVOID prepareTPIReqInfo(RequestPtr& request);
  MVOID prepareIORequest(const RequestPtr& request);
  MVOID prepareSyncCtrlMap(const RequestPtr& request);
  IOReqInfo prepareIOReqInfo(const RequestPtr& request);
  IOStreamOutMap prepareStreamOutMap(const RequestPtr& request);
  MVOID fetchMetaAndBuffer(RequestPtr& request);
  MVOID parseSFPIn(RequestPtr& request);

  std::shared_ptr<IBufferPool> createEISImgPool(const char* name, MSize size,
    MBOOL scaledDisplay);
  std::shared_ptr<IBufferPool> createImgPool(const char* name,
                                             MSize size,
                                             EImageFormat fmt);
  std::shared_ptr<IBufferPool> createWarpOutputPool(const char* name,
    MSize size, const EImageFormat format);

  MVOID releaseNodeSetting();
  MVOID releaseSyncSetting();
  MVOID releaseIOCtrl();
  MVOID releaseBuffer();

  MVOID applyMaskOverride(const RequestPtr& request);
  MVOID applyVarMapOverride(const RequestPtr& request);

  MVOID initTccsoBuf(IOStreamOutMap& outMap);
  MVOID initTenBitVssBuf(IOStreamOutMap& outMap);

 private:
  typedef std::list<StreamingFeatureNode*> NODE_LIST;

 private:
  MUINT32 mForceOnMask;
  MUINT32 mForceOffMask;
  MUINT32 mSensorIndex;
  StreamingFeaturePipeUsage mPipeUsage;
  MUINT32 mCounter = 0;
  MUINT32 mRecordCounter;
  FPSCounter mDisplayFPSCounter;
  FPSCounter mFrameFPSCounter;

  MINT32 mDebugDump;
  MINT32 mDebugDumpCount;
  MBOOL mDebugDumpByRecordNo;
  MINT32 mDebugDumpScope;
  MUINT32 mDebugDumpGroupMask = 0;
  MBOOL mDebugTopology = MFALSE;
  MBOOL mDebugIOCtrl = MFALSE;
  MBOOL mDebugSyncCtrl = MFALSE;
  MBOOL mForceIMG3O;
  MBOOL mForceWarpPass;
  MUINT32 mForceGpuOut;
  MBOOL mForceGpuRGBA;
  MBOOL mUsePerFrameSetting;
  MBOOL mForcePrintIO;
  MBOOL mForcePrintTimer = MFALSE;
  MBOOL mEarlyInited;
  MBOOL mEnSyncCtrl;

  RootNode mRootNode;
  P2ANode mG_P2A;
  P2ANode mG_P2A_B;
  P2SMNode mG_P2SM;
  G_MENode mG_ME;
  G_MENode mG_ME_B;
  G_DSNode mG_DS;
  G_DSNode mG_DS_B;
  G_DIPNode mG_DIP;
  G_DIPNode mG_DIP_B;
  NullNode mP2SW;
  TPI_AsyncNode mAsync;
  TPI_DispNode mDisp;
  WarpNode mWarpP;
  WarpNode mWarpR;
  DepthNode mDepth;
  // DepthPostNode mDepthPost;
  // DepthPostNode mDepthPost_B;
  BokehNode mBokeh;
  // BokehNode mBokeh_B;


  EISNode mEIS;
  HelperNode mHelper;
  VendorMDPNode mVmdpP;
  VendorMDPNode mVmdpR;

  TPI_APPNode mAppP;
  TPI_APPNode mAppR;

  MUINT32 mTPICount = 0;
  MUINT32 mTPI2Count = 0;
  std::array<TPINode, MAX_TPI_COUNT> mTPIs;
  // for record path use
  std::array<TPINode, MAX_TPI_COUNT> mTPI2s;
  std::shared_ptr<IBufferPool> mDepthYuvOutPool;
  std::vector<TPINode*> mPreTPIs;

  std::shared_ptr<IBufferPool> mBokehOutPool;
  std::shared_ptr<IBufferPool> mEisFullImgPool;
  std::shared_ptr<IBufferPool> mEisScaledDisplayPool;
  std::shared_ptr<IBufferPool> mWarpOutputPool;
  std::shared_ptr<IBufferPool> mScaledWarpOutputPool;
  std::shared_ptr<IBufferPool> mTPIBufferPool;
  std::shared_ptr<IBufferPool> mPreTPIBufferPool;
  std::shared_ptr<IBufferPool> mTPIBufferPool_r;
  std::shared_ptr<IBufferPool> mTccsoBufferPool;
  std::shared_ptr<IBufferPool> mTenBitVssBufferPool;
  std::shared_ptr<IBufferPool> mTenBitThumbnailBufferPool;
  std::shared_ptr<SharedBufferPool> mPreTPISharedBufferPool;
  std::shared_ptr<SharedBufferPool> mTPISharedBufferPool;
  std::shared_ptr<SharedBufferPool> mTPISharedBufferPool_r;
  std::shared_ptr<SharedBufferPool> mWarpInSharedBufferPool;
  std::shared_ptr<SharedBufferPool> mEisScaleSharedPool;

  Topology mTopology;
  NODE_LIST mNodes;
  IOCtrl mIOCtrl;
  SyncCtrlMediator mSyncCtrlMediator;

  std::shared_ptr<NodeSignal> mNodeSignal;
  std::shared_ptr<FrameControl> mMSSSync;
  std::shared_ptr<FrameControl> mPMSSSync;
  std::shared_ptr<FrameControl> mMotionSync;
  std::shared_ptr<FrameControl> mP2L1Sync;

  P2Group mP2GroupA;
  P2Group mP2GroupB;
  TPIMgr* mTPIMgr = NULL;

  EISQControl mEISQControl;

  std::shared_ptr<FeaturePipeDebugee<StreamingFeaturePipe>> mFPDebugee;

  SyncHubPair mLastSync;
  P2G::LazySync mLastBokSync = nullptr;
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#pragma pop_macro("_implicit")
#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_STREAMINGFEATUREPIPE_H_
