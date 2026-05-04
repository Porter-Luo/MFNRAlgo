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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_P2ANODE_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_P2ANODE_H_

#include <unordered_map>
#include <memory>
#include <vector>
#include <utility>
#include <map>

#include "StreamingFeatureNode.h"
#include "P2Group.h"
#include "ImgStreamBase.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class P2AEnqueData : public WatchDogData {
 public:
  P2AEnqueData() {}
  explicit P2AEnqueData(const RequestPtr& request) : mRequest(request) {}

 public:
  RequestPtr mRequest;
  P2GRes mP2GRes;
  std::shared_ptr<WaitNotifyCB> mNotifyCB;
  P2G::LazySyncList mOnFrameDone;
  mutable Timer mTimer;
  unsigned mHwEnqPackCnt = 0;
  bool mIsLastPack = false;
};

class P2ANode : virtual public StreamingFeatureNode,
                public G_NodeBase,
                public ImgStreamBase<P2AEnqueData> {
 public:
  using EnqueData = P2AEnqueData;
  using IPQInfo_const = PPUtil::IPQInfo_const;
  using Fn = void();

  class BasicLazyPair {
   public:
      BasicImg mBasic;
      LazyImg mLazy;
  };

  class NextInfos {
   public:
    PathEngineDataInfo mPathEngineDataInfo;
    HandleDataInfo mHandleDataInfo;
  };

  class InputInfo {
   public:
    MSize mP2Size;
    MSize mInputSize;
    MRectF mWarpCrop;
    MRectF mWarpZoomRoi;
    P2G::DomainTransform mP2Trans;
    SensorClipInfo mSensorClip;
    MRectF mP1F0ZoomROI;
  };

 public:
  explicit P2ANode(const char* name, GID gid);
  virtual ~P2ANode();

 public:
  MVOID dumpAdditionalInfo(IPrinter &printer) const override;

 public:
  virtual MBOOL onData(DataID id, const RequestPtr& data);
  virtual MBOOL onData(DataID id, const WarpData& warpData);
  virtual MBOOL onData(DataID id, const ImgBufferData& depthData);
  virtual IODemand queryIODemand(const IOReqInfo& reqInfo,
                                 const IODemandHint& hint);
  virtual MBOOL queryHasHWAbility() const;
 protected:
  virtual MBOOL onInit();
  virtual MBOOL onUninit();
  virtual MBOOL onNodeStart();
  virtual MBOOL onNodeStop();
  virtual void processEnque(uint32_t index);

 protected:
  virtual MVOID onImgStreamBaseCB(
                const std::shared_ptr<const NSImgStream::ImgParams>& params,
                const EnqueData& request);

 private:
  MVOID initImgStream();
  MVOID uninitImgStream();
  MVOID handleResultData(const RequestPtr& request, const EnqueData& data);

  MBOOL processP2A(uint32_t index);
  MVOID runP2(uint32_t index);

  NextInfos requestNextInfos(const RequestPtr& request,
                             IOReq& ioReq,
                             const P2GIn& p2gIn,
                             const InputInfo& inInfo,
                             IPQInfo_const pqInfo,
                             BasicLazyPair& full,
                             MRectF& warpinCrop);
  MBOOL canShare(const RequestPtr& request, const NextIO& next) const;
  InputInfo extractInputInfo(const RequestPtr& request,
                             const P2GIn& p2gIn,
                             const WarpImgGroup& warpImgGroup) const;
  MVOID requestNextReq(const RequestPtr& request,
                       IOReq& ioReq,
                       ImgBuffer& fullBuffer,
                       ImgBuffer& nextBuffer,
                       const NextIO& nextReq);

  BasicLazyPair prepareFull(const RequestPtr& request,
                            const P2GIn& p2gIn,
                            const InputInfo& inInfo,
                            const ImgBuffer& buffer,
                            IPQInfo_const pqInfo) const;
  BasicLazyPair prepareNext(const RequestPtr& request,
                       const P2GIn& p2gIn,
                       const InputInfo& inInfo,
                       const ImgBuffer& buffer,
                       const NextIO& nextReq,
                       IPQInfo_const pqInfo,
                       MRectF& warpinCrop) const;
  MBOOL prepareWarpmap(P2GIn& p2gIn,
                       const WarpImgGroup& warpImgGroup);
  MBOOL prepareTPIWarpmap(const P2GIn& p2gIn,
                          WarpImgGroup& warpImgGroup);
  MBOOL prepareBlurmap(P2GIn& p2gIn, const ImgBuffer& depthImg);

  P2G::IO makeIO(const RequestPtr& request,
                 const P2GIn& p2gIn,
                 const InputInfo& inInfo,
                 IOReq& ioReq,
                 const NextInfos& nexts,
                 IPQInfo_const pqInfo,
                 std::vector<LazyImg>& appTPIOut,
                 const WarpImgGroup& warpImgGroup,
                 const LazyImg& fullLazy);
  MVOID fillOut(const RequestPtr& request,
                const InputInfo& inInfo,
                const NextInfos& nexts,
                IOReq& ioReq,
                IPQInfo_const PQInfo,
                P2G::IO::OutData& out,
                std::vector<LazyImg>& appTPIOut,
                const LazyImg& fullLazy) const;

  BasicImg refineFull(const RequestPtr& request,
                       const InputInfo& inInfo,
                       const BasicLazyPair& fullInfo) const;

  BasicImg extractOut(std::vector<LazyImg>& ioOut,
                      const PPUtil::OutType& type) const;

  MVOID prepareTccso(LazyImg& img, NextIO& list) const;

  MVOID prepareTPIAPPImg(P2GOut& out, P2G::IO& io,
                         std::vector<LazyImg>& appTPIOut) const;

  MRectF applyTrans(const char* name,
                    const RequestPtr& request,
                    const P2G::DomainTransform& tran,
                    const MRectF& origCrop,
                    const MSize& inSize) const;

  MVOID enqueFeatureStream(
        const std::shared_ptr<NSImgStream::ImgParams>& params,
        EnqueData& data);
  MVOID handleBypass(uint32_t index);

  MVOID categorizeLazyImgs(PathEngineDataInfo& peData,
                            const NextIO& nextIO,
                            const LazyImg& lazy) const;

  MRectF calcLoselessCrop(const RequestPtr& request,
                          const MSize& srcSize,
                          const MSize& dstSize,
                          const P2G::DomainTransform& tran) const;
  MRectF roiSizeToCrop(const MRectF& roiCrop,
                       const MSizeF& outSize) const;
  void updateEISCache(const RequestPtr& request,
    const InputInfo& inInfo,
    const WarpImgGroup& warpImgGroup);
  MVOID freeWarpmap(P2GIn& p2gIn);
  MVOID freeBlurmap(P2GIn& p2gIn);

 private:
  void initReqRefCnt(uint32_t requestNo);
  uint32_t incReqRefCnt(uint32_t requestNo);
  uint32_t decReqRefCnt(uint32_t requestNo);

  std::mutex mLock;
  std::map<uint32_t, uint32_t> mReqRefCntMap;

 private:
  class WorkingData {
   public:
    WorkingData() {}

   public:
    EnqueData mEnqueData;
    P2G::RunCtrl mRunCtrl;
  };
  MVOID setWorkingData(uint32_t index);

 private:
  PPUtil::UserID mUser;
  DataQueue<RequestPtr> mRequests;
  DataQueue<WarpData> mWarpDatas;
  DataQueue<WorkingData> mWorkingDatas;
  DataQueue<ImgBufferData> mDepthDatas;
  std::shared_ptr<NSImgStream::IImgStream> mImgStream;
  P2G::IO::LoopData mLoopData;
  MBOOL mOneNodeMode = MTRUE;
  MBOOL mIsRecordGroup = MFALSE;
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_P2ANODE_H_
