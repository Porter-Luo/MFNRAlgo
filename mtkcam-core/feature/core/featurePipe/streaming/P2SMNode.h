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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_P2SMNODE_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_P2SMNODE_H_

#include <unordered_map>
#include <memory>
#include <vector>
#include <utility>
#include <queue>
#include <map>

#include "StreamingFeatureNode.h"
#include "P2Group.h"
#include "ImgStreamBase.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class P2SMEnqueData : public WatchDogData {
 public:
  P2SMEnqueData() {}
  explicit P2SMEnqueData(const RequestPtr& request) : mRequest(request) {}

 public:
  RequestPtr mRequest;
  P2GRes mP2GRes;
  std::shared_ptr<WaitNotifyCB> mNotifyCB;
  P2G::DumpInfo mDumpInfo;
  unsigned mHwEnqPackCnt = 0;
  bool mIsLastPack = false;

  MUINT32 mRecordRunCount = 0;
  MUINT32 mDropCount = 0;
};

class P2SMNode : virtual public StreamingFeatureNode,
                public G_NodeBase,
                public ImgStreamBase<P2SMEnqueData> {
 public:
  using EnqueData = P2SMEnqueData;
  using IPQInfo_const = PPUtil::IPQInfo_const;

  class NextInfo {
   public:
      BasicImg mBasic;
      LazyImg mLazy;
  };

  class NextInfos {
   public:
    NextInfo mFull;  // use IMG3O
    HandleDataInfo mHandleDataInfo;
    std::vector<LazyImg> mNextLazys;
  };

  class InputInfo {
   public:
    MSize mP2Size;
    MRectF mWarpCrop;
    P2G::DomainTransform mP2Trans;
    SensorClipInfo mSensorClip;
  };

  class MainData {
   public:
    MainData() { mBatchData = P2G::IO::makeBatchData(); }

//    P2G::POD mP2GBasic;
//    IAdvPQCtrl mPQCtrl;
    MUINT32 mReqCount = 1;
    MBOOL mIsRecord = MFALSE;
    MUINT32 mTimestampCode = 1;
    MRectF mRecordCrop;
//    P2G::Feature mAddOn;

    P2G::IO::BatchData mBatchData;
//    std::vector<MSize> mDSDNSizes;
//    P2G::ILazy<DSDNInfo> mDSDNInfo;
    std::vector<MSize> mP2Sizes;
  };

  class SubData {
   public:
    SubData() {}
    SubData(const std::shared_ptr<MainData>& main,
            LazyImg P1_F0,
            LazyImg P1_F1,
            LazyImg P1_ME,
            LazyImg P1_STT,
            LazyImg P1_ME_PREV)
        : mMainData(main), mP1_F0(P1_F0), mP1_F1(P1_F1),
          mP1_ME(P1_ME), mP1_STT(P1_STT), mP1_ME_PREV(P1_ME_PREV) {}

   public:
    std::shared_ptr<MainData> mMainData;
    LazyImg mP1_F0 = NULL;
    LazyImg mP1_F1 = NULL;
    LazyImg mP1_ME = NULL;
    LazyImg mP1_STT = NULL;
    LazyImg mP1_ME_PREV = NULL;
  };

  class P2SMOuts {
   public:
    MRectF getRecordCrop() const {
      return (!mRecord.empty()) ?
             mRecord.front().mAttr.mOutAttr.mCrop : MRectF();
    }
   public:
    NextIOList mDisp;
    NextIOList mRecord;
    NextIOList mFD;
    NextIOList mExtra;
    NextIOList mRemain;
  };

 public:
  explicit P2SMNode(const char* name, GID gid);
  virtual ~P2SMNode();
  MVOID flush();
 public:
  virtual MBOOL onData(DataID id, const RequestPtr& request);
  virtual MBOOL onData(DataID id, const WarpData& warpData);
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

  // mk_todo: for smvr
  MBOOL processP2SM(uint32_t index);
  MVOID runP2(uint32_t index);

  NextInfos requestNextInfos(const RequestPtr& request,
                             IOReq& ioReq,
                             const P2GIn& p2gIn,
                             const InputInfo& inInfo,
                             IPQInfo_const pqInfo);
  MBOOL canShare(const RequestPtr& request, const NextIO& next) const;
  InputInfo extractInputInfo(const RequestPtr& request,
                             const P2GIn& p2gIn,
                             const WarpImgGroup& warpImgGroup) const;
  MVOID requestNextReq(const RequestPtr& request,
                              IOReq &ioReq,
                              ImgBuffer& fullBuffer,
                              ImgBuffer& nextBuffer,
                              const NextIO& nextReq);
  NextInfo prepareFull(const RequestPtr& request,
                       const P2GIn& p2gIn,
                       const InputInfo& inInfo,
                       const ImgBuffer& buffer,
                       IPQInfo_const pqInfo) const;
  NextInfo prepareNext(const RequestPtr& request,
                       const P2GIn& p2gIn,
                       const InputInfo& inInfo,
                       const ImgBuffer& buffer,
                       const NextIO& nextReq,
                       IPQInfo_const pqInfo) const;

  MBOOL prepareWarpmap(P2GIn& p2gIn, const WarpImgGroup& warpImgGroup);

  P2G::IO makeIO(const RequestPtr& request,
                 const P2GIn& p2gIn,
                 const InputInfo& inInfo,
                 const std::shared_ptr<MainData>& mainData,
                 P2SMOuts &smOuts,
                 IPQInfo_const pqInfo,
                 P2G::IO::LoopData& loopData,
                 MUINT32 index);

  MVOID prepareGroupIO(const RequestPtr& request,
                 const P2GIn& p2gIn,
                 const InputInfo& inInfo,
                 const std::shared_ptr<MainData>& mainData,
                 const NextInfos& nexts,
                 P2SMEnqueData &data,
                 P2SMOuts& smOuts,
                 IPQInfo_const pqInfo,
                 std::vector<P2G::IO>& groupIO);
  MBOOL prepareMainData(const RequestPtr& request,
                 const P2GIn &p2gIn,
                 const std::shared_ptr<MainData>& mainData,
                 P2SMEnqueData& data,
                 P2SMOuts& smOuts);
  MBOOL prepareDrop(const RequestPtr& request,
                 const P2GIn& p2gIn,
                 P2SMEnqueData& data,
                 const std::shared_ptr<MainData>& mainData,
                 const P2SMOuts &smOuts);
  MVOID prepareMainRun(const RequestPtr& request,
                 const P2GIn& p2gIn,
                 const InputInfo& inInfo,
                 const std::shared_ptr<MainData>& mainData,
                 const NextInfos& nexts,
                 P2SMOuts &smOuts,
                 IPQInfo_const pqInfo,
                 std::vector<P2G::IO>& groupIO);
  MVOID prepareRecordRun(const RequestPtr& request,
                 const P2GIn& p2gIn,
                 const InputInfo& inInfo,
                 const std::shared_ptr<MainData>& mainData,
                 P2SMEnqueData& data,
                 P2SMOuts &smOuts,
                 IPQInfo_const pqInfo,
                 std::vector<P2G::IO>& groupIO);
  MBOOL updateSMVRResult(const RequestPtr& request,
                 const P2SMEnqueData& data);
  P2G::IO makeIO(const RequestPtr& request,
                 const P2GIn& p2gIn,
                 const InputInfo& inInfo,
                 const std::shared_ptr<MainData>& mainData,
                 const P2SMOuts &smOuts,
                 IPQInfo_const pqInfo,
                 P2G::IO::LoopData& loopData,
                 MUINT32 index);
  MVOID getP2SMOuts(const RequestPtr& request,
                 IOReq& ioReq,
                 P2SMOuts &smOuts);
  MVOID fillMainOut(const RequestPtr& request,
                 const InputInfo& inInfo,
                 const NextInfos& nexts,
                 P2SMOuts &smOuts,
                 IPQInfo_const pqInfo,
                 P2G::IO::OutData& out) const;
  MVOID fillRecordOut(const RequestPtr& request,
                 const InputInfo& inInfo,
                 NextIO &io,
                 IPQInfo_const pqInfo,
                 P2G::IO::OutData& out) const;

  BasicImg refineFull(const RequestPtr& request,
                       const InputInfo& inInfo,
                       const NextInfo& fullInfo) const;

  MRectF applyTrans(const char* name,
                    const RequestPtr& request,
                    const P2G::DomainTransform tran,
                    const MRectF& origCrop,
                    const MSize& inSize) const;

  MVOID enqueFeatureStream(
        const std::shared_ptr<NSImgStream::ImgParams>& params,
        EnqueData& data);
  MVOID handleBypass(uint32_t index);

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
  std::shared_ptr<NSImgStream::IImgStream> mImgStream;
  std::queue<SubData> mSubQueue;
  P2G::IO::LoopData mMainLoopData;
  P2G::IO::LoopData mRecordLoopData;
  MBOOL mOneNodeMode = MTRUE;
  MBOOL mIsRecordGroup = MFALSE;
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_P2SMNODE_H_
