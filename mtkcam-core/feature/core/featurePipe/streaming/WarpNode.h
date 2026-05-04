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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_WARPNODE_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_WARPNODE_H_

#include <memory>
#include <vector>
#include <deque>

#include "p2g/p2gMgr/IP2GMgr.h"
#include "mtkcam-interfaces/utils/odt/IOnDeviceTuning.h"
#include "featurePipe/core/include/JpegEncodeThread.h"
#include "MtkHeader.h"
#include "StreamingFeatureNode.h"
#include "WarpStreamBase.h"
#include "mtkcam-interfaces/utils/ndd/INdd.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class WarpEnqueData : public WatchDogData {
 public:
  RequestPtr mRequest;
  ImgBuffer mSrc;
  ImgBuffer mDst;
  ImgBuffer mWarp;
  WarpImg mWarpMap;
  TPIAPPRes mTpiAppRes;
  MBOOL mNeedDump = MFALSE;
};

/* For Queue record info used */
class WarpSrcInfo {
 public:
  MUINT32 mID = 0;
  MBOOL mValid = MFALSE;
  MBOOL mNeedWarp = MFALSE;
  BasicImg mInput;
  MRectF mCrop;
  Feature::P2Util::P2Pack mP2Pack;
};

class WarpDstInfo {
 public:
  MUINT32 mID = 0;
  MBOOL mNeedTempOut = MFALSE;
};

class WarpNode : public virtual StreamingFeatureNode,
                 public virtual WarpStreamBase<WarpEnqueData>,
                 public ISyncCtrlObserver {
 public:
  WarpNode(const char* name, SFN_HINT typeHint, MUINT32 poolID);
  virtual ~WarpNode();

  MVOID setInputBufferPool(const std::shared_ptr<SharedBufferPool>& pool);
  MVOID setOutputBufferPool(const std::shared_ptr<IBufferPool>& pool);
  MVOID clearTSQ();

 public:
  virtual MBOOL onData(DataID id, const BasicImgData& data);
  virtual MBOOL onData(DataID id, const DualBasicImgData& data);
  virtual MBOOL onData(DataID id, const WarpData& warpData);
  virtual MBOOL onData(DataID id, const VMDPReqData& data);
  virtual IODemand queryIODemand(const IOReqInfo& reqInfo,
                                 const IODemandHint& hint);
  virtual MBOOL queryHasHWAbility() const;
  MVOID setSyncCtrlWait(const std::shared_ptr<ISyncCtrl>& syncCtrl);
  MVOID setSyncCtrlSignal(const std::shared_ptr<ISyncCtrl>& syncCtrl);

 public:
  MVOID syncCtrlUpdate();

 protected:
  virtual MBOOL onInit();
  virtual MBOOL onUninit();
  virtual MBOOL onNodeStart();
  virtual MBOOL onNodeStop();
  virtual void processEnque(uint32_t index);
  void _processEnque(uint32_t index);

 private:
  MVOID setTimerIndex();
  SFN_TYPE::SFN_VALUE getSFNType();
  MVOID tryAllocateExtraInBuffer();
  MVOID processEISDump(const RequestPtr& request,
                      const WarpParam& param,
                      const WarpSrcInfo& srcInfo);
  MVOID fillNextIO(const IOReqInfo& reqInfo,
                   IODemand& demand,
                   const unsigned& poolID = 0);
  MVOID prepareNDDData(const RequestPtr& request,
                       const MUINT32& sensorId,
                       WarpParam& param);
  MBOOL processWarp(const RequestPtr& request,
                    const WarpImg& warpMap,
                    const WarpSrcInfo& srcInfo,
                    MUINT32 cycleMs,
                    MUINT32 scenarioFPS,
                    MBOOL flush,
                    ImgBuffer refPrvMap);
  MBOOL updateBufferOwner(const BasicImg& img);
  ImgBuffer prepareOutBuffer(const RequestPtr& request, WarpParam& param);
  MBOOL needTempOutBuffer(const RequestPtr& request);
  // MVOID applyDZ(const RequestPtr &request, WarpParam &param);
  MVOID enqueWarpStream(const std::shared_ptr<WarpParam>& param,
                        const WarpEnqueData& data);
  virtual MVOID onWarpStreamBaseCB(
                              const std::shared_ptr<const WarpParam>& param,
                              const WarpEnqueData& data);
  MVOID handleResultData(const RequestPtr& request,
                         const TPIAPPRes& tpiAppRes);
  MVOID dump(const WarpEnqueData& data,
             const MDPWrapper::PPIO_OUTPUT_ARRAY& out,
             MBOOL isPreview) const;
  MVOID dumpAdditionalInfo(IPrinter &printer) const override;
  MVOID processNDD(const std::shared_ptr<const WarpParam>& param,
    const WarpImg& warpMap);
  MVOID dumpNDD(const TuningUtils::eModule module, mcam::IImageBuffer* buffer,
    TuningUtils::NddData& nddData);

  ImgBuffer prepareOutBuffer(const WarpSrcInfo& src,
                             const WarpDstInfo& dst,
                             const MSizeF& warpOutSize);
  WarpSrcInfo extractSrc(const RequestPtr& request, const BasicImg& inputImg);
  WarpDstInfo prepareDst(const RequestPtr& request);
  WarpParam prepareWarpParam(const RequestPtr& request,
                             const WarpSrcInfo& src,
                             WarpDstInfo& dst,
                             const WarpImg& warpMap,
                             WarpEnqueData& data,
                             MUINT32 cycleMs,
                             MUINT32 scenarioFPS,
                             MBOOL bypass = MFALSE);
  MDPWrapper::PPIO_OUTPUT_ARRAY prepareMDPParam(
      const RequestPtr& request,
      const WarpSrcInfo& src,
      const WarpDstInfo& dst,
      const WarpImg& warpMap,
      WarpEnqueData& data,
      const P2G::DomainTransform& transform,
      MRectF& outDisplayCrop);

  MRectF refineMDPCrop(const MRectF& crop,
                       const MSizeF& warpOutSize,
                       const RequestPtr& request);

  static MSize toWarpOutSize(const MSizeF& inSize);
  MUINT32 getMaxCycleTimeMs(const RequestPtr& request);

  void prepareTccso(PPIO& ppio, NextIOList& list);
  void prepareTccso(PPIO& ppio, NextIO& io);
  void prepareTPIAPPImg(BasicImg& img, const PPIO& ppio);
  void updateEISCache(const RequestPtr& request, const WarpSrcInfo& src,
    const WarpParam& param, ImgBuffer refPrvMap);
  void errorHandleForDrop(const RequestPtr& request,
                          const WarpSrcInfo& srcInfo,
                          MUINT32 cycleMs,
                          MUINT32 scenarioFPS,
                          MBOOL flush);

 private:
  SFN_HINT mSFNHint = SFN_HINT::NONE;
  SFN_TYPE mSFNType;
  MUINT32 mPoolID = 0;
  MUINT32 mTimerIndex = 0;
  WarpStream* mWarpStream = NULL;
  DataQueue<BasicImgData> mInputImgDatas;
  DataQueue<WarpData> mWarpData;
  DataQueue<SyncCtrlData> mSyncCtrlDatas;
  std::shared_ptr<SharedBufferPool> mInputBufferPool;
  std::shared_ptr<IBufferPool> mOutputBufferPool;
  std::shared_ptr<JpegEncodeThread> mJpegEncodeThread;
  std::shared_ptr<TuningUtils::IOdtUtils> mOdt;

  FeaturePipeParam::MSG_TYPE mDoneMsg = FeaturePipeParam::MSG_INVALID;
  MUINT32 mExtraInBufferNeeded = 0;
  MUINT32 mForceExpectMS = 0;
  MUINT32 mEndTimeDecrease = 0;
  MBOOL mUseSharedInput = MFALSE;
  MBOOL mEnableNDD = MFALSE;
  MBOOL mNeedWarpoutBuf = MFALSE;
  // dump mode: record=0, preview=1, twin=2
  MUINT32 mEisDumpMode = 0;
  std::shared_ptr<IBufferPool> mDummyWarpMapPool = nullptr;
  std::shared_ptr<IBufferPool> mDummyImagePool = nullptr;
  ImgBuffer mDummyWmapBuffer = NULL;
  ImgBuffer mDummyImageBuffer = NULL;

  std::deque<WarpSrcInfo> mWarpSrcInfoQueue;
  const char* mLog = "";
  MUINT32 mFPSBase = 0;
  std::shared_ptr<ISyncCtrl> mSyncCtrlWait;
  std::shared_ptr<ISyncCtrl> mSyncCtrlSignal;
  MUINT32 mWaitFrame = 0;

  std::mutex mLock;
  std::vector<MUINT32> mPendingRequestNum;
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_WARPNODE_H_
