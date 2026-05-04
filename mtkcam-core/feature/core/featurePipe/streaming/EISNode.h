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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_EISNODE_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_EISNODE_H_

#include <deque>
#include <queue>
#include <map>
#include <memory>
#include <vector>

#include "NullNode.h"
#include "StreamingFeatureNode.h"
#include "featurePipe/core/include/JpegEncodeThread.h"
#include "mtkcam-core/feature/featurePipe/CapturePerfCtrler.h"

#if SUPPORT_EIS

class EisHal;
class EisHalMgr;
#define FLUSH_BATCH_NUM 5

using CapturePerfCtrler =
    NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CapturePerfCtrler;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class EISQData {
 public:
  EISQData() : mRequest(NULL) {}

  EISQData(const RequestPtr& request,
           const EIS_HAL_CONFIG_DATA& config,
           const MRectF& warpCrop)
      : mRequest(request), mConfig(config), mWarpCrop(warpCrop) {}

  MVOID setAlg(EISAlgMode mode, MINT32 counter) {
    mAlgMode = mode;
    mAlgCounter = counter;
  }

  MINT32 getReqNo() const {
    return (mRequest == NULL) ? -1 : mRequest->mRequestNo;
  }

  RequestPtr mRequest;
  EIS_HAL_CONFIG_DATA mConfig;
  MRectF mWarpCrop;
  EISAlgMode mAlgMode = EISALG_QUEUE_NONE;
  MINT32 mAlgCounter = 0;
  MBOOL pushOnly = MFALSE;
};

class EISNode : public StreamingFeatureNode {
 public:
  enum WarpFlag {
    WARP_PREVIEW = 0x1,
    WARP_RECORD = 0x10,
    WARP_TWIN = WARP_PREVIEW | WARP_RECORD,
  };
  struct FlushInfo {
    FlushInfo(MBOOL calcEIS_, MBOOL isFlush_,
        MUINT32 flushBatchNum_ = 0,
        MINT64 flushFrameTs_ = 0,
        MINT64 flushExpTime_ = 0,
        MINT64 flushLongExp_ = 0)
      : calcEIS(calcEIS_),
        isFlush(isFlush_),
        flushBatchNum(flushBatchNum_),
        flushFrameTs(flushFrameTs_),
        flushExpTime(flushExpTime_),
        flushLongExp(flushLongExp_) {}
    MBOOL calcEIS = false;
    MBOOL isFlush = false;
    MUINT32 flushBatchNum = FLUSH_BATCH_NUM;
    MINT64 flushFrameTs = 0;
    MINT64 flushExpTime = 0;
    MINT64 flushLongExp = 0;
  };
  struct EISIOSize {
    MSize inF0;
    MSize inF1;
    MSize inME;
    MSize inExtF0;
    MSize inExtF1;
    MSize inMaxStream;
    MRectF outF0;
    MRectF outF1;
    MRectF outME;
    MRectF outExtF0;
    MRectF outExtF1;
    MRectF outMaxStream;
  };

  struct EisPplData {
    MBOOL expNumValid = MFALSE;
    MINT32 expNum = 0;
    MBOOL hdrHalModeValid = MFALSE;
    MINT32 hdrHalMode = 0;

    // Out
    MINT32 staggerExpNum = 0;
    MINT64 eisTs = 0;
    MINT64 rst = 0;
    MINT32 expTime = 0;
    MINT32 longExpTime = 0;
    MINT32 iso = 0;
    EIS_AF_DATA afData;
    MSize sensorSize;
    MUINT32 sensorMode = 0;
  };
  explicit EISNode(const char* name);
  virtual ~EISNode();

 public:
  virtual MBOOL onData(DataID id, const RequestPtr& data);
  virtual MBOOL onData(DataID id, const WarpInCropData& data);
  void onFlush();  // only called by SFP flush, no inheritance
  virtual MBOOL onData(DataID id, const SatToEisData& data);

 protected:
  virtual MBOOL onInit();
  virtual MBOOL onUninit();
  virtual MBOOL onNodeStart();
  virtual MBOOL onNodeStop();
  virtual void processEnque(uint32_t index);
  void _processEnque(uint32_t index);
  void _onFlush();

 private:
  MBOOL initEIS();
  MVOID uninitEIS();
  MVOID prepareWarpmapPool();
  MBOOL prepareEIS(const RequestPtr& request,
                   const EISIn& eisIn,
                   EIS_HAL_CONFIG_DATA& config,
                   const WarpInCrop& warpInCrop,
                   const SatToEisParam& satToEisData);
  MVOID extractConfig(const RequestPtr& request,
                      const EisPplData& pplData,
                      const EISIn& eisIn,
                      EIS_HAL_CONFIG_DATA& config,
                      const WarpInCrop& warpInCrop,
                      const SatToEisParam& satToEisData);
  MBOOL prepareEISPplData(EisPplData& pplData,
                          const EISIn& eisIn,
                          const RequestPtr& request);
  MBOOL applyConfig(const RequestPtr& request, EIS_HAL_CONFIG_DATA& config);

  MVOID processEIS(const RequestPtr& request, const EISIn& eisIn,
                        const WarpInCrop& warpInCrop,
                        const SatToEisParam& satToEisData);
  MBOOL processEIS30(const RequestPtr& request,
                     EIS_HAL_CONFIG_DATA& config,
                     const EISIn& eisIn,
                     FlushInfo flushInfo);

  MVOID prepareFSC(const RequestPtr& request,
                   const IMetadata* halIn,
                   FSC_PACKAGE& fscCfg);

  EISQData decideQData(const RequestPtr& request,
                       const EIS_HAL_CONFIG_DATA& config,
                       const MBOOL calcEIS,
                       const MBOOL needFlush);
  MVOID configAdvEISConfig(const EISQData& qData,
                           const CameraMVGroup& mvGroup,
                           EIS_HAL_CONFIG_DATA& config);

  MSizeF getDomainOffset(const RequestPtr& request);

  MBOOL handleWarpResult(const RequestPtr& request,
                         const WarpImgGroup& warpImgGroup,
                         const StreamingFeatureDataID toWarpDataID,
                         const EISIn& eisIn);
  MVOID handleQDataWarpResult(const RequestPtr request,
                              const EISIn& eisIn,
                              const ImgBuffer& recordWarp,
                              const ImgBuffer& displayWarp,
                              const EISQData& qData,
                              const MBOOL isFlush,
                              CameraMVGroup mvGroup,
                              const WarpFlag warpFlag,
                              const EIS_HAL_CONFIG_DATA& eisConfig);
  MVOID handleEISIn(const RequestPtr& request, EISIn& eisIn);
  MRectF twoByteAlign(const MRectF crop);
  MVOID sourceDump(const RequestPtr& request, const EISIn& eisIn,
    const StreamingFeatureDataID toWarpDataID);
  MBOOL prepareFlushMap(const FlushInfo& info, const EISQData& qData,
    EIS_HAL_CONFIG_DATA& cfgData, EIS_FLUSH_DATA& flushData);
  MBOOL needFlushAll(const RequestPtr& request);
  MVOID flushDummy(const EISIn& eisIn, CameraMVGroup mvGroup);
  MVOID flushAllProcess(const EISIn& eisIn, const WarpInCrop& warpInCrop,
    const MUINT32 batchNum, const RequestPtr& currentReq,
    const SatToEisParam& satToEisData);
  MVOID calcEISCropRect(const EISIn& eisIn, const EIS_HAL_CONFIG_DATA& config);
  MVOID setClipInfo(const ImgBuffer& warpmap, ClipInfo& clip);
  MBOOL scalePreviewWMap(const RequestPtr& request, MBOOL isInline,
                         ImgBuffer& scaledWMap, WarpImg& warpImg,
                         const EIS_HAL_CONFIG_DATA& eisConfig);
  MBOOL createCameraMVBuf();

 private:
  // DataQueue<EISInData> mEISDatas;
  DataQueue<RequestPtr> mRequestData;
  DataQueue<WarpInCropData> mWarpInCrops;
  DataQueue<RequestPtr> mRequests;  // FIXME: root->EIS
  DataQueue<SatToEisData> mSatToEisData;
  std::shared_ptr<FatImageBufferPool> mF0WMapPool = NULL;
  std::shared_ptr<FatImageBufferPool> mScaleF0WMapPool = NULL;
  std::shared_ptr<FatImageBufferPool> mExtF0WMapPool = NULL;
  std::shared_ptr<FatImageBufferPool> mRefWMapPool = NULL;
  std::shared_ptr<FatImageBufferPool> mCameraMVBufPool = NULL;
  std::shared_ptr<JpegEncodeThread> mJpegEncodeThread = NULL;
  std::queue<ImgBuffer> mFlushMapQueue;
  std::queue<ImgBuffer> mDummyMapQueue;
  ImgBuffer mPrvRecMap = NULL;
  ImgBuffer mPrvDispMap = NULL;
  ImgBuffer mRefWarpMap = NULL;
  MUINT32 mWMapPoolSize = 0;
  MUINT32 mFlushBatch = 0;

  // EisHal* mpEisHal;
  std::shared_ptr<EisHalMgr> mEisHalMgr = NULL;
  MSize mWarpGridSize;
  MSize mWarpStrideSize;
  MSize mMaxStreamSize;
  EIS_HAL_CONFIG_DATA mEISHalCfgData;

  FSC_INFO mFSCInfo;

  std::deque<EISQData> mQueue;
  MBOOL mInFlush = MFALSE;
  NSCam::EIS::EisInfo mEisInfo;
  MRect mCachedPrvCrop;
  MRect mCachedRecCrop;
  MSizeF mDynPrvRatio;
  MSizeF mDynRecRatio;
  std::shared_ptr<CapturePerfCtrler> mPerfCtrler = NULL;

  // for source dump
  MINT64 mSourceDumpTs = 0;
  MUINT32 mStreamOrder = 1;  // increase streamOrder by 1 when switching camera
  MUINT32 mSourceDump = 0;
  MUINT32 mDumpIdx = 0;
  MBOOL mEnableDump = MFALSE;
  MBOOL mEISQuickDump = MFALSE;
  MBOOL mDumpFileCreated = false;

  MUINT32 mRefCount = 0;
  std::map<MUINT32, MUINT32> mDynRefCnt;
  std::queue<MUINT32> mSwitchFlushID;
  MUINT32 mLogCount = 0;
  MBOOL mFlushDone = MFALSE;
  MUINT32 mQueueFrameLeft = 0;
  MUINT32 mRecordNo = 0;
  MUINT32 mCurSensorId = 0;
  MUINT32 mWarpoutW = 0;
  MUINT32 mWarpoutH = 0;
  MUINT32 mEisDumpMode = 0;
  MSize mMaxBufSize;
  MINT32 mCamMVColumns = 0;  // 32
  MINT32 mCamMVRows = 0;  // 18 or 24
  MBOOL mInlineEIS = MTRUE;
  MBOOL mScaleNonInline = MFALSE;
  MBOOL mSepPrevRec = MFALSE;
  MBOOL mFlushAfterQueue = MFALSE;
  MBOOL mIsSAT = MFALSE;
  MFLOAT mStaticWidthRatio = 0;
  MFLOAT mStaticHeightRatio = 0;
  EISIOSize mEISIOSize;
  EISQ_ACTION mLastAction = EISQ_ACTION_NO;
  EISQ_ACTION mCurrAction = EISQ_ACTION_NO;
  MUINT32 mFusionBaseFrame = 0;
  std::deque<MUINT32> mCamIdQueue;
  std::vector<uint32_t> mActiveCameras;
  SAT_TO_EIS__INIT_PARAMS mSatEisInitParam;
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#else

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
typedef NullNode EISNode;
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // SUPPORT_EIS

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_EISNODE_H_
