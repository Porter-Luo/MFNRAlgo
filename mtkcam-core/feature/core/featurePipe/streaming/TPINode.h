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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_TPINODE_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_TPINODE_H_

#include <semaphore.h>
#include <queue>
#include <memory>
#include <map>

#include "StreamingFeatureNode.h"


using std::queue;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class TPINode : public StreamingFeatureNode {
 public:
  TPINode(const char* name, GID gid, MUINT32 index, TPIOEntry tpioentry);
  TPINode();
  virtual ~TPINode();
  MVOID initTPI(const char* name, GID gid, MUINT32 index, TPIOEntry tpioentry);
  MVOID setTPIMgr(TPIMgr* mgr);
  MVOID setP2GMgr(GID gid, P2G::P2GMgrPtr p2gMgr);
  MVOID setSharedBufferPool(const std::shared_ptr<SharedBufferPool>& pool);
  MVOID setMCNRUsageMap(GID gid, const MCNR::P2UsageMap &mcnrUsageMap);

 public:
  virtual MBOOL onData(DataID id, const BasicImgData&);
  virtual MBOOL onData(DataID id, const DualBasicImgData&);
  virtual MBOOL onData(DataID id, const DepthImgData&);
  virtual MBOOL onData(DataID id, const TPIData&);
  virtual MBOOL onData(DataID id, const RequestPtr& request);  // pretpi only
  virtual IODemand queryIODemand(const IOReqInfo& reqInfo,
                                 const IODemandHint& hint);
  void onFlush();  // only called by SFP flush, no inheritance

 protected:
  virtual MBOOL onInit();
  virtual MBOOL onUninit();
  virtual MBOOL onNodeStart();
  virtual MBOOL onNodeStop();
  virtual void processEnque(uint32_t index);
  void _processEnque(uint32_t index);
  void _onFlush();

 private:
  class TPIQData {
   public:
    MBOOL mIsValid = MFALSE;
    MBOOL mPushOnly = MFALSE;

    RequestPtr mRequest;
    BasicImg mInput;


   public:
    TPIQData() {}
    TPIQData(const RequestPtr& request, const BasicImg& in)
        : mIsValid(MTRUE), mRequest(request), mInput(in) {}
    explicit TPIQData(const RequestPtr& request)
        : mIsValid(MTRUE), mRequest(request) {}
    ~TPIQData() {}
  };

  struct PreTPIQueueItem {
    RequestPtr mRequest[2];
    BasicImg mF0[2];
    BasicImg mF1[2];
    P2GIn mP2GIn[2];
    TPI_BUFFER_ID mQueueId[2] = {TPI_BUFFER_ID_UNKNOWN,
                                 TPI_BUFFER_ID_UNKNOWN};
  };

 private:
  MBOOL initSettings();
  MBOOL initPlugin();
  TPI_ConfigInfo getTPIConfig() const;
  MBOOL prepareBufferPool();
  MVOID freeBufferPool();
  MBOOL uninitPlugin();

  MBOOL initInRes(const RequestPtr& request, TPIRes& in);
  MBOOL prepareInRes(const RequestPtr& request, TPIRes& in);
  MBOOL prepareOutRes(const RequestPtr& request, const TPIRes& in, TPIRes& out);
  MVOID prepareOutResInplace(TPIRes& out, unsigned id, unsigned srcId);
  MBOOL prepareOutResWarpOnly(const RequestPtr& request, const TPIRes& in,
                             TPIRes& out);
  MBOOL updateBufferOwner(const RequestPtr& request, TPIRes::BasicImgMap& map);
  MBOOL process(RequestPtr& request,
                const TPIRes& in,
                TPIRes& out,
                TPIQData& outQData);
  MVOID prepareEnqueInfo(const RequestPtr& request, TPI_EnqueInfo& enqueInfo);
  std::map<MINT32, MSize> getWarpOutSize(GID gid);
  MVOID parseNext(const RequestPtr& request,
                IOReq& ioReq, NextIOList& nextIOList);
  MVOID fillNextIO(IODemand& demand,
                  const PPUtil::SENSOR_ID& sensorID,
                  const IOStreamType& stream,
                  const unsigned& poolID = 0);
  MVOID handleBypass(const RequestPtr& request, const TPIRes& in, TPIRes& out);
  template <typename Log>
  MVOID dumpLog(Log& log,
                const RequestPtr& request,
                bool isBeforePlugin,
                const TPIRes& in,
                const TPIRes& out,
                TPI_Meta meta[],
                unsigned metaCount,
                TPI_Image img[],
                unsigned imgCount);
  MVOID dumpInBuffer(const RequestPtr& request, const TPIRes& in);
  MVOID dumpOutBuffer(const RequestPtr& request, const TPIRes& out);
  MVOID flushQueue();
  MVOID flushRecQueue();
  MVOID handleFlushDummyData(const RequestPtr& recReq);
  MVOID handleFlushDummyWarpPassData(const RequestPtr& recReq);
  MVOID handleFlushQueueData(const RequestPtr& request, const TPIRes& out);
  MVOID handleFlushNonInlineQueueData(const RequestPtr& request,
                                          const TPIRes& out);
  MVOID handleResultData(TPIRes& out,
                         const RequestPtr& gnlReq,
                         const TPIQData& outQData);
  MVOID handleWarpData(TPIRes& out,
                         const RequestPtr& gnlReq,
                         const TPIQData& outQData);
  MVOID rebuildP2GInDump(P2GIn p2gIns[],
                        const RequestPtr& request, const TPIRes& out,
                        const char* prefix);
  MVOID rebuildP2GInMeta(P2GIn& p2g,
                         const RequestPtr& request,
                         const int group);
  MVOID rebuildP2GInSrcInit(const TPIRes& out, P2GIn src[],
                            SFPIO::GroupMode groupIn,
                            SFPIO::GroupMode groupOut);
  MVOID rebuildP2GInInF0F1(P2GIn &p2g, TPIRes& out,
                                const RequestPtr& request,
                                const RequestPtr src_request[],
                                const P2GIn p2g_src[], const int group);
  MVOID buildDefaultWMP(P2GIn &p2g, const TPIRes& out, const int group);
  MVOID rebuildP2GInWMP(P2GIn &p2g, const TPIRes& out, const int group);
  MVOID rebuildP2GInGroupSync(P2GIn p2gIns[2], const TPIRes& out);
  MVOID rebuildP2GInXTRAW(P2GIn p2gIns[2], const RequestPtr& request);
  MVOID rebuildP2GIn(P2GIn p2gIns[2], TPIRes& out,
                      const RequestPtr& request);
  MVOID appendDepthMetaResult(TPIData& data, const DepthImgData& depthData);
  MVOID setLoseLessVar(RequestPtr& request,
                      const TPI_Data& data);
  MVOID filterResult(const RequestPtr& request,
                     TPI_Image img[],
                     unsigned imgCount,
                     TPI_Data& result);
  MVOID processN3DQueue(const RequestPtr& request, TPIRes& out);
  MVOID processFlushedData(const TPIQData& flushedData);
  MVOID processNonInlineFlushedData(const TPIQData& flushedData);
  MVOID restoreResIn(const TPIQData& flushedData, TPIRes& in);
  MVOID processRecData(const RequestPtr& request,
                       const BasicImg& input,
                       const TPI_Data& tpiData,
                       TPIQData& outQData,
                       TPIRes& out);
  MVOID processRecQueueData(const RequestPtr& request,
                            const BasicImg& input,
                            const TPI_Data& tpiData,
                            TPIQData& outQData,
                            TPIRes& out);
  MVOID processNIRecData(const RequestPtr& request,
                          const TPI_Data& tpiData,
                          TPIQData& recQData,
                          TPIRes& out);
  MVOID processPreTPIFlushedData(const PreTPIQueueItem& item);
  MVOID restorePreTPIRes(const PreTPIQueueItem& item, TPIRes& in);
  MVOID processQueueData(const RequestPtr& request,
                      TPI_Image img[],
                      unsigned imgCount,
                      const TPI_Data& tpiData,
                      TPIRes& out);
  MVOID processImgSrc(const RequestPtr& request,
                      TPI_Image img[],
                      unsigned imgCount,
                      TPIRes& out);
  MVOID processEarlyRelease(RequestPtr& request,
                            TPI_Image img[],
                            unsigned imgCount);
  MBOOL needOutputRecord(const RequestPtr& request);
  MBOOL toRecReq(VMDPReqData& outRecReq,
                 RequestPtr& recReq,
                 const BasicImg& img,
                 const TPIQData& recData,
                 const RequestPtr& request);
  MBOOL toWarpRecReq(WarpData& warpData,
                 RequestPtr& recReq,
                 const TPIQData& recData,
                 const RequestPtr& request);
  MVOID prepareWarpImgGroup(VMDPReq& vmdpReq,
                            const TPIRes& out,
                            unsigned warpId);
  MVOID prepareWarpImgGroup(WarpData& warpData,
                            const TPIRes& out,
                            bool isRecord = false);
  MVOID updateTSQInfo(TSQRecInfo& recInfo, const TPIQData& qData);
  MVOID updateRQQInfo(RequestPtr& recReq, const TPIQData& qData);
  static MVOID onPipeCB(const TPI_NodePackPtr pPack);

  TPI_BUFFER_ID toScaleID(TPI_BUFFER_ID);
  TPI_BUFFER_ID toQueueID(TPI_BUFFER_ID);

 private:
  GID mGroupID = GID_INVALID;
  TPIOEntry mTPIOEntry = TPIOEntry::UNKNOWN;
  const char *mTPINodeName;
  MUINT32 mTPINodeIndex = 0;
  MUINT32 mPoolID = 0;
  MUINT32 mSlavePoolID = 0;
  TPIMgr* mTPIMgr = NULL;
  TPIUsage mTPIUsage;
  TPIO mTPINodeIO;

  MBOOL mIsTPILog = MFALSE;
  MBOOL mIsFirstTPI = MFALSE;
  MBOOL mIsLastTPI = MFALSE;
  MBOOL mIsPreTPI = MFALSE;
  MBOOL mIsInplace = MFALSE;
  MBOOL mIsInputCrop = MFALSE;
  MBOOL mIsDivNode = MFALSE;
  MBOOL mIsDivPath = MFALSE;
  MBOOL mUseDivDisplay = MFALSE;
  MBOOL mIsTPI_P_R = MFALSE;
  MBOOL mIsFlusingDummy = MTRUE;
  MBOOL mUseOutXTRAW = MTRUE;
  MBOOL mXTRAWFmtConv = MFALSE;  // use XTRAW to convert format for WPE input
  MUINT32 mQueueCount = 0;
  MUINT32 mDelayCount = 0;
  MBOOL mWaitDepthData = MFALSE;
  MBOOL mWaitSlaveData = MFALSE;
  MBOOL mForceErase = MFALSE;
  TPI_BufferInfo mInputInfo;
  MSize mCustomSize;
  MBOOL mUseSharedInput = MFALSE;

  DataQueue<TPIData> mData;
  DataQueue<BasicImgData> mSlaveData;
  DataQueue<DepthImgData> mDepthDatas;
  DataQueue<BasicImgData> mCleanYuv;

  std::shared_ptr<SharedBufferPool> mSharedBufferPool;
  std::shared_ptr<FatImageBufferPool> mWMapPool;
  std::shared_ptr<ImageBufferPool> mQueueExF0Pool;
  std::shared_ptr<FatImageBufferPool> mQueueExF1Pool;
  std::shared_ptr<FatImageBufferPool> mQueueExMEPool;
  queue<TPIQData> mTPIQueue;
  queue<TPIQData> mPreTPIWQueue;

  queue<PreTPIQueueItem> mPreTPIQueue;

  struct PreTPIXTRAWItem {
    int     mReqNo;
    LazyImg mOutF0;
    LazyImg mOutF1;
    LazyImg mOutME;
  };
  queue<PreTPIXTRAWItem> mPreTPIXTREWQueue;

  // Only for MTKSAT currently
  std::mutex mRequestLock;
  sem_t mEmptyMapFlag;
  std::map<uint32_t, RequestPtr> mRequestMap;

  enum QueueState {NONE, PUSH, PUSH_POP, FLUSH};
  QueueState mPrevQueueState = NONE;
  QueueState mCurrQueueState = NONE;
  QueueState mPostEISQState = NONE;

  P2G::P2GMgrPtr mP2GMgr[2];
  MCNR::P2UsageMap mMCNRUsageMap[2];
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_TPINODE_H_
