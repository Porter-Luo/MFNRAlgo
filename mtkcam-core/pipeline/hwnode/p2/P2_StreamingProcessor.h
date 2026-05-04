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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#ifndef PIPELINE_HWNODE_P2_P2_STREAMINGPROCESSOR_H_
#define PIPELINE_HWNODE_P2_P2_STREAMINGPROCESSOR_H_

#include <list>
#include <map>
#include <memory>
#include <queue>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include "mtkcam-core/feature/featurePipe/IStreamingFeaturePipe.h"
#include "mtkcam-core/aaahal/ae_mgr/ae_setting.h"

#include "P2_Processor.h"
#include "P2_SMVRQueue.h"
#include "P2_Util.h"

#include "mtkcam-interfaces/feature/utils/FeatureCache.h"
#include "mtkcam-interfaces/feature/eis/gis_calibration.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3AAssist.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/thirdparty/mtk/mtk_feature_type.h"

using NSCam::NSCamFeature::NSFeaturePipe::FeaturePipeParam;
using NSCam::NSCamFeature::NSFeaturePipe::IStreamingFeaturePipe;
using NSCam::PPUtil::StreamInfo;

namespace P2 {

class ME0Mgr {
 public:
  enum Policy { POLICY_NO_CACHE };

 public:
  class Cache {
   public:
    Cache();
    explicit Cache(const P2Util::SensorIn::Img& me,
                   const P2Util::SensorIn::Img& extMe);

   public:
    P2Util::SensorIn::Img mPrev;
    P2Util::SensorIn::Img mExtPrev;
  };

 public:
  ME0Mgr();
  ~ME0Mgr();
  MVOID init(const std::vector<MUINT32>& sensorIDs);
  MVOID uninit();
  Cache updateME0(const ILog& log,
                  const P2Util::SensorIn::Img& me,
                  const P2Util::SensorIn::Img& extMe,
                  MUINT32 sensorID);
  MVOID releaseME0(const ILog& log, Policy policy);
  MVOID releasebySensorID(const MUINT32 sensorID);
  MVOID releaseUnusedME0Cache(const ILog& log,
                              const std::set<MUINT32 /*sID*/>& curr);

 private:
  std::mutex mMutex;
  MBOOL mReady = MFALSE;
  std::unordered_map<MUINT32, Cache> mHolder;
};

class SatMgr final {
 public:
  struct Cache {
    P2Util::SensorIn::Img mFE;

    bool isValid() const { return mFE.mBuf != nullptr; }
  };
  class SensorInCache {
   public:
    SensorInCache() = default;
    virtual ~SensorInCache() = default;

    void insert(const uint32_t sensorID, const Cache& imgs);
    void print() const;
    bool isValid() const;

   private:
    std::unordered_map<uint32_t, Cache> mCacheMap;
  };

 public:
  SatMgr();
  virtual ~SatMgr();

  SatMgr(const SatMgr& rhs) = delete;
  SatMgr& operator=(const SatMgr& rhs) = delete;

 public:
  void push(const int32_t MWFrameNo, const SensorInCache& cache);
  void pop(const int32_t MWFrameNo);

  void clear();

 private:
  void lifeCycleCheck();

 private:
  std::mutex mLock;
  // key: MWFrameNo
  std::unordered_map<int32_t, SensorInCache> mSensorInCacheMap;
};

class DepthMgr {
 public:
  enum BufferType { DEPTH, FE, AI_STREAM };
  struct Cache {
    P2Util::SensorIn::Img mCurDepth;
    P2Util::SensorIn::Img mPreDepth;
    P2Util::SensorIn::Img mFE;
    P2Util::SensorIn::Img mAIStream;

    bool isValid() const { return mCurDepth.mBuf || mPreDepth.mBuf ||
                                  mFE.mBuf || mAIStream.mBuf; }
  };
  class SensorInCache {
   public:
    SensorInCache();
    virtual ~SensorInCache();

    void insert(const uint32_t sensorID, const Cache& imgs);
    void erase(const uint32_t sensorID);
    void print() const;
    void get(Cache*& cache, const uint32_t sensorID);

    bool isValid() const;

   private:
    std::unordered_map<uint32_t, Cache> mCacheMap;
  };
  class InputChecker {
   public:
    explicit InputChecker(bool useFEInput);
    virtual ~InputChecker();

    MBOOL checkRequestMeta(const std::shared_ptr<P2Request>& request,
                          const uint32_t& sensorID);
    MBOOL checkRequestImage(const std::shared_ptr<P2Request>& request,
                           const uint32_t& sensorID);
   private:
    bool isUseFEInput;
  };

 public:
  DepthMgr();
  virtual ~DepthMgr();

  DepthMgr(const DepthMgr& rhs) = delete;
  DepthMgr& operator=(const DepthMgr& rhs) = delete;

 public:
  bool isReleased(const int32_t MWFrameNo);
  void push(const int32_t MWFrameNo, const SensorInCache& cache);
  void pop(const int32_t MWFrameNo);
  void release(const int32_t MWFrameNo, const uint32_t sensorID,
               const BufferType& bufferType);
  void clear();

 public:
  P2Util::SensorIn::Img mPreDepth;

 private:
  void lifeCycleCheck();

 private:
  std::mutex mLock;
  // key: MWFrameNo
  std::unordered_map<int32_t, SensorInCache> mSensorInCacheMap;
};

class StreamingProcessor
    : virtual public Processor<P2InitParam,
                               P2ConfigParam,
                               std::vector<std::shared_ptr<P2Request>>> {
 public:
  enum SFPGroupMode { eGroupInvalid, eGroupOne, eGroupDiv, eGroupSensor };
  enum GroupID { GroupID_A, GroupID_B, GroupID_C, GroupID_MAX };
  enum ReqAction { REQ_ACT_KEEP, REQ_ACT_DROP_ONE, REQ_ACT_DROP_ALL };

  struct MainIn {
    MUINT32 mSensorID = INVALID_SENSOR_ID;
    MSize mSensorSize;
    P2Util::SensorIn::Img mF0;
    P2Util::SensorIn::Img mF1;
    P2Util::SensorIn::Img mME0;
    P2Util::SensorIn::Img mExtF0;
    P2Util::SensorIn::Img mExtF1;
    P2Util::SensorIn::Img mExtME0;
    template <typename Log>
    void print(Log& log, const char* prefix = NULL) const;
  };
  class GroupInCache {
   public:
    std::map<GroupID, MainIn> mGroupInMap;
    std::map<MUINT32, GroupID> mSensorGroupMap;
    std::map<GroupID, MUINT32> mGroupSensorMap;
    std::set<MUINT32> mSensorIDs;
    ID_IMG mPreviewF0MirrorID = NO_IMG;
    MVOID clear() { mGroupInMap.clear(); }
    MUINT32 getSensorID(GroupID gid) const {
      return mGroupSensorMap.count(gid) ? mGroupSensorMap.at(gid)
                                        : INVALID_SENSOR_ID;
    }
    template <typename Log>
    void print(Log& log, const char* prefix) const;
  };

  class GroupOutCache {
   public:
    std::map<GroupID, std::list<P2Util::P2SOutImg>> mGroupOutMap;
    MVOID clear() { mGroupOutMap.clear(); }
    template <typename Log>
    void print(Log& log, const char* prefix) const;
  };

  struct GenOut {
    std::shared_ptr<P2Img> mDisplay;
    std::shared_ptr<P2Img> mRecord;
  };

  class QueueCache {
   public:
    struct SensorQueue {
      std::list<std::shared_ptr<P2Img>> mF0s;
      std::list<std::shared_ptr<P2Img>> mF1s;
      std::list<std::shared_ptr<P2Img>> mME0s;
      std::list<std::shared_ptr<P2Img>> mPrevMEs;
      MVOID clear() {
        mF0s.clear();
        mF1s.clear();
        mME0s.clear();
        mPrevMEs.clear();
      }
    };

    std::map<MUINT32, SensorQueue> mSensorQueueMap;
    std::list<P2Util::P2SOutImg> mOuts;
    std::list<std::shared_ptr<P2Meta>> mOutMetas;
    MVOID clear() {
      mSensorQueueMap.clear();
      mOuts.clear();
      mOutMetas.clear();
    }
    template <typename Log>
    void print(Log& log, const char* prefix) const;
  };

  class P2RequestPack {
   public:
    enum ReleaseMask {
      RELEASE_ALL_IMG = 1 << 0,
      RELEASE_ME = 1 << 1,
      RELEASE_DEPTHUSAGE = 1 << 2,
      RELEASE_UN_QUEUE_IMG = 1 << 3,
      RELEASE_UN_SELECT_IMG = 1 << 4,
      RELEASE_QUEUE_VSS_IMG = 1 << 5,
      RELEASE_OUT_META = 1 << 6,
      RELEASE_ALL_META = 1 << 7,
      RELEASE_ALL_IMG_META = RELEASE_ALL_IMG | RELEASE_ALL_META,
    };
    P2RequestPack() = delete;
    P2RequestPack(const P2ConfigInfo& configInfo,
                  const std::list<std::shared_ptr<P2Request>>& requests,
                  SFPGroupMode groupInMode,
                  SFPGroupMode groupOutMode,
                  const std::map<MUINT32, GroupID>& lastGroupMap,
                  MBOOL copyOutMeta);
    virtual ~P2RequestPack();

    MVOID updateBufferResult(MBOOL result);
    MVOID updateMetaResult(MBOOL result);
    MVOID dropRecord();
    MVOID updateVRTimestamp(MUINT32 run);
    MVOID updateP2DebugData();
    MVOID prepareQueueCache(MBOOL isP1Q, MBOOL isPTPIQ);
    MVOID earlyRelease(MUINT32 mask,
                       const std::set<MUINT32>& sensorIDs,
                       const std::set<MUINT32>& releaseQueueSIDs = {});
    GenOut getGeneralOut() const;
    MUINT32 getNumDisplay() const;
    MUINT32 getNumRecord() const;
    MBOOL hasIn(GroupID gid) const;
    MBOOL hasOut(GroupID gid) const;
    IMetadata* getOutMetaPtr(ID_META id) const;
    IMetadata* getPhyOutMetaPtr(MUINT32 sensorID) const;

    MBOOL isValid() const;
    MVOID dump(const char* prefix = NULL) const;

    template <typename Log>
    void print(Log& log, const char* prefix) const;

   private:
    MVOID parseMainInput(const P2ConfigInfo& configInfo,
                         const std::shared_ptr<P2Request>& req,
                         MUINT32 sensorID,
                         MainIn& out);
    MVOID parseSensorInput(const std::shared_ptr<P2Request>& req,
                           MUINT32 sensorID);
    MVOID parseOutput(const std::shared_ptr<P2Request>& req,
                      std::list<P2Util::P2SOutImg>& outs);

    MVOID decideGroupInCache(const std::map<MUINT32, MainIn>& mainIns,
                             MUINT32 masterID,
                             const std::map<MUINT32, GroupID>& lastGroupMap,
                             MBOOL hasRecord);
    MVOID decideGroupOutCache(ID_IMG prvSrcMirrorID,
                              const std::list<P2Util::P2SOutImg>& outs);

   public:
    std::shared_ptr<IMetadata> mCopyAppOutMeta;
    std::shared_ptr<IMetadata> mCopyHalOutMeta;
    std::shared_ptr<P2Request> mAnyRequest;
    ILog mLog;
    std::shared_ptr<FeaturePipeParam> mFPP;
    P2Pack mP2Pack;
    MUINT32 mMasterID;
    SFPGroupMode mGroupInMode = eGroupInvalid;
    SFPGroupMode mGroupOutMode = eGroupInvalid;
    std::list<std::shared_ptr<P2Request>> mRequests;

    std::unordered_map<MUINT32, P2Util::SensorIn> mSensorIns;
    std::unordered_map<ID_META, std::shared_ptr<P2Meta>> mOutMetas;
    std::unordered_map<MUINT32, std::shared_ptr<P2Meta>> mOutPhyMeta;
    GroupInCache mInCache;
    GroupOutCache mOutCache;
    QueueCache mQueueCache;

   private:
    MBOOL mIsValid = MFALSE;
    MBOOL mCopyOutMeta = MFALSE;
  };

  class Payload {
   public:
    Payload(StreamingProcessor* parent,
            const std::shared_ptr<P2RequestPack>& reqPack,
            const ILog& mainLog);
    virtual ~Payload();
    FeaturePipeParam* getMainFeaturePipeParam();

   public:
    StreamingProcessor* mParent = nullptr;
    std::shared_ptr<P2RequestPack> mRequestPack;
    const ILog mLog;
  };

  struct EisAeInfo {
    MINT32 expTime;
    MINT32 longExpTime;
    MINT32 gain;
  };

 public:
  StreamingProcessor();
  virtual ~StreamingProcessor();

 protected:
  virtual MBOOL onInit(const P2InitParam& param);
  virtual MVOID onUninit();
  virtual MVOID onThreadStart();
  MVOID onThreadStop() override;
  virtual MBOOL onConfig(const P2ConfigParam& param);
  virtual MBOOL onEnque(
                const std::vector<std::shared_ptr<P2Request>>& requests);
  virtual MVOID onNotifyFlush();
  virtual MVOID onWaitFlush();
  virtual MVOID onIdle();

 private:
  IStreamingFeaturePipe::UsageHint getFeatureUsageHint(
      const P2ConfigInfo& config);
  MBOOL needReConfig(const P2ConfigInfo& oldConfig,
                     const P2ConfigInfo& newConfig);
  MBOOL initFeaturePipe(const P2ConfigInfo& config);
  MVOID uninitFeaturePipe();
  MBOOL init3A();
  MVOID uninit3A();
  MVOID initGisCali();
  MVOID uninitGisCali();
  MVOID waitFeaturePipeDone();

  MVOID incPayloadCount(const ILog& log);
  MVOID decPayloadCount(const ILog& log);

  MVOID incPayload(const std::shared_ptr<Payload>& payload);
  MBOOL decPayload(FeaturePipeParam& param,
                   const std::shared_ptr<Payload>& payload,
                   MBOOL checkOrder);

  MBOOL processP2(const std::shared_ptr<Payload>& payload);
  MVOID onFPipeCB(FeaturePipeParam::MSG_TYPE msg,
                  FeaturePipeParam& param,
                  const FeaturePipeParam::MSG_INFO& info,
                  const std::shared_ptr<Payload>& payload);
  static MBOOL sFPipeCB(FeaturePipeParam::MSG_TYPE msg,
                        const FeaturePipeParam::MSG_INFO& info,
                        FeaturePipeParam& param);
  std::shared_ptr<P2RequestPack> makeRequestPacks(
      const std::vector<std::shared_ptr<P2Request>>& requests) const;
  std::shared_ptr<Payload> makePayLoad(
      const std::vector<std::shared_ptr<P2Request>>& requests,
      const std::shared_ptr<P2RequestPack>& reqPacks) const;
  MBOOL prepareInputs(const std::shared_ptr<Payload>& payload);
  MBOOL prepareOutputs(const std::shared_ptr<Payload>& payload) const;
  MVOID releaseResource(const std::vector<std::shared_ptr<P2Request>>& requests,
                        MUINT32 res) const;
  MVOID toSFPIO(const std::shared_ptr<Payload>& payload,
                FeaturePipeParam& featureParam) const;

  ReqAction isRequestValid(
      const std::shared_ptr<P2Request>& request) const;
  ReqAction isRequestValid_VSDOF(
      const std::shared_ptr<P2Request>& request) const;
  ReqAction isRequestValid_Zoom(
      const std::shared_ptr<P2Request>& request) const;
  StreamInfo toStreamInfo(P2Util::P2SOutImg& img);

 private:
  // Features
  MVOID decideGroupMode();
  MVOID prepareFeatureParam(FeaturePipeParam& param,
                            P2Util::SensorIn& input,
                            const GenOut& out,
                            const ILog& log);
  MBOOL prepareCommon(std::shared_ptr<P2RequestPack>& reqPack,
                      const ILog& log) const;
  // EIS
  MBOOL isAdvEIS() const;
  MBOOL isAdvEIS(MUINT32 eisMode) const;
  MBOOL prepareEISVar(P2Util::SensorIn& input,
                      FeaturePipeParam& featureParam) const;
  MBOOL prepareEISMask(FeaturePipeParam& featureParam) const;
  MBOOL prepareEIS(FeaturePipeParam& featureParam,
                   P2Util::SensorIn& input,
                   const GenOut& out,
                   const ILog& log) const;

  // FSC
  MBOOL prepareFSC(FeaturePipeParam& featureParam,
                   P2Util::SensorIn& input, const ILog& log) const;
  MBOOL isSubPixelEnabled() const;
  MVOID drawLine(const std::shared_ptr<P2Img>& img) const;
  MVOID drawP2InputLine(const std::shared_ptr<Payload>& payload) const;
  MVOID drawP2OutputLine(const std::shared_ptr<Payload>& payload) const;

  // ME
  MBOOL prepareME0(const std::shared_ptr<Payload>& payload);

  // Depth
  bool prepareDepth(const std::shared_ptr<Payload>& payload);

  // Sat
  bool prepareSat(const std::shared_ptr<Payload>& payload);

  // 3rd party
  MBOOL prepareTP(P2Util::SensorIn& input, const ILog& log) const;

  // SMVR
  MBOOL prepareSMVR(const std::shared_ptr<P2RequestPack>& reqPack,
                    const ILog& log);
  MBOOL processSMVRQ(const FeaturePipeParam& param,
                     const std::shared_ptr<Payload>& payload);
  MVOID flushSMVRQ();
  MBOOL isBatchSMVR() const;
  MUINT32 getSMVRCount(const ILog& log,
                       const P2Util::SensorIn& in,
                       const std::shared_ptr<P2RequestPack>& reqPack);
  MUINT32 getSMVRFPS(const ILog& log,
                     const std::shared_ptr<P2Meta>& inHal) const;
  MVOID prepareSMVRQueue(const ILog& log,
                         const std::shared_ptr<P2Request>& request,
                         const P2Util::SensorIn& in,
                         MUINT32 reqCount);
  MVOID prepareSMVRVar(const ILog& log,
                       FeaturePipeParam& featureParam,
                       MUINT32 reqCount) const;
  MVOID releaseSMVRQueue(MUINT32 run, MUINT32 drop);
  MVOID updateSMVRTimestamp(const std::shared_ptr<Payload>& payload,
                            MUINT32 run);
  MVOID updateSMVRMeta(const std::shared_ptr<Payload>& payload,
                       MUINT32 queueCount);

  // Stereo
  MBOOL prepareStereoMessage(const std::shared_ptr<P2RequestPack>& reqPack,
                    const ILog& log);

  // loseless crop
  MRectF enlargeROI(const MRectF& roi, MFLOAT ratioW, MFLOAT ratioH) const;

  // VSDoF
  bool isMtkDepth() const {
    return mP2Info.getConfigInfo().mUsageHint.mDualMode &
           NSCam::v1::Stereo::E_STEREO_FEATURE_MTK_DEPTHMAP;
  }
  bool isMtkVSDoF() const {
    return mP2Info.getConfigInfo().mUsageHint.mDualMode &
           NSCam::v1::Stereo::E_STEREO_FEATURE_VSDOF;
  }
  bool isPure3rdVSDoF() const {
    return mP2Info.getConfigInfo().mUsageHint.mDualMode &
           NSCam::v1::Stereo::E_STEREO_FEATURE_THIRD_PARTY;
  }

  // Sat
  bool isMtkSat() const {
    return mP2Info.getConfigInfo().mUsageHint.mTP &
           NSCam::NSPipelinePlugin::MTK_FEATURE_MTKSAT;
  }

  // HDR10+
  MBOOL supportVssToneMapping(NSCam::EImageFormat vssFmt) const;

 private:
  ILog mLog;

  P2Info mP2Info;

  IStreamingFeaturePipe* mFeaturePipe = nullptr;
  IStreamingFeaturePipe::UsageHint mPipeUsageHint;

  SFPGroupMode mGroupInMode = eGroupInvalid;
  SFPGroupMode mGroupOutMode = eGroupInvalid;

 private:
  std::atomic<MUINT32> mPayloadCount = {0};
  std::mutex mPayloadMutex;
  std::condition_variable mPayloadCondition;
  std::list<std::shared_ptr<Payload>> mPayloadList;

  std::map<MUINT32, GroupID> mLastSensorGroupMap;
  std::unordered_map<MUINT32,
        std::shared_ptr<mtk::hal3a::IHal3AAssist> > mHal3AMap;

  bool mBypssSFP = false;
  bool mCopyOutMeta = false;
  bool mEarlyRelease = false;

  // for ME
  ME0Mgr mME0Mgr;

  // for Depth
  std::shared_ptr<DepthMgr> mDepthMgr = NULL;

  // for Sat
  std::shared_ptr<SatMgr> mSatMgr = NULL;

  // for draw line
  MUINT32 mDrawType = 0;
  MUINT32 mDrawDefaultPosition = 0;
  MUINT32 mDrawMoveSpeed = 0;
  MUINT32 mDrawLineWidth = 0;
  MUINT32 mDrawValue = 0;
  // for p2 readback
  MUINT32 mReadbackMask = 0;
  // for ut meta dump
  MUINT32 mDumpMeta = 0;
  // for loseless crop
  MUINT32 mForcedNoLoseless = 0;

  SMVRQueue mSMVRQueue;
  MBOOL mSMVROverBurst = MFALSE;
  std::shared_ptr<GisCalibration> mpGISCalibration = NULL;
  MINT64 mLastP1timestamp = 0;
  MBOOL mUseGrallocTSQ = MFALSE;
};

}  // namespace P2

#endif  // PIPELINE_HWNODE_P2_P2_STREAMINGPROCESSOR_H_
