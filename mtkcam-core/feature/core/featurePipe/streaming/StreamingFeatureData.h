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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_STREAMINGFEATUREDATA_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_STREAMINGFEATUREDATA_H_

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>
#include <map>

#include "MtkHeader.h"

#include "featurePipe/core/include/CamNodeULog.h"
#include "featurePipe/core/include/IIBuffer.h"
#include "featurePipe/core/include/IOUtil.h"
#include "featurePipe/core/include/TuningBufferPool.h"
#include "featurePipe/p2g/include/p2g/common/DumpInfo.h"

#include "StreamingFeaturePipeUsage.h"
#include "StreamingFeatureTimer.h"

#include "EISQControl.h"
#include "MDPWrapper.h"
#include "OutputControl.h"

#include "tpi/TPIMgr.h"
#include "P2Group_type.h"

#include "StreamingFeatureType.h"
#include "NextIO.h"
#include "SyncCtrlMediator.h"

#define SFP_GET_REQ_LOGSTR(req) (req == NULL) ? "" : req->mLog.getLogStr()
#define P2_CAM_TRACE_REQ(lv, req) P2_CAM_TRACE_INFO(lv, SFP_GET_REQ_LOGSTR(req))
#define SFPWatchdog Utils::ULog::ULogTimeBombHandle

using std::string;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

using PPUtil::PPIO;
using PPUtil::StreamInfo;
using NSCam::NSPipelinePlugin::TPIReqInfo;

class StreamingFeatureNode;

class StreamingFeatureRequest {
 private:
  // must allocate extParam before everything else
  std::shared_ptr<FeaturePipeParam> mExtParam;

 public:
  // alias members, do not change initialize order
  const StreamingFeaturePipeUsage& mPipeUsage;
  VarMap<SFP_VAR>& mVarMap;
  const std::shared_ptr<Feature::P2Util::P2DebugData>& mP2Debug;
  const Feature::P2Util::P2Pack& mP2Pack;
  Feature::ILog mLog;
  SFPIO& mSFPIO;
  SENSOR_ID mSlaveID;
  SENSOR_ID mSlaveID2;
  SENSOR_ID mMasterID;
  IOReqMap mIOReqMap;
  SyncCtrlMap mSyncCtrlMap;

  MUINT32 mFeatureMask;
  MBOOL mIsFetchInputFailed = MFALSE;
  const MUINT32 mRequestNo;
  const MUINT32 mRecordNo;
  const MUINT32 mMWFrameNo;
  IStreamingFeaturePipe::eAppMode mAppMode;
  StreamingFeatureTimer mTimer;
  MINT32 mDebugDump;
  Feature::P2Util::P2DumpType mP2DumpType = Feature::P2Util::P2_DUMP_NONE;
  HelperRWData mHelperNodeData;  // NOTE can only access by helper node thread
  MBOOL mDispNodeData = MTRUE;
  TPIOFrame mTPIFrame;
  std::shared_ptr<TPIReqInfo> mTPIReqInfo;

  SyncHubPair mPrevSync;
  SyncHubPair mCurrSync;

  P2G::LazySync mDepthBlurmapDoneSync = nullptr;
  P2G::LazySync mPrevBokSync = nullptr;
  P2G::LazySync mCurrBokSync = nullptr;

  P2G::LazyHwFence mEarlyWarpEnqFence_P;
  P2G::LazyHwFence mEarlyWarpEnqFence_R;

 public:
  StreamingFeatureRequest(const StreamingFeaturePipeUsage& pipeUsage,
                          const std::shared_ptr<FeaturePipeParam>& extParam,
                          MUINT32 requestNo, MUINT32 recordNo,
                          const EISQState& eisQ);
  ~StreamingFeatureRequest();

  MVOID setDisplayFPSCounter(FPSCounter* counter);
  MVOID setFrameFPSCounter(FPSCounter* counter);
  MVOID resetCounter();
  MVOID calcZoomROI();
  MVOID checkBufferHoldByReq() const;
  MVOID checkSyncCtrlMap() const;
  MVOID checkTPIReqInfoCount() const;
  MVOID setSyncCtrlData(const StreamingFeatureNode* node,
                        const IOStreamType& stream,
                        const SyncOrder& syncOrder,
                        MUINT32 frameGap);
  MBOOL updateResult(MBOOL result);
  MBOOL doExtCallback(FeaturePipeParam::MSG_TYPE msg);
  MVOID updateP1Data();
  MVOID setF0InputTimestamp();

  mcam::IImageBuffer* getDisplayOutputBuffer();
  mcam::IImageBuffer* getAsyncSrcBuffer();
  MVOID clearAsyncBuffers();
  MSize* getAsyncSrcSize();

  MRectF getZoomROI(GID gid) const;
  MRectF getZoomROIBySensor(GID gid, const SENSOR_ID &sensorID) const;
  MRect getSensorCrop() const;
  MRectF getDisplayCrop(MUINT32 sensorID);
  MUINT32 getDisplayTransform(MUINT32 sensorID);
  MRectF getPhysicalCrop(SFPIO::GroupID gid, MUINT32 sensorID);
  MUINT32 getPhysicalTransform(SFPIO::GroupID gid, MUINT32 sensorID);
  MRect getXtrCrop() const;
  const SFPIO::P1Data& getP1Data(const SENSOR_ID& sID);
  MSize getGroupInMasterF0();
  MRectF getForcePrvCrop();
  MRectF getForceRecCrop();

  IOReq popIOReq(const StreamingFeatureNode* node);
  SyncCtrlData popSyncCtrlData(const StreamingFeatureNode* node);
  NextIO popAsync(const StreamingFeatureNode* node);
  ImgBuffer getAsyncImg(const StreamingFeatureNode* node);

  MBOOL isVssFromRecord() const;

  EISSourceDumpInfo getEISDumpInfo();

  MBOOL hasGeneralOutput() const;
  MBOOL hasDisplayOutput() const;
  MBOOL hasFDOutput() const;
  MBOOL hasRecordOutput() const;
  MBOOL hasGroupAOutput() const;
  MBOOL hasGroupBOutput() const;
  MBOOL hasExtraOutput() const;
  MBOOL hasPhysicalOutput(SFPIO::GroupID gid) const;
  MBOOL hasAsyncSrc() const;

  DECLARE_VAR_MAP_INTERFACE(mVarMap,
                            SFP_VAR,
                            setVar,
                            getVar,
                            tryGetVar,
                            clearVar);

  MVOID setSyncHubPair(const SyncHubPair& prevSync,
                       const SyncHubPair& currSync);
  MVOID markFetchInputFailed();
  MVOID setGSyncBokeh(const P2G::LazySync& prevBokSync,
                      const P2G::LazySync& currBokSync);
  MVOID setFenceEarlyWarpEnq(const P2G::LazyHwFence& prevFence,
                             const P2G::LazyHwFence& recFence);
  MVOID setDumpProp(MINT32 start, MINT32 count,
                    MBOOL byRecordNo, MINT32 dumpLevel, MUINT32 dumpGroup);
  MVOID setForceIMG3O(MBOOL forceIMG3O);
  MVOID setForceWarpPass(MBOOL forceWarpPass);
  MVOID setForceGpuOut(MUINT32 forceGpuOut);
  MVOID setForceGpuRGBA(MBOOL forceGpuRGBA);
  MVOID setForcePrintIO(MBOOL forcePrintIO);
  MVOID setForcePrintTimer(MBOOL forcePrintTimer);
  MVOID setForcePrvCrop(const MRectF& prvCrop);
  MVOID setForceRecCrop(const MRectF& recCrop);
  MVOID setEISDumpInfo(const EISSourceDumpInfo& info);
  // use for release buffer when display done
  MVOID pushEarlyReleaseSensor(MUINT32 sID);

  MBOOL isForceIMG3O() const;

  const char* getFeatureMaskName() const;
  MBOOL needEIS() const;
  MBOOL needPreviewEIS() const;
  MBOOL needTPIPreYuv() const;
  MBOOL needTPIYuv() const;
  MBOOL needTPIYuv_R() const;
  MBOOL needTPIAsync() const;
  MBOOL needEarlyAsync(MUINT32 hwUsedNum) const;
  MBOOL isAsyncSrcBufFormatSupported() const;
  MBOOL needWarp() const;
  MBOOL needEarlyDisplay() const;
  MBOOL needP2AEarlyDisplay() const;
  MBOOL skipMDPDisplay() const;
  MBOOL needFSC() const;
  MBOOL needDump() const;
  MBOOL needGroupDump(const GID& gid) const;
  MBOOL needNddDump() const;
  MBOOL needRegDump() const;
  P2G::DumpScope getDumpScope() const;
  EISQ_ACTION getEISQAction() const;
  MUINT32 getEISQCounter() const;
  MBOOL useWarpPassThrough() const;
  MBOOL needPrintIO() const;
  SENSOR_ID getMasterID() const;
  MBOOL isMaster(const SENSOR_ID &sensorID) const;
  MBOOL needTOF() const;

  MUINT32 needTPILog() const;
  MUINT32 needTPIDump() const;
  MUINT32 needTPIScan() const;
  MUINT32 needTPIBypass() const;
  MUINT32 needTPIBypass(unsigned tpiNodeID) const;

  MSizeF getEISMarginPixel() const;
  MUINT32 getAppFPS() const;
  MUINT32 getNodeFPS() const;
  MUINT32 getNodeCycleTimeMs() const;
  MBOOL isMasterChanged() const;
  MINT64 getMasterTimestamp() const;

  IMetadata* getAppMeta() const;
  IMetadata* getHalMeta(const SENSOR_ID& sID) const;
  IMetadata* getP1AppMeta(const SENSOR_ID& sID) const;
  MVOID getTPIMeta(TPIRes& res) const;
  MVOID appendMetaResult(const IMetadata* appOut, const IMetadata* halOut);

  static NSCam::Utils::ULog::RequestTypeId getULogRequestTypeId() {
    return NSCam::Utils::ULog::REQ_STR_FPIPE_REQUEST;
  }

  NSCam::Utils::ULog::RequestSerial getULogRequestSerial() const {
    return mRequestNo;
  }

 private:
  MVOID checkEISQControl();
  mcam::IImageBuffer* prepareAsyncSrc();

  void appendEisTag(string& str, MUINT32 mFeatureMask) const;
  void appendFSCTag(string& str, MUINT32 mFeatureMask) const;
  void appendVendorTag(string& str, MUINT32 mFeatureMask) const;
  void appendNoneTag(string& str, MUINT32 mFeatureMask) const;
  void appendDefaultTag(string& str, MUINT32 mFeatureMask) const;

 private:
  std::unordered_map<GID, std::map<MUINT32, MRectF>> mGeneralZoomROIMap;
  MBOOL mHasGeneralOutput = MFALSE;
  mcam::IImageBuffer* mAsyncSrcBuf = NULL;
  EImageFormat mAsyncSrcBufFormat = eImgFmt_UNKNOWN;
  MBOOL mIsAsyncSrcBufFormatSupported = MFALSE;
  ImgBuffer mNextAsync = NULL;


  FPSCounter* mDisplayFPSCounter = NULL;
  FPSCounter* mFrameFPSCounter = NULL;

  static std::unordered_map<MUINT32, std::string> mFeatureMaskNameMap;

  MBOOL mResult;
  MBOOL mNeedDump;
  P2G::DumpScope mDumpScope;
  MUINT32 mDumpGroupMask = 0;
  MBOOL mForceIMG3O;
  MBOOL mForceWarpPass;
  MUINT32 mForceGpuOut;
  MBOOL mForceGpuRGBA;
  MBOOL mForcePrintIO;
  MBOOL mForcePrintTimer = MFALSE;
  EISQState mEISQState;
  EISSourceDumpInfo mEisDumpInfo;
  std::unordered_map<GID, OutputControl> mOutputControlMap;
  MRectF mForcePrvCrop;
  MRectF mForceRecCrop;

  MUINT32 mTPILog = 0;
  MUINT32 mTPIDump = 0;
  MUINT32 mTPIScan = 0;
  MUINT32 mTPIBypass = 0;

  std::vector<MUINT32> mReleaseSensorIDs;
  MBOOL mVssFromRecord = MFALSE;

  MUINT32 mAppFPS = 30;
  MUINT32 mNodeCycleTimeMs = 0;
  MUINT32 mNodeFPS = 30;

  MBOOL mHasOutYuv = MFALSE;

  MBOOL mMasterChanged = MFALSE;

 public:  // add for P2G
  P2GIn& getP2gIn(enum GID id) {
    return ((id == GID_B) ? mSFPIn.mGroupB : mSFPIn.mGroupA);
  }
  SFPIn mSFPIn;
  SFPIO::GroupID mMasterGroupID = SFPIO::GroupID::INVALID;
};  // class StreamingFeatureRequest end

class WatchDogData {
 public:
  MVOID setWatchDog(const SFPWatchdog& watchdog) const {
    mCBWatchDog = watchdog;
  }

 private:
  mutable SFPWatchdog mCBWatchDog;
};

template <typename T>
class Data {
 public:
  T mData;
  RequestPtr mRequest;

  // lower value will be process first
  MUINT32 mPriority;

  Data() : mPriority(0) {}

  virtual ~Data() {}

  Data(const T& data, const RequestPtr& request, MINT32 nice = 0)
      : mData(data), mRequest(request), mPriority(request->mRequestNo) {
    if (nice > 0) {
      // TODO(MTK) : watch out for overflow
      mPriority += nice;
    }
  }

  T& operator->() { return mData; }

  const T& operator->() const { return mData; }

  inline uint32_t getID() const {return mRequest->mRequestNo;}

  class IndexConverter {
   public:
    static unsigned getID(const Data& data) {
      return data.mRequest->mRequestNo;
    }
    static unsigned getPriority(const Data& data) { return data.mPriority; }
  };

  static NSCam::Utils::ULog::RequestTypeId getULogRequestTypeId() {
    return NSCam::Utils::ULog::REQ_STR_FPIPE_REQUEST;
  }

  NSCam::Utils::ULog::RequestSerial getULogRequestSerial() const {
    return mRequest->mRequestNo;
  }
};

typedef Data<ImgBuffer> ImgBufferData;
typedef Data<EIS_HAL_CONFIG_DATA> EisConfigData;
typedef Data<FeaturePipeParam::MSG_TYPE> CBMsgData;
typedef Data<HelpReq> HelperData;
typedef Data<BasicImg> BasicImgData;
typedef Data<DualBasicImg> DualBasicImgData;
typedef Data<DepthImg> DepthImgData;
typedef Data<TPIRes> TPIData;
typedef Data<TPIAPPRes> TPIAPPData;
typedef Data<VMDPReq> VMDPReqData;
typedef Data<WarpImgGroup> WarpData;
typedef Data<EISIn> EISInData;
typedef Data<WarpInCrop> WarpInCropData;
typedef Data<SatToEisParam> SatToEisData;
typedef Data<P2GRes> P2GResData;
typedef Data<std::vector<P2GRes>> VecP2GResData;
typedef std::vector<WarpData> WarpDataList;

BasicImgData toBasicImgData(const DualBasicImgData& data);
VMDPReqData toVMDPReqData(const DualBasicImgData& data);

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_STREAMINGFEATUREDATA_H_
