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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_P2GMGR_P2GMGR_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_P2GMGR_P2GMGR_H_

#include <mtkcam-core/feature/fwmvp/IFWMVPAdapter.h>
#include <p2g/p2gMgr/IP2GMgr.h>
#include <p2g/wrapper/ISPFrameInfoUtil.h>
#include <p2g/p2gMgr/SkipMgr.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>
#include <mtkcam-core/feature/aiseg/aiseg_hal.h>
#include <mtkcam-core/feature/common/aiseg/IAisegContainer.h>
#include <p2g/wrapper/ImgStreamCtrlMetaUtil.h>

#include <atomic>
#include <map>
#include <memory>
#include <thread>
#include <vector>
#include <list>
#include <utility>
#include <string>
#include <unordered_map>

#include "SensorContext.h"
#include "SecPolicy.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

class P2GMgr_Usage {
 public:
  PhaseProfile mPhase;
  unsigned mNumPhase = 1;
  unsigned mMaxLayer = 0;
};

class P2GMgr : public IP2GMgr {
 public:
  using Usage = P2GMgr_Usage;
  using OutAttr = PPUtil::OutAttr;
  using Dataspace = mcam::Dataspace;

 public:
  explicit P2GMgr(const PPUtil::UserID& user);
  ~P2GMgr();

  bool init(const Config& config);
  void uninit();
  LogLevel getLogLevel() const;
  unsigned getNumPhase() const;
  MSize getP2F0Size(const SENSOR_ID& sID) const;
  DomainTransform getP2F0Trans(const SENSOR_ID& sID,
                               const MSize& inSize,
                               const MRectF& warpCrop,
                               const DomainTransform& f0Tran,
                               const MRectF& warpSrcZoomROI,
                               const MRectF& warpDstZoomROI,
                               const Feature::ILog &log) const;
  const MCNR::P2UsageMap getMCNRUsageMap() const;
  IO::LoopData makeInitLoopData() const;

  void allocate(BufferType type);
  ImgBuffer requestFullImgBuffer();

  PathTable calcPath(const std::vector<IO> &ioList,
                     const Feature::ILog &log);
  void recycle(const RefPath& path, unsigned frameID,
               const char* name);

  bool callISPHal(const ISPParams& params, const RunInfo& runInfo);
  bool callFWMVP(const FWMVPParams& params, const RunInfo& runInfo);
  bool callWMR(const WMRParams& params, const RunInfo& runInfo);
  bool callGyro(const GyroParams& params, const RunInfo& runInfo);

  void dumpStatus(IPrinter& printer) const override;

 private:
  struct PoolAttr {
    ByteAlign mStrideAlign = ByteAlign::NONE;
    bool mAlign = false;
    bool mBatch = false;
    bool mSingle = false;
    bool mFat = false;
    bool mNeedRegisterFWMVP = false;
    bool mPingPong = false;
  };

 private:
  struct AISegInfo {
    unsigned mUseAISegMask = 0;       // AISeg: config use
    bool mAISegEnable = false;        // AISeg: per-frame use
    unsigned mUseAIColorMask = 0;     // AIColor: config use
    bool mAIColorEnable = false;      // AIColor: per-frame use
    aiseg_config_info_t mAiSegConfigInfo;
    aiseg_map_index_t mAiSegMapIdx = aiseg_map_index_t::AISEG_MAP_NOT_SUPPORT;
    bool mHasRegisterAISeg = false;
  };

 private:
  struct SwData {
   public:
    bool mIsResetMode = false;
    MRect mCropUnion = MRect();

   public:
    template <typename Log>
    void print(Log& log, const char* prefix = NULL) const {
      log.print("%s SwData: mIsResetMode(%d), mCropUnion:(%dx%d)@(%dx%d)",
                prefix ? prefix : "", mIsResetMode,
                mCropUnion.p.x, mCropUnion.p.y,
                mCropUnion.s.w, mCropUnion.s.h);
    }
  };

 private:
  bool checkName();
  void initReleaseType();
  bool initPlatInfo();
  bool initConfig(const Config& config);
  bool initUsage();
  bool initSwitchCache();
  bool initOdtMap(const Config& config);
  bool initISPHal();
  void uninitISPHal();
  bool initFWMVPLib();
  void uninitFWMVPLib();
  bool initAISegHal();
  void uninitAISegHal();
  bool initGyroMVProvider();
  void uninitGyroMVProvider();
  bool initPool();
  void uninitPool();
  bool initPoolSize();
  bool initEngine();
  void uninitEngine();
  bool initISPMetaInfoHelper();
  void uninitISPMetaInfoHelper();
  bool initP2Skip();
  void uninitP2Skip();
  bool initImgStreamCtrlMetaUtil();
  void uninitImgStreamCtrlMetaUtil();
  void earlyReleaseMEProd();
  void earlyReleaseSttProd();
  void startBufferThread();
  void stopBufferThread();
  void setConfig(const Config& config);
  MSize refineAlign(const MSize &hint) const;
  BufferPoolCtrl createOdtPool(const char* name,
                               const PoolEnum& poolEnum,
                               LazyImg& img);
  BufferPoolCtrl createPool(const PoolAttr& attr,
                           const PoolEnum& poolEnum,
                           const char* name,
                           const MSize& size,
                           const EImageFormat& fmt,
                           const Dataspace& colorspace = Dataspace::UNKNOWN,
                           const std::vector<MUINT32>& strides = {}) const;
  void allocate(BufferPoolCtrl &pool);
  LazyImg makeZeroImg(const BufferPoolCtrl& pool,
                      const MSize& size = MSize()) const;
  LazyImg makeSWZeroImg(const BufferPoolCtrl& pool,
                        const MSize& size = MSize()) const;

  void prepareMESyncHandler(FrameSetting& setting,
      const std::shared_ptr<MEProdImp>& meProd);
  void prepareSttSyncHandler(FrameSetting& setting,
      const std::shared_ptr<SttProdImp>& meProd);

  void updateStaticPassValue(const FrameSetting& setting,
                             const MCNR::P2Usage& p2Usage);
  FrameSetting resetFrameSetting(const IO& io, MCNR::SwitchCache& switchCache,
                                 const MCNR::P2Usage& p2Usage,
                                 const SENSOR_ID sID);
  void updateFrameSetting(IO& io, const MCNR::P2Usage& p2Usage);
  void updateSwitchCache(MCNR::SwitchCache& cache, const IO& io,
                                 const Feature::ILog &log);
  void updateISPFrameMetaInfo();
  void updateIOIn(IO& io, const MCNR::P2Usage& p2Usage);
  MRectF calF0Roi(const FrameSetting& setting, const MCNR::P2Usage& p2Usage);
  void printCATLog(const MCNR::P2UsageMap& usages) const;
  void refineOdtIn(IO::InData& in);
  PPUtil::ClipInfo parseWarpPts(const LazyImg& f0WMP,
                                const FrameSetting& setting,
                                const MCNR::P2Usage& p2Usage);
  WarpInfo prepareInlineWarpInfo(const LazyImg& f0WMP,
                                 const FrameSetting& setting,
                                 const MCNR::P2Usage& p2Usage);

 private:
  static void allocateBuffer(const std::atomic<bool>& abort,
                             const Usage& usage, PoolTable& table);
  static void allocateCB(const mcam::IImageBuffer* img,
                         const PoolConfig::CBParam& cbParam);
  static void releaseCB(const mcam::IImageBuffer* img,
                        const PoolConfig::CBParam& cbParam);

  static void releasePartialBuffers(PoolTable& table);
  static void pushPartialBuffer(const PoolTable& table,
                                std::list<BufferPoolCtrl>& list);

 private:
  enum class State { NONE, READY, FAIL };
  enum class ReleaseType { NONE, PARTIAL_RELEASE, STATIC_RELEASE };
  PPUtil::UserID mUser;
  std::string mUserAiSeg;
  State mState = State::NONE;
  bool mPrintIO = false;
  bool mPrintBPMap = false;
  LogLevel mLogLevel;

  Config mConfig;

  Usage mUsage;
  MCNR::PlatInfo mMCNRPlat;
  MCNR::P2UsageMap mMCNRUsageMap;
  using StaticPassValuePtr = std::shared_ptr<StaticPassValue>;
  std::unordered_map<SENSOR_ID, StaticPassValuePtr> mStaticPassValueMap;
  size_t mBatchNum = 0;
  bool mUseFatPool = false;
  bool mUsePoolCB = false;
  bool mForcePPPool = false;
  bool mUsePPPool = false;
  bool mNeedRegFWMVP = false;
  EImageFormat mImg3oFmt = eImgFmt_UNKNOWN;
  int mBufferRound = 0;
  bool mBatchTuning = false;
  int mForceWpeTuning = 0;
  int mForceLWpe = 0;
  int mForceHwMvp = 0;
  int mForceHwMM = 0;
  int mForceHwMEL1 = 0;
  int mForceHwMMGyro = 1;
  int mForceXtr = 0;
  int mForceIspVer = 0;
  int mForceSecure = 0;
  int mForceF0DS = 0;
  ReleaseType mReleaseType = ReleaseType::NONE;
  int mForceNRX = -1;
  int mForceNRXCost = -1;
  int mForceIsoThres = -1;
  int mForceIsoOffset = -1;
  int mForcePowerMode = -1;
  int mForceRingBuf = -1;
  unsigned mUsePFTMask = 0;
  int mForceTncCurr = 0;
  int mForceCsmcsoN2 = 0;
  bool mForceGyroLatest = false;
  bool mForceFWCost = false;
  bool mForceSeqEnq = false;
  bool mDebugMgr = false;
  bool mIsNDD = false;
  bool mIDIRemoval = false;
  bool mSeqEnq = false;

  SensorContextMap mSensorContextMap;
  mtk_isp_buf_info mISPHalInfo;
  AISegInfo mAISegInfo;
  size_t mTunBufSize = 256;
  size_t mSttBufSize = 256;
  size_t mFstBufSize = 256;
  size_t mFmb0BufSize = 256;
  size_t mFmb1BufSize = 256;

  size_t mSWHistBufSize = 256;

  size_t mFWMEFstSize = 0;
  size_t mFWMMFstSize = 0;
  size_t mFWMMMilSize = 0;

  size_t mCsmcsoSize = 0;

  size_t mGyroBufSize = 32*24*4;
  size_t mValidGyroNum = 24;
  MSize  mGyroMVSize = MSize(32, 24);

  PoolTable mPool;
  std::map<PPUtil::SENSOR_ID, PathEngine> mEngines;
  std::map<PPUtil::SENSOR_ID, std::shared_ptr<TuningUtils::IOdtUtils>> mOdtMap;
  std::map<PPUtil::SENSOR_ID, MCNR::SwitchCache> mSwitchMap;

  std::thread mBufferThread;
  std::atomic<bool> mBufferThreadAbort;

  std::shared_ptr<FWMVP::IFWMVPAdapter> mFWMVPAdapter = NULL;
  std::shared_ptr<NSCam::Utils::GyroMVProvider> mpGyroMVProvider = nullptr;
  std::map<PPUtil::SENSOR_ID, std::shared_ptr<AisegHal>> mAisegHalMap;
  std::shared_ptr<IAisegContainer> mAisegContainer;
  std::shared_ptr<ImgStreamCtrlMetaUtil> mCtrlMetaUtil;
  std::shared_ptr<GSyncMonitor> mpGSyncMonitor = nullptr;

  uint32_t mTuningAction = (uint32_t)-1;

  MBOOL mOdt_enable = MFALSE;
  SecPolicy mSecPolicy;

  LazyImg mMmapDs1ZeroCur;
  std::vector<std::pair<MSize, LazyImg>> mMmapDs1Zeros;
  std::unique_ptr<ISPFrameInfoUtil> mISPFrameInfoUtil;
  LazyImg mDummyAISegMap;
  std::unique_ptr<SkipMgr> mSkipMgr;

  struct MEStaticData {
    using MEUsage = MCNR::MEUsage;

    LazyImg mMV0;
    LazyImg mMV1;
    LazyImg mMV0_PREV;
    LazyImg mMV1_PREV;
    LazyImg mFMB0;
    LazyImg mFMB1;

    bool valid() const;
  };

  // Only for pure HWME mode. Reserve one set l0 size - data for all sensors.
  MEStaticData mMEStatic;

  struct Img4oF0StaticData {
    ImgBuffer mIMG4O_F0_R;
    ImgBuffer mIMG4O_F0_W;

    bool valid() const;
  };

  Img4oF0StaticData mImg4oF0Static;
};

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_P2GMGR_P2GMGR_H_
