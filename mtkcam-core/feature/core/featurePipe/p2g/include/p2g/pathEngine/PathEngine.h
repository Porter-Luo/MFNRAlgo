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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_PATHENGINE_PATHENGINE_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_PATHENGINE_PATHENGINE_H_

// DO NOT add include header without UT check
#include <list>
#include <utility>
#include <vector>
#include <map>
#include <memory>

#include "PathEngine_type.h"
#include "PathEngine_log.h"
// DO NOT add include header without UT check

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

class PathEngine_Config {
 public:
  enum FenceGroup {
    FENCE_GROUP_NONE = 0,
    FENCE_GROUP_A,
    FENCE_GROUP_B,
  };
  signed mSensorID = -1;
  unsigned mLogLevel = 0;
  unsigned mFPS = 30;
  unsigned mPrevFps = 30;
  bool mIsSMVR = false;
  bool mIsBokeh = false;
  MSize mMaxInSize;
  bool mIsGroupA = false;
  bool mIsGroupB = false;
  bool mIsNDD = false;
  bool mIsODT = false;
  bool mIsSecure = false;
  MCNR::PlatInfo mMCNRPlat;
  MCNR::P2Usage mMCNRUsage;
  bool mProvideME = false;
  bool mProvideStt = false;
  bool mUseNRX = false;
  bool mUseNRXCost = false;
  bool mNeedCost = false;
  bool mUseZeroTNRWO = true;
  bool mUseRingBuffer = false;
  bool mUseHWMM = false;
  bool mUseHWMMGyro = true;
  bool mUsePFT = false;
  bool mIDIRemoval = false;
  bool mUseTncPrev = true;
  bool mUseCsmcsoN2 = false;
  bool mIsSeqEnque = false;

 public:
  template <typename Log>
  void print(Log& log) const {
    log.print("sID=%D logLV=%d fps=%d smvr(%d) bokeh(%d) maxIn(%dx%d) "
              "ProvideME=%d ProvideStt=%d "
              "HWMM(w/gyro)=%d(%d) PFT=%d RingBuffer=%d secure=%d "
              "isGpA=%d isGpB=%d isNdd=%d isOdt=%d NRX=(%d/cost %d) "
              "zeroTNRWO=%d seqEnq=%d",
               mSensorID, mLogLevel, mFPS, mIsSMVR, mIsBokeh,
               mMaxInSize.w, mMaxInSize.h,
               mProvideME, mProvideStt,
               mUseHWMM, mUseHWMMGyro, mUsePFT, mUseRingBuffer,
               mIsSecure, mIsGroupA, mIsGroupB, mIsNDD, mIsODT, mUseNRX,
               mUseNRXCost, mUseZeroTNRWO, mIsSeqEnque);
    mMCNRUsage.print(log, " MCNR:");
  }
};

class PathEngine_Usage {
 public:
  signed mSensorID = -1;
  unsigned mLogLevel = 0;
  unsigned mFPS = 30;
  unsigned mPrevFps = 30;
  bool mIsSMVR = false;
  MSize mMaxInSize;

  MCNR::DSMode mDSMode = MCNR::DSMode::UNKNOWN;
  MCNR::LowPowerMode mLowPowerMode = MCNR::LowPowerMode::OFF;
  unsigned mLayer = 0;
  unsigned mTNRLayer = 0;  // Layer of TNR (not IDI)
  bool mIsInWarp = false;
  bool mIsEarlyEnque = false;
  bool mUseME = true;
  bool mIsInkMode = false;
  int mInkMode = -1;
  bool mIsAIInkMode = false;
  bool mProbeDL = false;
  bool mIsNDD = false;
  bool mIsODT = false;
  bool mUseZoomFlow = false;
  float mZoomResMargin = 1.0f;
  MRect mZoomResShift;
  bool mUsePFT = false;
  bool mUseTncPrev = true;
  bool mUseCsmcsoN2 = false;
  bool mUseNRX = false;
  bool mUseNRXCost = false;
  bool mNeedCost = false;
  bool mUseZeroTNRWO = true;
  bool mIsBokeh = false;

  MCNR::MEMode mMEMode = MCNR::MEMode::UNKNOWN;
  MSize mME0Size;
  MSize mME1Size;
  MSize mMEMILSize;
  MSize mMEConfSize;
  MMapSizes mMMapSizes;
  MSize mMV0Size;
  MSize mMV1Size;
  MSize mFmb0Size;
  MSize mFmb1Size;

  MSize mP1F0Size;
  MSize mP1F1Size;
  MSize mP1MESize;
  MSize mAISegMapSize;
  MSize mWMPSize;
  MSize mBMPF0Size;
  MSize mBMPF1Size;

  DSInfos mDSInfos;
  MCNRSizes mFnSizes;
  MCNRSizes mConfSizes;
  MCNRSizes mVBISizes;
  MCNRSizes mWTSizes;
  MCNRRatios mRatios;
  unsigned mIDILayer = 0;
  MSize mIDISize;

  bool mLoopME0 = false;
  bool mNeedGenP1F0 = false;
  bool mNeedGenP1F1 = false;
  bool mNeedGenP1ME = false;
  bool mUseRingBuffer = false;
  bool mUseHWCost = false;

  HwSelector mHwSelector;
  PortSelector mPortSelector;

 public:
  template <typename Log>
  void print(Log& log) const {
    log.print("sID=%d logLV=%d fps=%d maxIn(%dx%d) "
              "ds=%s layer=%d inWarp=%d zoom=%d "
              "zMargin/shift=%f(%d,%d,%dx%d) "
              "early=%d me=%d(%s) me0/1/conf=(%dx%d)/(%dx%d)/(%dx%d) "
              "mv0/1=(%dx%d)/(%dx%d) fmb0/1=(%dx%d)/(%dx%d) "
              "MIL=(%dx%d) PFT=%d NRX=(%d/cost %d) zeroTNRWO=%d",
              mSensorID, mLogLevel, mFPS, mMaxInSize.w, mMaxInSize.h,
              toName(mDSMode), mLayer, mIsInWarp,
              mUseZoomFlow, mZoomResMargin, mZoomResShift.p.x,
              mZoomResShift.p.y, mZoomResShift.s.w, mZoomResShift.s.h,
              mIsEarlyEnque, mUseME, toName(mMEMode),
              mME0Size.w, mME0Size.h, mME1Size.w, mME1Size.h,
              mMEConfSize.w, mMEConfSize.h,
              mMV0Size.w, mMV0Size.h, mMV1Size.w, mMV1Size.h,
              mFmb0Size.w, mFmb0Size.h, mFmb1Size.w, mFmb1Size.h,
              mMEMILSize.w, mMEMILSize.h,
              mUsePFT, mUseNRX, mUseNRXCost, mUseZeroTNRWO);
    log.printSizes(" mmap", mMMapSizes);
    log.print(" p1F0/F1/ME=(%dx%d)/(%dx%d)/(%dx%d)",
              mP1F0Size.w, mP1F0Size.h, mP1F1Size.w, mP1F1Size.h,
              mP1MESize.w, mP1MESize.h);
    log.printSizes(" FN", mFnSizes);
    log.printSizes(" CONF", mConfSizes);
    log.printSizes(" VBI", mVBISizes);
    log.printSizes(" WT", mWTSizes);
    log.print(" idi=%d/(%dx%d) loopME0=%d, needGenP1(F0/F1/ME)=(%d/%d/%d)",
              mIDILayer, mIDISize.w, mIDISize.h, mLoopME0,
              mNeedGenP1F0, mNeedGenP1F1, mNeedGenP1ME);
    log.print(" inkMode=%d probeDL=%d IsNDD=%d IsODT=%d",
              mInkMode, mProbeDL, mIsNDD, mIsODT);
    mHwSelector.print(log);
    mPortSelector.print(log);
  }
};

class RingBufferPools {
  using Usage = PathEngine_Usage;

 public:
  struct RingBuf {
    int32_t MAX_RING_SIZE = 0;
    int32_t curCount = 0;
    std::vector<LazyImg> buffers;

    void update() {
      if (MAX_RING_SIZE) ++curCount %= MAX_RING_SIZE;
    }
  };

  RingBuf mIMG4O_F0;
  RingBuf mIMG4O_F1;
  MCNR::MCNR_ARRAY<RingBuf> mIMG3O_FN;
  MCNR::MCNR_ARRAY<RingBuf> mTNRMO_FN;
  MCNR::MCNR_ARRAY<RingBuf> mVBI_FN;
  RingBuf mNRX;
  RingBuf mTRAW_STT;
  RingBuf mME_IN;
  RingBuf mMV0;
  RingBuf mMV1;
  RingBuf mCONF;
  MCNR::MCNR_ARRAY<RingBuf> mCIs;
  RingBuf mMMAPs_0;
  RingBuf mMMAPs_1;
  RingBuf mMMAPs_2;
  RingBuf mMMAPs_3;

 public:
  bool init(const Usage& usage, const PoolTable &pools);
  template <typename Log>
  void print(Log& log) const {
    log.print("IMG4O_F0.MAX_RING_SIZE(%d), IMG4O_F1.MAX_RING_SIZE(%d), "
              "NRX.MAX_RING_SIZE(%d), TRAW_STT.MAX_RING_SIZE(%d), "
              "ME_IN.MAX_RING_SIZE(%d), MV0.MAX_RING_SIZE(%d), "
              "MV1.MAX_RING_SIZE(%d), CONF.MAX_RING_SIZE(%d), "
              "MMAPs_0.MAX_RING_SIZE(%d), MMAPs_1.MAX_RING_SIZE(%d), "
              "MMAPs_2.MAX_RING_SIZE(%d), MMAPs_3.MAX_RING_SIZE(%d), ",
              mIMG4O_F0.MAX_RING_SIZE, mIMG4O_F1.MAX_RING_SIZE,
              mNRX.MAX_RING_SIZE, mTRAW_STT.MAX_RING_SIZE,
              mME_IN.MAX_RING_SIZE, mMV0.MAX_RING_SIZE,
              mMV1.MAX_RING_SIZE, mCONF.MAX_RING_SIZE,
              mMMAPs_0.MAX_RING_SIZE, mMMAPs_1.MAX_RING_SIZE,
              mMMAPs_2.MAX_RING_SIZE, mMMAPs_3.MAX_RING_SIZE);
    log.print("IMG3O_FN.MAX_RING_SIZE :");
    for (const auto& e : mIMG3O_FN) {
      log.print("[%d], ", e.MAX_RING_SIZE);
    }
    log.print("TNRMO_FN.MAX_RING_SIZE :");
    for (const auto& e : mTNRMO_FN) {
      log.print("[%d], ", e.MAX_RING_SIZE);
    }
    log.print("VBI_FN.MAX_RING_SIZE :");
    for (const auto& e : mVBI_FN) {
      log.print("[%d], ", e.MAX_RING_SIZE);
    }
    log.print("CIs.MAX_RING_SIZE :");
    for (const auto& e : mCIs) {
      log.print("[%d], ", e.MAX_RING_SIZE);
    }
  }
};

class SMVRInfo {
 public:
  explicit SMVRInfo(int32_t logLevel = 0): mSMVRLogLevel(logLevel) {}
  void updateMain(const PEU_Board &bb);
  void updateForLastRun(const IO& io);

 public:
  // common
  int32_t mSMVRLogLevel = 0;
  bool mResetTNR = true;
  int32_t mBatchIdx = 0;
  unsigned mBatchNum = 0;

  // Tuning
  BPSrcImg mTR_ME_L1_TUN;
  BPSrcImg mME_A_TUN;
  BPSrcImg mTR_HWMVP_TUN;
  MCNR::MCNR_ARRAY<BPSrcImg> mTR_DS_CURR_TUN_FN;
  MCNR::MCNR_ARRAY<BPSrcImg> mLTR_DS_PREV_TUN_FN;
  BPSrcImg mLTR_VBI_TUN;
  MCNR::MCNR_ARRAY<BPSrcImg> mLTR_CONF_TUN_FN;
  MCNR::MCNR_ARRAY<BPSrcImg> mDIP_TUN_FN;
  BPSrcImg mPMDP_TUN;
  BPSrcImg mPQDIP_TUN;
  BPSrcImg mWPE_W_TUN;
  BPSrcImg mFWME_A_FST;
  BPSrcImg mME_GYRO;
  BPSrcImg mICGYRO_MIL;
  BPSrcImg mICGYRO_MM_FST;

  // sync_notify/wait: mk_todo
  BPSrcSync mDIP_F1_SYNC;
  BPSrcSync mTRAW_STT_SYNC;
  BPSrcSync mFWME_A_FST_SYNC;
  BPSrcSync mME_MVP_SYNC;
  BPSrcSync mDIP_TUN_SYNC;

  BPSrcFence mME_L1_TO_ME_M2;      // mode2
  BPSrcFence mME_L1_TO_ME_M3;      // mode3

  BPSrcFenceList mvDIP_F1_TO_NEXT_PRV_DS_F1;

  BPSrcSync mME_N_ENQ_DONE;
  BPSrcSync mDS_N_ENQ_DONE;
  BPSrcSync mDIP_N_ENQ_DONE;
};

class PathEngine {
 public:
  using InMode = MCNR::InMode;
  using OutMode = MCNR::OutMode;
  using MEMode = MCNR::MEMode;

  using UserID = PPUtil::UserID;
  using Config = PathEngine_Config;
  using Usage = PathEngine_Usage;
  using Board = PEU_Board;
  using RingBuf = RingBufferPools::RingBuf;

  using Attr = PEU::Attr;

 public:
  PathEngine();
  explicit PathEngine(const UserID& user);
  ~PathEngine();
  bool init(const Config &config, const PoolTable &pool);
  bool uninit();

  Path calculate(const std::vector<IO>& ios);
  void calculate_skip(const std::vector<IO>& ios);

 private:
  enum class State { NONE, READY, FAIL };
  struct META_IN_T;
  struct META_OUT_T;
  struct IMG_OUT_T;
  struct DS_OUT_T;
  struct OUT_T;
  struct TUN_T;
  struct DIP_T;
  struct PQDIP_T;
  struct WPE_T;
  struct TRAW_T;
  struct FWMVP_T;

  struct PathBlocks {
    Board mBB;
    Board* mpBB = &mBB;
    SubPath mInRefine;
    SubPath mInTraw;
    SubPath mWMP;
    SubPath mME_GYRO;
    SubPath mME_IN;
    SubPath mME_R1;
    SubPath mME_R2;
    SubPath mME_MVP;
    SubPath mAISeg_WPE;
    SubPath mDS_CURR;
    SubPath mDS_PREV;
    SubPath mCONF;
    SubPath mWT1;
    SubPath mNRX;
    SubPath mDIP;

    PathBlocks() {}
    PathBlocks(const PathBlocks& pb);
    PathBlocks& operator=(const PathBlocks& pb);
  };

 private:
  bool checkUserName();
  bool checkConfig(const Config& config);
  void checkIO(const std::vector<IO>& ios);
  void checkIO(const IO& io);
  bool initUsage(const Config& config);
  bool initPool(const PoolTable& pool);

  FrameSetting initFrameSetting(const FrameSetting& inSetting);

  void generatePath_SMVR(Path& path, const std::vector<IO>& ios);
  void generatePath_LowLatency(Path& path, const IO& io);
  void generatePath_SS(Path& path, const IO& io);
  void generateSubPath_MCNR(PathBlocks& pb, const IO& io,
                            const SMVRInfo& smvrInfo = SMVRInfo());
  void generateSubPath_Skip(const IO& io,
                            const SMVRInfo& smvrInfo = SMVRInfo());
  void generateSubPath_VLPNR(PathBlocks& pb, const IO& io,
                             const SMVRInfo& smvrInfo = SMVRInfo());
  void generateSubPath_HWME(PathBlocks& pb, const IO& io,
                             const SMVRInfo& smvrInfo = SMVRInfo());
  void generateSubPath_SS(PathBlocks& pb, const IO& io,
                          const SMVRInfo& smvrInfo = SMVRInfo());
  void generatePath(Path& path, const IO& io);
  void generatePath_Skip(const IO& io);
  void generatePath_VLPNR(Path& path, const IO& io);
  void generatePath_HWME(Path& path, const IO& io);
  void setPathOrderMCNR(Path& path, PathBlocks& pb) const;
  void setPathOrderVLPNR(Path& path, PathBlocks& pb) const;
  void setPathOrderHWME(Path& path, PathBlocks& pb) const;
  void setPathOrderSS(Path& path, PathBlocks& pb) const;
  void setPathGroupSync(PathBlocks& pb,
                        const GroupSync& sync,
                        unsigned syncID) const;
  void updatePathGroupSync(Board& bb,
                           const GroupSync& sync,
                           unsigned syncID) const;
  bool hasNonUfoOut(const BPOutMap::IMG_OUT_T& imgOut) const;
  void extractOut(BPOutMap& inOut, const IO& io) const;
  void extractOut_Skip(BPOutMap& inOut, const IO& io) const;
  void printGFence(const unsigned reqNo,
                   const LazyGFence& gfence, GFence_PT gfenceType) const;
  void prepareGroupFence(PathEngine::Board& bb, const GroupSync& sync,
                         const unsigned reqNo, bool bIsSkipFlow = false) const;
  void prepareBoard(Board& bb, const BPOutMap& inOut, const IO& io,
                    const SMVRInfo &smvrInfo = SMVRInfo()) const;
  void prepareFenceTable(Board& bb, const IO& io, const BPOutMap& out,
                         const SMVRInfo& smvrInfo, unsigned syncID) const;
  void prepareBoard_Skip(Board& bb, BPOutMap& inOut, const IO& io,
                      const SMVRInfo &smvrInfo = SMVRInfo()) const;
  void prepareFenceTable_Skip(Board& bb, const IO& io, const SMVRInfo& smvrInfo,
                              unsigned syncID) const;
  void prepareBoard_CommonInOut(Board& bb, const SMVRInfo &smvrInfo,
                                const BPOutMap::IMG_OUT_T& imgOut);
  void refineLOOP_IN(SubPath& path, Board& bb) const;

  void prepareMCNRPreProc(SubPath& path, Board& bb) const;
  void prepareMCNRPreProc_Basic(SubPath& path, Board& bb) const;
  void refineP1_IN(SubPath& path, Board& bb) const;

  void prepareWMP(SubPath& path, Board& bb) const;
  void prepareME_IN_L0(SubPath& path, Board& bb) const;
  void prepareME_IN_L1(SubPath& path, Board& bb) const;
  void prepareME_IN_L1_PREV(SubPath& path, Board& bb) const;
  void refineME_IN(SubPath& path, Board& bb) const;
  void prepareME_R1(SubPath& path, Board& bb) const;
  void prepareME_R2(SubPath& path, Board& bb) const;
  void prepareMEInfo_R1_Skip(Board& bb) const;
  void prepareMEInfo_R2_Skip(Board& bb) const;
  void prepareME_MVP(SubPath& path, Board& bb) const;
  void prepareFWME_M0(SubPath& path, Board& bb) const;
  void prepareHWME_M0(SubPath& path, Board& bb) const;
  void prepareGyro(SubPath& path, Board& bb) const;
  void prepareFWMM(SubPath& path, Board& bb) const;
  void prepareHWME_M1(SubPath& path, Board& bb) const;
  void prepareFWMVP(SubPath& path, Board& bb) const;
  void prepareHWMVP(SubPath& path, Board& bb) const;
  void prepareFWME_M2(SubPath& path, Board& bb, PEU::Stage st) const;
  void prepareHWME_M2(SubPath& path, Board& bb, PEU::Stage st) const;
  void prepareFWME_M3(SubPath& path, Board& bb, PEU::Stage st) const;
  void prepareHWME_M3(SubPath& path, Board& bb, PEU::Stage st) const;

  void prepareAISeg_WPE(SubPath& path, Board& bb) const;
  void prepareDS_CURR(SubPath& path, Board& bb) const;
  void prepareDS_PREV(SubPath& path, Board& bb) const;
  void prepareDS_TNR_VBI(SubPath& path, Board& bb) const;
  void prepareDIP_IN_CONF(SubPath& path, Board& bb) const;
  void prepareDIP_IN_WT1(SubPath& path, Board& bb) const;
  void prepareDIP_IN_WT0(SubPath& path, Board& bb) const;
  void prepareDIP_IN_NRX(SubPath& path, Board& bb) const;
  void prepareDIP(SubPath& path, Board& bb,
                  const BPOutMap::META_OUT_T& metaOut,
                  const BPOutMap::IMG_OUT_T& imgOut) const;
  void prepareDIP_SS(SubPath& path, Board& bb,
                     const BPOutMap::META_OUT_T& metaOut,
                     const BPOutMap::IMG_OUT_T& imgOut) const;
  void prepareDIP_IDI(SubPath& path, Board& bb, const LazyImg& tnrso) const;
  void prepareDIP_B1(SubPath& path, Board& bb) const;
  BPOutMap::IMG_OUT_T selectInkImgOut(const BPOutMap::IMG_OUT_T& imgOut) const;
  MRectF applyTrans(const char* name,
                    const P2G::DomainTransform& tran,
                    const MRectF& origCrop,
                    const MSize& inSize);
  void setPMDPCrop(Board& bb, const LazyImg& inImg, const LazyImg& outImg);
  void preparePMDP(SubPath& path, Board& bb,
                   const BPOutMap::IMG_OUT_T& imgOut);
  void prepareInkPQDIP(SubPath& path, Board& bb,
                       const BPOutMap::IMG_OUT_T& imgOut) const;
  void prepareLoopOut(const Board& bb, const IO& io) const;
  void prepareMEInfo(const Board& bb, const IO& io) const;
  void prepareSttInfo(const Board& bb, const IO& io) const;

  void fillImgOut(PEU& p2hw, const BPOutMap::IMG_OUT_T& imgOut) const;
  void fillMetaOut(PEU& p2sw, const BPOutMap::META_OUT_T& metaOut) const;
  void fillDIP_SW(PEU& peu, const DIP_T& dip) const;
  void fillPQDIP_SW(PEU& peu, const PQDIP_T& pqdip) const;
  void fillWPE_SW(PEU& peu, const WPEInfo& wpeInfo) const;
  void fillWPE_SW_WT(PEU& peu, const WPEInfo& wpeInfo) const;
  void fillTRAW_SW(PEU& peu, const TRAW_T& traw,
                   HwSelector::TRAWParam* pCustParam = NULL) const;
  void fillFWMVP_SW(PEU& peu, const FWMVP_T& fwmvp) const;
  void fillDIP_HW(PEU& peu, const DIP_T& dip) const;
  void fillPQDIP_HW(PEU& peu, const PQDIP_T& pqdip) const;
  void fillWPE_HW(PEU& peu, const WPE_T& wpe) const;
  void fillWPE_TNR_HW(PEU& peu, const WPE_T& wpe) const;
  void fillTRAW_HW(PEU& peu, const TRAW_T& traw,
                   HwSelector::TRAWParam* pCustParam = NULL) const;
  void fillHWCost_FST(PEU& p2hw, const Board& bb) const;
  void updatePQDIPCrop(PEU &hw) const;
  void setPQCtrl_SW(PEU &sw, const PEU &hw) const;

  int getInkRatio() const;
  LazyImg getRingBuffer(RingBuf& ringBuf, const MRect& crop = MRect()) const;
  PEU& makePEU(std::list<PEU>& path,
               PEU::Stage stage, uint32_t batchIdx = 0) const;
  PEU& makeTunPEU(std::list<PEU>& subPath,
                  PEU::Stage stage,
                  const BPSrcImg& tun,
                  const Board& bb) const;
  LazyImg makeWpeTun() const;
  LazyImg findBestMMap(const MSize& target,
                       const MMapSizes& sizes,
                       const MCNR::MMAP_ARRAY<BPSrcImg>& mmaps) const;
  void pushBreak(Path& path, const char* name) const;
  void pushEnqueBreak(std::list<PEU>& subPath) const;
  void pushZero(SubPath& path, const BPSrcImg& img) const;

  void checkBoard(const char* name, const IO& io, const Board& bb) const;
  void checkPath(const char* name, const IO& io, PathTable& table) const;
  void checkPath(const char* name, const IO& io, Path& path) const;
  bool verify(const IO& io, const Board& bb) const;
  bool verify(const IO& io, const Path& path) const;
  const char* toStr(State state) const;

 private:
  State mState = State::NONE;
  bool mPrintIO = false;
  bool mCheckPath = false;
  int32_t mForceDip0Mmap = -1;
  bool mCrossNodeGSync = false;
  bool mMeFrameDoneSync = false;
  bool mNeedHack = false;
  bool mMEInkMode0 = false;
  UserID mUser;
  Config mConfig;
  Usage mUsage;
  PoolTable mPool;
  std::shared_ptr<RingBufferPools> mpRingPool = nullptr;

  int32_t mSMVRLogLevel = 0;
  const MUINT32 NO_FENCE = 0;
};

template <typename... Args>
void appendSW(Path& path, SubPath& subPath) {
  path.splice(subPath.mSW);
}

template <typename... Args>
void appendHW(Path& path, SubPath& subPath) {
  path.splice(subPath.mHW);
}

template <typename... Args>
void appendSW(Path& path, SubPath& firstSubPath, Args&&... args) {
  appendSW(path, firstSubPath);
  appendSW(path, std::forward<Args>(args)...);
}

template <typename... Args>
void appendHW(Path& path, SubPath& firstSubPath, Args&&... args) {
  appendHW(path, firstSubPath);
  appendHW(path, std::forward<Args>(args)...);
}

template <typename... Args>
void appendSW(std::list<PEU>& peus, SubPath& subPath) {
  peus.splice(peus.end(), subPath.mSW);
}

template <typename... Args>
void appendHW(std::list<PEU>& peus, SubPath& subPath) {
  peus.splice(peus.end(), subPath.mHW);
}

template <typename... Args>
void appendSW(std::list<PEU>& peus, SubPath& firstSubPath, Args&&... args) {
  appendSW(peus, firstSubPath);
  appendSW(peus, std::forward<Args>(args)...);
}

template <typename... Args>
void appendHW(std::list<PEU>& peus, SubPath& firstSubPath, Args&&... args) {
  appendHW(peus, firstSubPath);
  appendHW(peus, std::forward<Args>(args)...);
}

template <typename SyncT1, typename SyncT2, typename... Args>
void appendSW(Path& path, const SyncT1& prevDone, const SyncT2& currDone,
              SubPath& firstSubPath, Args&&... args);

template <typename SyncT1, typename SyncT2, typename SyncT3, typename SyncT4,
          typename... Args>
void appendHW(Path& path, const SyncT1& prevEnqD, const SyncT2& currEnqD,
              const SyncT3& syncWait, const SyncT4& syncNotify,
              SubPath& firstSubPath, Args&&... args);

void addFrameDoneNotify(Path& path, const BPSrcSyncList& notifyList);
void addFrameDoneWait(Path& path, const BPSrcSyncList& waitList);

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_PATHENGINE_PATHENGINE_H_
