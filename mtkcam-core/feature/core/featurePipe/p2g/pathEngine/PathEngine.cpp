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

// DO_NOT_ADD_OTHER_HEADER
#include <p2g/pathEngine/PathEngine.h>
#include <mtkcam-core/feature/pputil/AutoLog.h>
#include <p2g/p2gMgr/SkipMgr.h>
// DO_NOT_ADD_OTHER_HEADER
#include <algorithm>
#include <chrono>
#include <list>
#include <string>
#include <utility>
#include <vector>
#include <memory>
#include <queue>

#ifdef _LOCAL_HOST_UT_
// #include "test/UT_LogUtil.h"
#else  // _LOCAL_HOST_UT_
#include <mtkcam-core/feature/pputil/PropUtil.h>
#include <p2g/pathEngine/mtkcam_dep/depend_log.h>
#include "../DebugControl.h"
#define PIPE_CLASS_TAG "P2G_PathEngine"
#define PIPE_TRACE TRACE_P2G_PATH_ENGINE
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);
#endif  // _LOCAL_HOST_UT_

#ifdef SIZEOF
#undef SIZEOF
#endif
#define SIZEOF(array) (sizeof(array)/sizeof(array[0]))

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {


constexpr int NUM_CLEAN_TRAW_OUT = 3;

using Hide::makeLazyImg;
using Hide::makeZeroImg;
using Hide::makeSync;
using Hide::makeSyncIf;
using Hide::makeWaitSync;
using Hide::makeNotifySync;
using Hide::toOutAttr;
using Hide::makeFence;
using Hide::makeFenceIf;
using Hide::updateFence;
using Hide::updateFenceIf;
using Hide::makeGroupASyncPrev;
using Hide::makeGroupASyncCurr;
using Hide::makeGroupBSyncCurr;
using Hide::makeGroupBSyncNext;

static auto makeLazyImgIfNull = [](BPSrcImg& img, auto&&... args) {
  if (!img)
    img = Hide::makeLazyImg(std::forward<decltype(args)>(args)...);
};

static auto makeZeroImgIfNull = [](BPSrcImg& img, auto&&... args) {
  if (!img)
    img = Hide::makeZeroImg(std::forward<decltype(args)>(args)...);
};

using PPUtil::AutoLog;

using HS = HwSelector;

static void printQ(const char* str) {
  MY_LOGD("%s", str);
}
static void (*sLogPrinter)(const char*) = printQ;

static void printConfig(const char* str) {
  MY_LOGI("%s", str);
}
static void (*configLogPrinter)(const char*) = printConfig;

MRect toCrop(const MSize& s) {
  return MRect(s.w, s.h);
}

bool isValid(const MRectF& rec) {
  return rec.s.w && rec.s.h;
}

bool isValid(const MSize& size) {
  return size.w > 0 && size.h > 0;
}

bool isValid(const MSizeF& size) {
  return size.w > 0.0f && size.h > 0.0f;
}


MRect toUnionCrop(const MRectF& crp, const MSize& maxSize, const MRect& shift) {
  MRect out = MRect(MPoint(crp.p.x, crp.p.y),
                    MSize(std::ceil(crp.s.w), std::ceil(crp.s.h)));
  int tmpX = std::max<int>((out.p.x - shift.p.x), 0);
  int tmpY = std::max<int>((out.p.y - shift.p.y), 0);
  out.p.x = (tmpX & ~7);
  out.p.y = (tmpY & ~7);
  out.s.w = (out.s.w + shift.s.w + ((tmpX - out.p.x) << 1) + 1) & ~1;
  out.s.h = (out.s.h + shift.s.h + ((tmpY - out.p.y) << 1) + 1) & ~1;
  out.s.w = (out.p.x + out.s.w) > maxSize.w ? maxSize.w - out.p.x : out.s.w;
  out.s.h = (out.p.y + out.s.h) > maxSize.h ? maxSize.h - out.p.y : out.s.h;
  return out;
}

MVOID accumulateUnion(MRectF& dst, const MRectF& src) {
  if (isValid(dst)) {
    MPointF m;
    m.x = std::max(dst.p.x + dst.s.w, src.p.x + src.s.w);
    m.y = std::max(dst.p.y + dst.s.h, src.p.y + src.s.h);
    dst.p.x = std::min(dst.p.x, src.p.x);
    dst.p.y = std::min(dst.p.y, src.p.y);
    dst.s.w = m.x - dst.p.x;
    dst.s.h = m.y - dst.p.y;
  } else {
    dst = src;
  }
}

struct PathEngine::META_OUT_T {
  IMetadataPtr mAppOut = IMetadataPtr();
  IMetadataPtr mExAppOut = IMetadataPtr();
  IMetadataPtr mHalOut = IMetadataPtr();
};

struct PathEngine::IMG_OUT_T {
  LazyImg mIMG2O;
  LazyImg mIMG3O;
  LazyImg mWDMAO;
  LazyImg mWROTO;
  LazyImg mMMAPO;
  LazyImg mCONFO;
  MRect mCropUnion;
  std::vector<LazyImg> mPMDPOut;
};

struct PathEngine::OUT_T {
  META_OUT_T mMetaOut;
  IMG_OUT_T mImgOut;
};

struct PathEngine::TUN_T {
  TUN_T()
  {}

  explicit TUN_T(const Board& bb)
    : mAppInMeta(bb.mAppInMeta.get())
    , mHalInMeta(bb.mHalInMeta.get())
  {}

  IMetadataPtr mAppInMeta = IMetadataPtr();
  IMetadataPtr mHalInMeta = IMetadataPtr();
  LazyImg mP1STT;
  LazyImg mP2STT;
  LazyImg mTRSTT;

  IMetadataPtr mAppOutMeta = IMetadataPtr();
  IMetadataPtr mExAppOutMeta = IMetadataPtr();
  IMetadataPtr mHalOutMeta = IMetadataPtr();
  LazyImg mTuning;
};

struct PathEngine::DIP_T {
  DSInfo mDSInfo;
  BPSrcImg mIMGI;
  BPSrcImg mTuning;
  BPSrcImg mTRSTT;
  BPSrcImg mVIPI;
  BPSrcImg mRECI;
  BPSrcImg mRECI_D2;
  BPSrcImg mRECI_D3;
  BPSrcImg mTNRWI;
  BPSrcImg mTNRMI;
  BPSrcImg mTNRSI;
  BPSrcImg mTNRCI;
  BPSrcImg mTNRLI;
  BPSrcImg mTNRVBI;
  BPSrcImg mCSMCSI;
  BPSrcImg mCSMCSI_FW;
  BPSrcImg mCSMCSI_FW_DUMMY;
  BPSrcImg mBOKI;
  BPSrcImg mBOKMI;
  BPSrcImg mCSMCSO_FW;

  BPSrcImg mIMG2O;
  BPSrcImg mIMG3O;
  BPSrcImg mIMG4O;
  BPSrcImg mTNRWO;
  BPSrcImg mTNRMO;
  BPSrcImg mTNRSO;
  BPSrcImg mCSMCSO;
  BPSrcImg mCNRO;
  BPSrcImg mBOKMO;
};

struct PathEngine::PQDIP_T {
  DSInfo mDSInfo;
  BPSrcImg mIMGI;
  BPSrcImg mTuning;
};

struct PathEngine::WPE_T {
  DSInfo mDSInfo;
  WPEInfo mWpeInfo;
  bool mIS_MMAP = false;
  BPSrcImg mWPEI;
  BPSrcImg mVECI;
  BPSrcImg mVECI_Cost;
  BPSrcImg mTuning;
  BPSrcImg mWPEO;
  BPSrcImg mMASKO;

  operator bool() const {
    return static_cast<bool>(mWPEI.get());
  }
};

struct PathEngine::TRAW_T {
  DSInfo mDSInfo;
  MSize mRealInSize;
  BPSrcImg mDL_In;

  BPSrcImg mIMGI;
  BPSrcImg mTuning;

  BPSrcImg mYUV1O;
  BPSrcImg mYUV2O;
  BPSrcImg mYUV3O;
  BPSrcImg mYUV4O;
  BPSrcImg mYUV5O;
  BPSrcImg mMEO;
  BPSrcImg mFDO;
  BPSrcImg mSTTO;
  BPSrcImg mTIMGO;

  DSRatio mRatio_1O = DSRatio::ANY;
  DSRatio mRatio_2O = DSRatio::ANY;
  DSRatio mRatio_3O = DSRatio::ANY;
  DSRatio mRatio_4O = DSRatio::ANY;
  DSRatio mRatio_5O = DSRatio::ANY;
};

struct PathEngine::FWMVP_T {
  LazyImg mWMPI;
  LazyImg mWMP2O;
  LazyImg mWMP3O;
  LazyImg mWMP4O;
};

void SMVRInfo::updateMain(const PEU_Board &bb) {
  TRACE_FUNC_ENTER();
  mTR_ME_L1_TUN = bb.mTR_ME_L1_TUN;
  mME_A_TUN = bb.mME_A_TUN;
  mTR_HWMVP_TUN = bb.mTR_HWMVP_TUN;
  mTR_DS_CURR_TUN_FN = bb.mTR_DS_CURR_TUN_FN;
  mLTR_DS_PREV_TUN_FN = bb.mLTR_DS_PREV_TUN_FN;
  mLTR_VBI_TUN = bb.mLTR_VBI_TUN;
  mLTR_CONF_TUN_FN = bb.mLTR_CONF_TUN_FN;
  mDIP_TUN_FN = bb.mDIP_TUN_FN;
  mPMDP_TUN = bb.mPMDP_TUN;
  mPQDIP_TUN = bb.mPQDIP_TUN;
  mWPE_W_TUN = bb.mWPE_W_TUN;
  mFWME_A_FST = bb.mFWME_A_FST;
  mME_GYRO = bb.mME_GYRO;
  mICGYRO_MIL = bb.mICGYRO_MIL;
  mICGYRO_MM_FST = bb.mICGYRO_MM_FST;

  // Sync
  mTRAW_STT_SYNC = NULL;
  mFWME_A_FST_SYNC = bb.mFWME_A_FST_SYNC_NOTIFY;
  mME_MVP_SYNC = bb.mME_MVP_SYNC_NOTIFY;
  mDIP_TUN_SYNC = bb.mDIP_TUN_SYNC_NOTIFY;
  mDIP_F1_SYNC = NULL;

  mME_L1_TO_ME_M2 = bb.mFence.mME_L1_TO_ME_M2;          // mode2
  mME_L1_TO_ME_M3 = bb.mFence.mME_L1_TO_ME_M3;          // mode3

  mvDIP_F1_TO_NEXT_PRV_DS_F1 = std::move(bb.mFence.mvDIP_F1_TO_NEXT_PRV_DS_F1);

  mME_N_ENQ_DONE = bb.mME_N_ENQ_DONE;
  mDS_N_ENQ_DONE = bb.mDS_N_ENQ_DONE;
  mDIP_N_ENQ_DONE = bb.mDIP_N_ENQ_DONE;

  mResetTNR = false;

  TRACE_FUNC_EXIT();
}

void SMVRInfo::updateForLastRun(const IO& io) {
  TRACE_FUNC_ENTER();
  unsigned syncID = io.mFrameSetting.mReqNo;
  mDIP_F1_SYNC = makeSync("dipF1", syncID);

  TRACE_FUNC_EXIT();
}

bool RingBufferPools::init(const Usage& usage, const PoolTable &pools) {
  AutoLog log(sLogPrinter);
  bool ret = true;
  const auto &fs = usage.mFnSizes;
  const auto &vbs = usage.mVBISizes;
  const auto &cs = usage.mConfSizes;
  const auto &me1Size = usage.mME1Size;
  const auto &mv0Size = usage.mMV0Size;
  const auto &mv1Size = usage.mMV1Size;
  const auto &meConfSize = usage.mMEConfSize;
  const auto &mmapSizes = usage.mMMapSizes;

  #define MAKE_RING_BUFFER(pool, buffer, ringBuf, div, function, ...)          \
  ringBuf.MAX_RING_SIZE = pool.buffer.getNeed() / div;                         \
  for (int i = 0; i < ringBuf.MAX_RING_SIZE; i++) {                            \
    auto img = function(pool.buffer, ##__VA_ARGS__);                           \
    if (img == nullptr) {                                                      \
      ret = false;                                                             \
      MY_LOGE("RingBuffer make img(%s) FAIL!", #ringBuf);                      \
    } else {                                                                   \
      ringBuf.buffers.push_back(img);                                          \
    }                                                                          \
  }                                                                            \

  #define MAKE_ARRAY_RING_BUFFER(buffer, function, idx, size)                  \
  buffer[idx].MAX_RING_SIZE = pools.buffer[idx].getNeed();                     \
  for (int j = 0; j < buffer[idx].MAX_RING_SIZE; j++) {                        \
    auto img = function(pools.buffer[idx], size[idx]);                         \
    if (img == nullptr) {                                                      \
      ret = false;                                                             \
      MY_LOGE("RingBuffer make img(%s) FAIL!", #buffer);                       \
    } else {                                                                   \
      buffer[idx].buffers.push_back(img);                                      \
    }                                                                          \
  }                                                                            \

  MAKE_RING_BUFFER(pools, mIMG4O_F0, mIMG4O_F0, 1, makeZeroImg, fs[0],
                   MRect(MPoint(), fs[0]))
  MAKE_RING_BUFFER(pools, mIMG4O_F1, mIMG4O_F1, 1, makeLazyImg, fs[1])
  MAKE_RING_BUFFER(pools, mNRX, mNRX, 1, makeLazyImg, fs[1])
  MAKE_RING_BUFFER(pools, mTRAW_STT, mTRAW_STT, 1, makeLazyImg)
  MAKE_RING_BUFFER(pools, mME_IN, mME_IN, 1, makeLazyImg, me1Size)
  MAKE_RING_BUFFER(pools, mME_MV0, mMV0, 1, makeLazyImg, mv0Size, GImg::ERASE)
  MAKE_RING_BUFFER(pools, mME_MV1, mMV1, 1, makeLazyImg, mv1Size, GImg::ERASE)
  MAKE_RING_BUFFER(pools, mME_CONF, mCONF, 1, makeLazyImg, meConfSize)
  MAKE_RING_BUFFER(pools, mME_MMAP, mMMAPs_0, 1, makeLazyImg, mmapSizes[0])
  MAKE_RING_BUFFER(pools, mTNR_MMAP, mMMAPs_1, 3, makeLazyImg, mmapSizes[1])
  MAKE_RING_BUFFER(pools, mTNR_MMAP, mMMAPs_2, 3, makeLazyImg, mmapSizes[2])
  MAKE_RING_BUFFER(pools, mTNR_MMAP, mMMAPs_3, 3, makeLazyImg, mmapSizes[3])

  for (int i = 1; i < mIMG3O_FN.size(); i++) {
    if (!pools.mIMG3O_FN[i].getPool())
      break;
    MAKE_ARRAY_RING_BUFFER(mIMG3O_FN, makeLazyImg, i, fs)
  }
  for (int i = 1; i < mTNRMO_FN.size(); i++) {
    if (!pools.mTNRMO_FN[i].getPool())
      break;
    MAKE_ARRAY_RING_BUFFER(mTNRMO_FN, makeLazyImg, i, fs)
  }
  for (int i = 1; i < mVBI_FN.size(); i++) {
    if (!pools.mVBI_FN[i].getPool())
      break;
    MAKE_ARRAY_RING_BUFFER(mVBI_FN, makeLazyImg, i, vbs)
  }

  for (int i = 0; i < usage.mTNRLayer; ++i) {
    if (usage.mFnSizes[i] < usage.mMEConfSize) {
      mCIs[i].MAX_RING_SIZE = 3;
      for (int j = 0; j < mCIs[i].MAX_RING_SIZE; j++) {
        auto img = makeLazyImg(pools.mTNR_CONF, cs[i]);
        if (img == nullptr) {
          ret = false;
          MY_LOGE("RingBuffer make img(mTNR_CONF) FAIL!");
        } else {
          mCIs[i].buffers.push_back(img);
        }
      }
    }
  }

  print(log);
  return ret;
}

template <typename... Args>
void setGroupSyncWait(std::list<PEU>& hw, BPSrcSync& bp_sync,
                      const GroupSync& sync, Args&&... args) {
  if (!hw.empty()) {
    auto &peu = hw.back();
    bp_sync = makeWaitSync(sync, std::forward<Args>(args)...);
    peu.mHWIn.mWait += bp_sync;
  }
}

template <typename... Args>
void setGroupASyncWaitCurr(std::list<PEU>& hw, BPSrcSync& bp_sync,
                           const GroupSync& sync, Args&&... args) {
  if (!hw.empty()) {
    auto &peu = hw.back();
    bp_sync = makeNotifySync(sync, std::forward<Args>(args)...);
    peu.mHWIn.mWait += bp_sync;
  }
}

template <typename... Args>
void setGroupSyncNotify(std::list<PEU>& hw, BPSrcSync& bp_sync,
                        const GroupSync& sync, Args&&... args) {
  if (!hw.empty()) {
    auto &peu = hw.back();
    bp_sync = makeNotifySync(sync, std::forward<Args>(args)...);
    peu.mHWOut.mEnqueNotify += bp_sync;
  }
}

template <typename... Args>
void setGroupBSyncNotifyCurr(std::list<PEU>& hw, BPSrcSync& bp_sync,
                             const GroupSync& sync, Args&&... args) {
  if (!hw.empty()) {
    auto &peu = hw.back();
    bp_sync = makeWaitSync(sync, std::forward<Args>(args)...);
    peu.mHWOut.mEnqueNotify += bp_sync;
  }
}

template <typename... Args>
void setGroupSyncNotifyFrameDone(std::list<PEU>& hw, BPSrcSync& bp_sync,
                                 const GroupSync& sync, Args&&... args) {
  if (!hw.empty()) {
    auto &peu = hw.back();
    bp_sync = makeNotifySync(sync, std::forward<Args>(args)...);
    peu.mFrameDone += bp_sync;
  }
}

template <typename... Args>
void setGroupSync(std::list<PEU>& hw, BPSrcSync& bp_sync_wait,
                  BPSrcSync& bp_sync_enq_notify, const GroupSync& sync,
                  Args&&... args) {
  if (!hw.empty()) {
    auto &peu = hw.back();
    bp_sync_wait = makeWaitSync(sync, std::forward<Args>(args)...);
    bp_sync_enq_notify = makeNotifySync(sync, std::forward<Args>(args)...);
    peu.mHWIn.mWait += bp_sync_wait;
    peu.mHWOut.mEnqueNotify += bp_sync_enq_notify;
  }
}

template <typename... Args>
void updateGroupSyncWait(BPSrcSync& bp_sync, const GroupSync& sync,
                         Args&&... args) {
  if (bp_sync.mDstLinks.size() != 0) {
    bp_sync.update(makeWaitSync(sync, std::forward<Args>(args)...));
  }
}

template <typename... Args>
void updateGroupASyncWaitCurr(BPSrcSync& bp_sync, const GroupSync& sync,
                              Args&&... args) {
  if (bp_sync.mDstLinks.size() != 0) {
    bp_sync.update(makeNotifySync(sync, std::forward<Args>(args)...));
  }
}

template <typename... Args>
void updateGroupSyncNotify(BPSrcSync& bp_sync, const GroupSync& sync,
                           Args&&... args) {
  if (bp_sync.mDstLinks.size() != 0) {
    bp_sync.update(makeNotifySync(sync, std::forward<Args>(args)...));
  }
}

template <typename... Args>
void updateGroupBSyncNotifyCurr(BPSrcSync& bp_sync, const GroupSync& sync,
                                Args&&... args) {
  if (bp_sync.mDstLinks.size() != 0) {
    bp_sync.update(makeWaitSync(sync, std::forward<Args>(args)...));
  }
}

template <typename... Args>
void updateGroupSyncNotifyFrameDone(BPSrcSync& bp_sync,
                                    const GroupSync& sync, Args&&... args) {
  if (bp_sync.mDstLinks.size() != 0) {
    bp_sync.update(makeNotifySync(sync, std::forward<Args>(args)...));
  }
}

template <typename... Args>
void updateGroupSync(BPSrcSync& bp_sync_wait, BPSrcSync& bp_sync_enq_notify,
                     const GroupSync& sync, Args&&... args) {
  if (bp_sync_wait.mDstLinks.size() != 0 &&
      bp_sync_enq_notify.mDstLinks.size() != 0) {
    bp_sync_wait.update(makeWaitSync(sync, std::forward<Args>(args)...));
    bp_sync_enq_notify.update(makeNotifySync(sync,
                                             std::forward<Args>(args)...));
  }
}


PathEngine::PathEngine() {
}

PathEngine::PathEngine(const UserID& user)
  : mUser(user) {
  TRACE_FUNC_ENTER();
  int check = PPUtil::property_get_int32(KEY_FORCE_CHECK_PATH,
                                         VAL_FORCE_CHECK_PATH);
  mCheckPath = (check == FORCE_ON) ? true :
               (check == FORCE_OFF) ? false : ENABLE_CHECK_PATH;
  mPrintIO = !!PPUtil::property_get_int32(KEY_PRINT_ENGINE, VAL_PRINT_ENGINE);

  mSMVRLogLevel = PPUtil::property_get_int32("vendor.debug.smvr.loglevel", 1);
  mForceDip0Mmap = PPUtil::property_get_int32(
                   "vendor.debug.p2g.engine.force.dip0.mmap", -1);
  mCrossNodeGSync = PPUtil::property_get_bool(
                     "vendor.debug.p2g.engine.use.cross.node.gsync", 0);
  mMeFrameDoneSync = PPUtil::property_get_bool(
                     "vendor.debug.p2g.engine.force.me.framedone.sync", 0);
  mNeedHack = PPUtil::property_get_bool(
                "vendor.debug.p2g.engine.hack", 0);
  mMEInkMode0 = PPUtil::property_get_bool(KEY_ME_INK_MODE0, VAL_ME_INK_MODE0);
  TRACE_FUNC_EXIT();
}

PathEngine::~PathEngine() {
  TRACE_FUNC_ENTER();
  if (mState != State::NONE) {
    uninit();
  }
  TRACE_FUNC_EXIT();
}

bool PathEngine::init(const Config &config, const PoolTable &pool) {
  TRACE_FUNC_ENTER();
  bool ret = false;
  if (mState == State::NONE) {
    ret = checkUserName() &&
          checkConfig(config) &&
          initUsage(config) &&
          initPool(pool);
    mState = ret ? State::READY : State::FAIL;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool PathEngine::uninit() {
  TRACE_FUNC_ENTER();
  if (mState != State::NONE) {
    mState = State::NONE;
  }
  TRACE_FUNC_EXIT();
  return true;
}

void PathEngine::checkIO(const std::vector<IO>& ios) {
  MY_LOGF_IF(ios.empty(), "Error: ios vector is empty");
  for (const IO& io : ios) {
    checkIO(io);
  }
}

void PathEngine::checkIO(const IO& io) {
  MY_LOGF_IF(!io.mLoopIn, "Error: io.mLoopIn is nullptr");
  MY_LOGF_IF(!io.mLoopOut, "Error: io.mLoopOut is nullptr");
}

Path PathEngine::calculate(const std::vector<IO>& ios) {
  TRACE_FUNC_ENTER();

  checkIO(ios);
  Path path;

  const IO& io = ios[0];
  if (mState == State::READY && io.mLoopIn && io.mLoopOut) {
    path.mFrameSetting = io.mFrameSetting;
    if (!mUsage.mIsSMVR) {
      MY_LOGF_IF(ios.size() > 1, "!!err: io size should be 1");
    }
    if (MCNR::hasMCNR(mUsage.mDSMode)) {
      // multi-scale
      if (mUsage.mIsSMVR) {
        generatePath_SMVR(path, ios);
        checkPath("path71_ms_SMVR", io, path);
      } else if (mUsage.mIsEarlyEnque) {
        generatePath_LowLatency(path, io);
        checkPath("path7_ms_lowlatency", io, path);
      } else if (mConfig.mMCNRUsage.mIOInfo.mIsOutME) {
        generatePath_HWME(path, io);
        checkPath("path_HWME", io, path);
      } else if (io.mFrameSetting.mTNROff) {
        generatePath_VLPNR(path, io);
        checkPath("path_VLPNR", io, path);
      } else if (io.mFrameSetting.mLowPowerSwitch &&
                 mUsage.mLowPowerMode == MCNR::LowPowerMode::SS) {
        generatePath_SS(path, io);
        checkPath("path_ss", io, path);
      } else {
        generatePath(path, io);
        checkPath("path71_ms", io, path);
      }
    }

    path.addAttr(Attr::IS_ISP71);
  } else {
    MY_LOGW("User(%s) calculate fail: state=%s loopIn=%d loopOut=%d",
            mUser.c_str(), toStr(mState),
            static_cast<bool>(io.mLoopIn), static_cast<bool>(io.mLoopOut));
  }

  TRACE_FUNC_EXIT();
  return path;
}

void PathEngine::calculate_skip(const std::vector<IO>& ios) {
  TRACE_FUNC_ENTER();
  MY_LOGF_IF(mUsage.mIsSMVR, "SMVR is not supported for MW Skip so far");

  checkIO(ios);

  const IO& io = ios[0];
  if (mState == State::READY && io.mLoopIn && io.mLoopOut) {
    auto& refPaths = io.mFrameSetting.mCluster->mTable.mPaths;
    for (auto& refPath : refPaths) {
      refPath.mpPath->mFrameSetting = io.mFrameSetting;
    }
    generatePath_Skip(io);
  } else {
    MY_LOGW("User(%s) calculate fail: state=%s loopIn=%d loopOut=%d",
            mUser.c_str(), toStr(mState),
            static_cast<bool>(io.mLoopIn), static_cast<bool>(io.mLoopOut));
  }

  checkPath("path_skip", io, io.mFrameSetting.mCluster->mTable);

  TRACE_FUNC_EXIT();
}

bool PathEngine::checkUserName() {
  TRACE_FUNC_ENTER();
  AutoLog log(sLogPrinter);
  log.print("user(%s)", mUser.c_str());
  TRACE_FUNC_EXIT();
  return mUser.isValid();
}

bool PathEngine::checkConfig(const Config& cfg) {
  TRACE_FUNC_ENTER();
  AutoLog log(configLogPrinter);
  cfg.print(log);
  TRACE_FUNC_EXIT();
  return true;
}

bool PathEngine::initUsage(const Config &config) {
  TRACE_FUNC_ENTER();
  AutoLog log(sLogPrinter);
  const auto& mcnrUsage = config.mMCNRUsage;
  const auto& meUsage = config.mMCNRUsage.mME;
  const auto& mcnrProp = config.mMCNRUsage.mProperty;
  const auto& mcnrCfg = config.mMCNRUsage.mConfig;
  const auto& mcnrIOInfo = config.mMCNRUsage.mIOInfo;

  mConfig = config;

  mUsage.mSensorID = config.mSensorID;
  mUsage.mLogLevel = config.mLogLevel;
  mUsage.mFPS = config.mFPS;
  mUsage.mPrevFps = config.mPrevFps;
  mUsage.mMaxInSize = config.mMaxInSize;

  mUsage.mIsSMVR = config.mIsSMVR;
  mUsage.mIsBokeh = config.mIsBokeh;
  mUsage.mIsNDD = config.mIsNDD;
  mUsage.mIsODT = config.mIsODT;

  MY_LOGF_IF(!mcnrCfg.mLayer, "Invalid MCNR layer=%u", mcnrCfg.mLayer);
  mUsage.mLayer = mcnrCfg.mLayer;
  bool noIDI = config.mIDIRemoval && mcnrCfg.mLayer < MCNR::MAX_MCNR_LAYER;
  mUsage.mTNRLayer = noIDI ? mcnrCfg.mLayer : mcnrCfg.mLayer - 1;
  mUsage.mIsInWarp = mcnrProp.mIsInWarp;
  mUsage.mIsEarlyEnque = mcnrProp.mIsEarlyEnque;
  mUsage.mProbeDL = mcnrProp.mProbeDL;
  mUsage.mUseZoomFlow = mcnrProp.mUseZoomFlow;
  mUsage.mZoomResMargin = std::max<float>(mcnrProp.mZoomReserveMargin, 1.0f);
  if (mUsage.mZoomResMargin > 1.0f) {
    MSizeF s = MSizeF(mcnrUsage.mFnSizes[0]) * (mUsage.mZoomResMargin - 1.0f);
    MUINT32 x = static_cast<unsigned>(std::ceil(s.w / 2.0f));
    MUINT32 y = static_cast<unsigned>(std::ceil(s.h / 2.0f));
    mUsage.mZoomResShift = MRect(MPoint(x, y), MSize(x*2, y*2));
  }
  mUsage.mUsePFT = config.mUsePFT;
  mUsage.mUseTncPrev = config.mUseTncPrev;
  mUsage.mUseCsmcsoN2 = config.mUseCsmcsoN2;
  mUsage.mUseNRX = config.mUseNRX;
  mUsage.mUseNRXCost = config.mUseNRXCost;
  mUsage.mNeedCost = config.mNeedCost;
  mUsage.mUseZeroTNRWO = config.mUseZeroTNRWO;
  mUsage.mUseRingBuffer = config.mUseRingBuffer;
  mUsage.mUseHWCost = mcnrProp.mCostInfo.mUseHWCost;

  int maxInkLayer = mUsage.mTNRLayer - 1;
  if (mcnrProp.mIsAIInkMode) {
    mUsage.mIsAIInkMode = true;
  } else if (mcnrProp.mInkMode >= 0 && mcnrProp.mInkMode <= maxInkLayer) {
    if (!(mUsage.mUsePFT && mcnrProp.mInkMode == 1)) {
      mUsage.mIsInkMode = true;
      mUsage.mInkMode = mcnrProp.mInkMode;
    } else {
      MY_LOGW("Force InkMode off because some limitation");
    }
  } else if (mcnrProp.mInkMode >= 0 && mcnrProp.mInkMode > maxInkLayer) {
    MY_LOGW("Invalid InkMode value: %d", mcnrProp.mInkMode);
    mUsage.mIsInkMode = false;
    mUsage.mInkMode = -1;
  }

  mUsage.mUseME = mcnrProp.mUseME;
  mUsage.mDSMode = mcnrCfg.mDSMode;
  mUsage.mLowPowerMode = mcnrCfg.mLowPowerMode;

  mUsage.mMEMode = meUsage.mMode;
  mUsage.mME0Size = meUsage.mL0Size;
  mUsage.mME1Size = meUsage.mL1Size;
  mUsage.mMEMILSize = meUsage.mMILSize;
  mUsage.mMEConfSize = meUsage.mConfSize;
  mUsage.mMMapSizes = meUsage.mMMapSizes;
  mUsage.mMV0Size = meUsage.mMV0Size;
  mUsage.mMV1Size = meUsage.mMV1Size;
  mUsage.mFmb0Size = meUsage.mFmb0Size;
  mUsage.mFmb1Size = meUsage.mFmb1Size;

  mUsage.mP1F0Size = mcnrUsage.mP1F0Size;
  mUsage.mP1F1Size = mcnrUsage.mP1F1Size;
  mUsage.mP1MESize = mcnrUsage.mP1MESize;
  mUsage.mAISegMapSize = mcnrUsage.mAISegMapSize;
  mUsage.mWMPSize = mcnrUsage.mWMPSize;
  mUsage.mBMPF0Size = mcnrUsage.mBMPF0Size;
  mUsage.mBMPF1Size = mcnrUsage.mBMPF1Size;

  mUsage.mDSInfos = mcnrUsage.mDSInfos;
  mUsage.mFnSizes = mcnrUsage.mFnSizes;
  mUsage.mConfSizes = mcnrUsage.mConfSizes;
  mUsage.mVBISizes = mcnrUsage.mVBISizes;
  mUsage.mWTSizes = mcnrUsage.mWTSizes;
  mUsage.mIDILayer = mcnrUsage.mIDILayer;
  mUsage.mIDISize = mcnrUsage.mIDISize;
  mUsage.mRatios = mcnrUsage.mRatios;

  mUsage.mNeedGenP1F1 = mcnrIOInfo.mNeedGenP1F1;
  mUsage.mNeedGenP1F0 = mcnrIOInfo.mNeedGenP1F0;
  mUsage.mNeedGenP1ME = mcnrIOInfo.mNeedGenP1ME;

  mUsage.mLoopME0 = (mcnrProp.mIsInWarp || mUsage.mNeedGenP1ME ||
                     mUsage.mIsSMVR || mUsage.mUsePFT);

  HS::Config hsCfg;
  hsCfg.mPlatInfo = mConfig.mMCNRPlat;
  hsCfg.mInMode = mcnrProp.mInMode;
  hsCfg.mApuDirectCoupleUseLtr = false;  // TODO(MTK): APU-LTR DirCouple owner
  hsCfg.mPreProcUseLtr = false;  // TODO(MTK): Pre-Proc node owner
  mUsage.mHwSelector.init(hsCfg);

  PortSelector::Config psCfg;
  psCfg.mIspVer = mConfig.mMCNRPlat.mHwIspVer;
  psCfg.mInWarp = mcnrProp.mIsInWarp;
  mUsage.mPortSelector.init(psCfg);

  mUsage.print(log);
  TRACE_FUNC_EXIT();
  return true;
}

bool PathEngine::initPool(const PoolTable &pool) {
  TRACE_FUNC_ENTER();
  mPool = pool;
  TRACE_FUNC_EXIT();
  return true;
}

void PathEngine::generatePath_SMVR(Path& path, const std::vector<IO>& ios) {
  TRACE_FUNC_ENTER();
  // 0. init paths size
  size_t runs = ios.size();
  if (runs <= 0) MY_LOGF("smvr: !!err: runs SHOULD NOT be 0");

  std::vector<PathBlocks> pbs;
  pbs.reserve(runs);

  // 1. prepare SMVRInfo, RingBufPool
  path.mFrameSetting.mMeBatchEnable = false;

  if (mUsage.mUseRingBuffer && !mpRingPool) {
    mpRingPool = std::make_shared<RingBufferPools>();
    if (mpRingPool == nullptr)
      MY_LOGF("[%s] Fail on make_shared<mpRingPool>", __FUNCTION__);
    mpRingPool->init(mUsage, mPool);
  }
  SMVRInfo smvrInfo(mSMVRLogLevel);
  smvrInfo.mBatchNum = runs;
  // 2. prepare subPath: reuse TUN/ME result
  bool useSS = ios[0].mFrameSetting.mLowPowerSwitch &&
               mUsage.mLowPowerMode == MCNR::LowPowerMode::SS;
  for (unsigned i = 0; i < runs; ++i) {
    PathBlocks pb;
    smvrInfo.mBatchIdx = i;
    if (ios[0].mFrameSetting.mTNROff) {
      generateSubPath_VLPNR(pb, ios[i], smvrInfo);
    } else if (useSS) {
      generateSubPath_SS(pb, ios[i], smvrInfo);
    } else {
      generateSubPath_MCNR(pb, ios[i], smvrInfo);
    }
    pbs.push_back(pb);
    if (i == 0) {
      smvrInfo.updateMain(*(pb.mpBB));
    }
  }

  // 3. reassemble path
  BPSrcSyncList meFrameDoneNotify({(*pbs.back().mpBB).mME_DUMP_NOTIFY});
  BPSrcSyncList dsFrameDoneNotify({(*pbs.back().mpBB).mDS_DUMP_NOTIFY});
  BPSrcSyncList dipFrameDoneWait({(*pbs.back().mpBB).mME_DUMP_WAIT,
                                  (*pbs.back().mpBB).mDS_DUMP_WAIT});
  appendSW(path, pbs[0].mInRefine);  // mk_todo: only 1st one?
  for (unsigned i = 0; i < 1; ++i) {
    appendSW(path, pbs[i].mWMP);
  }
  pushBreak(path, "P2A");
// mk_todo: debug, to restore
  for (unsigned i = 0; i < runs; ++i) {
    appendSW(path, pbs[i].mME_IN);
  }
  for (unsigned i = 0; i < runs; ++i) {
    appendSW(path, pbs[i].mME_GYRO);
  }
  for (unsigned i = 0; i < runs; ++i) {
    appendSW(path, pbs[i].mME_R1);
  }
  for (unsigned i = 0; i < runs; ++i) {
    appendHW(path, pbs[i].mME_IN);
  }
  for (unsigned i = 0; i < runs; ++i) {
    appendHW(path, pbs[i].mME_R1);
  }
  addFrameDoneNotify(path, meFrameDoneNotify);
  pushBreak(path, "ME");

  for (unsigned i = 0; i < runs; ++i) {
    appendSW(path, pbs[i].mDS_CURR);
  }
  if (!ios[0].mFrameSetting.mTNROff) {
    for (unsigned i = 0; i < runs; ++i) {
      appendSW(path, pbs[i].mME_MVP);
    }
    if (!useSS) {
      for (unsigned i = 0; i < runs; ++i) {
        appendSW(path, pbs[i].mDS_PREV);
      }
      for (unsigned i = 0; i < runs; ++i) {
        appendSW(path, pbs[i].mCONF);
      }
      for (unsigned i = 0; i < runs; ++i) {
        appendSW(path, pbs[i].mWT1);
      }
      for (unsigned i = 0; i < runs; ++i) {
        appendSW(path, pbs[i].mNRX);
      }
    }
  }
  for (unsigned i = 0; i < runs; ++i) {
    appendHW(path, pbs[i].mDS_CURR);
    if (!ios[0].mFrameSetting.mTNROff) {
      if (i == 0) {
        for (unsigned j = 0; j < runs; ++j) {
          appendHW(path, pbs[j].mME_MVP);
        }
      }
      if (!useSS)
        appendHW(path, pbs[i].mDS_PREV, pbs[i].mCONF, pbs[i].mWT1, pbs[i].mNRX);
    }
  }
  addFrameDoneNotify(path, dsFrameDoneNotify);
  pushBreak(path, "DS");

  for (unsigned i = 0; i < runs; ++i) {
    appendSW(path, pbs[i].mDIP);
    appendHW(path, pbs[i].mDIP);
  }
  addFrameDoneWait(path, dipFrameDoneWait);
  pushBreak(path, "DIP");

  TRACE_FUNC_EXIT();
}

void PathEngine::generatePath(Path& path, const IO& io) {
  TRACE_FUNC_ENTER();
  auto& sync = io.mFrameSetting.mGroupSync;
  unsigned syncID = io.mFrameSetting.mReqNo;
  PathBlocks pb;
  pb.mpBB = &(io.mFrameSetting.mCluster->mBB);

  generateSubPath_MCNR(pb, io);
  setPathGroupSync(pb, sync, syncID);
  setPathOrderMCNR(path, pb);

  checkBoard("path71_ms", io, *(pb.mpBB));
  TRACE_FUNC_EXIT();
}

void PathEngine::generatePath_Skip(const IO& io) {
  TRACE_FUNC_ENTER();
  auto& sync = io.mFrameSetting.mGroupSync;
  unsigned syncID = io.mFrameSetting.mReqNo;
  auto& bb = io.mFrameSetting.mCluster->mBB;

  generateSubPath_Skip(io);
  updatePathGroupSync(bb, sync, syncID);

  checkBoard("path_skip", io, bb);

  TRACE_FUNC_EXIT();
}

void PathEngine::generateSubPath_Skip(const IO& io,
                                      const SMVRInfo& smvrInfo) {
  TRACE_FUNC_ENTER();
  auto& bb  = io.mFrameSetting.mCluster->mBB;
  auto& out = bb.mOUT_T;

  extractOut_Skip(out, io);
  prepareBoard_Skip(bb, out, io, smvrInfo);

  // prepare MEInfo of me_r1 & me_r2
  prepareMEInfo_R1_Skip(bb);
  prepareMEInfo_R2_Skip(bb);

  prepareLoopOut(bb, io);
  if (!mConfig.mMCNRUsage.mIOInfo.mIsOutME) {
    prepareMEInfo(bb, io);
    prepareSttInfo(bb, io);
  }

  TRACE_FUNC_EXIT();
}

void PathEngine::extractOut_Skip(BPOutMap& out, const IO& io) const {
  TRACE_FUNC_ENTER();
  auto &outUnion = out.mImgOut.mCropUnion;
  out.mMetaOut.mAppOut.update(io.mOut.mAppOutMeta);
  out.mMetaOut.mExAppOut.update(io.mOut.mExAppOutMeta);
  out.mMetaOut.mHalOut.update(io.mOut.mHalOutMeta);

  out.mImgOut.mIMG2O.update(io.mOut.mIMG2O);
  out.mImgOut.mIMG3O.update(io.mOut.mIMG3O);
  bool wroto = true, wdmao = true;

  if (io.mOut.mFull) {
    out.mImgOut.mWDMAO.update(io.mOut.mFull);
    wdmao = false;
  }

  int pmdpIdx = 0;
  for (const LazyImg& img : io.mOut.mOut) {
    if (wdmao) {
      out.mImgOut.mWDMAO.update(img);
      wdmao = false;
    } else if (wroto) {
      out.mImgOut.mWROTO.update(img);
      wroto = false;
    } else {
      out.mImgOut.mPMDPOut[pmdpIdx].update(img);
      ++pmdpIdx;
    }
  }

  if (out.mImgOut.mPMDPOut.size() && !io.mOut.mIMG3O) {
    if (io.mIn.mP1_F0) {
      out.mImgOut.mIMG3O.get()->setPQInfo(io.mIn.mP1_F0->toPPIO().getPQInfo());
      TRACE_FUNC("mIMG3O %s", PPUtil::PQInfo::toString(
              out.mImgOut.mIMG3O.get()->toPPIO().getPQInfo().get()).c_str());
    } else {
      MY_LOGW("mIMG3O not assign PQInfo due to no io.mIn.mP1_F0");
    }
  }

  out.mImgOut.mMMAPO.update(io.mOut.mMMAPO);
  out.mImgOut.mCONFO.update(io.mOut.mCONFO);
  TRACE_FUNC_ENTER();
}

void PathEngine::prepareBoard_Skip(Board& bb, BPOutMap& inOut, const IO& io,
                                   const SMVRInfo &smvrInfo) const {
  TRACE_FUNC_ENTER();
  auto& sync = io.mFrameSetting.mGroupSync;
  prepareGroupFence(bb, sync, io.mFrameSetting.mReqNo, true);

  const auto& loopIn = io.mLoopIn;

  bool useN2 = mUsage.mIsEarlyEnque;
  bb.mLog = io.mFrameSetting.mPassData->mLog;

  bb.mAppInMeta.update(io.mIn.mAppInMeta);
  bb.mHalInMeta.update(io.mIn.mHalInMeta);
  bb.mP1_F0.update(io.mIn.mP1_F0);
  bb.mP1_F1.updateIf(!bb.mNeedGenP1F1, io.mIn.mP1_F1);
  bb.mP1_ME.update(io.mIn.mP1_ME);
  bb.mAISEGMAP.update(io.mIn.mAISEGMAP);
  bb.mP1_STT.update(io.mIn.mP1_STT);
  bb.mWMP_F0.update(io.mIn.mWMP_F0);

  bb.mME_L0.updateIf(!!io.mIn.mME_L0, io.mIn.mME_L0);
  bb.mME_L1.update(io.mIn.mME_L1);
  if (io.mIn.mME_L0_PREV) {
    bb.mLOOP_ME_L0.update(io.mIn.mME_L0_PREV);
  } else if (mUsage.mUsePFT && loopIn->mME_L0_PFT) {
    bb.mLOOP_ME_L0.update(loopIn->mME_L0_PFT);
  } else {
    bb.mLOOP_ME_L0.update(io.mIn.mP1_ME_PREV ? io.mIn.mP1_ME_PREV :
                                               loopIn->mME_L0);
  }
  if (io.mIn.mME_L1_PREV) {
    bb.mLOOP_ME_L1.update(io.mIn.mME_L1_PREV);
  } else if (!mUsage.mUsePFT || bb.mSS) {
    bb.mLOOP_ME_L1.update(loopIn->mME_L1);
  }
  bb.mME_A_MV0.update(io.mIn.mME_MV0);
  bb.mME_B_MV0.update(io.mIn.mME_MV0);
  bb.mME_A_MV1.update(io.mIn.mME_MV1);
  bb.mME_B_MV1.update(io.mIn.mME_MV1);
  bb.mLOOP_ME_A_MV0.update(io.mIn.mME_MV0_PREV);
  bb.mLOOP_ME_B_MV0.update(io.mIn.mME_MV0_PREV);
  bb.mLOOP_ME_A_MV1.update(io.mIn.mME_MV1_PREV);
  bb.mLOOP_ME_B_MV1.update(io.mIn.mME_MV1_PREV);
  bb.mME_A_FMB0.update(io.mIn.mME_FMB0);
  bb.mME_B_FMB0.update(io.mIn.mME_FMB0);
  bb.mME_A_FMB1.update(io.mIn.mME_FMB1);
  bb.mME_B_FMB1.update(io.mIn.mME_FMB1);

  bb.mME_EIS_MV.update(io.mIn.mME_EIS_MV);
  bb.mSW_HIST.update(io.mIn.mSW_HIST);
  bb.mHasNonUfoOut = hasNonUfoOut(inOut.mImgOut);
  bb.mIsRepeating = io.mFrameSetting.mIsRepeating;

  bb.mBMP_F0.update(io.mIn.mBMP_F0);
  bb.mBMP_F1.update(io.mIn.mBMP_F1);

  bb.mLOOP_WMP_F0.update(loopIn->mWMP_F0);

  const bool& isPureME = mConfig.mMCNRUsage.mIOInfo.mIsPureME;

  if (!isPureME) {
    // FWME
    bb.mLOOP_FWME_A_FST.update(loopIn->mFWME_A_FST);
    bb.mLOOP_ME_A_FST.update(mUsage.mMEMode == MEMode::THREE_PASS ?
      loopIn->mME_A_FST_N2 : loopIn->mME_A_FST);
    bb.mLOOP_ME_B_FST.update(loopIn->mME_B_FST_N2);  // ME ARS: always T-2
    bb.mLOOP_MM_FST.update(loopIn->mMM_FST);

    bb.mME_FST_SYNC_WAIT.update(mUsage.mMEMode == MEMode::THREE_PASS ?
      loopIn->mME_FST_SYNC_N2 : loopIn->mME_FST_SYNC);
    bb.mMM_FST_SYNC_WAIT.update(loopIn->mMM_FST_SYNC);

    // HWME
    bb.mLOOP_ME_A_MV0.update(loopIn->mME_A_MV0);
    bb.mLOOP_ME_A_MV1.update(loopIn->mME_A_MV1);
    bb.mLOOP_ME_B_MV0.update(loopIn->mME_B_MV0);
    bb.mLOOP_ME_B_MV1.update(loopIn->mME_B_MV1);
  }

  if (!mUsage.mUseRingBuffer && !bb.mTNROff) {
    bb.mDIP_IMG4O_F0.update(io.mIn.mIMG4O_F0_W,
                            PPUtil::OutAttr(bb.mCropUnion, mUsage.mFnSizes[0]));
  }
  bb.mLOOP_TNR_SO.update(loopIn->mTNR_SO_F0);
  for (int i = 0; i < loopIn->mTNR_WO_FN.size(); i++) {
    bb.mLOOP_TNR_WO_FN[i].update(loopIn->mTNR_WO_FN[i]);
  }
  bb.mLOOP_IMG4O_F0.update(loopIn->mIMG4O_F0);
  bb.mLOOP_IMG4O_F1.update(loopIn->mIMG4O_F1);
  bb.mLOOP_NRX_F1_IN.update(loopIn->mNRX_F1_IN);
  bb.mLOOP_CSMCSO_F1.update(loopIn->mCSMCSO);
  bb.mLOOP_TRAW_STT.update(useN2 ? loopIn->mTRAW_STT_N2 : loopIn->mTRAW_STT);

  bb.mDIP_F1_SYNC_WAIT.update(loopIn->mDIP_F1_SYNC);
  bb.mAICOLOR_CSMCSO_SYNC_WAIT.update(mUsage.mUseCsmcsoN2 ?
                                       loopIn->mAICOLOR_CSMCSO_SYNC_N2 :
                                       loopIn->mAICOLOR_CSMCSO_SYNC);

  bb.mFence.mME_M1_TO_NEXT_ME_M0_W.update(loopIn->mFence.mME_M1_TO_NEXT_ME_M0);
#define PUSH_FS(listFence, pFence) if (pFence) { listFence.update(pFence); }
  if (bb.mTNROff) {
    bb.mFence.mDIP_F0_CATCH.resetUpdate();
    bb.mFence.mDIP_F1_TO_NEXT_PFT_ME_IN_W.update(
      loopIn->mFence.mDIP_F1_TO_NEXT_PFT_ME_IN);
    PUSH_FS(bb.mFence.mDIP_F0_CATCH, loopIn->mFence.mDIP_F1_TO_NEXT_WT_FIRST);
    PUSH_FS(bb.mFence.mDIP_F0_CATCH, loopIn->mFence.mDIP_F0_TO_NEXT_WT_F0);
    PUSH_FS(bb.mFence.mDIP_F0_CATCH, loopIn->mFence.mDIP_F1_TO_NEXT_PRV_DS_F1);
  } else if (bb.mSS) {
    bb.mFence.mDIP_F0_CATCH.resetUpdate();
    PUSH_FS(bb.mFence.mDIP_F0_CATCH, loopIn->mFence.mDIP_F1_TO_NEXT_PFT_ME_IN);
    PUSH_FS(bb.mFence.mDIP_F0_CATCH, loopIn->mFence.mDIP_F1_TO_NEXT_WT_FIRST);
    bb.mFence.mDIP_F0_TO_NEXT_WT_F0_W.update(
      loopIn->mFence.mDIP_F0_TO_NEXT_WT_F0);
    PUSH_FS(bb.mFence.mDIP_F0_CATCH, loopIn->mFence.mDIP_F1_TO_NEXT_PRV_DS_F1);
  } else {
    bb.mFence.mDIP_F1_TO_NEXT_PFT_ME_IN_W.update(
      loopIn->mFence.mDIP_F1_TO_NEXT_PFT_ME_IN);
    bb.mFence.mDIP_F1_TO_NEXT_WT_FIRST_W.update(
      loopIn->mFence.mDIP_F1_TO_NEXT_WT_FIRST);
    bb.mFence.mDIP_F0_TO_NEXT_WT_F0_W.update(
      loopIn->mFence.mDIP_F0_TO_NEXT_WT_F0);

    bb.mFence.mDIP_F1_TO_NEXT_PRV_DS_F1_W.update(
      loopIn->mFence.mDIP_F1_TO_NEXT_PRV_DS_F1);
  }
#undef PUSH_FS

  unsigned syncID = io.mFrameSetting.mReqNo;
  bb.mDIP_F1_SYNC_CONSUME.update(io.mFrameSetting.mNotifyDipF1_Consume);
  bb.mDIP_F1_SYNC_PRODUCE.update(io.mFrameSetting.mNotifyDipF1_Produce);
  bb.mDIP_F1_SYNC_ENQUE.update(io.mFrameSetting.mNotifyDip1_Enque);
  bb.mHWME_B_SYNC_CB.update(io.mFrameSetting.mNotifyHWME_B_CB);
  bb.mDSCur_SYNC_CB.update(io.mFrameSetting.mNotifyDSCur_CB);
  bb.mDIPEnqWaitBlurmap.update(io.mFrameSetting.mWaitDepthBlurmap);

  if (mUsage.mIsEarlyEnque) {
    bb.mTRAW_STT_SYNC_NOTIFY.update(syncID);
    bb.mTRAW_STT_SYNC_WAIT.update(loopIn->mTRAW_STT_SYNC_N2);
  } else {
    // bb.mDIP_F1_SYNC_NOTIFY = makeSync("dipF1", syncID); // replaced by fence
    if (!bb.mSkipTncso) {
      bb.mTRAW_STT_SYNC_NOTIFY.update(syncID);
    }
    bb.mFWME_A_FST_SYNC_NOTIFY.update(syncID);
    if (io.mFrameSetting.mPassData->mStaticPassValue->mCostInfo.mNeedCost) {
      bb.mME_MMAP_SYNC_NOTIFY.update(syncID);
    }
    if (mUsage.mMEMode != MEMode::ONE_PASS && !mConfig.mMCNRPlat.mHasHWMVP) {
      bb.mME_MVP_SYNC_NOTIFY.update(syncID);
    }
    if (mUsage.mMEMode == MEMode::THREE_PASS) {
      bb.mME_FST_SYNC_NOTIFY.update(syncID);
      bb.mMM_FST_SYNC_NOTIFY.update(syncID);
    } else if (mUsage.mMEMode == MEMode::ONE_PASS_MODE_3) {
      bb.mME_FST_SYNC_NOTIFY.update(syncID);
    }
    if (mUsage.mUseTncPrev && !bb.mResetTNC) {
      bb.mTRAW_STT_SYNC_WAIT.update(loopIn->mTRAW_STT_SYNC);
    }

    bb.mP2A_W_ENQ_DONE.update(loopIn->mP2A_ENQ_DONE);
    bb.mME_W_ENQ_DONE.update(loopIn->mME_ENQ_DONE);
    bb.mDS_W_ENQ_DONE.update(loopIn->mDS_ENQ_DONE);
    bb.mDIP_W_ENQ_DONE.update(loopIn->mDIP_ENQ_DONE);
    bb.mP2A_N_ENQ_DONE.update(syncID);
    bb.mME_N_ENQ_DONE.update(syncID);
    bb.mDS_N_ENQ_DONE.update(syncID);
    bb.mDIP_N_ENQ_DONE.update(syncID);

    bb.mME_N_DS_ENQ.update(syncID);
    bb.mDS_N_DIP_ENQ.update(syncID);
    bb.mDIP_N_ME_ENQ.update(syncID);
    bb.mDS_N_ME_ENQ.update(syncID);
    bb.mME_W_DIP_ENQ.update(loopIn->mME_W_DIP_ENQ);
    bb.mME_W_DS_ENQ.update(loopIn->mME_W_DS_ENQ);
  }

  if (mUsage.mMEMode == MEMode::THREE_PASS) {
    bb.mME_M0_SYNC_NOTIFY.update(syncID);
    if ((mMeFrameDoneSync || mUsage.mIsNDD)) {
      bb.mME_M0_FRAME_DONE_NOTIFY.update(syncID);
    }
  }

  if (bb.mAISegEnable && mUsage.mIsInWarp) {
    bb.mWPE_AISEG_SYNC_NOTIFY.update(syncID);
  }

  if (bb.mAIColorEnable) {
    bb.mAICOLOR_CSMCSO_SYNC_NOTIFY.update(syncID);
  }

  if (bb.mNeedGenF1WMP) {
    bb.mWMP_F1_SYNC_NOTIFY.update(syncID);
  }
  if (bb.mNeedGenMEWMP) {
    bb.mWMP_ME_SYNC_NOTIFY.update(syncID);
  }
  if (bb.mNeedGenAISEGWMP) {
    bb.mWMP_AISEG_SYNC_NOTIFY.update(syncID);
  }

  if (mConfig.mIsNDD) {
    bb.mME_DUMP_NOTIFY.update(syncID);
    bb.mDS_DUMP_NOTIFY.update(syncID);
  }

  prepareFenceTable_Skip(bb, io, smvrInfo, syncID);
}

void PathEngine::generatePath_VLPNR(Path& path, const IO& io) {
  TRACE_FUNC_ENTER();
  auto& sync = io.mFrameSetting.mGroupSync;
  unsigned syncID = io.mFrameSetting.mReqNo;
  PathBlocks pb;
  pb.mpBB = &(io.mFrameSetting.mCluster->mBB);

  generateSubPath_VLPNR(pb, io);
  setPathGroupSync(pb, sync, syncID);
  setPathOrderVLPNR(path, pb);

  checkBoard("path_VLPNR", io, *(pb.mpBB));
  TRACE_FUNC_EXIT();
}

void PathEngine::generatePath_HWME(Path& path, const IO& io) {
  TRACE_FUNC_ENTER();
  PathBlocks pb;
  pb.mpBB = &(io.mFrameSetting.mCluster->mBB);
  generateSubPath_HWME(pb, io);
  setPathOrderHWME(path, pb);

  checkBoard("path7_HWME", io, *(pb.mpBB));
  TRACE_FUNC_EXIT();
}

void PathEngine::generatePath_SS(Path& path, const IO& io) {
  TRACE_FUNC_ENTER();
  auto& sync = io.mFrameSetting.mGroupSync;
  unsigned syncID = io.mFrameSetting.mReqNo;
  PathBlocks pb;
  pb.mpBB = &(io.mFrameSetting.mCluster->mBB);

  generateSubPath_SS(pb, io);
  setPathGroupSync(pb, sync, syncID);
  setPathOrderSS(path, pb);

  checkBoard("path_ss", io, *(pb.mpBB));
  TRACE_FUNC_EXIT();
}

void PathEngine::setPathOrderMCNR(Path& path, PathBlocks& pb) const {
  bool hasHwMVP = mConfig.mMCNRPlat.mHasHWMVP;
  bool useHWMM = mConfig.mUseHWMM;
  BPSrcSyncList meFrameDoneNotify({(*pb.mpBB).mME_DUMP_NOTIFY});
  BPSrcSyncList dsFrameDoneNotify({(*pb.mpBB).mDS_DUMP_NOTIFY});
  BPSrcSyncList dipFrameDoneWait({(*pb.mpBB).mME_DUMP_WAIT,
                                  (*pb.mpBB).mDS_DUMP_WAIT});

  // Pipe_X: P2A Node
  pushBreak(path, "P2A");

  if (hasHwMVP && useHWMM) {
    // Pipe_A: ME Node
    appendSW(path, pb.mInRefine);
    appendSW(path, (*pb.mpBB).mME_W_ENQ_DONE, nullptr,
                   pb.mWMP, pb.mME_GYRO, pb.mInTraw, pb.mME_IN,
                   pb.mME_R1, pb.mME_R2, pb.mAISeg_WPE);
    appendHW(path, nullptr, (*pb.mpBB).mME_N_ENQ_DONE,
                   (*pb.mpBB).mME_W_DIP_ENQ, (*pb.mpBB).mME_N_DS_ENQ,
                   pb.mInTraw, pb.mME_IN, pb.mME_R1, pb.mME_R2, pb.mAISeg_WPE);
    addFrameDoneNotify(path, meFrameDoneNotify);
    pushBreak(path, "ME");
    // Pipe_A: DS Node
    appendSW(path, (*pb.mpBB).mDS_W_ENQ_DONE, nullptr,
                   pb.mDS_CURR, pb.mDS_PREV, pb.mME_MVP,
                   pb.mCONF, pb.mWT1, pb.mNRX);
    appendHW(path, (*pb.mpBB).mDIP_W_ENQ_DONE, (*pb.mpBB).mDS_N_ENQ_DONE,
                   (*pb.mpBB).mDS_W_ME_ENQ, (*pb.mpBB).mDS_N_DIP_ENQ,
                   pb.mDS_CURR, pb.mDS_PREV, pb.mME_MVP,
                   pb.mCONF, pb.mWT1, pb.mNRX);
    addFrameDoneNotify(path, dsFrameDoneNotify);
    pushBreak(path, "DS");
    // Empty
  } else {
    // Pipe_A: ME Node
    appendSW(path, pb.mInRefine);
    appendSW(path, (*pb.mpBB).mME_W_ENQ_DONE, nullptr,
                   pb.mWMP, pb.mME_GYRO, pb.mInTraw, pb.mME_IN,
                   pb.mDS_CURR, pb.mME_R1, pb.mAISeg_WPE);
    appendHW(path, nullptr, (*pb.mpBB).mME_N_ENQ_DONE,
                   (*pb.mpBB).mME_W_DIP_ENQ, (*pb.mpBB).mME_N_DS_ENQ,
                   pb.mInTraw, pb.mME_IN, pb.mDS_CURR, pb.mME_R1,
                   pb.mAISeg_WPE);
    addFrameDoneNotify(path, meFrameDoneNotify);
    pushBreak(path, "ME");
    // Pipe_A: DS Node
    if (hasHwMVP) {
      appendSW(path, (*pb.mpBB).mDS_W_ENQ_DONE, nullptr,
                     pb.mME_R2, pb.mDS_PREV, pb.mME_MVP,
                     pb.mCONF, pb.mWT1, pb.mNRX);
      appendHW(path, (*pb.mpBB).mDIP_W_ENQ_DONE, (*pb.mpBB).mDS_N_ENQ_DONE,
                     (*pb.mpBB).mDS_W_ME_ENQ, (*pb.mpBB).mDS_N_DIP_ENQ,
                     pb.mME_R2, pb.mDS_PREV, pb.mME_MVP,
                     pb.mCONF, pb.mWT1, pb.mNRX);
    } else {
      // FWMVP need 2 round enque
      appendSW(path, (*pb.mpBB).mDS_W_ENQ_DONE, nullptr,
                     pb.mME_R2, pb.mDS_PREV);
      appendHW(path, (*pb.mpBB).mDIP_W_ENQ_DONE, nullptr,
                     (*pb.mpBB).mDS_W_ME_ENQ, nullptr,
                     pb.mME_R2, pb.mDS_PREV);
      appendSW(path, pb.mME_MVP, pb.mCONF, pb.mWT1, pb.mNRX);
      appendHW(path, nullptr, (*pb.mpBB).mDS_N_ENQ_DONE,
                     nullptr, (*pb.mpBB).mDS_N_DIP_ENQ,
                     pb.mCONF, pb.mWT1, pb.mNRX);
    }
    addFrameDoneNotify(path, dsFrameDoneNotify);
    pushBreak(path, "DS");
  }
  // Pipe_B: DIP Node
  appendSW(path, (*pb.mpBB).mDIP_W_ENQ_DONE, nullptr,
                 pb.mDIP);
  appendHW(path, nullptr, (*pb.mpBB).mDIP_N_ENQ_DONE,
                 (*pb.mpBB).mDIP_W_DS_ENQ, (*pb.mpBB).mDIP_N_ME_ENQ,
                 pb.mDIP);
  addFrameDoneWait(path, dipFrameDoneWait);
  pushBreak(path, "DIP");
}

void PathEngine::setPathOrderVLPNR(Path& path, PathBlocks& pb) const {
  bool hasHwMVP = mConfig.mMCNRPlat.mHasHWMVP;
  bool useHWMM = mConfig.mUseHWMM;
  BPSrcSyncList meFrameDoneNotify({(*pb.mpBB).mME_DUMP_NOTIFY});
  BPSrcSyncList dsFrameDoneNotify({(*pb.mpBB).mDS_DUMP_NOTIFY});
  BPSrcSyncList dipFrameDoneWait({(*pb.mpBB).mME_DUMP_WAIT,
                                  (*pb.mpBB).mDS_DUMP_WAIT});

  // Pipe_X: P2A Node
  pushBreak(path, "P2A");

  if (hasHwMVP && useHWMM) {
    // Pipe_A: ME Node
    appendSW(path, pb.mInRefine);
    appendSW(path, (*pb.mpBB).mME_W_ENQ_DONE, nullptr,
                   pb.mWMP, pb.mME_GYRO, pb.mInTraw, pb.mME_IN,
                   pb.mME_R1, pb.mME_R2, pb.mAISeg_WPE);
    appendHW(path, nullptr, (*pb.mpBB).mME_N_ENQ_DONE,
                   (*pb.mpBB).mME_W_DIP_ENQ, (*pb.mpBB).mME_N_DS_ENQ,
                   pb.mInTraw, pb.mME_IN, pb.mME_R1, pb.mME_R2, pb.mAISeg_WPE);
    addFrameDoneNotify(path, meFrameDoneNotify);
    pushBreak(path, "ME");

    // Pipe_A: DS Node
    appendSW(path, (*pb.mpBB).mDS_W_ENQ_DONE, nullptr,
                   pb.mDS_CURR);
    appendHW(path, (*pb.mpBB).mDIP_W_ENQ_DONE, (*pb.mpBB).mDS_N_ENQ_DONE,
                   (*pb.mpBB).mDS_W_ME_ENQ, (*pb.mpBB).mDS_N_DIP_ENQ,
                   pb.mDS_CURR);
    addFrameDoneNotify(path, dsFrameDoneNotify);
    pushBreak(path, "DS");
    // Empty
  } else {
    // Pipe_A: ME Node
    appendSW(path, pb.mInRefine);
    appendSW(path, (*pb.mpBB).mME_W_ENQ_DONE, nullptr,
                   pb.mWMP, pb.mME_GYRO, pb.mInTraw, pb.mME_IN,
                   pb.mDS_CURR, pb.mME_R1, pb.mAISeg_WPE);
    appendHW(path, nullptr, (*pb.mpBB).mME_N_ENQ_DONE,
                   (*pb.mpBB).mME_W_DIP_ENQ, (*pb.mpBB).mME_N_DS_ENQ,
                   pb.mInTraw, pb.mME_IN, pb.mDS_CURR, pb.mME_R1,
                   pb.mAISeg_WPE);
    addFrameDoneNotify(path, meFrameDoneNotify);
    pushBreak(path, "ME");

    // Pipe_A: DS Node
    appendSW(path, (*pb.mpBB).mDS_W_ENQ_DONE, nullptr,
                   pb.mME_R2);
    appendHW(path, (*pb.mpBB).mDIP_W_ENQ_DONE, (*pb.mpBB).mDS_N_ENQ_DONE,
                   (*pb.mpBB).mDS_W_ME_ENQ, (*pb.mpBB).mDS_N_DIP_ENQ,
                   pb.mME_R2);
    addFrameDoneNotify(path, dsFrameDoneNotify);
    pushBreak(path, "DS");
  }

  // Pipe_B: DIP Node
  appendSW(path, (*pb.mpBB).mDIP_W_ENQ_DONE, nullptr,
                 pb.mDIP);
  appendHW(path, nullptr, (*pb.mpBB).mDIP_N_ENQ_DONE,
                 (*pb.mpBB).mDIP_W_DS_ENQ, (*pb.mpBB).mDIP_N_ME_ENQ,
                 pb.mDIP);
  addFrameDoneWait(path, dipFrameDoneWait);
  pushBreak(path, "DIP");
}

void PathEngine::setPathOrderHWME(Path& path, PathBlocks& pb) const {
  BPSrcSyncList meFrameDoneNotify({(*pb.mpBB).mME_DUMP_NOTIFY});
  BPSrcSyncList dsFrameDoneNotify({(*pb.mpBB).mDS_DUMP_NOTIFY});
  BPSrcSyncList dipFrameDoneWait({(*pb.mpBB).mME_DUMP_WAIT,
                                  (*pb.mpBB).mDS_DUMP_WAIT});

  // Pipe_X: P2A Node
  // appendSW(path, pb.mInRefine, pb.mInTraw, pb.mWMP);
  // appendHW(path, pb.mInTraw);
  pushBreak(path, "P2A");

  // Pipe_A: ME Node
  appendSW(path, (*pb.mpBB).mME_W_ENQ_DONE, nullptr,
                 pb.mWMP, pb.mME_IN, pb.mME_R1);
  appendHW(path, nullptr, (*pb.mpBB).mME_N_ENQ_DONE,
                 (*pb.mpBB).mME_W_DS_ENQ, (*pb.mpBB).mME_N_DS_ENQ,
                 pb.mME_IN, pb.mME_R1);
  addFrameDoneNotify(path, meFrameDoneNotify);
  pushBreak(path, "ME");

  // Pipe_A: DS Node
  appendSW(path, (*pb.mpBB).mDS_W_ENQ_DONE, nullptr,
                 pb.mME_R2);
  appendHW(path, nullptr, (*pb.mpBB).mDS_N_ENQ_DONE,
                 (*pb.mpBB).mDS_W_ME_ENQ, (*pb.mpBB).mDS_N_ME_ENQ,
                 pb.mME_R2);
  addFrameDoneNotify(path, dsFrameDoneNotify);
  pushBreak(path, "DS");
}

void PathEngine::setPathOrderSS(Path& path, PathBlocks& pb) const {
  bool hasHwMVP = mConfig.mMCNRPlat.mHasHWMVP;
  bool useHWMM = mConfig.mUseHWMM;
  BPSrcSyncList meFrameDoneNotify({(*pb.mpBB).mME_DUMP_NOTIFY});
  BPSrcSyncList dsFrameDoneNotify({(*pb.mpBB).mDS_DUMP_NOTIFY});
  BPSrcSyncList dipFrameDoneWait({(*pb.mpBB).mME_DUMP_WAIT,
                                  (*pb.mpBB).mDS_DUMP_WAIT});

  // Pipe_X: P2A Node
  pushBreak(path, "P2A");

  if (hasHwMVP && useHWMM) {
    // Pipe_A: ME Node
    appendSW(path, pb.mInRefine);
    appendSW(path, (*pb.mpBB).mME_W_ENQ_DONE, nullptr,
                   pb.mWMP, pb.mME_GYRO, pb.mInTraw, pb.mME_IN,
                   pb.mME_R1, pb.mME_R2);
    appendHW(path, nullptr, (*pb.mpBB).mME_N_ENQ_DONE,
                   (*pb.mpBB).mME_W_DIP_ENQ, (*pb.mpBB).mME_N_DS_ENQ,
                   pb.mInTraw, pb.mME_IN, pb.mME_R1, pb.mME_R2);
    addFrameDoneNotify(path, meFrameDoneNotify);
    pushBreak(path, "ME");
    // Pipe_A: DS Node
    appendSW(path, (*pb.mpBB).mDS_W_ENQ_DONE, nullptr,
                   pb.mDS_CURR, pb.mME_MVP);
    appendHW(path, (*pb.mpBB).mDIP_W_ENQ_DONE, (*pb.mpBB).mDS_N_ENQ_DONE,
                   (*pb.mpBB).mDS_W_ME_ENQ, (*pb.mpBB).mDS_N_DIP_ENQ,
                   pb.mDS_CURR, pb.mME_MVP);
    addFrameDoneNotify(path, dsFrameDoneNotify);
    pushBreak(path, "DS");
    // Empty
  } else {
    // Pipe_A: ME Node
    appendSW(path, pb.mInRefine);
    appendSW(path, (*pb.mpBB).mME_W_ENQ_DONE, nullptr,
                   pb.mWMP, pb.mME_GYRO, pb.mInTraw, pb.mME_IN,
                   pb.mDS_CURR, pb.mME_R1);
    appendHW(path, nullptr, (*pb.mpBB).mME_N_ENQ_DONE,
                   (*pb.mpBB).mME_W_DIP_ENQ, (*pb.mpBB).mME_N_DS_ENQ,
                   pb.mInTraw, pb.mME_IN, pb.mDS_CURR, pb.mME_R1);
    addFrameDoneNotify(path, meFrameDoneNotify);
    pushBreak(path, "ME");
    // Pipe_A: DS Node
    if (hasHwMVP) {
      appendSW(path, (*pb.mpBB).mDS_W_ENQ_DONE, nullptr,
                     pb.mME_R2, pb.mME_MVP);
      appendHW(path, (*pb.mpBB).mDIP_W_ENQ_DONE, (*pb.mpBB).mDS_N_ENQ_DONE,
                     (*pb.mpBB).mDS_W_ME_ENQ, (*pb.mpBB).mDS_N_DIP_ENQ,
                     pb.mME_R2, pb.mME_MVP);
    } else {
      // FWMVP need 2 round enque
      appendSW(path, (*pb.mpBB).mDS_W_ENQ_DONE, nullptr,
                     pb.mME_R2);
      appendHW(path, (*pb.mpBB).mDIP_W_ENQ_DONE, nullptr,
                     (*pb.mpBB).mDS_W_ME_ENQ, nullptr,
                     pb.mME_R2);
      appendSW(path, pb.mME_MVP, pb.mCONF);
      appendHW(path, nullptr, (*pb.mpBB).mDS_N_ENQ_DONE,
                     nullptr, (*pb.mpBB).mDS_N_DIP_ENQ,
                     pb.mCONF);
    }
    addFrameDoneNotify(path, dsFrameDoneNotify);
    pushBreak(path, "DS");
  }
  // Pipe_B: DIP Node
  appendSW(path, (*pb.mpBB).mDIP_W_ENQ_DONE, nullptr,
                 pb.mDIP);
  appendHW(path, nullptr, (*pb.mpBB).mDIP_N_ENQ_DONE,
                 (*pb.mpBB).mDIP_W_DS_ENQ, (*pb.mpBB).mDIP_N_ME_ENQ,
                 pb.mDIP);
  addFrameDoneWait(path, dipFrameDoneWait);
  pushBreak(path, "DIP");
}

void PathEngine::setPathGroupSync(PathBlocks& pb,
                                  const GroupSync& sync,
                                  unsigned syncID) const {
  bool hasHwMVP = mConfig.mMCNRPlat.mHasHWMVP;
  bool useHWMM = mConfig.mUseHWMM;

  auto& bbGPSync = pb.mpBB->mGpSync;

  setGroupSync(pb.mME_IN.mHW, bbGPSync.mME_WAIT,
               bbGPSync.mME_ENQ_NOTIFY, sync, "ME", syncID);
  setGroupSync(pb.mDIP.mHW, bbGPSync.mDIP_WAIT,
               bbGPSync.mDIP_ENQ_NOTIFY, sync, "DIP", syncID);
  if (!useHWMM) {
    setGroupSync(pb.mME_R2.mHW, bbGPSync.mDS_WAIT,
                 bbGPSync.mDS_ENQ_NOTIFY, sync, "DS", syncID);
  }
  if (!useHWMM && !hasHwMVP) {
    setGroupSync(pb.mCONF.mHW, bbGPSync.mDS_R2_WAIT,
                 bbGPSync.mDS_R2_ENQ_NOTIFY, sync, "DS_R2", syncID);
  }
  if (mCrossNodeGSync) {
    if (!useHWMM) {
      if (mConfig.mIsGroupA) {
        setGroupSyncWait(pb.mME_IN.mHW, bbGPSync.mDS_T_ME_WAIT,
                         sync, "DS_T_ME", syncID);
        setGroupASyncWaitCurr(pb.mME_R2.mHW, bbGPSync.mME_T_DS_WAIT,
                              sync, "ME_T_DS", syncID);
      }
      if (mConfig.mIsGroupB) {
        setGroupBSyncNotifyCurr(pb.mDS_CURR.mHW, bbGPSync.mME_T_DS_NOTIFY,
                                sync, "ME_T_DS", syncID);
        setGroupSyncNotify(pb.mWT1.mHW, bbGPSync.mDS_T_ME_NOTIFY,
                           sync, "DS_T_ME", syncID);
      }
    }
  }
}

void PathEngine::updatePathGroupSync(Board& bb,
                                     const GroupSync& sync,
                                     unsigned syncID) const {
  bool hasHwMVP = mConfig.mMCNRPlat.mHasHWMVP;
  bool useHWMM = mConfig.mUseHWMM;

  auto& bbGPSync = bb.mGpSync;

  updateGroupSync(bbGPSync.mME_WAIT, bbGPSync.mME_ENQ_NOTIFY,
                  sync, "ME", syncID);
  updateGroupSync(bbGPSync.mDIP_WAIT, bbGPSync.mDIP_ENQ_NOTIFY,
                  sync, "DIP", syncID);
  if (!useHWMM) {
    updateGroupSync(bbGPSync.mDS_WAIT, bbGPSync.mDS_ENQ_NOTIFY,
                    sync, "DS", syncID);
  }
  if (!useHWMM && !hasHwMVP) {
    updateGroupSync(bbGPSync.mDS_R2_WAIT, bbGPSync.mDS_R2_ENQ_NOTIFY,
                    sync, "DS_R2", syncID);
  }
  if (mCrossNodeGSync) {
    if (!useHWMM) {
      if (mConfig.mIsGroupA) {
        updateGroupSyncWait(bbGPSync.mDS_T_ME_WAIT,
                            sync, "DS_T_ME", syncID);
        updateGroupASyncWaitCurr(bbGPSync.mME_T_DS_WAIT,
                                 sync, "ME_T_DS", syncID);
      }
      if (mConfig.mIsGroupB) {
        updateGroupBSyncNotifyCurr(bbGPSync.mME_T_DS_NOTIFY,
                                   sync, "ME_T_DS", syncID);
        updateGroupSyncNotify(bbGPSync.mDS_T_ME_NOTIFY,
                              sync, "DS_T_ME", syncID);
      }
    }
  }
}

void PathEngine::generatePath_LowLatency(Path& path, const IO& io) {
  TRACE_FUNC_ENTER();
  PathBlocks pb;
  pb.mpBB = &(io.mFrameSetting.mCluster->mBB);
  generateSubPath_MCNR(pb, io);

  appendSW(path, pb.mME_GYRO);
  appendSW(path, pb.mInRefine, pb.mInTraw, pb.mWMP, pb.mME_R1, pb.mME_MVP,
                 pb.mDS_CURR, pb.mDS_PREV, pb.mCONF, pb.mWT1, pb.mNRX, pb.mDIP);
  appendHW(path, pb.mInTraw, pb.mME_R1, pb.mME_MVP,
                 pb.mDS_CURR, pb.mDS_PREV, pb.mCONF, pb.mWT1, pb.mNRX, pb.mDIP);
  pushBreak(path, "Break");

  checkBoard("path7_ms_lowlatency", io, *(pb.mpBB));
  TRACE_FUNC_EXIT();
}

void PathEngine::generateSubPath_MCNR(PathBlocks& pb, const IO& io,
                                      const SMVRInfo& smvrInfo) {
  TRACE_FUNC_ENTER();
  auto& bb = *(pb.mpBB);
  BPOutMap& out = bb.mOUT_T;

  extractOut(out, io);
  prepareBoard(bb, out, io, smvrInfo);
  refineLOOP_IN(pb.mInRefine, bb);

  prepareMCNRPreProc(pb.mInTraw, bb);
  refineP1_IN(pb.mInTraw, bb);

  prepareWMP(pb.mWMP, bb);

  prepareME_IN_L0(pb.mME_IN, bb);
  prepareME_IN_L1(pb.mME_IN, bb);
  refineME_IN(pb.mME_IN, bb);
  prepareME_IN_L1_PREV(pb.mME_IN, bb);  // Replace loopin if pft enable
  prepareBoard_CommonInOut(bb, smvrInfo, out.mImgOut);
  prepareGyro(pb.mME_GYRO, bb);
  prepareME_R1(pb.mME_R1, bb);
  prepareME_R2(pb.mME_R2, bb);
  prepareME_MVP(pb.mME_MVP, bb);

  prepareAISeg_WPE(pb.mAISeg_WPE, bb);

  prepareDS_CURR(pb.mDS_CURR, bb);
  prepareDS_PREV(pb.mDS_PREV, bb);
  prepareDS_TNR_VBI(pb.mDS_PREV, bb);

  prepareDIP_IN_CONF(pb.mCONF, bb);
  prepareDIP_IN_WT1(pb.mWT1, bb);
  prepareDIP_IN_NRX(pb.mNRX, bb);
  prepareDIP(pb.mDIP, bb, out.mMetaOut, out.mImgOut);
  prepareInkPQDIP(pb.mDIP, bb, out.mImgOut);
  preparePMDP(pb.mDIP, bb, out.mImgOut);

  prepareLoopOut(bb, io);
  prepareMEInfo(bb, io);
  prepareSttInfo(bb, io);

  TRACE_FUNC_EXIT();
}

void PathEngine::generateSubPath_VLPNR(PathBlocks& pb, const IO& io,
                                       const SMVRInfo& smvrInfo) {
  TRACE_FUNC_ENTER();
  auto& bb = *(pb.mpBB);
  BPOutMap& out = bb.mOUT_T;

  extractOut(out, io);
  prepareBoard(bb, out, io, smvrInfo);
  refineLOOP_IN(pb.mInRefine, bb);

  prepareMCNRPreProc(pb.mInTraw, bb);
  refineP1_IN(pb.mInTraw, bb);

  prepareWMP(pb.mWMP, bb);

  prepareME_IN_L0(pb.mME_IN, bb);
  prepareME_IN_L1(pb.mME_IN, bb);
  refineME_IN(pb.mME_IN, bb);
  prepareME_IN_L1_PREV(pb.mME_IN, bb);  // Replace loopin if pft enable
  prepareBoard_CommonInOut(bb, smvrInfo, out.mImgOut);
  prepareGyro(pb.mME_GYRO, bb);
  prepareME_R1(pb.mME_R1, bb);
  prepareME_R2(pb.mME_R2, bb);

  prepareAISeg_WPE(pb.mAISeg_WPE, bb);

  prepareDS_CURR(pb.mDS_CURR, bb);

  prepareDIP(pb.mDIP, bb, out.mMetaOut, out.mImgOut);
  prepareInkPQDIP(pb.mDIP, bb, out.mImgOut);
  preparePMDP(pb.mDIP, bb, out.mImgOut);

  prepareLoopOut(bb, io);
  prepareMEInfo(bb, io);
  prepareSttInfo(bb, io);

  TRACE_FUNC_EXIT();
}

void PathEngine::generateSubPath_HWME(PathBlocks& pb, const IO& io,
                                      const SMVRInfo& smvrInfo) {
  TRACE_FUNC_ENTER();
  auto& bb = *(pb.mpBB);
  BPOutMap& out = bb.mOUT_T;

  extractOut(out, io);
  prepareBoard(bb, out, io, smvrInfo);

  if (!mConfig.mMCNRUsage.mIOInfo.mIsPureME) {
    refineLOOP_IN(pb.mInRefine, bb);

    prepareWMP(pb.mWMP, bb);

    prepareME_IN_L0(pb.mME_IN, bb);
    prepareME_IN_L1(pb.mME_IN, bb);
    refineME_IN(pb.mME_IN, bb);
    prepareBoard_CommonInOut(bb, smvrInfo, out.mImgOut);
    prepareME_R1(pb.mME_R1, bb);
    prepareME_R2(pb.mME_R2, bb);

    prepareLoopOut(bb, io);
  } else {
    prepareBoard_CommonInOut(bb, smvrInfo, out.mImgOut);
    prepareME_R1(pb.mME_R1, bb);
    prepareME_R2(pb.mME_R2, bb);
  }

  TRACE_FUNC_EXIT();
}

void PathEngine::generateSubPath_SS(PathBlocks& pb, const IO& io,
                                      const SMVRInfo& smvrInfo) {
  TRACE_FUNC_ENTER();
  auto& bb = *(pb.mpBB);
  BPOutMap& out = bb.mOUT_T;
  extractOut(out, io);
  prepareBoard(bb, out, io, smvrInfo);
  refineLOOP_IN(pb.mInRefine, bb);

  prepareMCNRPreProc(pb.mInTraw, bb);
  refineP1_IN(pb.mInTraw, bb);

  prepareWMP(pb.mWMP, bb);

  prepareME_IN_L0(pb.mME_IN, bb);
  prepareME_IN_L1(pb.mME_IN, bb);
  refineME_IN(pb.mME_IN, bb);
  prepareBoard_CommonInOut(bb, smvrInfo, out.mImgOut);
  prepareGyro(pb.mME_GYRO, bb);
  prepareME_R1(pb.mME_R1, bb);
  prepareME_R2(pb.mME_R2, bb);
  prepareME_MVP(pb.mME_MVP, bb);

  prepareDS_CURR(pb.mDS_CURR, bb);

  prepareDIP_SS(pb.mDIP, bb, out.mMetaOut, out.mImgOut);
  prepareInkPQDIP(pb.mDIP, bb, out.mImgOut);
  preparePMDP(pb.mDIP, bb, out.mImgOut);

  prepareLoopOut(bb, io);
  prepareMEInfo(bb, io);
  prepareSttInfo(bb, io);

  TRACE_FUNC_EXIT();
}

bool PathEngine::hasNonUfoOut(const BPOutMap::IMG_OUT_T& imgOut) const {
  return imgOut.mIMG2O ||
         (imgOut.mIMG3O && !isUFBC(imgOut.mIMG3O.get())) ||
         imgOut.mWDMAO || imgOut.mWROTO;
}

void PathEngine::extractOut(BPOutMap &out, const IO& io) const {
  TRACE_FUNC_ENTER();
  const auto &fs = mUsage.mFnSizes;
  auto &outUnion = out.mImgOut.mCropUnion;
  out.mMetaOut.mAppOut = io.mOut.mAppOutMeta;
  out.mMetaOut.mExAppOut = io.mOut.mExAppOutMeta;
  out.mMetaOut.mHalOut = io.mOut.mHalOutMeta;

  out.mImgOut.mIMG2O = io.mOut.mIMG2O;
  out.mImgOut.mIMG3O = io.mOut.mIMG3O;
  bool wroto = true, wdmao = true;
  MRectF cropUnion;
  if (io.mOut.mIMG2O) accumulateUnion(cropUnion, io.mOut.mIMG2O->getCrop());
  if (io.mOut.mIMG3O) accumulateUnion(cropUnion, io.mOut.mIMG3O->getCrop());
  if (io.mOut.mFull) {
    out.mImgOut.mWDMAO = io.mOut.mFull;
    accumulateUnion(cropUnion, io.mOut.mFull->getCrop());
    wdmao = false;
  }

  for (const LazyImg& img : io.mOut.mOut) {
    if (wdmao) {
      out.mImgOut.mWDMAO = img;
      accumulateUnion(cropUnion, img->getCrop());
      wdmao = false;
    } else if (wroto) {
      out.mImgOut.mWROTO = img;
      accumulateUnion(cropUnion, img->getCrop());
      wroto = false;
    } else {
      accumulateUnion(cropUnion, img->getCrop());
      out.mImgOut.mPMDPOut.emplace_back(img);
    }
  }
  for (auto& pmdpOut : out.mImgOut.mPMDPOut) {
    // setAsRootSrc MUST be called after parsing output, because this function
    // called will invalid when the vector increase its size (vector do copy!)
    pmdpOut.setAsRootSrc();
  }

  outUnion = (mUsage.mUseZoomFlow && isValid(cropUnion))
                    ? toUnionCrop(cropUnion, fs[0], mUsage.mZoomResShift)
                    : toCrop(fs[0]);
  MY_LOGD_IF(mPrintIO,
              "out Crop Union(%f, %f, %fx%f),final Union (%d, %d, %dx%d)",
              cropUnion.p.x, cropUnion.p.y, cropUnion.s.w, cropUnion.s.h,
              outUnion.p.x, outUnion.p.y, outUnion.s.w, outUnion.s.h);
  if (out.mImgOut.mPMDPOut.size() && !out.mImgOut.mIMG3O) {
    out.mImgOut.mIMG3O = makeLazyImg(mPool.mIMG3O_FN[0], outUnion.s, outUnion);
    if (io.mIn.mP1_F0) {
      out.mImgOut.mIMG3O.get()->setPQInfo(io.mIn.mP1_F0->toPPIO().getPQInfo());
      TRACE_FUNC("mIMG3O %s", PPUtil::PQInfo::toString(
              out.mImgOut.mIMG3O.get()->toPPIO().getPQInfo().get()).c_str());
    } else {
      MY_LOGW("mIMG3O not assign PQInfo due to no io.mIn.mP1_F0");
    }
  }

  out.mImgOut.mMMAPO = io.mOut.mMMAPO;
  out.mImgOut.mCONFO = io.mOut.mCONFO;

  TRACE_FUNC_EXIT();
}

void PathEngine::printGFence(const unsigned reqNo,
                             const LazyGFence& gfence,
                             GFence_PT gfenceType) const {
  TRACE_FUNC_ENTER();
  AutoLog log(sLogPrinter);
  log.print("Prepare %s reqNo(%u)", mConfig.mIsGroupA ? "GPA" :
                                    mConfig.mIsGroupB ? "GPB" : "UNKNOWN",
                                    reqNo);
  if (gfenceType == GFence_PT::PREV) {
    gfence->printPrev(log);
  } else if (gfenceType == GFence_PT::CURR) {
    gfence->printCurr(log);
  } else if (gfenceType == GFence_PT::NEXT) {
    gfence->printNext(log);
  }
  TRACE_FUNC_EXIT();
}

void PathEngine::prepareGroupFence(PathEngine::Board& bb,
                                   const GroupSync& sync,
                                   const unsigned reqNo,
                                   bool bIsSkipFlow) const {
#define setWaitFence(lazyG, fence)                \
if (bIsSkipFlow) {                                \
  bb.mFence.mGpWait.fence.update(lazyG->fence);   \
} else {                                          \
  bb.mFence.mGpWait.fence = lazyG->fence;         \
}
#define setNotifyFence(lazyG, fence)              \
if (bIsSkipFlow) {                                \
  bb.mFence.mGpNotify.fence.update(lazyG->fence); \
} else {                                          \
  bb.mFence.mGpNotify.fence = lazyG->fence;       \
}
  if (mConfig.mIsGroupA) {
    LazyGFence prev = makeGroupASyncPrev(sync, "GPA_PRV", reqNo);
    LazyGFence curr = makeGroupASyncCurr(sync, "GPA_CUR", reqNo);
    if (prev) {
      if (mPrintIO) printGFence(reqNo, prev, GFence_PT::PREV);
      // previous sync
      setWaitFence(prev, mDIP_F0_B_TO_NEXT_DIP_FIRST_A);
    }
    if (curr) {
      if (mPrintIO) printGFence(reqNo, curr, GFence_PT::CURR);
      // current sync
      // wait
      setWaitFence(curr, mDIP_F1_B_TO_DIP_F0_A);
      // notify
      setNotifyFence(curr, mDIP_F1_A_TO_DIP_FIRST_B);
      setNotifyFence(curr, mDIP_F0_A_TO_DIP_F0_B);
    }
  } else if (mConfig.mIsGroupB) {
    LazyGFence curr = makeGroupBSyncCurr(sync, "GPB_CUR", reqNo);
    LazyGFence next = makeGroupBSyncNext(sync, "GPB_NEX", reqNo);
    if (curr) {
      if (mPrintIO) printGFence(reqNo, curr, GFence_PT::CURR);
      // current sync
      // wait
      setWaitFence(curr, mDIP_F1_A_TO_DIP_FIRST_B);
      setWaitFence(curr, mDIP_F0_A_TO_DIP_F0_B);
      // notify
      setNotifyFence(curr, mDIP_F1_B_TO_DIP_F0_A);
    }
    if (next) {
      if (mPrintIO) printGFence(reqNo, next, GFence_PT::NEXT);
      // next sync
      setNotifyFence(next, mDIP_F0_B_TO_NEXT_DIP_FIRST_A);
    }
  }
#undef setWaitFence
#undef setNotifyFence
}

void PathEngine::prepareBoard(Board& bb, const BPOutMap& inOut,
                              const IO& io,
                              const SMVRInfo& smvrInfo) const {
  TRACE_FUNC_ENTER();
  auto& sync = io.mFrameSetting.mGroupSync;
  prepareGroupFence(bb, sync, io.mFrameSetting.mReqNo);

  const auto& loopIn = io.mLoopIn;

  bool useN2 = mUsage.mIsEarlyEnque;

  bb.mLog = io.mFrameSetting.mPassData->mLog;
  bb.mBatchIdx = io.mBatchIdx;
  bb.isBatchFirst = bb.mBatchIdx == 0;
  bb.isBatchLast = bb.mBatchIdx == (smvrInfo.mBatchNum - 1);
  bb.mResetTNR = io.mFrameSetting.mResetTNR && smvrInfo.mResetTNR;
  bb.mTNROff = io.mFrameSetting.mTNROff;
  bb.mResetTNC = io.mFrameSetting.mResetTNC;
  bb.mSS = io.mFrameSetting.mLowPowerSwitch &&
           mUsage.mLowPowerMode == MCNR::LowPowerMode::SS;
  bb.mAISegEnable = io.mFrameSetting.mAISegEnable;
  bb.mAIColorEnable = io.mFrameSetting.mAIColorEnable;
  bb.mNeedGenP1F1 = mUsage.mNeedGenP1F1 ||
                    (mConfig.mMCNRUsage.mIOInfo.mMayLostP1F1 && !io.mIn.mP1_F1);
  bb.mNeedGenP1ME = mUsage.mNeedGenP1ME ||
                    (mConfig.mMCNRUsage.mIOInfo.mMayLostP1ME && !io.mIn.mP1_ME);
  bb.mCropUnion = inOut.mImgOut.mCropUnion;
  bb.mAppInMeta = io.mIn.mAppInMeta;
  bb.mHalInMeta = io.mIn.mHalInMeta;
  bb.mP1_F0 = io.mIn.mP1_F0;
  bb.mP1_F1 = !bb.mNeedGenP1F1 ? io.mIn.mP1_F1 : NULL;
  bb.mP1_ME = io.mIn.mP1_ME;
  bb.mAISEGMAP = io.mIn.mAISEGMAP;
  bb.mP1_STT = io.mIn.mP1_STT;
  bb.mWMP_F0 = io.mIn.mWMP_F0;

  bb.mME_L0 = io.mIn.mME_L0 ? io.mIn.mME_L0 : NULL;
  bb.mME_L1 = io.mIn.mME_L1;
  if (io.mIn.mME_L0_PREV) {
    bb.mLOOP_ME_L0 = io.mIn.mME_L0_PREV;
  } else if (mUsage.mUsePFT && loopIn->mME_L0_PFT) {
    bb.mLOOP_ME_L0 = loopIn->mME_L0_PFT;
  } else if (mUsage.mIsSMVR) {
    bb.mLOOP_ME_L0 = loopIn->mME_L0;
  } else {
    bb.mLOOP_ME_L0 = io.mIn.mP1_ME_PREV ? io.mIn.mP1_ME_PREV :
                                          loopIn->mME_L0;
  }
  if (io.mIn.mME_L1_PREV) {
    bb.mLOOP_ME_L1 = io.mIn.mME_L1_PREV;
  } else if (!mUsage.mUsePFT || bb.mSS) {
    bb.mLOOP_ME_L1 = loopIn->mME_L1;
  }
  bb.mME_A_MV0 = io.mIn.mME_MV0;
  bb.mME_B_MV0 = io.mIn.mME_MV0;
  bb.mME_A_MV1 = io.mIn.mME_MV1;
  bb.mME_B_MV1 = io.mIn.mME_MV1;
  bb.mLOOP_ME_A_MV0 = io.mIn.mME_MV0_PREV;
  bb.mLOOP_ME_B_MV0 = io.mIn.mME_MV0_PREV;
  bb.mLOOP_ME_A_MV1 = io.mIn.mME_MV1_PREV;
  bb.mLOOP_ME_B_MV1 = io.mIn.mME_MV1_PREV;
  bb.mME_A_FMB0 = io.mIn.mME_FMB0;
  bb.mME_B_FMB0 = io.mIn.mME_FMB0;
  bb.mME_A_FMB1 = io.mIn.mME_FMB1;
  bb.mME_B_FMB1 = io.mIn.mME_FMB1;

  bb.mNeedGenF1WMP = mConfig.mMCNRUsage.mIOInfo.mNeedP1F1 && mUsage.mIsInWarp;
  bb.mNeedGenMEWMP = !bb.mNeedGenP1ME && mUsage.mIsInWarp;
  bb.mNeedGenAISEGWMP = bb.mAISegEnable && mUsage.mIsInWarp;
  bb.mBypassMEL1 =
    (!bb.mNeedGenP1ME && mUsage.mIsInWarp) || !mConfig.mMCNRPlat.mHasHWMEL1;
  bb.mME_EIS_MV = io.mIn.mME_EIS_MV;
  bb.mSW_HIST = io.mIn.mSW_HIST;
  bb.mNeedPMDP = inOut.mImgOut.mPMDPOut.size();
  bb.mNeedPreProc = bb.mNeedGenP1F1;
  bb.mSkipTncso = io.mFrameSetting.mSkipTncso;
  bb.mHasNonUfoOut = hasNonUfoOut(inOut.mImgOut);
  bb.mIsRepeating = io.mFrameSetting.mIsRepeating;

  bb.mBMP_F0 = io.mIn.mBMP_F0;
  bb.mBMP_F1 = io.mIn.mBMP_F1;
  bb.mNeedWaitBMP = mUsage.mIsBokeh;

  bb.mAIColorStatus.mPrev = loopIn->mPrvAIColorStatus;
  bb.mAIColorStatus.mCurr = io.mFrameSetting.mAISegMapValid ?
                                AIColorStatus::VALID : AIColorStatus::DUMMY;

  bb.mLoopCropUnion = loopIn->mCropUnion;
  bb.mLOOP_WMP_F0 = loopIn->mWMP_F0;

  const bool& isPureME = mConfig.mMCNRUsage.mIOInfo.mIsPureME;

  if (!isPureME) {
    // FWME
    bb.mLOOP_FWME_A_FST = loopIn->mFWME_A_FST;
    bb.mLOOP_ME_A_FST = mUsage.mMEMode == MEMode::THREE_PASS ?
      loopIn->mME_A_FST_N2 : loopIn->mME_A_FST;
    bb.mLOOP_ME_B_FST = loopIn->mME_B_FST_N2;  // ME ARS: always T-2
    bb.mLOOP_MM_FST = loopIn->mMM_FST;

    bb.mME_FST_SYNC_WAIT = mUsage.mMEMode == MEMode::THREE_PASS ?
      loopIn->mME_FST_SYNC_N2 : loopIn->mME_FST_SYNC;
    bb.mMM_FST_SYNC_WAIT = loopIn->mMM_FST_SYNC;

    // HWME
    bb.mLOOP_ME_A_MV0 = loopIn->mME_A_MV0;
    bb.mLOOP_ME_A_MV1 = loopIn->mME_A_MV1;
    bb.mLOOP_ME_B_MV0 = loopIn->mME_B_MV0;
    bb.mLOOP_ME_B_MV1 = loopIn->mME_B_MV1;
  }

  bb.mDIP_IMG4O_F0_R = io.mIn.mIMG4O_F0_R;
  bb.mDIP_IMG4O_F0_W = io.mIn.mIMG4O_F0_W;
  bb.mLOOP_TNR_SO = loopIn->mTNR_SO_F0;
  for (int i = 0; i < loopIn->mTNR_WO_FN.size(); i++) {
    bb.mLOOP_TNR_WO_FN[i] = loopIn->mTNR_WO_FN[i];
  }
  bb.mLOOP_IMG4O_F0 = loopIn->mIMG4O_F0;
  bb.mLOOP_IMG4O_F1 = loopIn->mIMG4O_F1;
  bb.mLOOP_NRX_F1_IN = loopIn->mNRX_F1_IN;
  bb.mLOOP_CSMCSO_F1 = loopIn->mCSMCSO;
  bb.mLOOP_TRAW_STT = useN2 ? loopIn->mTRAW_STT_N2 : loopIn->mTRAW_STT;

  bb.mDIP_IMGI_FN[0] = bb.mP1_F0;
  bb.mDIP_IMGI_FN[1] = bb.mP1_F1;
  bb.mDIP_VIPI_FN[0] = bb.mLOOP_IMG4O_F0;
  bb.mDIP_VIPI_FN[1] = bb.mLOOP_IMG4O_F1;

  bb.mDIP_IMG3O_FN[0] = inOut.mImgOut.mIMG3O;

  bb.mDIP_F1_SYNC_WAIT = loopIn->mDIP_F1_SYNC;
  bb.mAICOLOR_CSMCSO_SYNC_WAIT = mUsage.mUseCsmcsoN2 ?
                                  loopIn->mAICOLOR_CSMCSO_SYNC_N2 :
                                  loopIn->mAICOLOR_CSMCSO_SYNC;

  bb.mFence.mME_M1_TO_NEXT_ME_M0_W = loopIn->mFence.mME_M1_TO_NEXT_ME_M0;
#define PUSH_FS(listFence, pFence) if (pFence) listFence += pFence
  if (bb.mTNROff) {
    bb.mFence.mDIP_F1_TO_NEXT_PFT_ME_IN_W =
      loopIn->mFence.mDIP_F1_TO_NEXT_PFT_ME_IN;
    PUSH_FS(bb.mFence.mDIP_F0_CATCH, loopIn->mFence.mDIP_F1_TO_NEXT_WT_FIRST);
    PUSH_FS(bb.mFence.mDIP_F0_CATCH, loopIn->mFence.mDIP_F0_TO_NEXT_WT_F0);
    PUSH_FS(bb.mFence.mDIP_F0_CATCH, loopIn->mFence.mDIP_F1_TO_NEXT_PRV_DS_F1);
  } else if (bb.mSS) {
    PUSH_FS(bb.mFence.mDIP_F0_CATCH, loopIn->mFence.mDIP_F1_TO_NEXT_PFT_ME_IN);
    PUSH_FS(bb.mFence.mDIP_F0_CATCH, loopIn->mFence.mDIP_F1_TO_NEXT_WT_FIRST);
    bb.mFence.mDIP_F0_TO_NEXT_WT_F0_W = loopIn->mFence.mDIP_F0_TO_NEXT_WT_F0;
    PUSH_FS(bb.mFence.mDIP_F0_CATCH, loopIn->mFence.mDIP_F1_TO_NEXT_PRV_DS_F1);
  } else {
    bb.mFence.mDIP_F1_TO_NEXT_PFT_ME_IN_W =
      loopIn->mFence.mDIP_F1_TO_NEXT_PFT_ME_IN;
    bb.mFence.mDIP_F1_TO_NEXT_WT_FIRST_W =
      loopIn->mFence.mDIP_F1_TO_NEXT_WT_FIRST;
    bb.mFence.mDIP_F0_TO_NEXT_WT_F0_W = loopIn->mFence.mDIP_F0_TO_NEXT_WT_F0;
    if (!mUsage.mIsSMVR || bb.isBatchFirst) {
      bb.mFence.mDIP_F1_TO_NEXT_PRV_DS_F1_W =
        loopIn->mFence.mDIP_F1_TO_NEXT_PRV_DS_F1;
    } else {
      bb.mFence.mDIP_F1_TO_NEXT_PRV_DS_F1_W =
        smvrInfo.mvDIP_F1_TO_NEXT_PRV_DS_F1[bb.mBatchIdx - 1];
    }
  }
#undef PUSH_FS

  unsigned syncID = io.mFrameSetting.mReqNo;
  bb.mDIP_F1_SYNC_CONSUME = io.mFrameSetting.mNotifyDipF1_Consume;
  bb.mDIP_F1_SYNC_PRODUCE = io.mFrameSetting.mNotifyDipF1_Produce;
  bb.mDIP_F1_SYNC_ENQUE = io.mFrameSetting.mNotifyDip1_Enque;
  bb.mHWME_B_SYNC_CB = io.mFrameSetting.mNotifyHWME_B_CB;
  bb.mDSCur_SYNC_CB = io.mFrameSetting.mNotifyDSCur_CB;
  bb.mDIPEnqWaitBlurmap = io.mFrameSetting.mWaitDepthBlurmap;

  if (mUsage.mIsSMVR) {
    // sw -> hw/ hw -> sw
    bb.mDIP_TUN_SYNC_NOTIFY = smvrInfo.mDIP_TUN_SYNC ? NULL:
                                 makeSync("dipTun", syncID);
    bb.mDIP_TUN_SYNC_WAIT = bb.mDIP_TUN_SYNC_NOTIFY;

    // todo: it needs to re-organize smvrInfo update tuning data
    bb.mTR_ME_L1_TUN = smvrInfo.mTR_ME_L1_TUN;
    bb.mME_L1 = mUsage.mUseRingBuffer ?
      getRingBuffer(mpRingPool->mME_IN, toCrop(mUsage.mME0Size)) :
      Hide::makeLazyImg(mPool.mME_IN, mUsage.mME1Size,
                        toCrop(mUsage.mME0Size), mUsage.mME0Size);

    if (bb.isBatchFirst) {
      bb.mME_W_ENQ_DONE = loopIn->mME_ENQ_DONE ?
        loopIn->mME_ENQ_DONE : NULL;
      bb.mDS_W_ENQ_DONE = loopIn->mDS_ENQ_DONE ?
        loopIn->mDS_ENQ_DONE : NULL;
      bb.mDIP_W_ENQ_DONE = loopIn->mDIP_ENQ_DONE ?
        loopIn->mDIP_ENQ_DONE : NULL;
    }
    bb.mME_N_ENQ_DONE = smvrInfo.mME_N_ENQ_DONE ? smvrInfo.mME_N_ENQ_DONE:
                      BPSrcSync(makeSync("meEnqD", syncID));
    bb.mDS_N_ENQ_DONE = smvrInfo.mDS_N_ENQ_DONE ? smvrInfo.mDS_N_ENQ_DONE:
                      BPSrcSync(makeSync("dsEnqD", syncID));
    bb.mDIP_N_ENQ_DONE = smvrInfo.mDIP_N_ENQ_DONE ?
                      smvrInfo.mDIP_N_ENQ_DONE:
                      BPSrcSync(makeSync("dipEnqD", syncID));

    if (bb.mBatchIdx == 0) {
      bb.mTRAW_STT_SYNC = makeSync("trawStt", syncID);
      bb.mTRAW_STT_SYNC_WAIT = mUsage.mUseTncPrev && !bb.mResetTNC ?
        BPSrcSync(loopIn->mTRAW_STT_SYNC) : bb.mTRAW_STT_SYNC;
      LazySync traw_sync = bb.mTRAW_STT_SYNC.get();
      bb.mTRAW_EARLY_CB =
        P2G::GSyncCall::make("trawCB", io.mFrameSetting.mReqNo, [traw_sync] {
          traw_sync->notify();
        });
      if (mUsage.mMEMode == MEMode::BATCH_MODE_3) {
        bb.mME_FST_SYNC = makeSync("meFst", syncID);
        LazySync me_sync = bb.mME_FST_SYNC.get();
        bb.mME_FST_EARLY_CB =
          P2G::GSyncCall::make("meFstCB", io.mFrameSetting.mReqNo, [me_sync] {
            me_sync->notify();
          });
      }
    } else {
      // pass TRAW_STT_SYNC to next batch
      bb.mTRAW_STT_SYNC = loopIn->mTRAW_STT_SYNC;
    }

    if (mUsage.mUseRingBuffer) {
      bb.mFence.mDIP_F0_TO_NEXT_CUR_DS_W =
        loopIn->mFence.mDIP_F0_TO_NEXT_CUR_DS_N3;
    }

    MY_LOGD_IF(mSMVRLogLevel, "smvr: reqNo(%u), batchIdx(%d), "
      "ResetTNR(Final(%d): ioReset(%d), smvrInfo_reset(%d)), "
      "smvr.DIP_F1_SYNC(%p), bb.DIP_F1_SYNC(%p), bb_DIP_F1_WAIT(%p), "
      "TRAW_STT_SYNC(%p), FWME_A_FST_SYNC(%p), "
      "ME_MVP_SYNC(%p), mDIP_TUN_SYNC(%p)",
      io.mFrameSetting.mReqNo, bb.mBatchIdx,
      bb.mResetTNR, io.mFrameSetting.mResetTNR, smvrInfo.mResetTNR,
      smvrInfo.mDIP_F1_SYNC.get().get(), bb.mDIP_F1_SYNC_NOTIFY.get().get(),
        bb.mDIP_F1_SYNC_WAIT.get().get(),
      smvrInfo.mTRAW_STT_SYNC.get().get(),
        smvrInfo.mFWME_A_FST_SYNC.get().get(),
      smvrInfo.mME_MVP_SYNC.get().get(), smvrInfo.mDIP_TUN_SYNC.get().get());
  } else if (mUsage.mIsEarlyEnque) {
    bb.mDIP_F1_SYNC_NOTIFY = nullptr;
    bb.mTRAW_STT_SYNC_NOTIFY = makeSync("trawStt", syncID);
    bb.mTRAW_STT_SYNC_WAIT = loopIn->mTRAW_STT_SYNC_N2;
  } else {
    // bb.mDIP_F1_SYNC_NOTIFY = makeSync("dipF1", syncID); // replaced by fence
    if (!bb.mSkipTncso) {
      bb.mTRAW_STT_SYNC_NOTIFY = makeSync("trawStt", syncID);
    }
    bb.mFWME_A_FST_SYNC_NOTIFY = makeSync("fwmeA_F", syncID);
    if (io.mFrameSetting.mPassData->mStaticPassValue->mCostInfo.mNeedCost) {
      bb.mME_MMAP_SYNC_NOTIFY = makeSync("mmpCost", syncID);
      bb.mME_MMAP_SYNC_NOTIFY.get()->enableTrace();
    }
    if (mUsage.mMEMode != MEMode::ONE_PASS && !mConfig.mMCNRPlat.mHasHWMVP) {
      bb.mME_MVP_SYNC_NOTIFY = makeSync("fwMVP", syncID);
    }
    if (mUsage.mMEMode == MEMode::THREE_PASS) {
      bb.mME_FST_SYNC_NOTIFY = makeSync("meFst", syncID);
      bb.mMM_FST_SYNC_NOTIFY = makeSync("mmFst", syncID);
    } else if (mUsage.mMEMode == MEMode::ONE_PASS_MODE_3) {
      bb.mME_FST_SYNC_NOTIFY = makeSyncIf(!isPureME, "meFst", syncID);
    }
    bb.mTRAW_STT_SYNC_WAIT = mUsage.mUseTncPrev && !bb.mResetTNC ?
      BPSrcSync(loopIn->mTRAW_STT_SYNC) : bb.mTRAW_STT_SYNC_NOTIFY;
    bb.mFWME_A_FST_SYNC_WAIT = bb.mFWME_A_FST_SYNC_NOTIFY;
    bb.mME_MMAP_SYNC_WAIT = bb.mME_MMAP_SYNC_NOTIFY;
    bb.mME_MVP_SYNC_WAIT = bb.mME_MVP_SYNC_NOTIFY;

    bb.mP2A_W_ENQ_DONE = loopIn->mP2A_ENQ_DONE;
    bb.mME_W_ENQ_DONE  = loopIn->mME_ENQ_DONE;
    bb.mDS_W_ENQ_DONE  = loopIn->mDS_ENQ_DONE;
    bb.mDIP_W_ENQ_DONE = loopIn->mDIP_ENQ_DONE;
    bb.mP2A_N_ENQ_DONE = makeSync("p2aEnqD", syncID);
    bb.mME_N_ENQ_DONE  = makeSync("meEnqD",  syncID);
    bb.mDS_N_ENQ_DONE  = makeSync("dsEnqD",  syncID);
    bb.mDIP_N_ENQ_DONE = makeSync("dipEnqD", syncID);

    // sync for SeqEnq
    bb.mME_N_DS_ENQ = makeSyncIf(mConfig.mIsSeqEnque, "meDs", syncID);
    bb.mDS_N_DIP_ENQ = makeSyncIf(mConfig.mIsSeqEnque, "dsDip", syncID);
    bb.mDIP_N_ME_ENQ = makeSyncIf(mConfig.mIsSeqEnque, "dipMe", syncID);
    bb.mDS_W_ME_ENQ = bb.mME_N_DS_ENQ;
    bb.mDIP_W_DS_ENQ = bb.mDS_N_DIP_ENQ;
    bb.mME_W_DIP_ENQ = loopIn->mME_W_DIP_ENQ;
    // sync for SeqEnq(HWME)
    bool isOutME = mConfig.mMCNRUsage.mIOInfo.mIsOutME;
    bb.mDS_N_ME_ENQ =
                makeSyncIf(mConfig.mIsSeqEnque && !mConfig.mUseHWMM && isOutME,
                           "dsMe", syncID);
    bb.mME_W_DS_ENQ = loopIn->mME_W_DS_ENQ;
  }

  if (mUsage.mMEMode == MEMode::THREE_PASS) {
    bb.mME_M0_SYNC_NOTIFY = makeSync("meM0", syncID);
    bb.mME_M0_SYNC_WAIT = bb.mME_M0_SYNC_NOTIFY;
    if ((mMeFrameDoneSync || mUsage.mIsNDD)) {
      bb.mME_M0_FRAME_DONE_NOTIFY = makeSync("M0_T_M1", syncID);
      bb.mME_M0_FRAME_DONE_WAIT = bb.mME_M0_FRAME_DONE_NOTIFY;
    }
  }

  if (mUsage.mMEMode == MEMode::THREE_PASS ||
      mUsage.mMEMode == MEMode::ONE_PASS_MODE_3 ||
      mUsage.mMEMode == MEMode::BATCH_MODE_3) {
    bb.mME_GYRO_INFO = std::make_shared<GyroInfo>();
  }

  if (bb.mAISegEnable && mUsage.mIsInWarp) {
    bb.mWPE_AISEG_SYNC_NOTIFY = makeSync("wpeAI", syncID);
    bb.mWPE_AISEG_SYNC_WAIT = bb.mWPE_AISEG_SYNC_NOTIFY;
  }

  if (bb.mAIColorEnable) {
    bb.mAICOLOR_CSMCSO_SYNC_NOTIFY = makeSync("csmcso", syncID);
  }

  if (bb.mNeedGenF1WMP) {
    bb.mWMP_F1_SYNC_NOTIFY = makeSync("wmpF1", syncID);
    bb.mWMP_F1_SYNC_WAIT = bb.mWMP_F1_SYNC_NOTIFY;
  }
  if (bb.mNeedGenMEWMP) {
    bb.mWMP_ME_SYNC_NOTIFY = makeSync("wmpMe", syncID);
    bb.mWMP_ME_SYNC_WAIT = bb.mWMP_ME_SYNC_NOTIFY;
  }
  if (bb.mNeedGenAISEGWMP) {
    bb.mWMP_AISEG_SYNC_NOTIFY = makeSync("wmpAI", syncID);
    bb.mWMP_AISEG_SYNC_WAIT = bb.mWMP_AISEG_SYNC_NOTIFY;
  }

  if (mConfig.mIsNDD) {
    bb.mME_DUMP_NOTIFY = makeSync("medump", syncID, true);
    bb.mDS_DUMP_NOTIFY = makeSync("dsdump", syncID, true);
    bb.mME_DUMP_WAIT = bb.mME_DUMP_NOTIFY;
    bb.mDS_DUMP_WAIT = bb.mDS_DUMP_NOTIFY;
  }

  prepareFenceTable(bb, io, inOut, smvrInfo, syncID);
  TRACE_FUNC_EXIT();
}

int calcRun(int need, int port, int min) {
  TRACE_FUNC_ENTER();
  int run = 0;
  if (port <= 0) {
    port = 1;
  }
  run = (need + port - 1) / port;
  if (run < min) run = min;
  TRACE_FUNC_EXIT();
  return run;
}

void PathEngine::prepareFenceTable(Board& bb,
                                   const IO& io,
                                   const BPOutMap& out,
                                   const SMVRInfo& smvrInfo,
                                   unsigned syncID) const {
  std::chrono::steady_clock::time_point start =
    std::chrono::steady_clock::now();
  auto& skip_info = bb.mFence.mSkipInfo;
  int numPrvDsOut = 0, numPrvDsRun = 0, numCurDsRun = 0;
  int numConfTR = 0;
  int numWtWPE = 0;
  bool needVbi = (mUsage.mLayer >= 5);
  const bool& isOutMCNR = mConfig.mMCNRUsage.mIOInfo.mIsOutMCNR;
  bool needTNR = !bb.mTNROff && isOutMCNR;
  bool hasPQDIPOut = out.mImgOut.mWDMAO || out.mImgOut.mWROTO;
  if (isOutMCNR) {
    for (int i = 2; i < mUsage.mLayer; ++i) {
      ++numPrvDsOut;
    }
    numPrvDsRun = calcRun(numPrvDsOut, NUM_CLEAN_TRAW_OUT, 1);
    numCurDsRun = numPrvDsRun;
    for (int i = 0; i < mUsage.mLayer-1; ++i) {
      if (mUsage.mFnSizes[i] < mUsage.mMEConfSize) {
        ++numConfTR;
      }
    }
    for (int i = 0; i < mUsage.mLayer - 1; ++i) {
      for (int j = 0; j < mUsage.mMMapSizes.size(); ++j) {
        if (mUsage.mMMapSizes[j] <= mUsage.mWTSizes[i]) {
          ++numWtWPE;
          break;
        }
      }
    }
  }
  bool needWt1 = (numWtWPE >= 2);
  bool needWt0 = (numWtWPE >= 1);

  // store repeating data for skip flow
  skip_info.numPrvDsRun = numPrvDsRun;
  skip_info.numCurDsRun = numCurDsRun;
  skip_info.numConfTR = numConfTR;
  skip_info.needVbi = needVbi;
  skip_info.needTNR = needTNR;
  skip_info.needWt1 = needWt1;
  skip_info.needWt0 = needWt0;

  bb.mFence.mDIPNotifyEarlyWarpEnq_P = io.mFrameSetting.mNotifyEarlyWarpEnq_P;
  bb.mFence.mDIPNotifyEarlyWarpEnq_R = io.mFrameSetting.mNotifyEarlyWarpEnq_R;

  if (!bb.mSS) {
    bb.mFence.mCUR_DS_F1_TO_CUR_DS_F4 =
      makeFenceIf(mUsage.mIsInWarp && numCurDsRun == 2, "CDS1_4", syncID);
    bb.mFence.mPRV_DS_F1_TO_PRV_DS_F4 =
      makeFenceIf(needTNR && (numPrvDsRun == 2), "PDS1_4", syncID);
    bb.mFence.mPRV_DS_F1_TO_PRV_DS_VBI =
      makeFenceIf(needTNR && (numPrvDsRun == 1) && needVbi, "PDS1_VB", syncID);
    bb.mFence.mCONF_LAST_TO_DIP_FIRST =
      makeFenceIf(needTNR && numConfTR, "CON_DPF", syncID);
    bb.mFence.mWT_LAST_TO_DIP_FIRST =
      makeFenceIf(needTNR && needWt1, "WT1_DPF", syncID);
    bb.mFence.mDIP_F1_TO_DIP_F0 = makeFenceIf(isOutMCNR, "DP1_DP0", syncID);
    bb.mFence.mCUR_DS_LAST_TO_DIP_FIRST =
      makeFenceIf(needTNR, "CDS_DPF", syncID);
    bb.mFence.mNRX_TO_DIP_F0 =
      makeFenceIf(needTNR && mUsage.mUseNRX, "NRX_DP0", syncID);
  }

  // me in have to wait pre-proc iff both f1 & mel0 missing
  bb.mFence.mTR_TO_ME_IN =
    makeFenceIf(bb.mNeedPreProc && bb.mNeedGenP1ME, "TR_MEIN", syncID);
  bb.mFence.mTR_TO_mCUR_DS_F1 = makeFenceIf(bb.mNeedPreProc, "TR_CDS", syncID);
  bb.mFence.mME_L0_TO_ME_L1 =
    makeFenceIf((bb.mNeedGenP1ME || mUsage.mIsInWarp) && !bb.mBypassMEL1,
                "MEL0_L1", syncID);
  bb.mFence.mWT_F0_TO_DIP_F0 = makeFenceIf(needTNR && needWt0,
                                           "WT0_DP0", syncID);
  bb.mFence.mDIP_F0_TO_PMDP = makeFenceIf(bb.mNeedPMDP, "DP0_MDP", syncID);
  bb.mFence.mDIP_F0_TO_INK_PQDIP =
    makeFenceIf(mUsage.mIsInkMode && bb.mHasNonUfoOut, "DP0_INK", syncID);

  const bool isPureME = mConfig.mMCNRUsage.mIOInfo.mIsPureME;

  if (mUsage.mIsSMVR) {
    if (mUsage.mMEMode == MEMode::BATCH) {  // mode2
      if (!bb.mSS) {
        bb.mFence.mME_M2_TO_PRV_DS_F1 = makeFenceIf(needTNR, "M2_PDS1", syncID);
      }
      bb.mFence.mME_L1_TO_ME_M2 = (smvrInfo.mME_L1_TO_ME_M2) ?
        smvrInfo.mME_L1_TO_ME_M2 : BPSrcFence(makeFenceIf(
          mConfig.mMCNRPlat.mHasHWMEL1, "MEL1_M2", syncID));
      bb.mFence.mME_M2_TO_HW_MMAP =
        makeFenceIf(needTNR && mConfig.mMCNRPlat.mHasHWMVP, "M2_MMAP", syncID);
    } else if (mUsage.mMEMode == MEMode::BATCH_MODE_3) {  // mode3
      if (!bb.mSS) {
        bb.mFence.mME_M3_TO_PRV_DS_F1 = makeFenceIf(needTNR, "M3_PDS1", syncID);
      }
      bb.mFence.mME_L1_TO_ME_M3 = (smvrInfo.mME_L1_TO_ME_M3) ?
        smvrInfo.mME_L1_TO_ME_M3 : BPSrcFence(makeFenceIf(
          mConfig.mMCNRPlat.mHasHWMEL1, "MEL1_M3", syncID));
      bb.mFence.mME_M3_TO_HW_MMAP =
        makeFenceIf(needTNR && mConfig.mMCNRPlat.mHasHWMVP, "M3_MMAP", syncID);
    }
    if (!bb.mSS) {
      bb.mFence.mHW_MMAP_TO_WT_FIRST =
        makeFenceIf(needTNR && mConfig.mMCNRPlat.mHasHWMVP && needWt1,
                    "MMAP_WT", syncID);
      if (bb.isBatchFirst) {
        for (size_t i = 0; i < smvrInfo.mBatchNum; ++i) {
          bb.mFence.mvDIP_F1_TO_NEXT_PRV_DS_F1 += makeFence("DP1_NDS",
                                                            syncID);
        }
      }
      bb.mFence.mDIP_F1_TO_NEXT_PRV_DS_F1_N =
        (bb.isBatchFirst) ?
        bb.mFence.mvDIP_F1_TO_NEXT_PRV_DS_F1[bb.mBatchIdx] :
        smvrInfo.mvDIP_F1_TO_NEXT_PRV_DS_F1[bb.mBatchIdx];
    }
    bb.mFence.mHW_MMAP_TO_WT_F0 =
      makeFenceIf(needTNR && mConfig.mMCNRPlat.mHasHWMVP && numWtWPE,
                  "MAP_WT0", syncID);
    if (mUsage.mUseRingBuffer) {
      bb.mFence.mDIP_F0_TO_NEXT_CUR_DS_N = makeFence("DP0_NDS", syncID);
    }
  } else {
    if (mUsage.mMEMode == MEMode::THREE_PASS) {
      if (!bb.mSS) {
        bb.mFence.mPFT_ME_L1_TO_ME_M0 = makeFenceIf(
          mUsage.mUsePFT && mConfig.mMCNRPlat.mHasHWMEL1, "PL1_M0", syncID);
        bb.mFence.mME_M1_TO_PRV_DS_F1 = makeFenceIf(needTNR, "M1_PDS", syncID);
        bb.mFence.mME_M1_TO_CONF_FIRST =
          makeFenceIf(needTNR && numConfTR, "M1_CONF", syncID);
      }

      bb.mFence.mME_L1_TO_ME_M0 =
        makeFenceIf(mConfig.mMCNRPlat.mHasHWMEL1, "MEL1_M0", syncID);
      bb.mFence.mME_M0_TO_ME_M1 = makeFence("MEM0_M1", syncID);
      bb.mFence.mME_M1_TO_HW_MMAP =
        makeFenceIf(needTNR && mConfig.mMCNRPlat.mHasHWMVP, "M1_MMAP", syncID);
      bb.mFence.mME_M1_TO_NEXT_ME_M0_N = makeFence("M1_NM0", syncID);
    } else if (mUsage.mMEMode == MEMode::ONE_PASS_MODE_3) {
      if (!bb.mSS) {
        bb.mFence.mPFT_ME_L1_TO_ME_M3 =
          makeFenceIf(mUsage.mUsePFT, "PL1_M3", syncID);
        bb.mFence.mME_M3_TO_PRV_DS_F1 = makeFenceIf(needTNR, "M3_PDS", syncID);
        bb.mFence.mME_M3_TO_CONF_FIRST =
          makeFenceIf(needTNR && numConfTR, "M3_CONF", syncID);
      }

      bb.mFence.mME_L1_TO_ME_M3 = makeFenceIf(
        !isPureME && mConfig.mMCNRPlat.mHasHWMEL1, "MEL1_M3", syncID);
      bb.mFence.mME_M3_TO_HW_MMAP =
        makeFenceIf(needTNR && mConfig.mMCNRPlat.mHasHWMVP, "M3_MMAP", syncID);
    }

    if (!bb.mSS) {
      bb.mFence.mPRV_DS_LAST_TO_DIP_FIRST =
        makeFenceIf(needTNR && !needVbi, "PDS_DPF", syncID);
      bb.mFence.mPRV_DS_VBI_TO_DIP_FIRST =
        makeFenceIf(needTNR && needVbi, "VBI_DPF", syncID);
      bb.mFence.mHW_MMAP_TO_WT_FIRST = makeFenceIf(
        needTNR && mConfig.mMCNRPlat.mHasHWMVP && needWt1, "MMAP_WT", syncID);
      bb.mFence.mDIP_F1_TO_NEXT_PRV_DS_F1_N =
        makeFenceIf(needTNR && !mUsage.mUsePFT, "DP1_NDS", syncID);
      bb.mFence.mDIP_F1_TO_NEXT_PFT_ME_IN_N =
        makeFenceIf(mUsage.mUsePFT, "DP1_PL1", syncID);
    }

    bb.mFence.mDIP_F0_TO_NEXT_WT_F0_N =
      makeFenceIf(needTNR && needWt0, "DP0_NWT", syncID);
    bb.mFence.mHW_MMAP_TO_WT_F0 = makeFenceIf(
      needTNR && mConfig.mMCNRPlat.mHasHWMVP && needWt0, "MAP_WT0", syncID);
  }

  if (!bb.mSS) {
    bb.mFence.mDIP_F1_TO_NEXT_WT_FIRST_N =
      makeFenceIf(needTNR && needWt1 && (!mUsage.mUsePFT), "DP1_NWT", syncID);
  }

  std::chrono::steady_clock::time_point end = std::chrono::steady_clock::now();
  std::chrono::duration<double> duration = end-start;
  int64_t durMs =
    std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
  MY_LOGW_IF(durMs >= 10,
           "Acquire ImgStream token too long: %" PRId64 " ms", durMs);
}

void PathEngine::prepareFenceTable_Skip(Board& bb,
                                        const IO& io,
                                        const SMVRInfo& smvrInfo,
                                        unsigned syncID) const {
  (void) smvrInfo;
  std::chrono::steady_clock::time_point start =
    std::chrono::steady_clock::now();
  auto& skip_info = bb.mFence.mSkipInfo;
  auto& numPrvDsRun = skip_info.numPrvDsRun;
  auto& numCurDsRun = skip_info.numCurDsRun;
  auto& numConfTR = skip_info.numConfTR;
  auto& needVbi = skip_info.needVbi;
  auto& needTNR = skip_info.needTNR;
  auto& needWt1 = skip_info.needWt1;
  auto& needWt0 = skip_info.needWt0;

  bb.mFence.mDIPNotifyEarlyWarpEnq_P.update(
                                      io.mFrameSetting.mNotifyEarlyWarpEnq_P);
  bb.mFence.mDIPNotifyEarlyWarpEnq_R.update(
                                      io.mFrameSetting.mNotifyEarlyWarpEnq_R);

  if (!bb.mSS) {
    updateFenceIf(mUsage.mIsInWarp && numCurDsRun == 2,
                  bb.mFence.mCUR_DS_F1_TO_CUR_DS_F4, syncID);
    updateFenceIf(needTNR && (numPrvDsRun == 2),
                  bb.mFence.mPRV_DS_F1_TO_PRV_DS_F4, syncID);
    updateFenceIf(needTNR && (numPrvDsRun == 1) && needVbi,
                  bb.mFence.mPRV_DS_F1_TO_PRV_DS_VBI, syncID);
    updateFenceIf(needTNR && numConfTR,
                  bb.mFence.mCONF_LAST_TO_DIP_FIRST, syncID);
    updateFenceIf(needTNR && needWt1,
                  bb.mFence.mWT_LAST_TO_DIP_FIRST, syncID);
    updateFenceIf(mConfig.mMCNRUsage.mIOInfo.mIsOutMCNR,
                  bb.mFence.mDIP_F1_TO_DIP_F0, syncID);
    updateFenceIf(needTNR,
                  bb.mFence.mCUR_DS_LAST_TO_DIP_FIRST, syncID);
    updateFenceIf(needTNR && mUsage.mUseNRX,
                  bb.mFence.mNRX_TO_DIP_F0, syncID);
  }
  updateFenceIf(bb.mNeedPreProc && bb.mNeedGenP1ME,
                bb.mFence.mTR_TO_ME_IN, syncID);
  updateFenceIf(bb.mNeedPreProc,
                bb.mFence.mTR_TO_mCUR_DS_F1, syncID);
  updateFenceIf(!bb.mBypassMEL1, bb.mFence.mME_L0_TO_ME_L1, syncID);
  updateFenceIf(needTNR && needWt0,
                bb.mFence.mWT_F0_TO_DIP_F0, syncID);
  updateFenceIf(bb.mNeedPMDP, bb.mFence.mDIP_F0_TO_PMDP, syncID);
  updateFenceIf(mUsage.mIsInkMode && bb.mHasNonUfoOut,
                bb.mFence.mDIP_F0_TO_INK_PQDIP, syncID);

  const bool isPureME = mConfig.mMCNRUsage.mIOInfo.mIsPureME;

  if (mUsage.mMEMode == MEMode::THREE_PASS) {
    if (!bb.mSS) {
      updateFenceIf(mUsage.mUsePFT && mConfig.mMCNRPlat.mHasHWMEL1,
                    bb.mFence.mPFT_ME_L1_TO_ME_M0, syncID);
      updateFenceIf(needTNR,
                    bb.mFence.mME_M1_TO_PRV_DS_F1, syncID);
      updateFenceIf(needTNR && numConfTR,
                    bb.mFence.mME_M1_TO_CONF_FIRST, syncID);
    }

    updateFenceIf(mConfig.mMCNRPlat.mHasHWMEL1,
                  bb.mFence.mME_L1_TO_ME_M0, syncID);
    bb.mFence.mME_M0_TO_ME_M1.update(syncID);
    updateFenceIf(needTNR && mConfig.mMCNRPlat.mHasHWMVP,
                  bb.mFence.mME_M1_TO_HW_MMAP, syncID);
    bb.mFence.mME_M1_TO_NEXT_ME_M0_N.update(syncID);
  } else if (mUsage.mMEMode == MEMode::ONE_PASS_MODE_3) {
    if (!bb.mSS) {
      updateFenceIf(mUsage.mUsePFT,
                    bb.mFence.mPFT_ME_L1_TO_ME_M3, syncID);
      updateFenceIf(needTNR,
                    bb.mFence.mME_M3_TO_PRV_DS_F1, syncID);
      updateFenceIf(needTNR && numConfTR,
                    bb.mFence.mME_M3_TO_CONF_FIRST, syncID);
    }
    updateFenceIf(!isPureME && mConfig.mMCNRPlat.mHasHWMEL1,
                  bb.mFence.mME_L1_TO_ME_M3, syncID);
    updateFenceIf(needTNR && mConfig.mMCNRPlat.mHasHWMVP,
                  bb.mFence.mME_M3_TO_HW_MMAP, syncID);
  }

  if (!bb.mSS) {
    updateFenceIf(needTNR && !needVbi,
                  bb.mFence.mPRV_DS_LAST_TO_DIP_FIRST, syncID);
    updateFenceIf(needTNR && needVbi,
                  bb.mFence.mPRV_DS_VBI_TO_DIP_FIRST, syncID);
    updateFenceIf(needTNR && mConfig.mMCNRPlat.mHasHWMVP && needWt1,
                  bb.mFence.mHW_MMAP_TO_WT_FIRST, syncID);
    updateFenceIf(needTNR && !mUsage.mUsePFT,
                  bb.mFence.mDIP_F1_TO_NEXT_PRV_DS_F1_N, syncID);
    updateFenceIf(mUsage.mUsePFT,
                  bb.mFence.mDIP_F1_TO_NEXT_PFT_ME_IN_N, syncID);
  }

  updateFenceIf(needTNR && needWt0,
                bb.mFence.mDIP_F0_TO_NEXT_WT_F0_N, syncID);
  updateFenceIf(needTNR && mConfig.mMCNRPlat.mHasHWMVP &&
                needWt0 && !mUsage.mUseNRXCost,
                bb.mFence.mHW_MMAP_TO_WT_F0, syncID);

  if (!bb.mSS) {
    updateFenceIf(needTNR && needWt1 && (!mUsage.mUsePFT),
                bb.mFence.mDIP_F1_TO_NEXT_WT_FIRST_N, syncID);
  }

  std::chrono::steady_clock::time_point end = std::chrono::steady_clock::now();
  std::chrono::duration<double> duration = end-start;
  int64_t durMs =
    std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
  MY_LOGW_IF(durMs >= 10,
           "Acquire ImgStream token too long: %" PRId64 " ms", durMs);
}

void PathEngine::refineLOOP_IN(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();
  if (bb.mResetTNR) {
    if (mConfig.mMCNRUsage.mIOInfo.mIsOutMCNR) {
      const auto &fs = mUsage.mFnSizes;
      bb.mLOOP_IMG4O_F0 = bb.mP1_F0;
      bb.mLOOP_IMG4O_F1 = mUsage.mUseRingBuffer ?
          getRingBuffer(mpRingPool->mIMG4O_F1) :
          makeLazyImg(mPool.mIMG4O_F1, fs[1]);
      bb.mLOOP_NRX_F1_IN = mUsage.mUseRingBuffer ?
          getRingBuffer(mpRingPool->mIMG3O_FN[1]) :
          makeLazyImg(mPool.mIMG3O_FN[1], fs[1]);
      pushZero(path, bb.mLOOP_IMG4O_F0);
      pushZero(path, bb.mLOOP_IMG4O_F1);
      pushZero(path, bb.mLOOP_NRX_F1_IN);
      bb.mDIP_VIPI_FN[0] = bb.mLOOP_IMG4O_F0;
      bb.mDIP_VIPI_FN[1] = bb.mLOOP_IMG4O_F1;
      bb.mLoopCropUnion = bb.mCropUnion;

      bb.mLOOP_TNR_SO = makeZeroImg(mPool.mTNR_SO);
      pushZero(path, bb.mLOOP_TNR_SO);

      for (int i = 0; i < mUsage.mTNRLayer; ++i) {
        bb.mLOOP_TNR_WO_FN[i] = makeZeroImg(i ? mPool.mWT1 : mPool.mWT0,
                                            mUsage.mWTSizes[i]);
        pushZero(path, bb.mLOOP_TNR_WO_FN[i]);
      }
    }

    bb.mLOOP_CSMCSO_F1 = makeZeroImg(mPool.mCSMCSO);
    pushZero(path, bb.mLOOP_CSMCSO_F1);

    bb.mLOOP_WMP_F0 = bb.mWMP_F0;
    bb.mLOOP_ME_L0 = bb.mME_L0;
    bb.mLOOP_ME_L1 = bb.mME_L1;
    bb.mLOOP_ME_A_MV0 = mUsage.mUseRingBuffer ? getRingBuffer(mpRingPool->mMV0)
                        : makeZeroImg(mPool.mME_MV0, mUsage.mMV0Size);
    bb.mLOOP_ME_A_MV1 = mUsage.mUseRingBuffer ? getRingBuffer(mpRingPool->mMV1)
                        : makeZeroImg(mPool.mME_MV1, mUsage.mMV1Size);
    pushZero(path, bb.mLOOP_ME_A_MV0);
    pushZero(path, bb.mLOOP_ME_A_MV1);

    bb.mLOOP_ME_B_MV0 = mUsage.mUseRingBuffer ? nullptr :
                        makeZeroImg(mPool.mME_MV0, mUsage.mMV0Size);
    bb.mLOOP_ME_B_MV1 = mUsage.mUseRingBuffer ? nullptr :
                        makeZeroImg(mPool.mME_MV1, mUsage.mMV1Size);
    pushZero(path, bb.mLOOP_ME_B_MV0);
    pushZero(path, bb.mLOOP_ME_B_MV1);

    bb.mAIColorStatus.mPrev = AIColorStatus::DUMMY;

    bb.mDIP_F1_SYNC_WAIT = nullptr;
    bb.mME_FST_SYNC_WAIT = nullptr;
    bb.mMM_FST_SYNC_WAIT = nullptr;
    bb.mAICOLOR_CSMCSO_SYNC_WAIT = nullptr;
  }

  TRACE_FUNC_EXIT();
}

void PathEngine::prepareMCNRPreProc(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();
  if (bb.mNeedPreProc) {
    prepareMCNRPreProc_Basic(path, bb);
  }
  TRACE_FUNC_EXIT();
}

void PathEngine::prepareMCNRPreProc_Basic(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();
  // NOTE:
  // PreProc only help to generate missing F1 buffer
  // Moreover, missing ME buffer will be generated in prepareME_IN_L0()

  bool genF1ByPreProc = bb.mNeedGenP1F1;

  if (genF1ByPreProc) {
    bb.mP1_F1 = makeLazyImg(mPool.mP1_F1, mUsage.mP1F1Size,
                            toCrop(mUsage.mP1F0Size));
  }

  BPSrcImg& bbTun = bb.mPREPROC_TR_TUN;
  bool needTun = !(bbTun);
  bbTun = bbTun ? bbTun : BPSrcImg(makeLazyImg(mPool.mTRAW_TUN));

  TRAW_T traw;
  traw.mRealInSize = mUsage.mP1F0Size;
  traw.mIMGI = bb.mP1_F0;
  traw.mTuning = bbTun;

  if (genF1ByPreProc) {
    traw.mYUV2O = bb.mP1_F1;
    traw.mRatio_2O = mUsage.mRatios[0];
  }

  if (needTun) {
    PEU& sw = makeTunPEU(path.mSW, SW_DS_F1_IN, bbTun, bb);
    fillTRAW_SW(sw, traw);
  }

  PEU& hw = makePEU(path.mHW, HW_DS_F1_IN, bb.mBatchIdx);
  hw.mNotifyFences += bb.mFence.mTR_TO_ME_IN;
  hw.mNotifyFences += bb.mFence.mTR_TO_mCUR_DS_F1;
  HS::TRAWParam trParam(false /*needTNCS*/, isUFBC(traw.mIMGI.get()));
  fillTRAW_HW(hw, traw, &trParam);

  TRACE_FUNC_EXIT();
}

void PathEngine::refineP1_IN(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();
  (void)path;
  bb.mDIP_IMGI_FN[0] = bb.mP1_F0;
  bb.mDIP_IMGI_FN[1] = bb.mP1_F1;
  if (mConfig.mIsSecure && bb.mResetTNR) {
    bb.mLOOP_IMG4O_F0 = bb.mP1_F0;
    bb.mDIP_VIPI_FN[0] = bb.mLOOP_IMG4O_F0;
  }

  TRACE_FUNC_EXIT();
}

void PathEngine::prepareWMP(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();
  PEU_Stage wmpStage = SW_WMR;

  if (bb.mNeedGenF1WMP) {
    PEU& peu = makePEU(path.mSW, wmpStage, bb.mBatchIdx);
    bb.mWMP_F1 = makeLazyImg(mPool.mWMP_F1, mUsage.mWMPSize);
    peu.mSWIn.mWMRI = bb.mWMP_F0;
    peu.mSWIn.mWMR_DST_WIN = bb.mP1_F1;
    peu.mSWIn.mWMR_DST_WOUT_S = mUsage.mFnSizes[1];
    peu.mSWIn.mWMR_SRC_WIN = bb.mP1_F0;
    peu.mSWIn.mWMR_SRC_WOUT_S = mUsage.mFnSizes[0];
    peu.mSWOut.mWMRO = bb.mWMP_F1;
    peu.mSWOut.mNotify += bb.mWMP_F1_SYNC_NOTIFY;
    peu.mDSInfo = mUsage.mDSInfos[0];
  }
  if (bb.mNeedGenMEWMP) {
    PEU& peu = makePEU(path.mSW, wmpStage, bb.mBatchIdx);
    bb.mWMP_ME = makeLazyImg(mPool.mWMP_ME, mUsage.mWMPSize);
    peu.mSWIn.mWMRI = bb.mWMP_F0;
    peu.mSWIn.mWMR_DST_WIN = bb.mP1_ME;
    // No set DST WOUT because out size need re-cal by ratio
    peu.mSWIn.mWMR_SRC_WIN = bb.mP1_F0;
    peu.mSWIn.mWMR_SRC_WOUT_S = mUsage.mFnSizes[0];
    peu.mSWOut.mWMRO = bb.mWMP_ME;
    peu.mSWOut.mNotify += bb.mWMP_ME_SYNC_NOTIFY;
  }
  if (bb.mNeedGenAISEGWMP) {
    PEU& peu = makePEU(path.mSW, wmpStage, bb.mBatchIdx);
    bb.mWMP_AISEG = makeLazyImg(mPool.mWMP_AISEG, mUsage.mWMPSize);
    peu.mSWIn.mWMRI = bb.mWMP_F0;
    peu.mSWIn.mWMR_DST_WIN = bb.mAISEGMAP;
    // No set DST WOUT because out size need re-cal by ratio
    peu.mSWIn.mWMR_SRC_WIN = bb.mP1_F0;
    peu.mSWIn.mWMR_SRC_WOUT_S = mUsage.mFnSizes[0];
    peu.mSWOut.mWMRO = bb.mWMP_AISEG;
    peu.mSWOut.mNotify += bb.mWMP_AISEG_SYNC_NOTIFY;
  }
  TRACE_FUNC_EXIT();
}

void PathEngine::prepareME_IN_L0(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();
  auto& pool = mPool.mME_IN;
  auto& me0Size = mUsage.mME0Size;
  auto& bbTun = bb.mWPE_ME_L0_TUN;
  bbTun = bbTun ? bbTun : BPSrcImg(makeWpeTun());

  bool needDsME = false;
  bool needWPE = false;
  bool needAPL = false;
  BPSrcImg meL0;
  TRAW_T traw;
  HS::TRAWParam trParam;
  WPE_T bWPE;
  bWPE.mIS_MMAP = false;
  bWPE.mWpeInfo = WPEInfo(WPEInfo::WPE_WARPMAP);
  PEU_Stage swStage = CTRL_NO_RUN;
  PEU_Stage hwStage = CTRL_NO_RUN;
  bool useF1 = mUsage.mFnSizes[1].w >= me0Size.w &&
               mUsage.mFnSizes[1].h >= me0Size.h;
  unsigned fnIndex = useF1 ? 1 : 0;
  MY_LOGF_IF(bb.mNeedGenP1ME && !useF1 && (me0Size.w > mUsage.mFnSizes[0].w ||
              me0Size.h > mUsage.mFnSizes[0].h),
              "Can not gen ME(%dx%d), ME > F0(%dx%d)", me0Size.w, me0Size.h,
              mUsage.mFnSizes[0].w, mUsage.mFnSizes[0].h);
  if (bb.mNeedGenP1ME && mUsage.mIsInWarp) {
    needDsME = true;
    needWPE = true;
    meL0 = Hide::makeLazyImg(pool, me0Size, toCrop(mUsage.mFnSizes[fnIndex]));
    swStage = SW_WPE_DS_ME_L0;
    hwStage = HW_WPE_DS_ME_L0;
    bWPE.mWPEI = useF1 ? bb.mP1_F1 : bb.mP1_F0;
    bWPE.mVECI = useF1 ? bb.mWMP_F1 : bb.mWMP_F0;
    bWPE.mWPEO = mUsage.mProbeDL ? makeLazyImg(useF1 ? mPool.mWPEO_MEL0_F1 :
                                                       mPool.mWPEO_MEL0_F0,
                                               mUsage.mFnSizes[fnIndex])
                                 : NULL;

    traw.mRealInSize = mUsage.mFnSizes[fnIndex];
    traw.mYUV3O = meL0;
  } else if (bb.mNeedGenP1ME && !mUsage.mIsInWarp) {
    needDsME = true;
    needWPE = false;
    auto p1Size = useF1 ? mUsage.mP1F1Size : mUsage.mP1F0Size;
    meL0 = Hide::makeLazyImg(pool, me0Size, toCrop(p1Size));
    swStage = SW_DS_ME_L0;
    hwStage = HW_DS_ME_L0;
    traw.mIMGI = useF1 ? bb.mP1_F1 : bb.mP1_F0;
    traw.mRealInSize = p1Size;
    traw.mYUV3O = meL0;
    trParam.mUfoIn = isUFBC(traw.mIMGI.get());
  } else if (!bb.mNeedGenP1ME && mUsage.mIsInWarp) {
    needDsME = mConfig.mMCNRPlat.mHasHWMEL1;
    needWPE = true;
    meL0 = Hide::makeLazyImg(pool, me0Size, toCrop(mUsage.mP1MESize));

    swStage = SW_WPE_DS_ME_L0_L1;
    hwStage = HW_WPE_DS_ME_L0_L1;
    bb.mME_L1 = bb.mME_L1 ? bb.mME_L1 :
          mUsage.mIsODT ?
          BPSrcImg(makeZeroImg(mPool.mME_IN, mUsage.mME1Size,
                               toCrop(mUsage.mME0Size), mUsage.mME0Size)) :
          BPSrcImg(makeLazyImg(mPool.mME_IN, mUsage.mME1Size,
                               toCrop(mUsage.mME0Size), mUsage.mME0Size));

    bWPE.mWPEI = bb.mP1_ME;
    bWPE.mVECI = bb.mWMP_ME;
    bWPE.mTuning = bbTun;
    bWPE.mWPEO = meL0;

    traw.mRealInSize = mUsage.mME0Size;
    traw.mTuning = bbTun;
    traw.mYUV2O = bb.mME_L1;
    traw.mRatio_2O = DSRatio::D4;

    needAPL = mConfig.mMCNRPlat.mHasHWMEL1;
  } else {
    needDsME = false;  // no need gen P1ME
    needWPE = false;  // no need inline wpe
    meL0 = bb.mP1_ME;
  }
  bb.mME_L0 = meL0;
  if (needWPE || needDsME) {
    PEU& hw = makePEU(path.mHW, hwStage, bb.mBatchIdx);
    hw.mWaitFences += bb.mFence.mTR_TO_ME_IN;
    hw.mNotifyFences += bb.mFence.mME_L0_TO_ME_L1;
    if (bb.mBypassMEL1) {
      hw.mNotifyFences += bb.mFence.mME_L1_TO_ME_M0;
      hw.mNotifyFences += bb.mFence.mME_L1_TO_ME_M3;
    }

    if (needAPL)
      hw.addAttr(Attr::USE_APL);

    if (needWPE) {
      fillWPE_HW(hw, bWPE);
      hw.mHWIn.mWait +=
        (bWPE.mVECI.get() == bb.mWMP_F1.get()) ? bb.mWMP_F1_SYNC_WAIT :
                                                 bb.mWMP_ME_SYNC_WAIT;
    }

    if (needDsME) {
      BPSrcImg& bbTun = bb.mTR_ME_TUN;
      bool needTun = !(bbTun);
      bbTun = bbTun ? bbTun :
                      BPSrcImg(Hide::makeLazyImg(mPool.mTRAW_TUN));
      traw.mTuning = bbTun;
      traw.mDL_In = bWPE.mWPEI;
      if (needTun) {
        PEU& sw = makeTunPEU(path.mSW, swStage, bbTun, bb);
        fillTRAW_SW(sw, traw);
        if (needWPE && mConfig.mMCNRPlat.mHasWPETun) {
          // direct link WPE
          fillWPE_SW(sw, WPEInfo(WPEInfo::WPE_WARPMAP));
        }
      }
      fillTRAW_HW(hw, traw, &trParam);
    }
  }
  TRACE_FUNC_EXIT();
}

void PathEngine::prepareME_IN_L1(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();

  if (!bb.mBypassMEL1) {
    BPSrcImg& bbTun = bb.mTR_ME_L1_TUN;
    bool needTun = !(bbTun);

    bbTun = bbTun ? bbTun : BPSrcImg(makeLazyImg(mPool.mTRAW_TUN));
    bb.mME_L1 = bb.mME_L1 ? bb.mME_L1 :
          (mUsage.mIsODT) ?
          BPSrcImg(makeZeroImg(mPool.mME_IN, mUsage.mME1Size,
                               toCrop(mUsage.mME0Size), mUsage.mME0Size)) :
          BPSrcImg(makeLazyImg(mPool.mME_IN, mUsage.mME1Size,
                               toCrop(mUsage.mME0Size), mUsage.mME0Size));

    TRAW_T traw;
    traw.mRealInSize = mUsage.mME0Size;
    traw.mIMGI = bb.mME_L0;
    traw.mTuning = bbTun;
    traw.mYUV2O = bb.mME_L1;
    traw.mRatio_2O = DSRatio::D4;

    if (needTun) {
      PEU& sw = makeTunPEU(path.mSW, SW_DS_ME_L1, bbTun, bb);
      if (mUsage.mIsSMVR && bb.isBatchFirst) {
        sw.mSWIn.mWait += bb.mME_W_ENQ_DONE;
      }
      fillTRAW_SW(sw, traw);
    }

    PEU& hw = makePEU(path.mHW, HW_DS_ME_L1, bb.mBatchIdx);
    hw.mWaitFences += bb.mFence.mME_L0_TO_ME_L1;
    if (mUsage.mIsSMVR) {
      if (bb.isBatchFirst) {
        hw.mHWIn.mWait += bb.mME_W_ENQ_DONE;
        hw.mHWIn.mWait += bb.mDS_W_ENQ_DONE;
        hw.mHWIn.mWait += bb.mDIP_W_ENQ_DONE;
      }
      if (bb.isBatchLast) {
        hw.mNotifyFences += bb.mFence.mME_L1_TO_ME_M2;
        hw.mNotifyFences += bb.mFence.mME_L1_TO_ME_M3;
      }
    } else {
      hw.mNotifyFences += bb.mFence.mME_L1_TO_ME_M0;
      hw.mNotifyFences += bb.mFence.mME_L1_TO_ME_M3;
    }
    hw.addAttr(Attr::USE_APL);

    fillTRAW_HW(hw, traw);
  }
  TRACE_FUNC_EXIT();
}

void PathEngine::prepareME_IN_L1_PREV(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();

  if (mUsage.mUsePFT && mConfig.mMCNRPlat.mHasHWMEL1) {
    BPSrcImg& bbTun = bb.mPFT_ME_L1_TUN;
    bool needTun = !(bbTun);
    bbTun = bbTun ? bbTun : BPSrcImg(makeLazyImg(mPool.mTRAW_TUN));

    // PFT use resized mLOOP_ME_L0 as ME_P1
    bb.mLOOP_ME_L1 = mUsage.mIsODT ?
      makeZeroImg(mPool.mME_IN, mUsage.mME1Size,
                  toCrop(mUsage.mME0Size), mUsage.mME0Size) :
      makeLazyImg(mPool.mME_IN, mUsage.mME1Size,
                  toCrop(mUsage.mME0Size), mUsage.mME0Size);

    TRAW_T traw;
    traw.mRealInSize = mUsage.mME0Size;
    traw.mIMGI = bb.mLOOP_ME_L0;
    traw.mTuning = bbTun;
    traw.mYUV2O = bb.mLOOP_ME_L1;
    traw.mRatio_2O = DSRatio::D4;

    if (needTun) {
      PEU& sw = makeTunPEU(path.mSW, SW_DS_PFT_ME_L1, bbTun, bb);
      fillTRAW_SW(sw, traw);
    }

    PEU& hw = makePEU(path.mHW, HW_DS_PFT_ME_L1, bb.mBatchIdx);
    hw.mWaitFences += bb.mFence.mDIP_F1_TO_NEXT_PFT_ME_IN_W;
    hw.mNotifyFences += bb.mFence.mPFT_ME_L1_TO_ME_M0;
    hw.mNotifyFences += bb.mFence.mPFT_ME_L1_TO_ME_M3;
    hw.addAttr(Attr::USE_APL);

    fillTRAW_HW(hw, traw);
  }
  TRACE_FUNC_EXIT();
}

void PathEngine::refineME_IN(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();
  (void)path;
  if (bb.mResetTNR) {
    bb.mLOOP_ME_L0 = bb.mME_L0;
    bb.mLOOP_ME_L1 = bb.mME_L1;
  }
  TRACE_FUNC_EXIT();
}

void PathEngine::prepareBoard_CommonInOut(Board& bb, const SMVRInfo& smvrInfo,
                                          const BPOutMap::IMG_OUT_T& imgOut) {
  TRACE_FUNC_ENTER();

  if (mUsage.mIsSMVR) {
    // Tuning
//    bb.mTR_ME_L1_TUN = smvrInfo.mTR_ME_L1_TUN;
    bb.mME_A_TUN = smvrInfo.mME_A_TUN;
    bb.mTR_HWMVP_TUN = smvrInfo.mTR_HWMVP_TUN;
    bb.mTR_DS_CURR_TUN_FN = smvrInfo.mTR_DS_CURR_TUN_FN;
    bb.mLTR_DS_PREV_TUN_FN = smvrInfo.mLTR_DS_PREV_TUN_FN;
    bb.mLTR_VBI_TUN = smvrInfo.mLTR_VBI_TUN;
    bb.mLTR_CONF_TUN_FN = smvrInfo.mLTR_CONF_TUN_FN;
    bb.mDIP_TUN_FN = smvrInfo.mDIP_TUN_FN;
    bb.mPMDP_TUN = smvrInfo.mPMDP_TUN;
    bb.mPQDIP_TUN = smvrInfo.mPQDIP_TUN;
    bb.mWPE_W_TUN = smvrInfo.mWPE_W_TUN;
    bb.mFWME_A_FST = smvrInfo.mFWME_A_FST;
    bb.mME_GYRO = smvrInfo.mME_GYRO;
    bb.mICGYRO_MIL = smvrInfo.mICGYRO_MIL;
    bb.mICGYRO_MM_FST = smvrInfo.mICGYRO_MM_FST;
    // HW
    bb.mME_A_MV0 = mUsage.mUseRingBuffer ? getRingBuffer(mpRingPool->mMV0) :
      Hide::makeLazyImg(mPool.mME_MV0, mUsage.mMV0Size, GImg::ERASE);
    bb.mME_A_MV1 = mUsage.mUseRingBuffer ? getRingBuffer(mpRingPool->mMV1) :
      Hide::makeLazyImg(mPool.mME_MV1, mUsage.mMV1Size, GImg::ERASE);
    bb.mME_CONF = mUsage.mUseRingBuffer ? getRingBuffer(mpRingPool->mCONF) :
      Hide::makeLazyImg(mPool.mME_CONF, mUsage.mMEConfSize);
    auto& mmPool = mPool.mME_MMAP;
    auto& tnrmmPool = mPool.mTNR_MMAP;
    bb.mME_MMAPs[0] = mUsage.mUseRingBuffer ?
                      getRingBuffer(mpRingPool->mMMAPs_0) :
                      Hide::makeLazyImg(mmPool, mUsage.mMMapSizes[0]);
    bb.mME_MMAPs[1] = mUsage.mUseRingBuffer ?
                      getRingBuffer(mpRingPool->mMMAPs_1) :
                      Hide::makeLazyImg(tnrmmPool, mUsage.mMMapSizes[1]);
    bb.mME_MMAPs[2] = mUsage.mUseRingBuffer ?
                      getRingBuffer(mpRingPool->mMMAPs_2) :
                      Hide::makeLazyImg(tnrmmPool, mUsage.mMMapSizes[2]);
    bb.mME_MMAPs[3] = mUsage.mUseRingBuffer ?
                      getRingBuffer(mpRingPool->mMMAPs_3) :
                      Hide::makeLazyImg(tnrmmPool, mUsage.mMMapSizes[3]);
  } else if (mUsage.mMEMode != MEMode::OFF) {
    bb.mME_MMAPs[0] = imgOut.mMMAPO ? imgOut.mMMAPO :
      BPSrcImg(Hide::makeLazyImg(mPool.mME_MMAP, mUsage.mMMapSizes[0]));
    bb.mME_CONF = imgOut.mCONFO ? imgOut.mCONFO :
      BPSrcImg(Hide::makeLazyImg(mPool.mME_CONF, mUsage.mMEConfSize));

    if (mNeedHack) {
      bb.mME_MMAP0_HACK = Hide::makeLazyImg(
        mPool.mME_MMAP_HACK, mUsage.mMMapSizes[0]);
    }
  }

  TRACE_FUNC_EXIT();
}

void PathEngine::prepareME_R1(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();

  if (mUsage.mMEMode == MEMode::THREE_PASS) {
    prepareFWME_M0(path, bb);
    prepareHWME_M0(path, bb);
  } else if (mUsage.mMEMode == MEMode::ONE_PASS) {
    prepareFWME_M2(path, bb, SW_ME_1PASS);
    prepareHWME_M2(path, bb, HW_ME_1PASS);
  } else if (mUsage.mMEMode == MEMode::ONE_PASS_MODE_3) {
    prepareFWME_M3(path, bb, SW_ME_1PASS_MODE_3);
    prepareHWME_M3(path, bb, HW_ME_1PASS_MODE_3);
  } else if (mUsage.mMEMode == MEMode::BATCH) {
    prepareFWME_M2(path, bb, SW_ME_BATCH);
    prepareHWME_M2(path, bb, HW_ME_BATCH);
  } else if (mUsage.mMEMode == MEMode::BATCH_MODE_3) {
    prepareFWME_M3(path, bb, SW_ME_BATCH_MODE_3);
    prepareHWME_M3(path, bb, HW_ME_BATCH_MODE_3);
  } else if (mUsage.mMEMode == MEMode::OFF) {
    // mk_todo: ME off mode
  } else {
    // do nothing
  }

  // TODO(P2G): need add sync

  TRACE_FUNC_EXIT();
}

void PathEngine::prepareME_R2(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();

  if (mUsage.mMEMode == MEMode::THREE_PASS) {
    prepareFWMM(path, bb);
    prepareHWME_M1(path, bb);
  } else {
    // do nothing, only three pass ME has 2 round
  }

  // TODO(P2G): need add sync

  TRACE_FUNC_EXIT();
}

void PathEngine::prepareMEInfo_R1_Skip(Board& bb) const {
  TRACE_FUNC_ENTER();
  if (mConfig.mProvideME) {
    if (mUsage.mMEMode == MEMode::THREE_PASS) {
      bb.mMEInfo.mME_L1 = bb.mME_L1.get();
      bb.mMEInfo.mME_A_MV_L1 = bb.mME_A_MV1.get();
    } else if (mUsage.mMEMode == MEMode::ONE_PASS_MODE_3 ||
               mUsage.mMEMode == MEMode::BATCH_MODE_3) {
      bb.mMEInfo.mME_L1 = bb.mME_L1.get();
      bb.mMEInfo.mME_A_MV_L1 = bb.mME_A_MV1.get();
      bb.mMEInfo.mME_B_MV_L0 = bb.mME_A_MV0.get();
      bb.mMEInfo.mME_CONF = bb.mME_CONF.get();
      bb.mMEInfo.mME_B_FMB_L0 = bb.mME_A_FMB0.get();
      bb.mMEInfo.mME_MMAP = bb.mME_MMAPs[0].get();
    } else {
      // do nothing
    }
  }
  TRACE_FUNC_EXIT();
}

void PathEngine::prepareMEInfo_R2_Skip(Board& bb) const {
  TRACE_FUNC_ENTER();
  if (mConfig.mProvideME) {
    if (mUsage.mMEMode == MEMode::THREE_PASS) {
      bb.mMEInfo.mME_B_MV_L0 = bb.mME_B_MV0.get();
      bb.mMEInfo.mME_CONF = bb.mME_CONF.get();
      bb.mMEInfo.mME_B_FMB_L0 = bb.mME_B_FMB0.get();
      bb.mMEInfo.mME_MMAP = bb.mME_MMAPs[0].get();
    } else {
      // do nothing
    }
  }
  TRACE_FUNC_EXIT();
}

void PathEngine::prepareME_MVP(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();

  if (mUsage.mMEMode == MEMode::THREE_PASS) {
    if (mConfig.mMCNRPlat.mHasHWMVP) {
      prepareHWMVP(path, bb);
    } else {
      prepareFWMVP(path, bb);
    }
  } else if (mUsage.mMEMode == MEMode::ONE_PASS) {
    if (mConfig.mMCNRPlat.mHasHWMVP) {
      prepareHWMVP(path, bb);
    }
  } else if (mUsage.mMEMode == MEMode::ONE_PASS_MODE_3) {
    // FWMVP only exists before isp7.1
    // mode3 only exist after isp7s
    prepareHWMVP(path, bb);
  } else if (mUsage.mMEMode == MEMode::BATCH) {
    if (mConfig.mMCNRPlat.mHasHWMVP) {
      prepareHWMVP(path, bb);
    } else {  // mk_todo: sim 7.1 from 8195
      prepareFWMVP(path, bb);
    }
  } else if (mUsage.mMEMode == MEMode::BATCH_MODE_3) {
    // FWMVP only exists before isp7.1
    // mode3 only exist after isp7s
    prepareHWMVP(path, bb);
  } else if (mUsage.mMEMode == MEMode::OFF) {
    // do nothing
  } else {
    // do nothing
  }

  TRACE_FUNC_EXIT();
}

void PathEngine::prepareFWME_M0(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();

  // bb: prepare [out]
  BPSrcImg& bbTun = bb.mME_A_TUN;
  bool needTun = !(bbTun);
  bbTun = bbTun ? bbTun : BPSrcImg(Hide::makeLazyImg(mPool.mME_TUN));

  // PEU
  if (needTun) {
    bb.mFWME_A_FST = Hide::makeLazyImg(mPool.mFWME_FST);
    bb.mICGYRO_FST = Hide::makeLazyImg(mPool.mME_GYRO_FST);

    PEU& sw = makeTunPEU(path.mSW, SW_ME_3PASS_MODE_0, bbTun, bb);
    sw.addAttr(Attr::USE_F0_WARP_INFO);
    // [input]
    //  nvram     <-- isphal
    //  FW_ME_TCY <-- isphal
    //  iso       <-- hal meta

    // [loop input]
    sw.mSWIn.mFWME_A_FST_P = bb.mLOOP_FWME_A_FST;  // FWME FST [T-1]

    sw.mSWIn.mME_A_FST_P = bb.mLOOP_ME_A_FST;  // HWME_M0 [T-2]
    sw.mSWIn.mME_B_FST_P = bb.mLOOP_ME_B_FST;  // HWME_M1 [T-2]
    sw.mSWIn.mMM_FST_P = bb.mLOOP_MM_FST;      // MM      [T-1]
    // Pending: WPE_FST (T-3), replaced with other cost function
    sw.mSWIn.mME_GYRO = bb.mME_GYRO;
    sw.mSWIn.mME_GYRO_INFO = bb.mME_GYRO_INFO;  // Gyro ts
    sw.mSWIn.mEIS_WPE_MAP = bb.mWMP_F0;
    sw.mSWIn.mEIS_WPE_MAP_P = bb.mLOOP_WMP_F0;
    sw.mSWIn.mWait += bb.mME_FST_SYNC_WAIT;    // HWME_M1 [T-2]
    sw.mSWIn.mWait += bb.mMM_FST_SYNC_WAIT;    // MM      [T-1]

    // [out]
    sw.mSWOut.mFWME_A_FST = bb.mFWME_A_FST;
    sw.mSWOut.mICGYRO_MV = bb.mME_GYRO;
    sw.mSWOut.mICGYRO_FST = bb.mICGYRO_FST;
    sw.mSWOut.mTuning = bbTun;
    sw.mSWOut.mNotify += bb.mFWME_A_FST_SYNC_NOTIFY;
  }

  TRACE_FUNC_EXIT();
}

void PathEngine::prepareHWME_M0(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();

  // bb: prepare [out]
  bb.mME_A_MV0 = Hide::makeLazyImg(mPool.mME_MV0, mUsage.mMV0Size);
  bb.mME_A_MV1 = Hide::makeLazyImg(mPool.mME_MV1, mUsage.mMV1Size);

  bb.mME_A_FST = Hide::makeLazyImg(mPool.mME_FST);
  bb.mME_A_FMB0 = Hide::makeLazyImg(mPool.mME_FMB0, mUsage.mFmb0Size);
  bb.mME_A_FMB1 = Hide::makeLazyImg(mPool.mME_FMB1, mUsage.mFmb1Size);

  bool useInkMode0 = mUsage.mIsInkMode && mMEInkMode0;

  if (useInkMode0)
    bb.mME_CONF_INK = Hide::makeLazyImg(mPool.mME_CONF, mUsage.mMEConfSize);

  // PEU
  PEU& hw = makePEU(path.mHW, HW_ME_3PASS_MODE_0, bb.mBatchIdx);
  if (!mConfig.mMCNRPlat.mHasHWMEL1)
    hw.mWaitFences += bb.mFence.mDIP_F1_TO_NEXT_PFT_ME_IN_W;
  hw.mWaitFences += bb.mFence.mPFT_ME_L1_TO_ME_M0;
  hw.mWaitFences += bb.mFence.mME_L1_TO_ME_M0;
  hw.mWaitFences += bb.mFence.mME_M1_TO_NEXT_ME_M0_W;
  hw.mNotifyFences += bb.mFence.mME_M0_TO_ME_M1;

  PortSelector::ME_T me;

  me.mTuningA = bb.mME_A_TUN;
  me.mC0 = bb.mME_L0;
  me.mC1 = bb.mME_L1;
  me.mP0 = bb.mLOOP_ME_L0;
  me.mP1 = bb.mLOOP_ME_L1;
  me.mMV0PI = bb.mLOOP_ME_B_MV0;
  me.mMV1PI = bb.mLOOP_ME_A_MV1;

  me.mMV0O = bb.mME_A_MV0;
  me.mMV1O = bb.mME_A_MV1;
  me.mCONFO = useInkMode0 ? bb.mME_CONF_INK : bb.mME_CONF;
  me.mFSTO = bb.mME_A_FST;
  me.mFMB0O = bb.mME_A_FMB0;
  me.mFMB1O = bb.mME_A_FMB1;

  mUsage.mPortSelector.fillME_HW(hw, me);

  // sync: done in prepareHWME_M1 (..)
  if (mConfig.mProvideME) {
    bb.mMEInfo.mME_L1 = hw.mHWIn.mME_C1.get();
    bb.mMEInfo.mME_A_MV_L1 = hw.mHWOut.mME_MV1O.get();
  }

  hw.mHWOut.mNotify += bb.mME_M0_SYNC_NOTIFY;
  hw.mFrameDone += bb.mME_M0_FRAME_DONE_NOTIFY;

  TRACE_FUNC_EXIT();
}


void PathEngine::prepareGyro(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();

  if (mUsage.mMEMode == MEMode::THREE_PASS) {
  } else if (mUsage.mMEMode == MEMode::ONE_PASS_MODE_3 &&
             mConfig.mUseHWMMGyro) {
  } else if (mUsage.mMEMode == MEMode::BATCH_MODE_3 &&
             mConfig.mUseHWMMGyro && !(bb.mME_GYRO)) {
  } else {
    return;
  }

  // bb: prepare [out]
  bb.mME_GYRO = Hide::makeLazyImg(mPool.mME_GYRO);

  // PEU
  PEU& gyro = makePEU(path.mSW, SW_ME_GYRO, bb.mBatchIdx);
  gyro.mSYSOut.mGYRO = bb.mME_GYRO;
  gyro.mSYSOut.mGYRO_INFO = bb.mME_GYRO_INFO;

  TRACE_FUNC_EXIT();
}

void PathEngine::prepareFWMM(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();

  // bb: prepare [out]
  BPSrcImg& bbTun = bb.mFWMM_TUN;
  bool needTun = !(bbTun);
  bbTun = bbTun ? bbTun : BPSrcImg(Hide::makeLazyImg(mPool.mME_TUN));

  if (needTun) {
    makeLazyImgIfNull(bb.mMM_MIL, mPool.mMM_MIL, mUsage.mMEMILSize);
    bb.mMM_FST = Hide::makeLazyImg(mPool.mMM_FST);

    // PEU
    // mkInfo: isphal needs tun buf but no use indeed, maybe remove later
    PEU& sw = makeTunPEU(path.mSW, SW_ME_MM, bbTun, bb);
    sw.mSWIn.mWait += bb.mME_M0_SYNC_WAIT;
    sw.mSWIn.mWait += bb.mME_M0_FRAME_DONE_WAIT;
    sw.mSWOut.mNotify += bb.mMM_FST_SYNC_NOTIFY;

    sw.mSWIn.mME_GYRO_INFO = bb.mME_GYRO_INFO;
    sw.mSWOut.mTuning = bbTun;

    sw.mSWIn.mME_A_FST = bb.mME_A_FST;
    sw.mSWIn.mME_A_FMB0 = bb.mME_A_FMB0;
    sw.mSWIn.mME_GYRO = bb.mME_GYRO;
    sw.mSWIn.mME_EIS_MV = bb.mME_EIS_MV;
    sw.mSWOut.mFWMM_MIL = bb.mMM_MIL;
    sw.mSWOut.mFWMM_FST = bb.mMM_FST;
  }

  TRACE_FUNC_EXIT();
}

void PathEngine::prepareHWME_M1(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();

  // bb: prepare [out]
  if (!bb.mME_B_MV0) bb.mME_B_MV0 = bb.mME_A_MV0;   // reuse ME_A
  if (!bb.mME_B_MV1) bb.mME_B_MV1 = bb.mME_A_MV1;   // reuse ME_A
  bb.mME_B_FST = mUsage.mIsODT ?
           Hide::makeZeroImg(mPool.mME_FST) :
           Hide::makeLazyImg(mPool.mME_FST);        // ME_A/B separate
  bb.mME_B_FMB0 = bb.mME_A_FMB0;                    // reuse ME_A
  bb.mME_B_FMB1 = bb.mME_A_FMB1;                    // reuse ME_A

  // PEU
  PEU& hw = makePEU(path.mHW, HW_ME_3PASS_MODE_1, bb.mBatchIdx);
  hw.mWaitFences += bb.mFence.mME_M0_TO_ME_M1;
  hw.mNotifyFences += bb.mFence.mME_M1_TO_PRV_DS_F1;
  hw.mNotifyFences += bb.mFence.mME_M1_TO_HW_MMAP;
  hw.mNotifyFences += bb.mFence.mME_M1_TO_CONF_FIRST;
  hw.mNotifyFences += bb.mFence.mME_M1_TO_NEXT_ME_M0_N;

  PortSelector::ME_T me;

  me.mTuningA = bb.mME_A_TUN;
  me.mTuningB = bb.mME_B_TUN;
  me.mC0 = bb.mME_L0;
  me.mC1 = bb.mME_L1;
  me.mP0 = bb.mLOOP_ME_L0;
  me.mP1 = bb.mLOOP_ME_L1;
  me.mFSTI = bb.mME_A_FST;
  me.mFMB0I = bb.mME_A_FMB0;
  me.mFMB1I = bb.mME_A_FMB1;
  me.mMV0I = bb.mME_A_MV0;
  me.mMV1I = bb.mME_A_MV1;
  me.mMM_MILI = bb.mMM_MIL;
  me.mMM_FSTI = bb.mMM_FST;

  me.mMV0O = bb.mME_B_MV0;
  me.mMV1O = bb.mME_B_MV1;
  me.mCONFO = bb.mME_CONF;
  me.mMMAPO = bb.mME_MMAPs[0];
  me.mFSTO = bb.mME_B_FST;
  me.mFMB0O = bb.mME_B_FMB0;
  me.mFMB1O = bb.mME_B_FMB1;

  mUsage.mPortSelector.fillME_HW(hw, me);

  // sync
  hw.mHWOut.mNotify += bb.mHWME_B_SYNC_CB;
  hw.mHWOut.mNotify += bb.mME_FST_SYNC_NOTIFY;
  hw.mHWOut.mNotify += bb.mME_MMAP_SYNC_NOTIFY;
  if (mConfig.mProvideME) {
    bb.mMEInfo.mME_B_MV_L0 = hw.mHWOut.mME_MV0O.get();
    bb.mMEInfo.mME_CONF = hw.mHWOut.mME_CONFO.get();
    bb.mMEInfo.mME_B_FMB_L0 = hw.mHWOut.mME_FMB0.get();
    bb.mMEInfo.mME_MMAP = hw.mHWOut.mME_MMAPO.get();
  }

  TRACE_FUNC_EXIT();
}

void PathEngine::prepareFWMVP(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();

  // bb: prepare [out]
  auto& mmPool = mPool.mTNR_MMAP;
  // DS0
  if (!bb.mME_MMAPs[1])
    bb.mME_MMAPs[1] = Hide::makeLazyImg(mmPool, mUsage.mMMapSizes[1]);
  // DS1
  if (!bb.mME_MMAPs[2])
    bb.mME_MMAPs[2] = Hide::makeLazyImg(mmPool, mUsage.mMMapSizes[2]);
  // DS2
  if (!bb.mME_MMAPs[3])
    bb.mME_MMAPs[3] = Hide::makeLazyImg(mmPool, mUsage.mMMapSizes[3]);

  // PEU
  PEU& fwmvp = makePEU(path.mSW, SW_ME_FWMVP, bb.mBatchIdx);

  // [input]
  fwmvp.mWMPIn.mWMPI = mNeedHack ? bb.mME_MMAP0_HACK : bb.mME_MMAPs[0];

  // [loop input]: n/a
  //
  // [out]
  fwmvp.mWMPOut.mWMP2O = bb.mME_MMAPs[1];
  fwmvp.mWMPOut.mWMP3O = bb.mME_MMAPs[2];
  fwmvp.mWMPOut.mWMP4O = bb.mME_MMAPs[3];
  fwmvp.mSWOut.mNotify += bb.mME_MVP_SYNC_NOTIFY;

  TRACE_FUNC_EXIT();
}

void PathEngine::prepareHWMVP(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();

  auto& mmPool = mPool.mTNR_MMAP;
  // DS0
  if (!bb.mME_MMAPs[1])
    bb.mME_MMAPs[1] = Hide::makeLazyImg(mmPool, mUsage.mMMapSizes[1]);
  // DS1
  if (!bb.mME_MMAPs[2])
    bb.mME_MMAPs[2] = Hide::makeLazyImg(mmPool, mUsage.mMMapSizes[2]);
  // DS2
  if (!bb.mME_MMAPs[3])
    bb.mME_MMAPs[3] = Hide::makeLazyImg(mmPool, mUsage.mMMapSizes[3]);

  // PEU

  TRAW_T traw;
  // [input]
  traw.mRealInSize = mUsage.mMMapSizes[0];
  traw.mIMGI = mNeedHack ? bb.mME_MMAP0_HACK : bb.mME_MMAPs[0];
  // [out]
  traw.mYUV2O = bb.mME_MMAPs[1];
  traw.mYUV3O = bb.mME_MMAPs[2];
  traw.mYUV4O = bb.mME_MMAPs[3];

  PEU& hw = makePEU(path.mHW, HW_DS_HWMVP, bb.mBatchIdx);
  if (mUsage.mIsSMVR) {
    hw.mWaitFences += bb.mFence.mME_M2_TO_HW_MMAP;
    hw.mWaitFences += bb.mFence.mME_M3_TO_HW_MMAP;
    hw.mNotifyFences += bb.mFence.mHW_MMAP_TO_WT_F0;
    hw.mNotifyFences += bb.mFence.mHW_MMAP_TO_WT_FIRST;
  } else {
    hw.mWaitFences += bb.mFence.mME_M1_TO_HW_MMAP;
    hw.mWaitFences += bb.mFence.mME_M3_TO_HW_MMAP;
    hw.mNotifyFences += bb.mFence.mHW_MMAP_TO_WT_FIRST;
    hw.mNotifyFences += bb.mFence.mHW_MMAP_TO_WT_F0;
  }
  hw.mHWOut.mNotify += bb.mME_MVP_SYNC_NOTIFY;
  fillTRAW_HW(hw, traw);

  TRACE_FUNC_EXIT();
}

void PathEngine::prepareFWME_M2(SubPath& path, Board& bb, PEU_Stage st) const {
  TRACE_FUNC_ENTER();

  // bb: prepare [out]
  BPSrcImg& bbTun = bb.mME_A_TUN;
  bool needTun = !(bbTun);
  bbTun = bbTun ? bbTun : BPSrcImg(Hide::makeLazyImg(mPool.mME_TUN));

  // PEU
  if (needTun) {
    PEU& sw = makeTunPEU(path.mSW, st, bbTun, bb);
    if (mUsage.mIsInWarp) sw.addAttr(Attr::USE_F0_WARP_INFO);
    bb.mFWME_A_FST = Hide::makeLazyImg(mPool.mFWME_FST);

    // [input]
    //  nvram <-- isphal
    //  iso   <-- hal meta

    // [loop input]
    sw.mSWIn.mFWME_A_FST_P = bb.mLOOP_FWME_A_FST;  // FWME   FST [T-1]
    sw.mSWIn.mME_A_FST_P = bb.mLOOP_ME_A_FST;     // HWME_M2 FST [T-1].LastBatch

    // [out]
    sw.mSWOut.mFWME_A_FST = bb.mFWME_A_FST;
    sw.mSWOut.mTuning = bbTun;
    sw.mSWOut.mNotify += bb.mFWME_A_FST_SYNC_NOTIFY;
  }

  TRACE_FUNC_EXIT();
}

void PathEngine::prepareHWME_M2(SubPath& path, Board& bb, PEU::Stage st) const {
  TRACE_FUNC_ENTER();

  // bb: prepare [out]
  makeZeroImgIfNull(bb.mMM_MIL, mPool.mMM_MIL, mUsage.mMEMILSize);

  if (!bb.mME_A_MV0)
    bb.mME_A_MV0 = Hide::makeLazyImg(mPool.mME_MV0, mUsage.mMV0Size);
  if (!bb.mME_A_MV1)
    bb.mME_A_MV1 = Hide::makeLazyImg(mPool.mME_MV1, mUsage.mMV1Size);

  if (!bb.mME_CONF)
    bb.mME_CONF = Hide::makeLazyImg(mPool.mME_CONF, mUsage.mMEConfSize);
  if (!bb.mME_MMAPs[0])
    bb.mME_MMAPs[0]= Hide::makeLazyImg(
      mPool.mME_MMAP, mUsage.mMMapSizes[0]);

  if (!bb.mME_A_FST) bb.mME_A_FST = Hide::makeLazyImg(mPool.mME_FST);
  if (!bb.mME_A_FMB0)
    bb.mME_A_FMB0 = Hide::makeLazyImg(mPool.mME_FMB0, mUsage.mFmb0Size);
  if (!bb.mME_A_FMB1)
    bb.mME_A_FMB1 = Hide::makeLazyImg(mPool.mME_FMB1, mUsage.mFmb1Size);

  PEU& hw = makePEU(path.mHW, st, bb.mBatchIdx);
  if (mUsage.mIsSMVR) {
    if (bb.isBatchFirst) {
      hw.mWaitFences += bb.mFence.mME_L1_TO_ME_M2;
    }
    hw.mNotifyFences += bb.mFence.mME_M2_TO_PRV_DS_F1;
    hw.mNotifyFences += bb.mFence.mME_M2_TO_HW_MMAP;
  }

  // input
  hw.mHWIn.mME_C0 = bb.mME_L0;
  hw.mHWIn.mME_C1 = bb.mME_L1;
  hw.mHWIn.mTuning = bb.mME_A_TUN;
  hw.mHWIn.mME_MIL = bb.mMM_MIL;  // dummy use for mode(2)

  // loop-in
  hw.mHWIn.mME_P0 = bb.mLOOP_ME_L0;
  hw.mHWIn.mME_P1 = bb.mLOOP_ME_L1;
  hw.mHWIn.mME_A_MV0_P = bb.mLOOP_ME_A_MV0;
  hw.mHWIn.mME_A_MV1_P = bb.mLOOP_ME_A_MV1;

  // out
  hw.mHWOut.mME_MV0O = bb.mME_A_MV0;
  hw.mHWOut.mME_MV1O = bb.mME_A_MV1;
  hw.mHWOut.mME_CONFO = bb.mME_CONF;
  hw.mHWOut.mME_MMAPO = bb.mME_MMAPs[0];
  hw.mHWOut.mME_FST = bb.mME_A_FST;
  hw.mHWOut.mME_FMB0 = bb.mME_A_FMB0;
  hw.mHWOut.mME_FMB1 = bb.mME_A_FMB1;

  if (mUsage.mIsSMVR && bb.isBatchLast)
    hw.mHWOut.mEnqueNotify += bb.mME_N_ENQ_DONE;
  TRACE_FUNC_EXIT();
}

void PathEngine::prepareFWME_M3(SubPath& path, Board& bb, PEU::Stage st) const {
  TRACE_FUNC_ENTER();

  // bb: prepare [out]
  BPSrcImg& bbTun = bb.mME_A_TUN;
  bool needTun = !(bbTun);
  bbTun = bbTun ? bbTun : BPSrcImg(Hide::makeLazyImg(mPool.mME_TUN));
  // PEU
  if (needTun) {
    PEU& sw = makeTunPEU(path.mSW, st, bbTun, bb);
    sw.addAttr(Attr::USE_F0_WARP_INFO);

    bb.mFWME_A_FST = Hide::makeLazyImg(mPool.mFWME_FST);
    bb.mICGYRO_MIL = Hide::makeLazyImg(mPool.mMM_MIL, mUsage.mMEMILSize);
    bb.mICGYRO_MM_FST = Hide::makeLazyImg(mPool.mMM_FST);
    bb.mICGYRO_FST = Hide::makeLazyImg(mPool.mME_GYRO_FST);

    // [input]
    //  nvram     <-- isphal
    //  FW_ME_TCY <-- isphal
    //  iso       <-- hal meta

    // [loop input]
    sw.mSWIn.mME_A_FST_P   = bb.mLOOP_ME_A_FST;    // HWME_M3   [T-1].LastBatch
    sw.mSWIn.mFWME_A_FST_P = bb.mLOOP_FWME_A_FST;  // FWME      [T-1]
    sw.mSWIn.mMM_FST_P     = bb.mLOOP_MM_FST;      // HWMM      [T-1].LastBatch
    // Pending: WPE_FST (T-3), replaced with other cost function
    sw.mSWIn.mME_GYRO = bb.mME_GYRO;
    sw.mSWIn.mME_GYRO_INFO = bb.mME_GYRO_INFO;  // Gyro ts
    sw.mSWIn.mEIS_WPE_MAP = bb.mWMP_F0;
    sw.mSWIn.mEIS_WPE_MAP_P = bb.mLOOP_WMP_F0;
    sw.mSWIn.mWait += bb.mME_FST_SYNC_WAIT;        // HWME/HWMM [T-1].LastBatch

    // [out]
    sw.mSWOut.mFWME_A_FST =  bb.mFWME_A_FST;
    sw.mSWOut.mICGYRO_MV = bb.mME_GYRO;
    sw.mSWOut.mICGYRO_MIL = bb.mICGYRO_MIL;
    sw.mSWOut.mICGYRO_MM_FST = bb.mICGYRO_MM_FST;
    sw.mSWOut.mICGYRO_FST = bb.mICGYRO_FST;
    sw.mSWOut.mTuning     =  bbTun;
    sw.mSWOut.mNotify     += bb.mFWME_A_FST_SYNC_NOTIFY;
  }

  TRACE_FUNC_EXIT();
}

void PathEngine::prepareHWME_M3(SubPath& path, Board& bb, PEU::Stage st) const {
  TRACE_FUNC_ENTER();

  // bb: prepare [out]
  if (!bb.mME_A_MV0)
    bb.mME_A_MV0 = Hide::makeLazyImg(mPool.mME_MV0, mUsage.mMV0Size);
  if (!bb.mME_A_MV1)
    bb.mME_A_MV1 = Hide::makeLazyImg(mPool.mME_MV1, mUsage.mMV1Size);
  if (!bb.mME_CONF)
    bb.mME_CONF = Hide::makeLazyImg(mPool.mME_CONF, mUsage.mMEConfSize);
  if (!bb.mME_MMAPs[0])
    bb.mME_MMAPs[0] = Hide::makeLazyImg(
      mPool.mME_MMAP, mUsage.mMMapSizes[0]);
  if (!bb.mME_A_FST)
    bb.mME_A_FST = Hide::makeLazyImg(mPool.mME_FST);
  if (!bb.mME_A_FMB0)
    bb.mME_A_FMB0 = Hide::makeLazyImg(mPool.mME_FMB0, mUsage.mFmb0Size);
  if (!bb.mME_A_FMB1)
    bb.mME_A_FMB1 = Hide::makeLazyImg(mPool.mME_FMB1, mUsage.mFmb1Size);
  if (!bb.mMM_MIL)
    bb.mMM_MIL = Hide::makeLazyImg(mPool.mMM_MIL, mUsage.mMEMILSize);
  if (!bb.mMM_FST)
    bb.mMM_FST = Hide::makeLazyImg(mPool.mMM_FST);

  // PEU
  PEU& hw = makePEU(path.mHW, st, bb.mBatchIdx);
  if (mUsage.mIsSMVR) {  // SMVR
    if (bb.isBatchFirst) {
      hw.mWaitFences += bb.mFence.mME_L1_TO_ME_M3;
    }
    hw.mNotifyFences += bb.mFence.mME_M3_TO_PRV_DS_F1;
    hw.mNotifyFences += bb.mFence.mME_M3_TO_HW_MMAP;
  } else {  // Normal
    hw.mWaitFences += bb.mFence.mPFT_ME_L1_TO_ME_M3;
    hw.mWaitFences += bb.mFence.mME_L1_TO_ME_M3;
    hw.mNotifyFences += bb.mFence.mME_M3_TO_PRV_DS_F1;
    hw.mNotifyFences += bb.mFence.mME_M3_TO_HW_MMAP;
    hw.mNotifyFences += bb.mFence.mME_M3_TO_CONF_FIRST;
  }

  PortSelector::ME_T me;

  me.mTuningA = bb.mME_A_TUN;
  me.mC0 = bb.mME_L0;
  me.mC1 = bb.mME_L1;
  me.mP0 = bb.mLOOP_ME_L0;
  me.mP1 = bb.mLOOP_ME_L1;
  me.mMV0PI = bb.mLOOP_ME_A_MV0;
  me.mMV1PI = bb.mLOOP_ME_A_MV1;

  me.mMV0O  = bb.mME_A_MV0;
  me.mMV1O  = bb.mME_A_MV1;
  me.mMMAPO = bb.mME_MMAPs[0];
  me.mCONFO = bb.mME_CONF;
  me.mFMB0O = bb.mME_A_FMB0;
  me.mFMB1O = bb.mME_A_FMB1;
  me.mFSTO  = bb.mME_A_FST;

  mUsage.mPortSelector.fillME_HW(hw, me);

  // MM IO
  hw.mHWIn.mME_GYRO = bb.mME_GYRO;
  hw.mHWIn.mME_GYRO_INFO = bb.mME_GYRO_INFO;
  hw.mHWIn.mFWME_A_FST = bb.mFWME_A_FST;

  hw.mHWIn.mICGYRO_MIL = bb.mICGYRO_MIL;
  hw.mHWIn.mICGYRO_MM_FST = bb.mICGYRO_MM_FST;
  hw.mHWIn.mME_MIL = bb.mMM_MIL;
  hw.mHWIn.mMM_FST = bb.mMM_FST;

  hw.mHWOut.mMM_MIL = bb.mMM_MIL;
  hw.mHWOut.mMM_FST = bb.mMM_FST;

  // gsync
  hw.mHWOut.mNotify += bb.mMM_FST_SYNC_NOTIFY;   // Porting from MM
  hw.mHWOut.mNotify += bb.mHWME_B_SYNC_CB;       // Porting from HWME_M1
  hw.mHWOut.mNotify += bb.mME_FST_SYNC_NOTIFY;   // Porting from HWME_M1
  hw.mHWOut.mNotify += bb.mME_MMAP_SYNC_NOTIFY;  // Porting from HWME_M1

  if (mUsage.mIsSMVR && bb.isBatchFirst) {
    hw.mHWOut.mEnqueNotify += bb.mME_FST_EARLY_CB;
  }
  if (mUsage.mIsSMVR && bb.isBatchLast)
    hw.mHWOut.mEnqueNotify += bb.mME_N_ENQ_DONE;

  if (mConfig.mProvideME) {
    bb.mMEInfo.mME_L1 = hw.mHWIn.mME_C1.get();
    bb.mMEInfo.mME_A_MV_L1 = hw.mHWOut.mME_MV1O.get();
    bb.mMEInfo.mME_B_MV_L0 = hw.mHWOut.mME_MV0O.get();
    bb.mMEInfo.mME_CONF = hw.mHWOut.mME_CONFO.get();
    bb.mMEInfo.mME_B_FMB_L0 = hw.mHWOut.mME_FMB0.get();
    bb.mMEInfo.mME_MMAP = hw.mHWOut.mME_MMAPO.get();
  }

  TRACE_FUNC_EXIT();
}

void PathEngine::prepareAISeg_WPE(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();
  if (bb.mAISegEnable && mUsage.mIsInWarp) {
    auto& bbTun = bb.mWPE_AISEG_TUN;
    bool needTun = !(bbTun);
    bbTun = bbTun ? bbTun : BPSrcImg(makeWpeTun());

    WPE_T bWPE;
    bWPE.mWpeInfo = WPEInfo(WPEInfo::WPE_WARPMAP);
    bWPE.mWPEI = bb.mAISEGMAP;
    bWPE.mVECI = bb.mWMP_AISEG;
    bWPE.mTuning = bbTun;
    bWPE.mWPEO = makeLazyImg(mPool.mWPEO_AISEG, mUsage.mAISegMapSize);

    bb.mDIP_CSMCSI_F1 = bWPE.mWPEO;

    if (needTun) {
      PEU& sw = makeTunPEU(path.mSW, SW_WPE_AISEG, bbTun, bb);
      fillWPE_SW(sw, bWPE.mWpeInfo);
    }

    PEU& hw = makePEU(path.mHW, HW_WPE_AISEG, bb.mBatchIdx);
    fillWPE_HW(hw, bWPE);

    hw.mHWIn.mWait += bb.mWMP_AISEG_SYNC_WAIT;
    hw.mHWOut.mNotify += bb.mWPE_AISEG_SYNC_NOTIFY;
  }
  TRACE_FUNC_EXIT();
}

void PathEngine::prepareDS_CURR(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();
  int numDS = 0, numRun = 0;
  WPE_T bWPE;
  BPSrcImg bIn;

  auto &bF = bb.mDIP_IMGI_FN;
  auto &bIDI2_RECI = bb.mIDI2_RECI;
  auto &bTun = bb.mTR_DS_CURR_TUN_FN;
  auto &bStt = bb.mTRAW_STT;
  const auto &fs = mUsage.mFnSizes;
  PEU_Stage swf1 = mUsage.mIsInWarp ? SW_WPE_DS_CUR_F1 : SW_DS_CUR_F1;
  PEU_Stage hwf1 = mUsage.mIsInWarp ? HW_WPE_DS_CUR_F1 : HW_DS_CUR_F1;
  PEU_Stage swf4 = SW_DS_CUR_F4;
  PEU_Stage hwf4 = HW_DS_CUR_F4;
  DSRatio ratio = mUsage.mRatios[1];

  bool ufoIn = isUFBC(bb.mP1_F1.get());
  HS::TRAWParam trParam(true /* tncs */, ufoIn);
  if (mUsage.mIsInWarp) {
    bWPE.mIS_MMAP = false;
    bWPE.mWpeInfo = WPEInfo(WPEInfo::WPE_WARPMAP);
    bWPE.mWPEI = bb.mP1_F1;
    bWPE.mVECI = bb.mWMP_F1;
    bWPE.mWPEO = makeLazyImg(mUsage.mIsInWarp ? mPool.mWPEO_F1 :
                                                mPool.mIMG3O_FN[1],
                             mUsage.mFnSizes[1]);
    bF[1] = bWPE.mWPEO;
  } else {
    bIn = bb.mP1_F1;
    bF[1] = bb.mP1_F1;
  }

  int startOutLayer = 2;
  for (int i = startOutLayer; i < mUsage.mLayer; ++i) {
    bF[i] = mUsage.mUseRingBuffer ?
            getRingBuffer(mpRingPool->mIMG3O_FN[i],
                          toCrop(mUsage.mFnSizes[i-1])) :
            makeLazyImg(mPool.mIMG3O_FN[i], mUsage.mFnSizes[i],
                        toCrop(mUsage.mFnSizes[i-1]));
    ++numDS;
    if ((i + 1) == mUsage.mLayer) {
      bIDI2_RECI = bF[i];
    }
  }

  if (mUsage.mTNRLayer == mUsage.mLayer) {
    const unsigned& i = mUsage.mLayer;
    bF[i] = makeLazyImg(mPool.mIMG3O_RECI, mUsage.mFnSizes[i],
                        toCrop(mUsage.mFnSizes[i-1]));
    ++numDS;
    bIDI2_RECI = bF[i];
  }

  numRun = calcRun(numDS, NUM_CLEAN_TRAW_OUT, 1);

  MCNR::MCNR_ARRAY<bool> needTun = { false };
  for (int i = 0; i < numRun; ++i) {
    needTun[i] = !(bTun[i]);
    bTun[i] = bTun[i] ? bTun[i] : BPSrcImg(makeLazyImg(mPool.mTRAW_TUN));
  }

  if (!bb.mSkipTncso) {
    bStt = mUsage.mUseRingBuffer ? getRingBuffer(mpRingPool->mTRAW_STT) :
           makeLazyImg(mPool.mTRAW_STT);
  }

  struct Table {
    PEU_Stage swStage;
    PEU_Stage hwStage;
    WPE_T wpe;
    MSize   trInSize;
    BPSrcImg imgi;
    BPSrcImg tuning;
    BPSrcImg yuv2o;
    BPSrcImg yuv3o;
    BPSrcImg yuv4o;
    BPSrcImg stto;
  } table[] = {
    { swf1, hwf1, bWPE, fs[1], bIn,   bTun[0], bF[2], bF[3], bF[4], bStt},
    { swf4, hwf4, {},   fs[4], bF[4], bTun[1], bF[5], bF[6], {}   , {}},
  };

  MY_LOGF_IF(numRun > SIZEOF(table), "current DS numRun(%d) > tableSize(%zu)",
                                      numRun, SIZEOF(table));
  for (int i = 0; i < numRun; ++i) {
    bool lastRun = (i == numRun-1);
    const Table t = table[i];
    PEU& hw = makePEU(path.mHW, t.hwStage, bb.mBatchIdx);
    if (i == 0) {
      if (mUsage.mIsSMVR && bb.isBatchFirst) {
        // temporary solution
        hw.mHWIn.mWait += bb.mME_N_ENQ_DONE;
        //
        hw.mHWIn.mWait += bb.mME_W_ENQ_DONE;
        hw.mHWIn.mWait += bb.mDS_W_ENQ_DONE;
        hw.mHWIn.mWait += bb.mDIP_W_ENQ_DONE;
      }
      hw.mWaitFences += bb.mFence.mTR_TO_mCUR_DS_F1;
      hw.mNotifyFences += bb.mFence.mCUR_DS_F1_TO_CUR_DS_F4;
      if (mUsage.mIsSMVR && mUsage.mUseRingBuffer) {
        hw.mWaitFences += bb.mFence.mDIP_F0_TO_NEXT_CUR_DS_W;
      }
    } else if (i == 1) {
      hw.mWaitFences += bb.mFence.mCUR_DS_F1_TO_CUR_DS_F4;
    }
    if (lastRun) {
      hw.mNotifyFences += bb.mFence.mCUR_DS_LAST_TO_DIP_FIRST;
      if (mUsage.mIsSMVR && bb.isBatchLast && (bb.mTNROff || bb.mSS)) {
        hw.mHWOut.mEnqueNotify += bb.mDS_N_ENQ_DONE;
      }
    }

    if (t.stto) {
      hw.mHWOut.mNotify += bb.mTRAW_STT_SYNC_NOTIFY;
      if (mUsage.mIsSMVR && bb.isBatchFirst)
        hw.mHWOut.mNotify += bb.mTRAW_EARLY_CB;
    }
    if (t.wpe) {
      fillWPE_HW(hw, t.wpe);
      hw.mHWIn.mWait += bb.mWMP_F1_SYNC_WAIT;
    }

    TRAW_T traw;
    traw.mRealInSize = t.trInSize;
    traw.mIMGI = t.imgi;
    traw.mDL_In = t.wpe.mWPEI;
    traw.mTuning = t.tuning;
    traw.mYUV2O = t.yuv2o;
    traw.mYUV3O = t.yuv3o;
    traw.mYUV4O = t.yuv4o;
    traw.mSTTO = t.stto;
    traw.mRatio_2O = ratio;
    traw.mRatio_3O = ratio;
    traw.mRatio_4O = ratio;

    if (needTun[i]) {
      PEU& sw = makeTunPEU(path.mSW, t.swStage, t.tuning, bb);
      // Tuning need F0 info to simulate
      if (t.wpe) {
        sw.mSWIn.mISP_WPE_MAP = bb.mWMP_F0;
        sw.addAttr(Attr::USE_F0_WARP_INFO);
      }
      if (i == 0) {
        sw.addAttr(Attr::USE_F0_TG_CLIP);
        if (mUsage.mIsSMVR && bb.isBatchFirst) {
          sw.mSWIn.mWait += bb.mDS_W_ENQ_DONE;
        }
      }
      fillTRAW_SW(sw, traw, &trParam);
      if (t.wpe && mConfig.mMCNRPlat.mHasWPETun) {
        fillWPE_SW(sw, t.wpe.mWpeInfo);
      }
    }

    fillTRAW_HW(hw, traw, &trParam);

    if (mConfig.mProvideStt && hw.mHWOut.mTR_STT) {
      hw.mHWOut.mNotify += bb.mDSCur_SYNC_CB;
      bb.mSttInfo.mTrawStt = hw.mHWOut.mTR_STT.get();
    }
  }
  TRACE_FUNC_EXIT();
}

void PathEngine::prepareDS_PREV(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();
  int numLTOut = 0, numRun = 0;
  WPE_T bWPE;

  auto &bF = bb.mDIP_VIPI_FN;
  auto &bIn = bb.mLOOP_IMG4O_F1;
  auto &bWMP = bb.mWMP_F1;
  auto &bMMap = mNeedHack ? bb.mME_MMAP0_HACK : bb.mME_MMAPs[0];
  auto &bTun = bb.mLTR_DS_PREV_TUN_FN;
  auto &bVBI = bb.mDIP_VBI_FN[1];
  auto &bVBI2 = bb.mDIP_VBI_FN[2];
  const auto &fs = mUsage.mFnSizes;
  DSRatio ratio = mUsage.mRatios[1];
  PEU::Stage swf1 = SW_DS_PRE_F1, swf4 = SW_DS_PRE_F4;
  PEU::Stage hwf1 = HW_DS_PRE_F1, hwf4 = HW_DS_PRE_F4;

  for (int i = 1; i < mUsage.mLayer; ++i) {
    int inSize = (i == 1) ? 1 : i - 1;
    bF[i] = mUsage.mUseRingBuffer ?
            getRingBuffer(mpRingPool->mIMG3O_FN[i],
                          toCrop(mUsage.mFnSizes[inSize])) :
            makeLazyImg(mPool.mIMG3O_FN[i], mUsage.mFnSizes[i],
                        toCrop(mUsage.mFnSizes[inSize]));
    ++numLTOut;
  }
  bVBI = mUsage.mUseRingBuffer ? getRingBuffer(mpRingPool->mVBI_FN[1]) :
         makeLazyImg(mPool.mVBI_FN[1], mUsage.mVBISizes[1]);
  bVBI2 = bVBI;
  numRun = calcRun((numLTOut - 1), NUM_CLEAN_TRAW_OUT, 0);
  {
    bWPE.mVECI = bMMap;
    bWPE.mIS_MMAP = true;
    bWPE.mWpeInfo = WPEInfo(WPEInfo::WPE_MOTIONMAP);
    bWPE.mWPEI = bIn;
    bWPE.mWPEO = bF[1];
  }

  MCNR::MCNR_ARRAY<bool> needTun = { false };
  for (int i = 0; i < numRun; ++i) {
    needTun[i] = !(bTun[i]);
    bTun[i] = bTun[i] ? bTun[i] : BPSrcImg(makeLazyImg(mPool.mTRAW_TUN));
  }

  struct Table {
    PEU::Stage swStage;
    PEU::Stage hwStage;
    WPE_T wpe;
    MSize   ltrInSize;
    BPSrcImg imgi;
    BPSrcImg tuning;
    BPSrcImg yuv2o;
    BPSrcImg yuv3o;
    BPSrcImg yuv4o;
    BPSrcImg yuv5o;
  } table[] = {
    { swf1, hwf1, bWPE, fs[1], {},    bTun[0], bF[2], bF[3], bF[4], bVBI, },
    { swf4, hwf4, {},   fs[4], bF[4], bTun[1], bF[5], bF[6], {},    {}, },
  };

  MY_LOGF_IF(numRun > SIZEOF(table), "current DS numRun(%d) > tableSize(%zu)",
                                      numRun, SIZEOF(table));
  for (int i = 0; i < numRun; ++i) {
    bool lastRun = (i == numRun-1);
    const Table t = table[i];
    PEU& hw = makePEU(path.mHW, t.hwStage, bb.mBatchIdx);
    if (t.wpe) fillWPE_HW(hw, t.wpe);
    if (t.wpe) hw.addAttr(Attr::USE_MV_INFO);
    if (i == 0) {
      hw.mNeedHack = mNeedHack;
      if (mUsage.mIsSMVR) {
        hw.mWaitFences += bb.mFence.mME_M2_TO_PRV_DS_F1;
        hw.mWaitFences += bb.mFence.mME_M3_TO_PRV_DS_F1;
      } else {
        hw.mWaitFences += bb.mFence.mME_M1_TO_PRV_DS_F1;
        hw.mWaitFences += bb.mFence.mME_M3_TO_PRV_DS_F1;
      }
      hw.mWaitFences += bb.mFence.mDIP_F1_TO_NEXT_PRV_DS_F1_W;
      hw.mNotifyFences += bb.mFence.mPRV_DS_F1_TO_PRV_DS_F4;
      hw.mNotifyFences += bb.mFence.mPRV_DS_F1_TO_PRV_DS_VBI;
      hw.mHWIn.mWait += bb.mDIP_F1_SYNC_WAIT;
      hw.mHWIn.mWait += bb.mWMP_F1_SYNC_WAIT;
      hw.mHWOut.mEnqueNotify += bb.mDIP_F1_SYNC_CONSUME;
    } else if (i == 1) {
      hw.mWaitFences += bb.mFence.mPRV_DS_F1_TO_PRV_DS_F4;
    }
    if (lastRun) {
      hw.mNotifyFences += bb.mFence.mPRV_DS_LAST_TO_DIP_FIRST;
    }

    TRAW_T ltraw;
    ltraw.mRealInSize = t.ltrInSize;
    ltraw.mIMGI = t.imgi;
    ltraw.mDL_In = t.wpe.mWPEI;
    ltraw.mTuning = t.tuning;
    ltraw.mYUV2O = t.yuv2o;
    ltraw.mYUV3O = t.yuv3o;
    ltraw.mYUV4O = t.yuv4o;
    ltraw.mYUV5O = t.yuv5o;
    ltraw.mRatio_2O = ratio;
    ltraw.mRatio_3O = ratio;
    ltraw.mRatio_4O = ratio;
    ltraw.mRatio_5O = ratio;

    if (needTun[i]) {
      PEU& sw = makeTunPEU(path.mSW, t.swStage, t.tuning, bb);
      fillTRAW_SW(sw, ltraw);
      if (t.wpe && mConfig.mMCNRPlat.mHasWPETun) {
        fillWPE_SW(sw, t.wpe.mWpeInfo);
      }
    }

    fillTRAW_HW(hw, ltraw);
  }
  TRACE_FUNC_EXIT();
}

void PathEngine::prepareDS_TNR_VBI(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();

  if (mUsage.mTNRLayer > 3) {
    auto& bbTun = bb.mLTR_VBI_TUN;
    bool needTun = !(bbTun);

    auto& bbVBI = bb.mDIP_VBI_FN;
    DSRatio ratio = mUsage.mRatios[1];  // Currently all DS use same ratio

    bbTun = bbTun ? bbTun : BPSrcImg(makeLazyImg(mPool.mTRAW_TUN));
    for (int i = 3; i < mUsage.mTNRLayer; ++i) {
      bbVBI[i] = mUsage.mUseRingBuffer ?
                 getRingBuffer(mpRingPool->mVBI_FN[i],
                               toCrop(mUsage.mVBISizes[i-1])) :
                 makeLazyImg(mPool.mVBI_FN[i], mUsage.mVBISizes[i],
                             toCrop(mUsage.mVBISizes[i-1]));
    }

    TRAW_T ltraw;
    ltraw.mRealInSize = mUsage.mVBISizes[1];
    ltraw.mIMGI = bbVBI[2];
    ltraw.mTuning = bbTun;
    ltraw.mYUV2O = bbVBI[3];
    ltraw.mYUV3O = bbVBI[4];
    ltraw.mYUV4O = bbVBI[5];
    ltraw.mRatio_2O = ratio;
    ltraw.mRatio_3O = ratio;
    ltraw.mRatio_4O = ratio;

    if (needTun) {
      PEU& sw = makeTunPEU(path.mSW, SW_DS_PRE_VBI, bbTun, bb);
      fillTRAW_SW(sw, ltraw);
    }

    PEU& hw = makePEU(path.mHW, HW_DS_PRE_VBI, bb.mBatchIdx);
    hw.mWaitFences += bb.mFence.mPRV_DS_F1_TO_PRV_DS_VBI;
    hw.mNotifyFences += bb.mFence.mPRV_DS_VBI_TO_DIP_FIRST;
    fillTRAW_HW(hw, ltraw);
  }
  TRACE_FUNC_EXIT();
}

void PathEngine::prepareDIP_IN_CONF(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();
  auto& bbCI = bb.mTNR_CI_FN;

  bool useInkMode0 = mUsage.mIsInkMode && mMEInkMode0;

  if (useInkMode0 && !bb.mME_CONF_INK) {
    MY_LOGE("ME_CONF_INK(mode0) is nullptr, use ME_CONF(mode1)");
    bb.mME_CONF_INK = bb.mME_CONF;
  }

  auto& bbConf = useInkMode0 ? bb.mME_CONF_INK : bb.mME_CONF;
  auto& bbTun = bb.mLTR_CONF_TUN_FN;
  bool needTun = false;

  struct Table {
    PEU::Stage swStage;
    PEU::Stage hwStage;
  };
  Table tableDsConf[] = {
    { SW_DS_CONF0, HW_DS_CONF0 },
    { SW_DS_CONF1, HW_DS_CONF1 },
    { SW_DS_CONF2, HW_DS_CONF2 },
    { SW_DS_CONF3, HW_DS_CONF3 },
    { SW_DS_CONF4, HW_DS_CONF4 },
    { SW_DS_CONF5, HW_DS_CONF5 },
  };

  for (int i = 0; i < mUsage.mTNRLayer; ++i) {
    const Table t = tableDsConf[i];
    if (mUsage.mFnSizes[i] >= mUsage.mMEConfSize) {
      bbCI[i] = bbConf;
    } else {
      if (needTun) {
        bbTun[i] = bbTun[i] ? bbTun[i] :
                              BPSrcImg(makeLazyImg(mPool.mTRAW_TUN));
      }

      bbCI[i] = mUsage.mUseRingBuffer ?
        getRingBuffer(mpRingPool->mCIs[i], toCrop(mUsage.mMEConfSize)) :
        makeLazyImg(mPool.mTNR_CONF, mUsage.mConfSizes[i],
                    toCrop(mUsage.mMEConfSize));

      TRAW_T tr;
      tr.mDSInfo = mUsage.mDSInfos[i];
      tr.mRealInSize = mUsage.mMEConfSize;
      tr.mIMGI = bbConf;
      tr.mTuning = bbTun[i];
      tr.mYUV5O = bbCI[i];

      if (needTun) {
        PEU& sw = makeTunPEU(path.mSW, t.swStage, bbTun[i], bb);
        fillTRAW_SW(sw, tr);
      }

      PEU& hw = makePEU(path.mHW, t.hwStage, bb.mBatchIdx);
      hw.addAttr(Attr::USE_MV_INFO);
      fillTRAW_HW(hw, tr);
    }
  }

  if (path.mHW.size()) {
    auto &firstHw = path.mHW.front();
    firstHw.mWaitFences += bb.mFence.mME_M1_TO_CONF_FIRST;
    firstHw.mWaitFences += bb.mFence.mME_M3_TO_CONF_FIRST;
    firstHw.mHWIn.mWait += bb.mME_MVP_SYNC_WAIT;
    auto &lastHw = path.mHW.back();
    lastHw.mNotifyFences += bb.mFence.mCONF_LAST_TO_DIP_FIRST;
  }

  TRACE_FUNC_EXIT();
}

void PathEngine::prepareDIP_IN_WT1(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();
  auto& bbIn = bb.mLOOP_TNR_WO_FN;
  auto& bbOut = bb.mTNR_WI_FN;
  auto& bbMMaps = bb.mME_MMAPs;
  auto& bbTun = bb.mWPE_W_TUN;

  bool needTun = !(bbTun);

  for (int i = 1; i < mUsage.mTNRLayer; ++i) {
    bbOut[i] = makeLazyImg(mPool.mWT1, mUsage.mWTSizes[i]);
  }
  bbTun = bbTun ? bbTun : BPSrcImg(makeWpeTun());

  struct Table {
    PEU::Stage hwStage;
  } table[] = {
    { HW_WPE_W_F0, },
    { HW_WPE_W_F1, },
    { HW_WPE_W_F2, },
    { HW_WPE_W_F3, },
    { HW_WPE_W_F4, },
    { HW_WPE_W_F5, },
  };

  if (mConfig.mMCNRPlat.mHasWPETun && needTun) {
    PEU& sw = makeTunPEU(path.mSW, SW_WPE_W, bbTun, bb);
    if (mUsage.mIsSMVR && bb.isBatchFirst)
      sw.mSWIn.mWait += bb.mME_FST_SYNC;
    fillWPE_SW_WT(sw, WPEInfo(WPEInfo::WPE_MOTIONMAP));
  }

  for (int i = 1; i < mUsage.mTNRLayer; ++i) {
    const Table& t = table[i];
    LazyImg mmap;
    mmap = findBestMMap(mUsage.mWTSizes[i], mUsage.mMMapSizes, bbMMaps);
    if (mmap) {
      PEU& hw = makePEU(path.mHW, t.hwStage, bb.mBatchIdx);
      hw.addAttr(Attr::USE_MV_INFO);
      WPE_T wpe;
      wpe.mDSInfo = mUsage.mDSInfos[i];
      wpe.mIS_MMAP = true;
      wpe.mWpeInfo = WPEInfo(WPEInfo::WPE_MOTIONMAP);
      wpe.mWPEI = bbIn[i];
      wpe.mVECI = mmap;
      wpe.mTuning = bbTun;
      wpe.mWPEO = bbOut[i];
      fillWPE_HW(hw, wpe);
    } else {
      bbOut[i] = bbIn[i];
    }
  }

  if (path.mHW.size()) {
    auto &firstHw = path.mHW.front();
    firstHw.mWaitFences += bb.mFence.mHW_MMAP_TO_WT_FIRST;
    firstHw.mWaitFences += bb.mFence.mDIP_F1_TO_NEXT_WT_FIRST_W;
    auto &lastHw = path.mHW.back();

    if (mUsage.mIsSMVR && bb.isBatchLast)
      lastHw.mHWOut.mEnqueNotify += bb.mDS_N_ENQ_DONE;

    lastHw.mNotifyFences += bb.mFence.mWT_LAST_TO_DIP_FIRST;
  }

  TRACE_FUNC_EXIT();
}

void PathEngine::prepareDIP_IN_WT0(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();
  auto& bbIn = bb.mLOOP_TNR_WO_FN;
  auto& bbOut = bb.mTNR_WI_FN;
  auto& bbMMaps = bb.mME_MMAPs;
  auto& bbTun = bb.mWPE_W_TUN;

  bool needTun = !(bbTun);
  bbOut[0] = makeLazyImg(mPool.mWT0, mUsage.mWTSizes[0]);
  bbTun = bbTun ? bbTun : BPSrcImg(makeWpeTun());

  if (mConfig.mMCNRPlat.mHasWPETun && needTun) {
    PEU& sw = makeTunPEU(path.mSW, SW_WPE_W, bbTun, bb);
    if (mUsage.mIsSMVR && bb.isBatchFirst)
      sw.mSWIn.mWait += bb.mME_FST_SYNC;
    fillWPE_SW_WT(sw, WPEInfo(WPEInfo::WPE_MOTIONMAP));
  }

  LazyImg mmap = findBestMMap(mUsage.mWTSizes[0], mUsage.mMMapSizes, bbMMaps);
  if (mmap) {
    PEU& hw = makePEU(path.mHW, HW_WPE_W_F0, bb.mBatchIdx);
    hw.addAttr(Attr::USE_MV_INFO);
    WPE_T wpe;
    if (mUsage.mUseZoomFlow) {
      hw.addAttr(Attr::WPEI_USE_CROP_VIPI);
      hw.mHWIn.mVIPICrop = bb.mLoopCropUnion;
    }
    hw.mWaitFences += bb.mFence.mDIP_F0_TO_NEXT_WT_F0_W;
    hw.mWaitFences += bb.mFence.mHW_MMAP_TO_WT_F0;
    hw.mNotifyFences += bb.mFence.mWT_F0_TO_DIP_F0;
    wpe.mDSInfo = mUsage.mDSInfos[0];
    wpe.mIS_MMAP = true;
    wpe.mWpeInfo = WPEInfo(WPEInfo::WPE_MOTIONMAP);
    wpe.mWPEI = bbIn[0];
    wpe.mVECI = mmap;
    wpe.mTuning = bbTun;
    wpe.mWPEO = bbOut[0];
    fillWPE_HW(hw, wpe);
  } else {
    bbOut[0] = bbIn[0];
  }
  TRACE_FUNC_EXIT();
}

void PathEngine::prepareDIP_IN_NRX(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();
  if (mUsage.mUseNRX) {
    auto& bbIn = bb.mLOOP_NRX_F1_IN;
    auto& bbOut = bb.mDIP_RECI_D3_F0;
    auto& bbTun = bb.mWPE_W_TUN;
    bbOut = mUsage.mUseRingBuffer ? getRingBuffer(mpRingPool->mNRX) :
            makeLazyImg(mPool.mNRX, mUsage.mFnSizes[1]);
    bbTun = bbTun ? bbTun : BPSrcImg(makeWpeTun());

    PEU& hw = makePEU(path.mHW, HW_WPE_NRX_F1, bb.mBatchIdx);
    hw.addAttr(Attr::USE_MV_INFO);
    hw.mNotifyFences += bb.mFence.mNRX_TO_DIP_F0;
    WPE_T wpe;
    wpe.mDSInfo = mUsage.mDSInfos[0];
    wpe.mIS_MMAP = true;
    wpe.mWpeInfo = WPEInfo(WPEInfo::WPE_MOTIONMAP);
    wpe.mVECI = bb.mME_MMAPs[0];
    wpe.mVECI_Cost = bb.mME_MMAPs[2];
    wpe.mWPEI = bbIn;
    wpe.mTuning = bbTun;
    wpe.mWPEO = bbOut;
    fillWPE_HW(hw, wpe);
    // Warining: NRX cannot place in the same node with MEM1/M3
    if (mUsage.mUseNRXCost) hw.mHWIn.mWait += bb.mME_MMAP_SYNC_WAIT;
    if (mUsage.mUseHWCost) {
      fillHWCost_FST(hw, bb);
    }
  }
  TRACE_FUNC_EXIT();
}

#define GET_DIP0_STG(type, useTnr, useWpeEis, usePQDIP, useBokeh)         \
  (useTnr  &&  useWpeEis &&  usePQDIP) ? type##_WPEX2_PQDIP_F0:           \
  (useTnr  &&  useWpeEis && !usePQDIP) ? type##_WPEX2_DIP_F0:             \
  (useTnr  && !useWpeEis &&  usePQDIP && !useBokeh) ? type##_WPE_PQDIP_F0:\
  (useTnr  && !useWpeEis &&  usePQDIP && useBokeh) ?                      \
        type##_WPE_PQDIP_F0_BOK:                                          \
  (useTnr  && !useWpeEis && !usePQDIP && !useBokeh) ? type##_WPE_DIP_F0:  \
  (useTnr  && !useWpeEis && !usePQDIP && useBokeh) ?                      \
                                     type##_WPE_DIP_F0_BOK:               \
  (!useTnr &&  useWpeEis &&  usePQDIP) ? type##_WPE_PQDIP_F0_VLPNR:       \
  (!useTnr &&  useWpeEis && !usePQDIP) ? type##_WPE_DIP_F0_VLPNR:         \
  (!useTnr && !useWpeEis &&  usePQDIP && !useBokeh) ?                     \
                                          type##_PQDIP_F0_VLPNR:          \
  (!useTnr && !useWpeEis &&  usePQDIP && useBokeh) ?                      \
                                     type##_PQDIP_F0_VLPNR_BOK:           \
  (!useTnr && !useWpeEis && !usePQDIP && !useBokeh) ?                     \
                                          type##_DIP_F0_VLPNR:            \
  (!useTnr && !useWpeEis && !usePQDIP && useBokeh) ?                      \
                                    type##_DIP_F0_VLPNR_BOK:              \
  UNKNOWN;

#define GET_DIP1_STG(type, useTnr, usePFT, useAIColor, useBokeh)          \
  (useTnr  &&  usePFT && useAIColor && !useBokeh) ?                       \
                                       type##_DIP_F1_PFT_AICOLOR:         \
  (useTnr  &&  usePFT && useAIColor && useBokeh) ?                        \
                                   type##_DIP_F1_PFT_AICOLOR_BOK:         \
  (useTnr  &&  usePFT && !useAIColor && !useBokeh) ?                      \
                                        type##_DIP_F1_PFT:                \
  (useTnr  &&  usePFT && !useAIColor && useBokeh) ? type##_DIP_F1_PFT_BOK:\
  (useTnr  && !usePFT && useAIColor && !useBokeh) ? type##_DIP_F1_AICOLOR:\
  (useTnr  && !usePFT && useAIColor && useBokeh) ?                        \
                                   type##_DIP_F1_AICOLOR_BOK:             \
  (useTnr  && !usePFT && !useAIColor && !useBokeh) ? type##_DIP_F1:       \
  (useTnr  && !usePFT && !useAIColor && useBokeh) ? type##_DIP_F1_BOK:    \
  (!useTnr &&  usePFT && !useAIColor) ? type##_DIP_F1_PFT_VLPNR:          \
  (!useTnr &&  usePFT && useAIColor) ? type##_DIP_F1_PFT_AICOLOR_VLPNR:   \
  (!useTnr && !usePFT && useAIColor && !useBokeh) ?                       \
                                        type##_DIP_F1_AICOLOR_VLPNR:      \
  (!useTnr && !usePFT && useAIColor && useBokeh) ?                        \
                                  type##_DIP_F1_AICOLOR_VLPNR_BOK:        \
  (!useTnr && !usePFT && !useAIColor &&!useBokeh) ? type##_DIP_F1_VLPNR:  \
  (!useTnr && !usePFT && !useAIColor && useBokeh) ?                       \
                                    type##_DIP_F1_VLPNR_BOK:              \
  UNKNOWN;

void PathEngine::prepareDIP(SubPath& path, Board& bb,
                            const BPOutMap::META_OUT_T& metaOut,
                            const BPOutMap::IMG_OUT_T& imgOut) const {
  // TODO(P2G): handle f0 img3o for outs
  // TODO(P2G): group sw/hw
  TRACE_FUNC_ENTER();

  WPE_T eis, tnr;
  auto& bbLoopCSMCSO = bb.mLOOP_CSMCSO_F1;
  auto& bbWMP = bb.mWMP_F0;
  int mmapIdx = (mForceDip0Mmap >= 0 &&
                 mForceDip0Mmap <= 3) ? mForceDip0Mmap : 0;
  auto& bbMMAP = (mmapIdx > 0) ? bb.mME_MMAPs[mmapIdx] :
                 (mNeedHack ? bb.mME_MMAP0_HACK : bb.mME_MMAPs[0]);
  auto& bbMMAP_DS1 = bb.mME_MMAPs[2];
  auto& bbIMGI = bb.mDIP_IMGI_FN;
  auto& bbVIPI = bb.mDIP_VIPI_FN;
  auto& bbTun = bb.mDIP_TUN_FN;
  auto& bbCI = bb.mTNR_CI_FN;
  auto& bbWI = bb.mTNR_WI_FN;
  auto& bbVBI = bb.mDIP_VBI_FN;
  auto& bbCSMCSI = mUsage.mIsInWarp ? bb.mDIP_CSMCSI_F1 : bb.mAISEGMAP;
  auto& bbWO = bb.mTNR_WO_FN;
  auto& bbMO = bb.mTNR_MO_FN;
  auto& bbSO = bb.mTNR_SO_FN;
  auto& bbPFT2O = bb.mDIP_PFT_IMG2O_F1;
  auto& bb2O = bb.mDIP_IMG2O_FN;
  auto& bb3O = bb.mDIP_IMG3O_FN;
  auto& bb4O_F0 = bb.mDIP_IMG4O_F0;
  auto& bb4O_F1 = bb.mDIP_IMG4O_F1;
  auto& bbCSMCSO = bb.mDIP_CSMCSO_F1;
  auto& bbIDI = bb.mIDI;
  auto& bbIDI2_RECI = bb.mIDI2_RECI;
  auto& bbTRSTT =
    (mUsage.mIsEarlyEnque || mUsage.mUseTncPrev) && !bb.mResetTNC ?
    bb.mLOOP_TRAW_STT : bb.mTRAW_STT;
  auto& bbFWME_A_FST = bb.mFWME_A_FST;
  const auto &fs = mUsage.mFnSizes;
  bool useTnr = !bb.mTNROff;
  bool resetTnr = bb.mResetTNR;
  bool useAISeg = bb.mAISegEnable;
  bool useAIColor = bb.mAIColorEnable;
  bool useWpeEis = mUsage.mIsInWarp;
  bool useBokeh = mUsage.mIsBokeh;
  bool usePQDIP = imgOut.mWDMAO || imgOut.mWROTO;
  LazyImg eisWpeo = (useWpeEis && mUsage.mProbeDL) ?
                    makeLazyImg(mPool.mWPEO, fs[0]) : NULL;
  LazyImg tnrWpeo = (useTnr && mUsage.mProbeDL) ?
                      resetTnr ? makeLazyImg(mPool.mWPEO, fs[0]) :
                                 makeLazyImg(mPool.mWPETO, fs[0]) :
                    NULL;
  LazyImg tnrMasko = (useTnr && mUsage.mProbeDL) ?
                    makeZeroImg(mPool.mF0_MASKO, fs[0]) : NULL;
  LazyImg tnrso = mUsage.mTNRLayer != mUsage.mLayer && useTnr ?
    makeLazyImg(mPool.mTNR_SO) : NULL;
  // DIP stage 0 ~ 5 layer
  PEU_Stage swf0 =
      GET_DIP0_STG(SW, useTnr, useWpeEis, usePQDIP, useBokeh);
  PEU_Stage hwf0 =
      GET_DIP0_STG(HW, useTnr, useWpeEis, usePQDIP, useBokeh);
  PEU_Stage swf1 =
      GET_DIP1_STG(SW, useTnr, mUsage.mUsePFT, useAIColor, useBokeh);
  PEU_Stage hwf1 =
      GET_DIP1_STG(HW, useTnr, mUsage.mUsePFT, useAIColor, useBokeh);
  PEU_Stage swf2 = useTnr ? SW_DIP_F2 : SW_DIP_F2_VLPNR;
  PEU_Stage hwf2 = useTnr ? HW_DIP_F2 : HW_DIP_F2_VLPNR;
  PEU_Stage swf3 = useTnr ? SW_DIP_F3 : SW_DIP_F3_VLPNR;
  PEU_Stage hwf3 = useTnr ? HW_DIP_F3 : HW_DIP_F3_VLPNR;
  PEU_Stage swf4 = useTnr ? SW_DIP_F4 : SW_DIP_F4_VLPNR;
  PEU_Stage hwf4 = useTnr ? HW_DIP_F4 : HW_DIP_F4_VLPNR;
  PEU_Stage swf5 = useTnr ? SW_DIP_F5 : SW_DIP_F5_VLPNR;
  PEU_Stage hwf5 = useTnr ? HW_DIP_F5 : HW_DIP_F5_VLPNR;

  bbPFT2O = (mUsage.mUsePFT && !bbPFT2O) ?
    makeLazyImg(mPool.mIMG2O_PFT, mUsage.mME0Size, toCrop(fs[1])) : nullptr;
  bbCSMCSO = (useAIColor) ? makeLazyImg(mPool.mCSMCSO) : nullptr;
  if (bbCSMCSO) {
    bool isCsmcsoValid = (bb.mAIColorStatus.mCurr == AIColorStatus::VALID);
    bbCSMCSO.get()->setBufStatus(isCsmcsoValid);
  }

  MCNR::MCNR_ARRAY<bool> needTun = { false };
  for (int i = 0; i < mUsage.mTNRLayer; ++i) {
    if (useTnr) {
      bbWO[i] = i ? makeLazyImg(mPool.mWT1, mUsage.mWTSizes[i], toCrop(fs[i])):
                    (mUsage.mUseZeroTNRWO) ?
                    makeZeroImg(mPool.mWT0, mUsage.mWTSizes[i], bb.mCropUnion):
                    makeLazyImg(mPool.mWT0, mUsage.mWTSizes[i], bb.mCropUnion);
      bbMO[i] = !i ? NULL : mUsage.mUseRingBuffer ?
                getRingBuffer(mpRingPool->mTNRMO_FN[i]) :
                makeLazyImg(mPool.mTNRMO_FN[i], fs[i]);
      bbSO[i] = tnrso;
    }
    bb2O[i] = (i == 1 && mUsage.mUsePFT && bbPFT2O) ? bbPFT2O :
              (i == mUsage.mInkMode) ?
              BPSrcImg(makeLazyImg(mPool.mIMG2O_INK, fs[i])) :
              (i == 0 && imgOut.mIMG2O) ? imgOut.mIMG2O :
              mUsage.mIsAIInkMode ?
              BPSrcImg(makeLazyImg(mPool.mIMG2O_FN[i], fs[i])) :
              BPSrcImg();
    bb3O[i] = !i ? imgOut.mIMG3O : mUsage.mUseRingBuffer ?
              BPSrcImg(getRingBuffer(mpRingPool->mIMG3O_FN[i])) :
              BPSrcImg(makeLazyImg(mPool.mIMG3O_FN[i], fs[i]));
    needTun[i] = !(bbTun[i]);
    bbTun[i] = bbTun[i] ?
                 bbTun[i] : BPSrcImg(makeLazyImg(mPool.mDIP_TUN));
  }
  if (mUsage.mProbeDL && !bb3O[0]) {
    bb3O[0] = makeLazyImg(mPool.mIMG3O_FN[0], bb.mCropUnion.s, bb.mCropUnion);
  }
  if (useBokeh) {
    bb.mDIP_CNRO_F1 = makeLazyImg(mPool.mCNRO_F1, fs[1]);
    bb.mDIP_BOKMO_F1 = makeLazyImg(mPool.mBOKMO_F1, fs[1]);
    if (mUsage.mIsNDD) {
      bb.mDIP_CNRO_F0 = makeLazyImg(mPool.mCNRO_F0, fs[0]);
      bb.mDIP_BOKMO_F0 = makeLazyImg(mPool.mBOKMO_F0, fs[0]);
    }
  }

  const unsigned idi = mUsage.mIDILayer;
  bb4O_F0 = mUsage.mUseRingBuffer ?
            getRingBuffer(mpRingPool->mIMG4O_F0, bb.mCropUnion) :
            !useTnr ? NULL : bb.mDIP_IMG4O_F0_W ?
            GImg::make(bb.mDIP_IMG4O_F0_W,
                       PPUtil::OutAttr(bb.mCropUnion, fs[0]))
              : makeLazyImg(mPool.mIMG4O_F0, fs[0], bb.mCropUnion);
  bb4O_F1 = mUsage.mUseRingBuffer ?
            getRingBuffer(mpRingPool->mIMG4O_F1) :
            useTnr ? makeLazyImg(mPool.mIMG4O_F1, fs[1]) : NULL;

  if (useWpeEis) {
    eis.mIS_MMAP = false;
    eis.mWpeInfo = WPEInfo(WPEInfo::WPE_WARPMAP);
    eis.mWPEI = bbIMGI[0];
    eis.mVECI = bbWMP;
    eis.mWPEO = eisWpeo;
  }
  if (useTnr) {
    tnr.mWPEI = bbVIPI[0];
    tnr.mVECI = bbMMAP;
    tnr.mVECI_Cost = bbMMAP_DS1;
    tnr.mIS_MMAP = true;
    tnr.mWpeInfo = WPEInfo(WPEInfo::WPE_MOTIONMAP);
    tnr.mWPEO = tnrWpeo;
    tnr.mMASKO = tnrMasko;
  }

  struct Table {
    PEU::Stage swStage;
    PEU::Stage hwStage;
    BPSrcImg img2o;
    BPSrcImg img3o;
    BPSrcImg img4o;
    WPE_T wpeEIS;
    WPE_T wpeTNR;
  } table[] = {
    { swf0, hwf0, bb2O[0], bb3O[0], bb4O_F0, eis,  tnr,  },
    { swf1, hwf1, bb2O[1], bb3O[1], bb4O_F1, {},   {},   },
    { swf2, hwf2, bb2O[2], bb3O[2], {},      {},   {},   },
    { swf3, hwf3, bb2O[3], bb3O[3], {},      {},   {},   },
    { swf4, hwf4, bb2O[4], bb3O[4], {},      {},   {},   },
    { swf5, hwf5, bb2O[5], bb3O[5], {},      {},   {},   },
  };

  bool useIDI = mUsage.mTNRLayer != mUsage.mLayer && useTnr && idi > 0;

  if (useIDI) prepareDIP_IDI(path, bb, tnrso);

  // idi2 is the second small layer in the case of idi is used otherwise
  // is the smallest layer
  unsigned idi2 = mUsage.mTNRLayer - 1;
  for (int i = idi2; i >= 0; --i) {
    const Table& t = table[i];
    if (i == 0 && useTnr) {
      prepareDIP_IN_WT0(path, bb);
    }
    DIP_T dip;
    dip.mDSInfo = mUsage.mDSInfos[i];
    if (!useTnr) dip.mDSInfo.mTotal = mUsage.mDSInfos[i].mTotal - 1;  // no idi
    dip.mIMGI = t.wpeEIS ? BPSrcImg() : bbIMGI[i];
    dip.mVIPI = (t.wpeTNR || !useTnr) ? BPSrcImg() : bbVIPI[i];
    dip.mTuning = bbTun[i];
    dip.mTRSTT = bbTRSTT;
    dip.mTNRWI = bbWI[i];
    dip.mTNRCI = bbCI[i];
    dip.mTNRMI = bbMO[i+1];
    dip.mTNRSI = bbSO[i+1];
    dip.mRECI = (i == idi2) ? bbIDI2_RECI : bb3O[i+1];
    dip.mTNRLI = bbIDI;
    dip.mTNRVBI = bbVBI[i];
    dip.mIMG2O = t.img2o;
    dip.mIMG3O = t.img3o;
    dip.mIMG4O = t.img4o;
    dip.mTNRWO = bbWO[i];
    dip.mTNRMO = bbMO[i];
    dip.mTNRSO = bbSO[i];
    if (i == 1) {
      if (useAIColor) {
        dip.mCSMCSI_FW = bbCSMCSI;
        dip.mCSMCSI = bbCSMCSI;
        dip.mCSMCSO = bbCSMCSO;
        dip.mCSMCSI_FW_DUMMY = bb.mAISEGMAP;
      }
      if (useBokeh) {
        dip.mCNRO = bb.mDIP_CNRO_F1;
        dip.mIMG3O = nullptr;
      }
    }
    if (i == 0) {
      if (mUsage.mUseNRX) {
        dip.mRECI_D3 = bb.mDIP_RECI_D3_F0;
        if (mUsage.mIsInWarp) dip.mRECI_D2 = bbIMGI[1];
      }
      if (useAISeg) {
        dip.mCSMCSI_FW = bbCSMCSI;
        dip.mCSMCSI_FW_DUMMY = bb.mAISEGMAP;
      }
      if (useAIColor) {
        // input of FW_AIColor
        dip.mCSMCSO_FW = (bb.mAIColorStatus.mPrev == AIColorStatus::VALID) ?
                            bbLoopCSMCSO : BPSrcImg();
      }
      if (useBokeh) {
        dip.mBOKMI = bb.mDIP_BOKMO_F1;
        dip.mRECI = bb.mDIP_CNRO_F1;
        dip.mBOKI = bb3O[i+1];
        dip.mBOKMO = bb.mDIP_BOKMO_F0;
        dip.mCNRO = bb.mDIP_CNRO_F0;
      }
    }

    PEU* pSw = NULL;
    if (needTun[i]) {
      PEU_Stage swStage = t.swStage;
      PEU& sw = makeTunPEU(path.mSW, swStage, bbTun[i], bb);
      pSw = &sw;

      if (mConfig.mMCNRPlat.mHasWPETun) {
        if (t.wpeEIS)
          fillWPE_SW(sw, t.wpeEIS.mWpeInfo);
        if (t.wpeTNR)
          fillWPE_SW(sw, t.wpeTNR.mWpeInfo);
      }

      sw.mSWIn.mFWME_A_FST = bbFWME_A_FST;
      sw.addAttr(Attr::USE_F0_WARP_INFO);  // GPU Warp also need it
      sw.addAttr(Attr::USE_F0_TG_CLIP);
      if (i == mUsage.mInkMode || mUsage.mIsAIInkMode) {
        if (!(i == 1 && mUsage.mUsePFT && bbPFT2O)) {
          sw.addAttr(Attr::USE_INK);
        }
      }
      // Last DIP SW GSync when not using IDI
      if (i == idi2 && !useIDI) {
        sw.mSWIn.mWait += bb.mTRAW_STT_SYNC_WAIT;
        sw.mSWIn.mWait += bb.mFWME_A_FST_SYNC_WAIT;
        // 71 SMVR
        if (mUsage.mIsSMVR && bb.isBatchFirst && !mUsage.mUseTncPrev)
          sw.mSWIn.mWait += bb.mTRAW_STT_SYNC;
        sw.mSWOut.mNotify += bb.mDIP_TUN_SYNC_NOTIFY;
      }
      if (i == 1) {
        sw.mSWIn.mWait += bb.mWPE_AISEG_SYNC_WAIT;
      }
      if (i == 0) {
        sw.mSWIn.mWait += bb.mAICOLOR_CSMCSO_SYNC_WAIT;
        if (mUsage.mIsSMVR && bb.isBatchFirst) {
            sw.mSWIn.mWait += bb.mDIP_W_ENQ_DONE;
        }
      }
      fillDIP_SW(sw, dip);
      if (i == 0) {
        sw.mSWIn.mISP_WPE_MAP = bbWMP;
        sw.addAttr(Attr::USE_FD_DATA);
        sw.addAttr(Attr::USE_TNC_INFO);
        fillMetaOut(sw, metaOut);
      }
    }

    // EnqueBreak point for DIP when cost enabled
    if (mUsage.mNeedCost && i == 0 && !mUsage.mIsSMVR) pushEnqueBreak(path.mHW);

    PEU_Stage hwStage = t.hwStage;
    PEU& hw = makePEU(path.mHW, hwStage, bb.mBatchIdx);
    if (i == 1) {
      hw.mNotifyFences += bb.mFence.mDIP_F1_TO_NEXT_PRV_DS_F1_N;
      hw.mNotifyFences += bb.mFence.mDIP_F1_TO_NEXT_WT_FIRST_N;
      hw.mNotifyFences += bb.mFence.mDIP_F1_TO_NEXT_PFT_ME_IN_N;
      if (!useBokeh) {
        hw.mNotifyFences += bb.mFence.mDIP_F1_TO_DIP_F0;
        hw.mNotifyFences += bb.mFence.mGpNotify.mDIP_F1_A_TO_DIP_FIRST_B;
        hw.mNotifyFences += bb.mFence.mGpNotify.mDIP_F1_B_TO_DIP_F0_A;
      }
    } else if (i == 0) {
      hw.mWaitFences += bb.mFence.mNRX_TO_DIP_F0;
      hw.mWaitFences += bb.mFence.mDIP_F1_TO_DIP_F0;
      hw.mWaitFences += bb.mFence.mWT_F0_TO_DIP_F0;
      hw.mWaitFences += bb.mFence.mGpWait.mDIP_F1_B_TO_DIP_F0_A;
      hw.mWaitFences += bb.mFence.mGpWait.mDIP_F0_A_TO_DIP_F0_B;
      hw.mWaitFences += bb.mFence.mDIP_F0_CATCH;
      hw.mNotifyFences += bb.mFence.mDIP_F0_TO_NEXT_WT_F0_N;
      hw.mNotifyFences += bb.mFence.mDIP_F0_TO_PMDP;
      hw.mNotifyFences += bb.mFence.mDIP_F0_TO_INK_PQDIP;
      hw.mNotifyFences += bb.mFence.mGpNotify.mDIP_F0_A_TO_DIP_F0_B;
      hw.mNotifyFences += bb.mFence.mGpNotify.mDIP_F0_B_TO_NEXT_DIP_FIRST_A;
      if (!mUsage.mIsInkMode || !bb.mHasNonUfoOut) {
        hw.mNotifyFences += bb.mFence.mDIPNotifyEarlyWarpEnq_P;
        hw.mNotifyFences += bb.mFence.mDIPNotifyEarlyWarpEnq_R;
      }

      if (mUsage.mIsSMVR && mUsage.mUseRingBuffer) {
        hw.mNotifyFences += bb.mFence.mDIP_F0_TO_NEXT_CUR_DS_N;
      }
    } else if (i == idi2 && !useIDI) {  // IDI2 is first dip hw stage
      hw.mWaitFences += bb.mFence.mCUR_DS_LAST_TO_DIP_FIRST;
      hw.mWaitFences += bb.mFence.mGpWait.mDIP_F1_A_TO_DIP_FIRST_B;
      hw.mWaitFences += bb.mFence.mGpWait.mDIP_F0_B_TO_NEXT_DIP_FIRST_A;

      if (useTnr) {  // Waiting for TNR stage
        hw.mWaitFences += bb.mFence.mPRV_DS_LAST_TO_DIP_FIRST;
        hw.mWaitFences += bb.mFence.mPRV_DS_VBI_TO_DIP_FIRST;
        hw.mWaitFences += bb.mFence.mCONF_LAST_TO_DIP_FIRST;
        hw.mWaitFences += bb.mFence.mWT_LAST_TO_DIP_FIRST;
      }
    }
    // non 1 layer case, TODO(P2G): use me check
    if (useTnr) hw.addAttr(Attr::USE_MV_INFO);

    if (i == 1) {
      hw.mHWOut.mNotify += bb.mDIP_F1_SYNC_PRODUCE;
      hw.mHWOut.mEnqueNotify += bb.mDIP_F1_SYNC_ENQUE;
      hw.mHWOut.mNotify += bb.mDIP_F1_SYNC_NOTIFY;
      if ((mUsage.mIsSMVR && bb.isBatchFirst) || !mUsage.mIsSMVR) {
        hw.mHWOut.mNotify += bb.mAICOLOR_CSMCSO_SYNC_NOTIFY;
      }
      if (mUsage.mUsePFT) {
        hw.addAttr(Attr::USE_PFT);
      }
    } else if (mUsage.mIsSMVR) {
      // ref: smvr: DIPNode timing chart
      if (i == 0 && bb.isBatchLast) {
        hw.mHWOut.mEnqueNotify += bb.mDIP_N_ENQ_DONE;
      }
    }
    if (t.wpeEIS) fillWPE_HW(hw, t.wpeEIS);
    if (t.wpeTNR) fillWPE_TNR_HW(hw, t.wpeTNR);
    fillDIP_HW(hw, dip);
    if (i == 0) {
      if (mUsage.mUseHWCost) {
        fillHWCost_FST(hw, bb);
      }
      hw.mHWIn.mWait += bb.mME_MMAP_SYNC_WAIT;
      hw.mHWOut.mHalOutMeta = metaOut.mHalOut;
      if (mUsage.mUseZoomFlow) {
        hw.addAttr(Attr::WPETI_USE_CROP_VIPI);
        hw.mHWIn.mVIPICrop = bb.mLoopCropUnion;
      }
      if (!mUsage.mIsInkMode) {
        fillImgOut(hw, imgOut);
        updatePQDIPCrop(hw);
        if (needTun[i]) {
          setPQCtrl_SW(*pSw, hw);
        }
      }
    }

    if (i == 1 && useBokeh) prepareDIP_B1(path, bb);

    if (i == idi2 && !useIDI) {  // IDI2 is first dip hw stage
      // Porting from IDI stage
      if (mUsage.mIsSMVR && bb.isBatchFirst) {
        // temporary solution
        hw.mHWIn.mWait += bb.mDS_N_ENQ_DONE;

        hw.mHWIn.mWait += bb.mME_W_ENQ_DONE;
        hw.mHWIn.mWait += bb.mDS_W_ENQ_DONE;
        hw.mHWIn.mWait += bb.mDIP_W_ENQ_DONE;
      }

      hw.mHWIn.mWait += bb.mDIP_TUN_SYNC_WAIT;
    }
  }
  TRACE_FUNC_EXIT();
}

#undef GET_DIP0_STG
#undef GET_DIP1_STG

#define GET_DIP0_SS_STG(type, useWpeEis, usePQDIP) \
  (useWpeEis &&  usePQDIP)  ? type##_WPEX2_PQDIP_SS_F0 : \
  (useWpeEis && !usePQDIP)  ? type##_WPEX2_DIP_SS_F0 : \
  (!useWpeEis &&  usePQDIP) ? type##_WPE_PQDIP_SS_F0 : \
  (!useWpeEis && !usePQDIP) ? type##_WPE_DIP_SS_F0 : \
  UNKNOWN;

void PathEngine::prepareDIP_SS(SubPath& path, Board& bb,
                               const BPOutMap::META_OUT_T& metaOut,
                               const BPOutMap::IMG_OUT_T& imgOut) const {
  TRACE_FUNC_ENTER();

  auto& bbWMP = bb.mWMP_F0;
  int mmapIdx = (mForceDip0Mmap >= 0 &&
                 mForceDip0Mmap <= 3) ? mForceDip0Mmap : 0;
  auto& bbMMAP = (mmapIdx > 0) ? bb.mME_MMAPs[mmapIdx] :
                 (mNeedHack ? bb.mME_MMAP0_HACK : bb.mME_MMAPs[0]);
  auto& bbMMAP_DS1 = bb.mME_MMAPs[2];
  auto& bbIMGI = bb.mDIP_IMGI_FN[0];
  auto& bbVIPI = bb.mDIP_VIPI_FN[0];
  auto& bbTun = bb.mDIP_TUN_FN[0];
  auto& bbCI = bb.mME_CONF;
  auto& bbWI = bb.mTNR_WI_FN[0];
  auto& bbWO = bb.mTNR_WO_FN[0];
  auto& bb2O = bb.mDIP_IMG2O_FN[0];
  auto& bb3O = bb.mDIP_IMG3O_FN[0];
  auto& bb4O_F0 = bb.mDIP_IMG4O_F0;
  auto& bbTRSTT =
    (mUsage.mIsEarlyEnque || mUsage.mUseTncPrev) && !bb.mResetTNC ?
    bb.mLOOP_TRAW_STT : bb.mTRAW_STT;
  auto& bbFWME_A_FST = bb.mFWME_A_FST;
  const auto &fs = mUsage.mFnSizes[0];
  bool useTnr = !bb.mTNROff;
  bool resetTnr = bb.mResetTNR;
  bool useWpeEis = mUsage.mIsInWarp;
  bool usePQDIP = imgOut.mWDMAO || imgOut.mWROTO;
  LazyImg eisWpeo = (useWpeEis && mUsage.mProbeDL) ?
                    makeLazyImg(mPool.mWPEO, fs) : NULL;
  LazyImg tnrWpeo = (useTnr && mUsage.mProbeDL) ?
                      resetTnr ? makeLazyImg(mPool.mWPEO, fs) :
                                 makeLazyImg(mPool.mWPETO, fs) :
                    NULL;
  LazyImg tnrMasko = (useTnr && mUsage.mProbeDL) ?
                    makeZeroImg(mPool.mF0_MASKO, fs) : NULL;
  PEU_Stage swf0 = GET_DIP0_SS_STG(SW, useWpeEis, usePQDIP);
  PEU_Stage hwf0 = GET_DIP0_SS_STG(HW, useWpeEis, usePQDIP);

  auto needTun = !bbTun;
  bbTun = bbTun ? bbTun : BPSrcImg(makeLazyImg(mPool.mDIP_TUN));

  bbWO = (mUsage.mUseZeroTNRWO) ?
         makeZeroImg(mPool.mWT0, mUsage.mWTSizes[0], bb.mCropUnion):
         makeLazyImg(mPool.mWT0, mUsage.mWTSizes[0], bb.mCropUnion);
  bb2O = (!mUsage.mInkMode) ? BPSrcImg(makeLazyImg(mPool.mIMG2O_INK, fs)) :
         (imgOut.mIMG2O) ? imgOut.mIMG2O :
         mUsage.mIsAIInkMode ? BPSrcImg(makeLazyImg(mPool.mIMG2O_FN[0], fs)) :
         BPSrcImg();

  bb3O = imgOut.mIMG3O;
  bb4O_F0 = mUsage.mUseRingBuffer ?
            getRingBuffer(mpRingPool->mIMG4O_F0, bb.mCropUnion) :
            bb.mDIP_IMG4O_F0_W ?
            GImg::make(bb.mDIP_IMG4O_F0_W,
                       PPUtil::OutAttr(bb.mCropUnion, fs)) :
            makeLazyImg(mPool.mIMG4O_F0, fs, bb.mCropUnion);

  if (mUsage.mProbeDL && !bb3O) {
    bb3O = makeLazyImg(mPool.mIMG3O_FN[0], bb.mCropUnion.s, bb.mCropUnion);
  }

  WPE_T eis, tnr;

  if (useWpeEis) {
    eis.mIS_MMAP = false;
    eis.mWpeInfo = WPEInfo(WPEInfo::WPE_WARPMAP);
    eis.mWPEI = bbIMGI;
    eis.mVECI = bbWMP;
    eis.mWPEO = eisWpeo;
  }

  if (useTnr) {
    tnr.mWPEI = bbVIPI;
    tnr.mVECI = bbMMAP;
    tnr.mVECI_Cost = bbMMAP_DS1;
    tnr.mIS_MMAP = true;
    tnr.mWpeInfo = WPEInfo(WPEInfo::WPE_MOTIONMAP);
    tnr.mWPEO = tnrWpeo;
    tnr.mMASKO = tnrMasko;
  }

  prepareDIP_IN_WT0(path, bb);

  DIP_T dip;
  dip.mDSInfo = mUsage.mDSInfos[0];
  dip.mDSInfo.mTotal = 2;
  dip.mIMGI = eis ? BPSrcImg() : bbIMGI;
  dip.mVIPI = tnr ? BPSrcImg() : bbVIPI;
  dip.mTuning = bbTun;
  dip.mTRSTT = bbTRSTT;
  dip.mTNRWI = bbWI;
  dip.mTNRCI = bbCI;
  dip.mIMG2O = bb2O;
  dip.mIMG3O = bb3O;
  dip.mIMG4O = bb4O_F0;
  dip.mTNRWO = bbWO;

  PEU* pSw = NULL;
  if (needTun) {
    PEU& sw = makeTunPEU(path.mSW, swf0, bbTun, bb);
    pSw = &sw;

    if (mConfig.mMCNRPlat.mHasWPETun) {
      if (eis)
        fillWPE_SW(sw, eis.mWpeInfo);
      if (tnr)
        fillWPE_SW(sw, tnr.mWpeInfo);
    }

    sw.mSWIn.mFWME_A_FST = bbFWME_A_FST;
    sw.addAttr(Attr::USE_F0_WARP_INFO);  // GPU Warp also need it
    sw.addAttr(Attr::USE_F0_TG_CLIP);

    if (!mUsage.mInkMode || mUsage.mIsAIInkMode) {
      if (!imgOut.mIMG2O) {
        sw.addAttr(Attr::USE_INK);
      }
    }

    sw.mSWIn.mWait += bb.mTRAW_STT_SYNC_WAIT;
    sw.mSWIn.mWait += bb.mFWME_A_FST_SYNC_WAIT;
    if (mUsage.mIsSMVR && bb.isBatchFirst && !mUsage.mUseTncPrev)
      sw.mSWIn.mWait += bb.mTRAW_STT_SYNC;
    sw.mSWOut.mNotify += bb.mDIP_TUN_SYNC_NOTIFY;

    fillDIP_SW(sw, dip);

    sw.mSWIn.mISP_WPE_MAP = bbWMP;
    sw.addAttr(Attr::USE_FD_DATA);
    sw.addAttr(Attr::USE_TNC_INFO);
    fillMetaOut(sw, metaOut);
  }

  PEU& hw = makePEU(path.mHW, hwf0, bb.mBatchIdx);
  hw.mWaitFences += bb.mFence.mWT_F0_TO_DIP_F0;
  hw.mWaitFences += bb.mFence.mGpWait.mDIP_F0_A_TO_DIP_F0_B;
  hw.mWaitFences += bb.mFence.mGpWait.mDIP_F0_B_TO_NEXT_DIP_FIRST_A;
  hw.mWaitFences += bb.mFence.mDIP_F0_CATCH;
  hw.mNotifyFences += bb.mFence.mDIP_F0_TO_NEXT_WT_F0_N;
  hw.mNotifyFences += bb.mFence.mDIP_F0_TO_PMDP;
  hw.mNotifyFences += bb.mFence.mDIP_F0_TO_INK_PQDIP;
  hw.mNotifyFences += bb.mFence.mGpNotify.mDIP_F0_A_TO_DIP_F0_B;
  hw.mNotifyFences += bb.mFence.mGpNotify.mDIP_F0_B_TO_NEXT_DIP_FIRST_A;
  if (mUsage.mIsSMVR && mUsage.mUseRingBuffer) {
    hw.mNotifyFences += bb.mFence.mDIP_F0_TO_NEXT_CUR_DS_N;
  }
  if (!mUsage.mIsInkMode || !bb.mHasNonUfoOut) {
    hw.mNotifyFences += bb.mFence.mDIPNotifyEarlyWarpEnq_P;
    hw.mNotifyFences += bb.mFence.mDIPNotifyEarlyWarpEnq_R;
  }

  hw.addAttr(Attr::USE_MV_INFO);

  if (mUsage.mIsSMVR && bb.isBatchLast) {
    hw.mHWOut.mEnqueNotify += bb.mDIP_N_ENQ_DONE;
  }

  if (eis) fillWPE_HW(hw, eis);
  if (tnr) fillWPE_TNR_HW(hw, tnr);

  fillDIP_HW(hw, dip);

  hw.mHWIn.mWait += bb.mME_MMAP_SYNC_WAIT;

  if (mUsage.mUseZoomFlow) {
    hw.addAttr(Attr::WPETI_USE_CROP_VIPI);
    hw.mHWIn.mVIPICrop = bb.mLoopCropUnion;
  }

  if (!mUsage.mIsInkMode) {
    fillImgOut(hw, imgOut);
    updatePQDIPCrop(hw);
    if (needTun) setPQCtrl_SW(*pSw, hw);
  }

  if (mUsage.mIsSMVR && bb.isBatchFirst) {
    // temporary solution
    hw.mHWIn.mWait += bb.mDS_N_ENQ_DONE;

    hw.mHWIn.mWait += bb.mME_W_ENQ_DONE;
    hw.mHWIn.mWait += bb.mDS_W_ENQ_DONE;
    hw.mHWIn.mWait += bb.mDIP_W_ENQ_DONE;
  }

  hw.mHWIn.mWait += bb.mDIP_TUN_SYNC_WAIT;

  if (mUsage.mIsBokeh) {
    hw.mHWIn.mWait += bb.mDIPEnqWaitBlurmap;
  }

  TRACE_FUNC_EXIT();
}

#undef GET_DIP0_SS_STG

void PathEngine::prepareDIP_IDI(SubPath& path,
                                Board& bb,
                                const LazyImg& tnrso) const {
  TRACE_FUNC_ENTER();

  auto& bbIMGI = bb.mDIP_IMGI_FN;
  auto& bbVIPI = bb.mDIP_VIPI_FN;
  auto& bbTRSTT = mUsage.mIsEarlyEnque ? bb.mLOOP_TRAW_STT : bb.mTRAW_STT;
  auto& bbLoopS0 = bb.mLOOP_TNR_SO;
  auto& bbIDI = bb.mIDI;
  auto& bbSO = bb.mTNR_SO_FN;
  auto& bbTun = bb.mDIP_TUN_FN;
  auto& bbFWME_A_FST = bb.mFWME_A_FST;
  auto& bbWMP = bb.mWMP_F0;

  const unsigned idi = mUsage.mIDILayer;

  bool useTnr = !bb.mTNROff;
  bool needTun = !(bbTun[idi]);

  bbIDI = makeLazyImg(mPool.mIDI, mUsage.mIDISize);
  bbSO[idi] = tnrso;
  bbTun[idi] = bbTun[idi] ? bbTun[idi] : BPSrcImg(makeLazyImg(mPool.mDIP_TUN));

  DIP_T dip;
  dip.mDSInfo = mUsage.mDSInfos[idi];
  dip.mIMGI = bbIMGI[idi];
  dip.mVIPI = bbVIPI[idi];
  dip.mTRSTT = bbTRSTT;
  dip.mTNRSI = bbLoopS0;
  dip.mIMG3O = bbIDI;
  dip.mTNRSO = bbSO[idi];
  dip.mTuning = bbTun[idi];

  if (needTun) {
    PEU& sw = makeTunPEU(path.mSW, SW_DIP_IDI, bbTun[idi], bb);
    sw.addAttr(Attr::USE_F0_WARP_INFO);
    sw.addAttr(Attr::USE_TNC_INFO);
    sw.mSWIn.mISP_WPE_MAP = bbWMP;
    sw.addAttr(Attr::USE_F0_TG_CLIP);
    sw.addAttr(Attr::USE_FD_DATA);
    sw.mSWIn.mFWME_A_FST = bbFWME_A_FST;
    sw.mSWIn.mWait += bb.mTRAW_STT_SYNC_WAIT;
    sw.mSWIn.mWait += bb.mFWME_A_FST_SYNC_WAIT;
    // 71 SMVR
    if (mUsage.mIsSMVR && bb.isBatchFirst && !mUsage.mUseTncPrev)
      sw.mSWIn.mWait += bb.mTRAW_STT_SYNC;
    sw.mSWOut.mNotify += bb.mDIP_TUN_SYNC_NOTIFY;
    fillDIP_SW(sw, dip);
  }

  PEU& hw = makePEU(path.mHW, HW_DIP_IDI, bb.mBatchIdx);
  hw.mWaitFences += bb.mFence.mCUR_DS_LAST_TO_DIP_FIRST;
  hw.mWaitFences += bb.mFence.mPRV_DS_LAST_TO_DIP_FIRST;
  hw.mWaitFences += bb.mFence.mPRV_DS_VBI_TO_DIP_FIRST;
  hw.mWaitFences += bb.mFence.mCONF_LAST_TO_DIP_FIRST;
  hw.mWaitFences += bb.mFence.mWT_LAST_TO_DIP_FIRST;
  hw.mWaitFences += bb.mFence.mGpWait.mDIP_F1_A_TO_DIP_FIRST_B;
  hw.mWaitFences += bb.mFence.mGpWait.mDIP_F0_B_TO_NEXT_DIP_FIRST_A;

  if (mUsage.mIsSMVR && bb.isBatchFirst) {
    // temporary solution
    hw.mHWIn.mWait += bb.mDS_N_ENQ_DONE;
    //
    hw.mHWIn.mWait += bb.mME_W_ENQ_DONE;
    hw.mHWIn.mWait += bb.mDS_W_ENQ_DONE;
    hw.mHWIn.mWait += bb.mDIP_W_ENQ_DONE;
  }

  hw.mHWIn.mWait += bb.mDIP_TUN_SYNC_WAIT;
  fillDIP_HW(hw, dip);
  TRACE_FUNC_EXIT();
}

BPOutMap::IMG_OUT_T
PathEngine::selectInkImgOut(const BPOutMap::IMG_OUT_T& imgOut) const {
  BPOutMap::IMG_OUT_T inkImgOut;
  inkImgOut.mWDMAO = imgOut.mWDMAO ? imgOut.mWDMAO :
                     imgOut.mIMG2O ? imgOut.mIMG2O :
                     BPSrcImg();
  inkImgOut.mWROTO = imgOut.mWROTO ? imgOut.mWROTO :
                     imgOut.mIMG3O && !isUFBC(imgOut.mIMG3O.get()) ?
                                     imgOut.mIMG3O :
                     BPSrcImg();
  return inkImgOut;
}

void PathEngine::prepareDIP_B1(SubPath& path, Board& bb) const {
  TRACE_FUNC_ENTER();

  auto& bbTun = bb.mDIP_B1_TUN;
  bool needTun = !bbTun;

  PEU_Stage swb1 = !bb.mTNROff ? SW_DIP_B1_BOK : SW_DIP_B1_VLPNR_BOK;
  PEU_Stage hwb1 = !bb.mTNROff ? HW_DIP_B1_BOK : HW_DIP_B1_VLPNR_BOK;

  makeLazyImgIfNull(bbTun, mPool.mDIP_TUN);

  DIP_T dip;
  dip.mDSInfo = mUsage.mDSInfos[1];
  if (bb.mTNROff) dip.mDSInfo.mTotal = mUsage.mDSInfos[1].mTotal - 1;  // no idi
  dip.mTuning = bbTun;
  dip.mIMGI = bb.mDIP_CNRO_F1;
  dip.mBOKMI = bb.mBMP_F1;
  dip.mBOKMO = bb.mDIP_BOKMO_F1;
  dip.mIMG3O = bb.mDIP_IMG3O_FN[1];

  if (needTun) {
    PEU& sw = makeTunPEU(path.mSW, swb1, bbTun, bb);
    fillDIP_SW(sw, dip);
  }

  PEU& hw = makePEU(path.mHW, hwb1, bb.mBatchIdx);

  hw.mHWIn.mWait += bb.mDIPEnqWaitBlurmap;
  hw.mNotifyFences += bb.mFence.mDIP_F1_TO_DIP_F0;
  hw.mNotifyFences += bb.mFence.mGpNotify.mDIP_F1_A_TO_DIP_FIRST_B;
  hw.mNotifyFences += bb.mFence.mGpNotify.mDIP_F1_B_TO_DIP_F0_A;

  fillDIP_HW(hw, dip);

  TRACE_FUNC_EXIT();
}

MRectF PathEngine::applyTrans(const char* name,
                              const P2G::DomainTransform& tran,
                              const MRectF& origCrop,
                              const MSize& inSize) {
  MRectF out = origCrop;
  if (tran.hasAccumulation()) {
    out = tran.applyTo(origCrop);
    P2G::DomainTransform::refineBoundaryF(name, MSizeF(inSize), out, mPrintIO);
  }
  return out;
}

void PathEngine::setPMDPCrop(Board& bb, const LazyImg& inImg,
                             const LazyImg& outImg) {
  if (!inImg || !outImg) return;

  MSize s = inImg->getImgSize();
  MRectF crop = inImg->getCrop();
  MY_LOGF_IF(!isValid(s) || !isValid(crop.s),
             "PMDP in imgSize(%dx%d) crop(%.3fx%.3f)@(%.3f,%.3f) invalid!",
             s.w, s.h, crop.s.w, crop.s.h, crop.p.x, crop.p.y);
  P2G::DomainTransform trans;
  trans.accumulate("PMDPIn", bb.mLog, mUsage.mFnSizes[0], crop, s);
  outImg->setCrop(applyTrans("PMDPOut", trans, outImg->getCrop(), s));
}

void PathEngine::preparePMDP(SubPath& path, Board& bb,
                             const BPOutMap::IMG_OUT_T& imgOut) {
  TRACE_FUNC_ENTER();
  if (!imgOut.mPMDPOut.size()) return;
  BPOutMap::IMG_OUT_T pmdpImgOut;
  int PMDPOutSz = imgOut.mPMDPOut.size();
  for (int i = 0, last = PMDPOutSz - 1; i < PMDPOutSz; ) {
    // prepare buffers
    auto& bb3O = bb.mDIP_IMG3O_FN[0];
    auto& bbTun = bb.mPMDP_TUN;
    bool needTun = !(bbTun);
    bbTun = bbTun ? bbTun : BPSrcImg(makeLazyImg(mPool.mPMDP_TUN));

    pmdpImgOut.mWDMAO = imgOut.mPMDPOut[i];
    setPMDPCrop(bb, bb3O.get(), pmdpImgOut.mWDMAO.get());
    ++i;
    pmdpImgOut.mWROTO = (i <= last) ? imgOut.mPMDPOut[i] : BPSrcImg();
    setPMDPCrop(bb, bb3O.get(), pmdpImgOut.mWROTO.get());
    ++i;

    // prepare PEU
    PQDIP_T pqdip;
    pqdip.mIMGI = bb3O;
    pqdip.mTuning = bbTun;

    PEU& hw = makePEU(path.mHW, HW_PQDIP, bb.mBatchIdx);
    hw.mWaitFences += bb.mFence.mDIP_F0_TO_PMDP;

    fillPQDIP_HW(hw, pqdip);
    fillImgOut(hw, pmdpImgOut);
    if (needTun) {
      PEU& sw = makeTunPEU(path.mSW, SW_PQDIP, bbTun, bb);
      setPQCtrl_SW(sw, hw);
      fillPQDIP_SW(sw, pqdip);
    }
  }

  TRACE_FUNC_EXIT();
}

void PathEngine::prepareInkPQDIP(SubPath& path, Board& bb,
                                 const BPOutMap::IMG_OUT_T& imgOut) const {
  TRACE_FUNC_ENTER();
  if (mUsage.mIsInkMode && bb.mHasNonUfoOut) {
    // notice for skip flow
    BPOutMap::IMG_OUT_T inkImgOut = selectInkImgOut(imgOut);
    auto& bb2O = bb.mDIP_IMG2O_FN;
    auto& bbTun = bb.mPQDIP_TUN;
    bool needTun = !(bbTun);
    bbTun = bbTun ? bbTun : BPSrcImg(makeLazyImg(mPool.mPQDIP_TUN));

    PQDIP_T pqdip;
    pqdip.mIMGI = bb2O[mUsage.mInkMode];
    pqdip.mTuning = bbTun;

    PEU& hw = makePEU(path.mHW, HW_PQDIP, bb.mBatchIdx);
    hw.mWaitFences += bb.mFence.mDIP_F0_TO_INK_PQDIP;
    hw.mNotifyFences += bb.mFence.mDIPNotifyEarlyWarpEnq_P;
    hw.mNotifyFences += bb.mFence.mDIPNotifyEarlyWarpEnq_R;

    fillPQDIP_HW(hw, pqdip);
    fillImgOut(hw, inkImgOut);
    updatePQDIPCrop(hw);
    if (needTun) {
      PEU& sw = makeTunPEU(path.mSW, SW_PQDIP, bbTun, bb);
      setPQCtrl_SW(sw, hw);
      fillPQDIP_SW(sw, pqdip);
    }
  }
  TRACE_FUNC_EXIT();
}

void PathEngine::prepareLoopOut(const Board& bb, const IO& io) const {
  TRACE_FUNC_ENTER();
  const auto& loopOut = io.mLoopOut;
  if (!bb.mResetTNR) {
    loopOut->mTRAW_STT_N2 = io.mLoopIn->mTRAW_STT;
    loopOut->mME_A_FST_N2 = io.mLoopIn->mME_A_FST;
    loopOut->mME_B_FST_N2 = io.mLoopIn->mME_B_FST;
    loopOut->mME_FST_SYNC_N2 = io.mLoopIn->mME_FST_SYNC;
    loopOut->mTRAW_STT_SYNC_N2 = io.mLoopIn->mTRAW_STT_SYNC;
    loopOut->mAICOLOR_CSMCSO_SYNC_N2 = io.mLoopIn->mAICOLOR_CSMCSO_SYNC;
  }

  loopOut->mTNRFrameNo = io.mFrameSetting.mTNRFrameNo + 1;
  loopOut->mSensorID = io.mFrameSetting.mSensorID;
  loopOut->mInSize = io.mFrameSetting.mInSize;
  loopOut->mCropUnion = bb.mCropUnion;
  loopOut->mPrvAIColorStatus = bb.mAIColorStatus.mCurr;

  loopOut->mWMP_F0 = bb.mWMP_F0.get();

  loopOut->mME_L0 = (mUsage.mLoopME0 || bb.mNeedGenP1ME) ? bb.mME_L0.get() :
                                                           NULL;
  loopOut->mME_L0_PFT = bb.mDIP_PFT_IMG2O_F1.get();
  loopOut->mME_L1 = bb.mME_L1.get();

  loopOut->mFWME_A_FST = bb.mFWME_A_FST.get();
  loopOut->mMM_FST = bb.mMM_FST.get();

  for (int i = 0; i < loopOut->mTNR_WO_FN.size() ; i++) {
    loopOut->mTNR_WO_FN[i] = bb.mTNR_WO_FN[i].get();
  }
  loopOut->mTNR_SO_F0 = bb.mTNR_SO_FN[0].get();
  loopOut->mIMG4O_F0 = bb.mDIP_IMG4O_F0.get();
  loopOut->mIMG4O_F1 = bb.mDIP_IMG4O_F1.get();
  if (mUsage.mUseNRX) {
    loopOut->mNRX_F1_IN = mUsage.mIsBokeh ? bb.mDIP_CNRO_F1.get()
                                          : bb.mDIP_IMG3O_FN[1].get();
  }
  if (mUsage.mIsSMVR) {
    loopOut->mCSMCSO = (bb.isBatchFirst) ?
                        bb.mDIP_CSMCSO_F1.get() : io.mLoopIn->mCSMCSO;
  } else {
    loopOut->mCSMCSO = bb.mDIP_CSMCSO_F1.get();
  }

  loopOut->mME_A_FST = bb.mME_A_FST.get();
  loopOut->mME_B_FST = bb.mME_B_FST.get();
  loopOut->mME_A_MV0 = bb.mME_A_MV0.get();
  loopOut->mME_A_MV1 = bb.mME_A_MV1.get();
  loopOut->mME_B_MV0 = bb.mME_A_MV0.get();  // reuse ME_A
  loopOut->mME_B_MV1 = bb.mME_A_MV1.get();  // reuse ME_A
  loopOut->mTRAW_STT = bb.mTRAW_STT.get();

  loopOut->mDIP_F1_SYNC = bb.mDIP_F1_SYNC_NOTIFY.get();
  loopOut->mME_FST_SYNC = bb.mME_FST_SYNC_NOTIFY.get();
  loopOut->mMM_FST_SYNC = bb.mMM_FST_SYNC_NOTIFY.get();
  loopOut->mTRAW_STT_SYNC = bb.mTRAW_STT_SYNC_NOTIFY.get();
  if (mUsage.mIsSMVR && mUsage.mUseTncPrev) {
    // pass TRAW_STT_SYNC to next batch
    loopOut->mTRAW_STT_SYNC = bb.mTRAW_STT_SYNC.get();
  }
  if (mUsage.mIsSMVR) {
    loopOut->mAICOLOR_CSMCSO_SYNC = (bb.isBatchFirst) ?
      bb.mAICOLOR_CSMCSO_SYNC_NOTIFY.get() : io.mLoopIn->mAICOLOR_CSMCSO_SYNC;
  } else {
    loopOut->mAICOLOR_CSMCSO_SYNC = bb.mAICOLOR_CSMCSO_SYNC_NOTIFY.get();
  }

  loopOut->mFence.mME_M1_TO_NEXT_ME_M0 = bb.mFence.mME_M1_TO_NEXT_ME_M0_N.get();
  loopOut->mFence.mDIP_F1_TO_NEXT_PRV_DS_F1 =
    bb.mFence.mDIP_F1_TO_NEXT_PRV_DS_F1_N.get();
  loopOut->mFence.mDIP_F1_TO_NEXT_WT_FIRST =
    bb.mFence.mDIP_F1_TO_NEXT_WT_FIRST_N.get();
  loopOut->mFence.mDIP_F1_TO_NEXT_PFT_ME_IN =
    bb.mFence.mDIP_F1_TO_NEXT_PFT_ME_IN_N.get();
  loopOut->mFence.mDIP_F0_TO_NEXT_WT_F0 =
    bb.mFence.mDIP_F0_TO_NEXT_WT_F0_N.get();
  if (mUsage.mIsSMVR && mUsage.mUseRingBuffer) {
    loopOut->mFence.mDIP_F0_TO_NEXT_CUR_DS =
      bb.mFence.mDIP_F0_TO_NEXT_CUR_DS_N.get();
    loopOut->mFence.mDIP_F0_TO_NEXT_CUR_DS_N2 =
      io.mLoopIn->mFence.mDIP_F0_TO_NEXT_CUR_DS;
    loopOut->mFence.mDIP_F0_TO_NEXT_CUR_DS_N3 =
      io.mLoopIn->mFence.mDIP_F0_TO_NEXT_CUR_DS_N2;
  }
  if (mUsage.mIsSMVR && bb.isBatchLast) {
    loopOut->mME_ENQ_DONE = bb.mME_N_ENQ_DONE.get();
    loopOut->mDS_ENQ_DONE = bb.mDS_N_ENQ_DONE.get();
    loopOut->mDIP_ENQ_DONE = bb.mDIP_N_ENQ_DONE.get();
  } else if (!mUsage.mIsSMVR) {
    loopOut->mP2A_ENQ_DONE = bb.mP2A_N_ENQ_DONE.get();
    loopOut->mME_ENQ_DONE  = bb.mME_N_ENQ_DONE.get();
    loopOut->mDS_ENQ_DONE  = bb.mDS_N_ENQ_DONE.get();
    loopOut->mDIP_ENQ_DONE = bb.mDIP_N_ENQ_DONE.get();
    loopOut->mME_W_DIP_ENQ = bb.mDIP_N_ME_ENQ.get();
    loopOut->mME_W_DS_ENQ = bb.mDS_N_ME_ENQ.get();
  }
  TRACE_FUNC_EXIT();
}

void PathEngine::prepareMEInfo(const Board& bb, const IO& io) const {
  TRACE_FUNC_ENTER();

  if (io.mFrameSetting.mpMEInfo) {
    *(io.mFrameSetting.mpMEInfo.get()) = bb.mMEInfo;
    io.mFrameSetting.mpMEInfo->mHasHWMEL1 = mConfig.mMCNRPlat.mHasHWMEL1;
  }
  TRACE_FUNC_EXIT();
}

void PathEngine::prepareSttInfo(const Board& bb, const IO& io) const {
  TRACE_FUNC_ENTER();

  if (io.mFrameSetting.mpSttInfo) {
    *(io.mFrameSetting.mpSttInfo.get()) = bb.mSttInfo;
  }
  TRACE_FUNC_EXIT();
}

void PathEngine::fillImgOut(PEU& p2hw,
                            const BPOutMap::IMG_OUT_T& imgOut) const {
  TRACE_FUNC_ENTER();
  p2hw.mHWOut.mWDMAO = imgOut.mWDMAO;
  p2hw.mHWOut.mWROTO = imgOut.mWROTO;
  TRACE_FUNC_EXIT();
}

void PathEngine::fillMetaOut(PEU& p2sw,
                             const BPOutMap::META_OUT_T& metaOut) const {
  TRACE_FUNC_ENTER();
  p2sw.mSWOut.mAppOutMeta = metaOut.mAppOut;
  p2sw.mSWOut.mExAppOutMeta = metaOut.mExAppOut;
  p2sw.mSWOut.mHalOutMeta = metaOut.mHalOut;
  TRACE_FUNC_EXIT();
}

void PathEngine::fillDIP_SW(PEU& peu, const DIP_T& dip) const {
  TRACE_FUNC_ENTER();
  peu.mRealInSize = dip.mDSInfo.mFnSize;
  peu.mDSInfo = dip.mDSInfo;
  peu.mSWIn.mTR_STT = dip.mTRSTT;
  peu.mSWIn.mCSMCSI_FW = dip.mCSMCSI_FW;
  peu.mSWIn.mCSMCSI_FW_DUMMY = dip.mCSMCSI_FW_DUMMY;
  peu.mSWIn.mCSMCSO_FW = dip.mCSMCSO_FW;
  TRACE_FUNC_EXIT();
}

void PathEngine::fillPQDIP_SW(PEU& peu, const PQDIP_T& pqdip) const {
  TRACE_FUNC_ENTER();
  peu.mRealInSize = pqdip.mDSInfo.mFnSize;
  TRACE_FUNC_EXIT();
}

void PathEngine::fillWPE_SW(PEU& peu, const WPEInfo& info) const {
  TRACE_FUNC_ENTER();
  WPEInfo wpeInfo = info;
  wpeInfo.mHw = mUsage.mHwSelector.getHwTypeWPE(
    peu.mStage, HS::WPEParam(wpeInfo.mType, HS::SUB_STAGE::UNKNOWN));
  peu.mHwInfo.mWPEInfos.push_back(wpeInfo);
  TRACE_FUNC_EXIT();
}

void PathEngine::fillWPE_SW_WT(PEU& peu, const WPEInfo& info) const {
  TRACE_FUNC_ENTER();
  WPEInfo wpeInfo = info;
  wpeInfo.mHw = mUsage.mHwSelector.getHwTypeWPE(
    peu.mStage, HS::WPEParam(wpeInfo.mType, HS::SUB_STAGE::SW_WPE_W0));
  peu.mHwInfo.mWPEInfos.push_back(wpeInfo);
  wpeInfo.mHw = mUsage.mHwSelector.getHwTypeWPE(
    peu.mStage, HS::WPEParam(wpeInfo.mType, HS::SUB_STAGE::SW_WPE_W1));
  peu.mHwInfo.mWPEInfos.push_back(wpeInfo);
  TRACE_FUNC_EXIT();
}

void PathEngine::fillTRAW_SW(PEU& peu, const TRAW_T& traw,
                             HS::TRAWParam* pCustParam) const {
  TRACE_FUNC_ENTER();
  auto trawParam = pCustParam ? *pCustParam : HS::TRAWParam();
  peu.mHwInfo.mTRInfo.mType = mUsage.mHwSelector.getHwTypeTRAW(peu.mStage,
                                                               trawParam);
  peu.mRealInSize = traw.mRealInSize;
  peu.mSWIn.mColorSpace = traw.mDL_In ? traw.mDL_In.get()->getColorSpace():
                          traw.mIMGI ? traw.mIMGI.get()->getColorSpace() :
                          mcam::Dataspace::UNKNOWN;
  TRACE_FUNC_EXIT();
}

void PathEngine::fillFWMVP_SW(PEU& peu, const FWMVP_T& fwmvp) const {
  TRACE_FUNC_ENTER();
  peu.mWMPIn.mWMPI = fwmvp.mWMPI;
  peu.mWMPOut.mWMP2O = fwmvp.mWMP2O;
  peu.mWMPOut.mWMP3O = fwmvp.mWMP3O;
  peu.mWMPOut.mWMP4O = fwmvp.mWMP4O;
}

void PathEngine::fillDIP_HW(PEU& peu, const DIP_T& dip) const {
  TRACE_FUNC_ENTER();
  peu.mRealInSize = dip.mDSInfo.mFnSize;
  peu.mDSInfo = dip.mDSInfo;

  peu.mHWIn.mIMGI = dip.mIMGI;
  peu.mHWIn.mTuning = dip.mTuning;
  peu.mHWIn.mVIPI = dip.mVIPI;
  peu.mHWIn.mRECI = dip.mRECI;
  peu.mHWIn.mTNR_WI = dip.mTNRWI;
  peu.mHWIn.mTNR_MI = dip.mTNRMI;
  peu.mHWIn.mTNR_SI = dip.mTNRSI;
  peu.mHWIn.mTNR_CI = dip.mTNRCI;
  peu.mHWIn.mTNR_LI = dip.mTNRLI;
  peu.mHWIn.mTNR_VBI = dip.mTNRVBI;
  peu.mHWIn.mRECI_D2 = dip.mRECI_D2;
  peu.mHWIn.mRECI_D3 = dip.mRECI_D3;
  peu.mHWIn.mCSMCSI = dip.mCSMCSI;
  peu.mHWIn.mBOKPI = dip.mBOKI;
  peu.mHWIn.mBOKMI = dip.mBOKMI;

  peu.mHWOut.mIMG2O = dip.mIMG2O;
  peu.mHWOut.mIMG3O = dip.mIMG3O;
  peu.mHWOut.mIMG4O = dip.mIMG4O;
  peu.mHWOut.mTNR_WO = dip.mTNRWO;
  peu.mHWOut.mTNR_MO = dip.mTNRMO;
  peu.mHWOut.mTNR_SO = dip.mTNRSO;
  peu.mHWOut.mCSMCSO = dip.mCSMCSO;
  peu.mHWOut.mCNRO = dip.mCNRO;
  peu.mHWOut.mBOKMO = dip.mBOKMO;
  TRACE_FUNC_EXIT();
}

void PathEngine::fillPQDIP_HW(PEU& peu, const PQDIP_T& pqdip) const {
  TRACE_FUNC_ENTER();
  peu.mHWIn.mIMGI = pqdip.mIMGI;
  peu.mHWIn.mTuning = pqdip.mTuning;
  TRACE_FUNC_EXIT();
}

void PathEngine::fillWPE_HW(PEU& peu, const WPE_T& wpe) const {
  TRACE_FUNC_ENTER();
  WPEInfo wpeInfo = wpe.mWpeInfo;
  wpeInfo.mHw = mUsage.mHwSelector.getHwTypeWPE(
    peu.mStage, HS::WPEParam(wpeInfo.mType, HS::SUB_STAGE::UNKNOWN));
  peu.mHwInfo.mWPEInfos.push_back(wpeInfo);
  peu.mDSInfo = wpe.mDSInfo;
  peu.mHWIn.mIS_VECI_MMAP = wpe.mIS_MMAP;
  peu.mHWIn.mWPEI = wpe.mWPEI;
  peu.mHWIn.mVECI = wpe.mVECI;
  peu.mHWIn.mVECI_Cost = wpe.mVECI_Cost;
  peu.mHWIn.mTuning = wpe.mTuning;
  peu.mHWOut.mWPEO = wpe.mWPEO;
  peu.mHWOut.mWPE_MASKO = wpe.mMASKO;
  TRACE_FUNC_EXIT();
}

void PathEngine::fillWPE_TNR_HW(PEU& peu, const WPE_T& wpe) const {
  TRACE_FUNC_ENTER();
  WPEInfo wpeInfo = wpe.mWpeInfo;
  wpeInfo.mHw = mUsage.mHwSelector.getHwTypeWPE(
    peu.mStage, HS::WPEParam(wpeInfo.mType, HS::SUB_STAGE::UNKNOWN));
  peu.mHwInfo.mWPEInfos.push_back(wpeInfo);
  peu.mHWIn.mIS_VECI_TNR_MMAP = wpe.mIS_MMAP;
  peu.mHWIn.mWPEI_TNR = wpe.mWPEI;
  peu.mHWIn.mVECI_TNR = wpe.mVECI;
  peu.mHWIn.mVECI_TNR_Cost = wpe.mVECI_Cost;
  peu.mHWIn.mTuning = wpe.mTuning;
  peu.mHWOut.mWPEO_TNR = wpe.mWPEO;
  peu.mHWOut.mWPE_MASKO_TNR = wpe.mMASKO;
  TRACE_FUNC_EXIT();
}

void PathEngine::fillTRAW_HW(PEU& peu, const TRAW_T& traw,
                             HS::TRAWParam* pCustParam) const {
  TRACE_FUNC_ENTER();
  auto trawParam = pCustParam ? *pCustParam : HS::TRAWParam();
  peu.mHwInfo.mTRInfo.mType = mUsage.mHwSelector.getHwTypeTRAW(peu.mStage,
                                                               trawParam);
  peu.mDSInfo = traw.mDSInfo;
  peu.mRealInSize = traw.mRealInSize;
  peu.mHWIn.mIMGI = traw.mIMGI;
  peu.mHWIn.mTuning = traw.mTuning;
  peu.mHWOut.mTR_YUV1O = traw.mYUV1O;
  peu.mHWOut.mTR_YUV2O = traw.mYUV2O;
  peu.mHWOut.mTR_YUV3O = traw.mYUV3O;
  peu.mHWOut.mTR_YUV4O = traw.mYUV4O;
  peu.mHWOut.mTR_YUV5O = traw.mYUV5O;
  peu.mHWOut.mTR_TIMGO = traw.mTIMGO;
  peu.mHWOut.mTR_MEO = traw.mMEO;
  peu.mHWOut.mTR_STT = traw.mSTTO;
  peu.mHWOut.mTR_YUV1O_Ratio = traw.mRatio_1O;
  peu.mHWOut.mTR_YUV2O_Ratio = traw.mRatio_2O;
  peu.mHWOut.mTR_YUV3O_Ratio = traw.mRatio_3O;
  peu.mHWOut.mTR_YUV4O_Ratio = traw.mRatio_4O;
  peu.mHWOut.mTR_YUV5O_Ratio = traw.mRatio_5O;
  TRACE_FUNC_EXIT();
}

void PathEngine::fillHWCost_FST(PEU& p2hw, const Board& bb) const {
  switch (mUsage.mMEMode) {
    case MEMode::THREE_PASS:
      p2hw.mHWIn.mME_FST_Cost = bb.mME_B_FST;
      break;
    case MEMode::ONE_PASS:
      p2hw.mHWIn.mME_FST_Cost = bb.mME_A_FST;
      break;
    case MEMode::ONE_PASS_MODE_3:
      p2hw.mHWIn.mME_FST_Cost = bb.mME_A_FST;
      break;
    case MEMode::BATCH:
      p2hw.mHWIn.mME_FST_Cost = bb.mME_A_FST;
      break;
    case MEMode::BATCH_MODE_3:
      p2hw.mHWIn.mME_FST_Cost = bb.mME_A_FST;
      break;
    default:
      break;
  }
}

void PathEngine::updatePQDIPCrop(PEU &hw) const {
  TRACE_FUNC_ENTER();
  if (mUsage.mIsInkMode) {
    int ratio = getInkRatio();
    PPUtil::OutAttr oriWdmaoAttr = toOutAttr(hw.mHWOut.mWDMAO.get());
    PPUtil::OutAttr oriWrotoAttr = toOutAttr(hw.mHWOut.mWROTO.get());
    MRectF wdmaCrop = MRectF(MPointF(oriWdmaoAttr.mCrop.p.x/ratio,
                                     oriWdmaoAttr.mCrop.p.y/ratio),
                                     oriWdmaoAttr.mCrop.s/ratio);
    MRectF wrotCrop = MRectF(MPointF(oriWrotoAttr.mCrop.p.x/ratio,
                                     oriWrotoAttr.mCrop.p.y/ratio),
                                     oriWrotoAttr.mCrop.s/ratio);
    if (hw.mHWOut.mWDMAO) hw.mHWOut.mWDMAO.get()->setCrop(wdmaCrop);
    if (hw.mHWOut.mWROTO) hw.mHWOut.mWROTO.get()->setCrop(wrotCrop);
  }
  TRACE_FUNC_EXIT();
}

void PathEngine::setPQCtrl_SW(PEU &sw, const PEU &hw) const {
  TRACE_FUNC_ENTER();
  sw.mSWIn.mOutAttrArray.push_back(toOutAttr(hw.mHWOut.mWDMAO.get()));
  sw.mSWIn.mOutAttrArray.push_back(toOutAttr(hw.mHWOut.mWROTO.get()));
  TRACE_FUNC_EXIT();
}

int PathEngine::getInkRatio() const {
  TRACE_FUNC_ENTER();
  int dsRatio = 1;
  for (int i = 0; i < mUsage.mInkMode; ++i) {
    if (mUsage.mRatios[i] == DSRatio::D2) {
      dsRatio *= 2;
    } else if (mUsage.mRatios[i] == DSRatio::D4) {
      dsRatio *= 4;
    }
  }
  TRACE_FUNC_EXIT();
  return dsRatio;
}

LazyImg PathEngine::getRingBuffer(RingBuf& ringBuf, const MRect& crop) const {
  auto& curCount = ringBuf.curCount;
  auto img = ringBuf.buffers[curCount];
  auto cropF = PPUtil::toMRectF(crop);
  if (isValid(cropF)) img->setCrop(cropF);
  // update count
  // ++curCount %= ringBuf.MAX_RING_SIZE;
  ringBuf.update();
  return img;
}

PEU& PathEngine::makePEU(std::list<PEU>& subPath,
                         PEU::Stage stage, uint32_t batchIdx) const {
  subPath.emplace_back(stage, batchIdx);
  return subPath.back();
}

PEU& PathEngine::makeTunPEU(std::list<PEU>& subPath,
                            PEU::Stage stage,
                            const BPSrcImg& tun,
                            const Board& bb) const {
  PEU& peu = makePEU(subPath, stage, bb.mBatchIdx);
  peu.mSWIn.mAppInMeta = bb.mAppInMeta;
  peu.mSWIn.mHalInMeta = bb.mHalInMeta;
  peu.mSWIn.mSW_HIST = bb.mSW_HIST;
  peu.mSWOut.mTuning = tun;
  return peu;
}

LazyImg PathEngine::makeWpeTun() const {
  return mConfig.mMCNRPlat.mHasWPETun ? makeLazyImg(mPool.mWPE_TUN) : NULL;
}

LazyImg PathEngine::findBestMMap(const MSize& target,
                              const MMapSizes& sizes,
                              const MCNR::MMAP_ARRAY<BPSrcImg>& mmaps) const {
  TRACE_FUNC_ENTER();
  LazyImg img;
  static_assert(std::tuple_size<MMapSizes>::value <=
                std::tuple_size<MMapImgArray>::value);
  for (int i = 0; i < sizes.size(); ++i) {
    if (sizes[i] < target) {
      img = mmaps[i].get();
      break;
    }
  }
  TRACE_FUNC_EXIT();
  return img;
}

void PathEngine::pushBreak(Path& path, const char* name) const {
  TRACE_FUNC_ENTER();
  (void)name;
  path.mPEUs.emplace_back(PEU::Stage::CTRL_BREAK, 0);
  TRACE_FUNC_EXIT();
}

void PathEngine::pushEnqueBreak(std::list<PEU>& subPath) const {
  TRACE_FUNC_ENTER();
  makePEU(subPath, PEU::Stage::CTRL_ENQ_BREAK, 0);
  TRACE_FUNC_EXIT();
}

void PathEngine::pushZero(SubPath& path, const BPSrcImg& img) const {
  TRACE_FUNC_ENTER();
  PEU& peu = makePEU(path.mSW, PEU::Stage::CTRL_ZERO_IMG, 0);
  peu.mSYSOut.mZERO = img;
  TRACE_FUNC_EXIT();
}

void PathEngine::checkBoard(const char* name,
                            const IO& io,
                            const Board& bb) const {
  TRACE_FUNC_ENTER();
  bool pass = !mCheckPath || verify(io, bb);
  if (!pass) {
    MY_LOGF(" (%s/%s) verify fail", mUser.c_str(), name);
  } else if (mCheckPath) {
    MY_LOGD(" (%s/%s) verify pass", mUser.c_str(), name);
  }
  TRACE_FUNC_EXIT();
}

void PathEngine::checkPath(const char* name,
                           const IO& io,
                           PathTable& table) const {
  TRACE_FUNC_ENTER();
  for (auto& refPath : table.mPaths) {
    // FIX(SKIP) : checkpath failed since the path is splitted.
    checkPath(name, io, *refPath.mpPath);
  }
  TRACE_FUNC_EXIT();
}

void PathEngine::checkPath(const char* name,
                           const IO& io,
                           Path& path) const {
  TRACE_FUNC_ENTER();
  if (mCheckPath) path.mFrameSetting = io.mFrameSetting;
  bool pass = !mCheckPath || verify(io, path);

  if (mPrintIO || !pass) {
    AutoLog log(sLogPrinter);

    log.print("[%s][%s]: ", mUser.c_str(), name);
    io.print(log);

    log.print("[%s][%s]: ", mUser.c_str(), name);
    path.print(log);
  }

  if (!pass) {
    MY_LOGF(" (%s/%s) verify fail", mUser.c_str(), name);
  } else if (mCheckPath) {
    MY_LOGD(" (%s/%s) verify pass", mUser.c_str(), name);
  }
  TRACE_FUNC_EXIT();
}

const char* PathEngine::toStr(State state) const {
#pragma push_macro("CASE")
#define CASE(id, str) case State::id: return str
  switch (state) {
  CASE(NONE, "none");
  CASE(READY, "ready");
  CASE(FAIL, "fail");
  default:  return "na";
  }
#pragma pop_macro("CASE")
}

#pragma push_macro("PathBlocks_Cpy")
#define PathBlocks_Cpy(pb)              \
  mBB = pb.mBB;                         \
  if (pb.mpBB == &pb.mBB) {             \
    mpBB = &mBB;                        \
  }                                     \
  mInRefine = pb.mInRefine;             \
  mInTraw = pb.mInTraw;                 \
  mWMP = pb.mWMP;                       \
  mME_GYRO = pb.mME_GYRO;               \
  mME_IN = pb.mME_IN;                   \
  mME_R1 = pb.mME_R1;                   \
  mME_R2 = pb.mME_R2;                   \
  mME_MVP = pb.mME_MVP;                 \
  mAISeg_WPE = pb.mAISeg_WPE;           \
  mDS_CURR = pb.mDS_CURR;               \
  mDS_PREV = pb.mDS_PREV;               \
  mCONF = pb.mCONF;                     \
  mWT1 = pb.mWT1;                       \
  mNRX = pb.mNRX;                       \
  mDIP = pb.mDIP;

PathEngine::PathBlocks::PathBlocks(const PathEngine::PathBlocks& pb) {
  PathBlocks_Cpy(pb);
}

PathEngine::PathBlocks&
PathEngine::PathBlocks::operator=(const PathEngine::PathBlocks& pb) {
  PathBlocks_Cpy(pb);
  return *this;
}
#pragma pop_macro("PathBlocks_Cpy")

template <typename SyncT1, typename SyncT2, typename... Args>
void appendSW(Path& path, const SyncT1& prevDone, const SyncT2& currDone,
              SubPath& firstSubPath, Args&&... args) {
  std::list<PEU> peus;

  appendSW(peus, firstSubPath, std::forward<Args>(args)...);

  if (!peus.empty()) {
    MY_LOGF_IF(peus.front().mType == PEU_Type::CTRL_TYPE ||
               peus.back().mType == PEU_Type::CTRL_TYPE,
               "PEU to add frame sync must not in CTRL_TYPE");
    peus.front().mSWIn.mWait += prevDone;
    peus.back().mSWOut.mNotify += currDone;
    path.splice(peus);
  }
}

template <typename SyncT1, typename SyncT2, typename SyncT3, typename SyncT4,
          typename... Args>
void appendHW(Path& path, const SyncT1& prevEnqD, const SyncT2& currEnqD,
              const SyncT3& syncWait, const SyncT4& syncNotify,
              SubPath& firstSubPath, Args&&... args) {
  std::list<PEU> peus;

  appendHW(peus, firstSubPath, std::forward<Args>(args)...);

  if (!peus.empty()) {
    MY_LOGF_IF(peus.front().mType == PEU_Type::CTRL_TYPE ||
               peus.back().mType == PEU_Type::CTRL_TYPE,
               "PEU to add frame sync must not in CTRL_TYPE");
    peus.front().mHWIn.mWait += prevEnqD;
    peus.back().mHWOut.mEnqueNotify += currEnqD;
    peus.front().mHWIn.mWait += syncWait;
    peus.back().mHWOut.mEnqueNotify += syncNotify;
    path.splice(peus);
  }
}

void addFrameDoneNotify(Path& path, const BPSrcSyncList& notifyList) {
  if (path.mPEUs.size()) {
    PEU& lastPEU = path.mPEUs.back();
    lastPEU.mFrameDone += notifyList;
  }
}

void addFrameDoneWait(Path& path, const BPSrcSyncList& waitList) {
  if (path.mPEUs.size()) {
    PEU& lastPEU = path.mPEUs.back();
    lastPEU.mFrameDoneWait += waitList;
  }
}


}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
