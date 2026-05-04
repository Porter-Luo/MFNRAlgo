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

#include <p2g/p2gMgr/SkipMgr.h>
#include <p2g/pathEngine/PathEngine_enumerate.h>
#include <mtkcam-core/feature/pputil/LogString.h>
#include <mtkcam-core/feature/pputil/AutoLog.h>
#include <p2g/wrapper/StageUtil.h>  // isBS

#include <functional>
#include <memory>
#include <thread>
#include <utility>
#include <string>
#include <limits>
#include <vector>

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "SkipMgr"
#define PIPE_TRACE TRACE_P2G_SKIP
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

using NSCam::NSImgStream::FrameParams;
using NSCam::NSImgStream::ImgParams;

static const size_t gWarningCnt = 25;

static int32_t getClusterSize() {
  static int32_t res = PPUtil::property_get_int32(KEY_FORCE_CLUSTER_SIZE,
                                                  VAL_CLUSTER_SIZE);
  return res;
}

static bool forceCtrlCache() {
  static bool res = PPUtil::property_get_bool(KEY_P2SKIP_CTRLCACHE,
                                              VAL_P2SKIP_CTRLCACHE);
  return res;
}

static int32_t getDebugLevel_Skip() {
  static int32_t res =  PPUtil::property_get_int32(KEY_TRACE_P2SKIP,
                                                   TRACE_P2SKIP);
  return res;
}

static bool isPeuBS(const PEU& peu) {
  return (!isBreak(peu)) && (!isCtrl(peu)) && StageUtil::isBS(peu.mStage);
}

////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////
template<typename T, class ALLOC>
T& ClusteredType<T, ALLOC>::acquire(const Cluster& cluster, const PEU& peu) {
  std::unique_lock<std::mutex> _l(mMutex);
  auto& res = mMap[&peu];
  if (isRepeating(cluster.mNRHint) && !res) {
    MY_LOGF("null item in repeating frame, stage=%s, CID=%zu",
            toName(peu.mStage), cluster.getId());
  }
  if (!isRepeating(cluster.mNRHint) && res) {
    MY_LOGF("non-null item in non-repeating frame, stage=%s, CID=%zu",
            toName(peu.mStage), cluster.getId());
  }
  if (!res) {
    mList.emplace_back(ALLOC::allocate());
    res = &mList.back();
  }
  MY_LOGD_IF(getDebugLevel_Skip() > 2,
    "[FID=%u/CID=%zu] repeating=%d user=%s stage=%s res=0x%" PRIuPTR "",
    cluster.mFrameID, cluster.getId(), isRepeating(cluster.mNRHint),
    cluster.getUser(), toName(peu.mStage), addr(res));
  return *res;
}

template<typename T, class ALLOC>
void ClusteredType<T, ALLOC>::clear() {
  std::unique_lock<std::mutex> _l(mMutex);
  mList.clear();
  mMap.clear();
}

template class ClusteredType<ImgParamsSP, CustomAlloc<ImgParamsSP>>;
template class ClusteredType<ISPParams, CustomAlloc<ISPParams>>;
template class ClusteredType<FWMVPParams, CustomAlloc<FWMVPParams>>;
template class ClusteredType<WMRParams, CustomAlloc<WMRParams>>;
template class ClusteredType<GyroParams, CustomAlloc<GyroParams>>;
template class ClusteredType<MappingInfos_FP, CustomAlloc<MappingInfos_FP>>;
template class ClusteredType<MappingInfos_ISP, CustomAlloc<MappingInfos_ISP>>;

////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////
void Cluster::init(uint32_t id, const char* user) {
  mId = id;
  mUser = user;
}

void Cluster::clear() noexcept {
  mISPParams.clear();
  mImgParamsSP.clear();
  mFWMVPParams.clear();
  mWMRParams.clear();
  mGyroParams.clear();
  mMappingInfos_FP.clear();
  mMappingInfos_ISP.clear();
  mImgPtrs.clear();
  mTable = PathTable();
  mBB = PEU_Board();
  mBB.reset();
  mBB.setAsRootSrc();
  mRecycleClear = false;
}

////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////
void SkipMgr::config(const Config& config) {
  // SkipMgr_Common
  mCommon.mDebugLevel = getDebugLevel_Skip();
  // TODO(SKIP) : turning off Big Skip if NDD (from SW8).
  mCommon.mEnableCtrlCache = forceCtrlCache() &&
                             !config.mIsNDD;
  mCommon.mClusterNums = getClusterSize();
  mCommon.mMode = config.mMode;
  mCommon.mUser = config.mUser;
  //
  mRepeatingJudger = RepeatingJudger(mCommon);
  mResourceHandler = std::make_unique<ResourceHandler>(mCommon);
  if (!mResourceHandler) {
    MY_LOGF("failed to create mResourceHandler!!");
  }
  MY_LOGI("%s", mCommon.toString().c_str());
}

Cluster& SkipMgr::getCluster(const IO& io) {
  NRHint nrHint = mRepeatingJudger(io);
  auto frameID = io.mFrameSetting.mPassData->mLog.getLogFrameID();
  Cluster& cluster = mResourceHandler->acquire(frameID, nrHint);
  return cluster;
}

void SkipMgr::handleCalcPath(const IO& io, Cluster& cluster) {
  if (mCommon.mMode == SKIP_MODE::STOP) {
    return;
  }

  auto cid = cluster.getId();
  auto frameID = io.mFrameSetting.mPassData->mLog.getLogFrameID();
  NRHint nrHint = cluster.mNRHint;
  auto& bpmap = cluster.mBB;
  bool repeating = isRepeating(nrHint);
  //
  auto for_each_peu = [&paths = cluster.mTable.mPaths](auto&& fn) {
    for (auto& refPath : paths) {
      for (auto& peu : refPath.mpPath->mPEUs) {
        fn(peu);
      }
    }
  };

  // update cluster nrHint
  if (nrHint == NRHint::R) {
    mCnt_ExtendNR = 0;
    mCnt_Repeating++;
  } else if (nrHint == NRHint::NR) {
    mCnt_ExtendNR = 0;
    mCnt_Repeating = 0;
  } else if (nrHint == NRHint::ENR) {
    mCnt_ExtendNR++;
    mCnt_Repeating = 0;
  } else {
    MY_LOGF("invalid NRHint %s", toName(nrHint));
  }

  // update cluster
  cluster.mIsLastENR = isLastENR();

  // Big P2 Skip - change tuning buffer
  if (mCommon.mEnableCtrlCache) {
    if (!repeating && isLastENR()) {
      mBS_TUN.clear();
      for_each_peu([&](PEU& peu) {
        if (isPeuBS(peu)) {
          mBS_TUN.push_back(peu.mSWOut.mTuning);
          mBS_TUN.push_back(peu.mHWIn.mTuning);
          if (mCommon.mDebugLevel) {
            MY_LOGD("%s store tuning to mBS_TUN SWOut/HWIn:%p/%p",
                    toName(peu.mStage),
                    peu.mSWOut.mTuning.get() ?
                      peu.mSWOut.mTuning.get()->getBufferPtr() : nullptr,
                    peu.mHWIn.mTuning.get() ?
                      peu.mHWIn.mTuning.get()->getBufferPtr() : nullptr);
          }
        }
      });
    } else if (repeating && inNth_R(mCommon.mClusterNums)) {
      size_t cnt = 0;
      for_each_peu([&](PEU& peu) {
        if (isPeuBS(peu)) {
          peu.mSWOut.mTuning = mBS_TUN.at(cnt++);
          peu.mHWIn.mTuning = mBS_TUN.at(cnt++);
          // remove link relationship, no root source for bs tuning buffer.
          if (peu.mSWOut.mTuning && peu.mSWOut.mTuning.mpSrc) {
            BPSrcImg* bpImg = static_cast<BPSrcImg*>(peu.mSWOut.mTuning.mpSrc);
            bpImg->deAllLink();
          }
          if (peu.mHWIn.mTuning && peu.mHWIn.mTuning.mpSrc) {
            BPSrcImg* bpImg = static_cast<BPSrcImg*>(peu.mHWIn.mTuning.mpSrc);
            bpImg->deAllLink();
          }
          if (mCommon.mDebugLevel) {
            MY_LOGD("%s assign tuning from mBS_TUN SWOut/HWIn:%p/%p",
                toName(peu.mStage),
                peu.mSWOut.mTuning.get() ?
                  peu.mSWOut.mTuning.get()->getBufferPtr() : nullptr,
                peu.mHWIn.mTuning.get() ?
                  peu.mHWIn.mTuning.get()->getBufferPtr() : nullptr);
          }
        }
      });
    } else {
      mBS_TUN.clear();
    }
  }

  // link buffer relationship
  if (mCommon.mDebugLevel > 1) {
    PPUtil::AutoLog log(MAKE_PRINTER_D());
    for_each_peu([&](PEU& peu) {
      log.print("DST Link info Stage(%s)\n", toName(peu.mStage));
      peu.printLinkInfo(log);
    });
  }

  if (!repeating) {
    for_each_peu([&](PEU& peu) {
      auto& relImgs = cluster.getImgPtrs_w(peu);
      peu.applyLink(relImgs);
      MY_LOGD("%s linked img size=%zu",
              toName(peu.mStage), relImgs.size());
    });
    bpmap.clearSrcData();
  }

  if (mCommon.mDebugLevel > 1) {
    PPUtil::AutoLog log(MAKE_PRINTER_D());
    bpmap.printLinks(log);
  }

  // update buffer cache
  if (!repeating || (repeating && inNth_R(VAL_MAX_LOOP_FRAMES))) {
    /* NEVER change the order of update cache!!! */
    for_each_peu([&](PEU& peu) {
      for (auto& pImg : cluster.getImgPtrs_r(peu)) {
        if (pImg && *pImg) {
          (*pImg)->updateCacheInfo(cid, repeating);
        }
      }
    });
    updateCacheInfo_Loop(cid, repeating, io.mLoopIn, io.mLoopOut);
  }
}

void SkipMgr::recycle(const RefPath& path, uint32_t frameID,
                      const char* name) {
  mResourceHandler->recycle(path, frameID, name);
}

void SkipMgr::updateCacheInfo_Loop(size_t cId,
                                   bool isRepeating,
                                   const IO::LoopData_const& loopIn,
                                   const IO::LoopData& loopOut) {
  auto incCacheExtending = [&](const LazyImg& img,
                               [[maybe_unused]] PortParams param) {
    if (img) {
      auto& p = const_cast<LazyImg&>(img);
      p->updateCacheInfo(cId, isRepeating, true, true);
      p->tryRelease(false);
    }
  };
  auto decCacheExtending = [&](const LazyImg& img,
                               [[maybe_unused]] PortParams param) {
    if (img) {
      auto& p = const_cast<LazyImg&>(img);
      p->updateCacheInfo(cId, isRepeating, true, false);
      p->tryRelease(false);
    }
  };
  enumerateLoopOut(incCacheExtending, loopOut);
  enumerateLoopIn(decCacheExtending, loopIn);
}

////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////
ResourceHandler::ResourceHandler(const SkipMgr_Common& common)
    : mCommon(common)
    , mClusterIdCounter(0)
    , mPool(common.mClusterNums, "cluster_pool")
    , mMaxInflightNums(common.mClusterNums - VAL_MAX_LOOP_FRAMES) {
  MY_LOGF_IF(common.mClusterNums <= mMaxInflightNums,
              "not enough cluster num %zu for MaxInflightNums=%zu",
            mCommon.mClusterNums, mMaxInflightNums);
  mPool.for_each_element([&, id = 0](Cluster& cluster) mutable {
    cluster.init(id++, common.mUser);
  });
}

Cluster& ResourceHandler::acquire(uint32_t frameID, NRHint nrHint) {
  TRACE_FUNC_ENTER();
  size_t id = (mClusterIdCounter++) % (mCommon.mClusterNums);
  Cluster* p = mPool.acquire(id);
  p->mNRHint = nrHint;
  p->mIsCtrlCache = mCommon.mEnableCtrlCache ? (nrHint == NRHint::R) : false;
  p->mExecutedPath = 0;
  p->mFrameID = frameID;
  if (!isRepeating(nrHint)) p->clear();
  {
    std::unique_lock<std::mutex> _l(mInflightMutex);
    size_t cnt = 0;
    while (mInflightClusters.size() >= mMaxInflightNums) {
      if ((++cnt) > gWarningCnt) {
        MY_LOGW("blocking acquire cluster %zu from %s until recyle, "
                "inlfightNums=%zu/%zu, clusterNum=%zu",
                p->getId(), mCommon.mUser, mInflightClusters.size(),
              mMaxInflightNums, mCommon.mClusterNums);
        cnt = 0;
      }
      std::condition_variable cond;
      std::cv_status status =
          cond.wait_for(_l, std::chrono::milliseconds(4));
    }
    mInflightClusters.insert(std::make_pair(frameID, p));
    // As long as a requst is NR, the next 7 clusters is expected to be
    // cleared when they are acquired. To reach perfromance-friendly,
    // clear all idle clusters and clear remained ones in recycle().
    //
    // ## Only the NR cluster is not cleared.
    // ## SKIP_MODE::STOP alwaus do clear on recycle.
    if (mCommon.mMode != SKIP_MODE::STOP && nrHint == NRHint::NR) {
      clearClustersExcept(p->getId());
    }
  }
  MY_LOGD_IF(1 /*mCommon.mDebugLevel*/,
      "[FID=%u/CID=%zu] User=%s NRHint=%s",
      frameID, p->getId(), mCommon.mUser, toName(nrHint));
  TRACE_FUNC_EXIT();
  return *p;
}

void ResourceHandler::recycle(const RefPath& path, uint32_t frameID,
                              const char* name) {
  TRACE_FUNC_ENTER();
  std::unique_lock<std::mutex> _l(mInflightMutex);
  if (mInflightClusters.count(frameID) <= 0) {
    // MY_LOGW("failed to get cluster with frameID=%u, %s", frameID, name);
    return;
  }

  Cluster *p = mInflightClusters.at(frameID);
  if (p->mFrameID != frameID) {
    MY_LOGF("FID not match to CID=%zu, expect=%u, err=%u",
            p->getId(), p->mFrameID, frameID);
    return;
  }

  handleExecutedPath(*p, path);
  if (isFrameDone(*p)) {
    MY_LOGD_IF(mCommon.mDebugLevel,
      "[FID=%u/CID=%zu] recycled from %s, path.size()=%zu",
      frameID, p->getId(), name, p->mTable.mPaths.size());
    if (mCommon.mMode == SKIP_MODE::STOP || p->mRecycleClear) {
      p->clear();
    }
    mPool.recycle(p->getId());
    mInflightClusters.erase(frameID);
  }
  TRACE_FUNC_EXIT();
}

bool ResourceHandler::isFrameDone(Cluster& cluster) {
  bool hasPath = cluster.mTable.mPaths.size() != 0;
  if (hasPath) {
    cluster.mExecutedPath = cluster.mExecutedPath == 0 ?
                            cluster.mTable.mPaths.size() - 1 :
                            cluster.mExecutedPath - 1;
  }
  return hasPath && cluster.mExecutedPath == 0;
}

void ResourceHandler::handleExecutedPath(Cluster& cluster,
                                         const RefPath& path) {
  if (mCommon.mMode == SKIP_MODE::STOP) {
    // stop mode, release all resource --> clear PEUs on the path
    for (auto& cPath : cluster.mTable.mPaths) {
      if (cPath.mpPath == path.mpPath) {
        cPath.mpPath = NULL;
        break;
      }
    }
  } else {
    // normal mode, release limited resource (buffer) only
    for (auto& peu : path.mpPath->mPEUs) {
      bool isBS = isPeuBS(peu);
      for (auto& pImg : cluster.getImgPtrs_r(peu)) {
        bool noGImg = (!pImg || !(*pImg));
        bool isBSTun = mCommon.mEnableCtrlCache &&
                       isBS &&
                       ((*pImg) == peu.mSWOut.mTuning.get() ||
                        (*pImg) == peu.mHWIn.mTuning.get());
        bool isCacheTunFrame = isRepeating(cluster.mNRHint) ||
                            cluster.mIsLastENR;
        bool notRelease = noGImg || (isBSTun && isCacheTunFrame);
        MY_LOGD_IF(mCommon.mDebugLevel > 1 && notRelease,
            "%s not relesae tuning, buffer:%p ",
            toName(peu.mStage), (*pImg) ? (*pImg)->getBufferPtr() : nullptr);
        // release buffer
        bool releaseBuffer = !notRelease;
        if (releaseBuffer) {
          bool releaseGImg = (*pImg)->tryRelease();
          if (releaseGImg) {
            // release GImg
            (*pImg) = nullptr;
          }
        }
      }
    }
  }
}

void ResourceHandler::clearClustersExcept(const size_t& cid) {
  std::vector<bool> isInf(mCommon.mClusterNums, false);
  for (const auto& item : mInflightClusters) {
    if (item.second)
      isInf[item.second->getId()] = true;
  }

  mPool.for_each_element([&](Cluster& c) {
    size_t id = c.getId();
    if (!isInf[id]) {
      c.clear();
    } else {
      if (id != cid)
        c.mRecycleClear = true;
    }
  });

  if (mCommon.mDebugLevel) {
    std::string behavior = "";
    for (size_t i = 0; i < isInf.size(); ++i) {
      behavior += behavior.empty() ? "" : "|";
      if (i == cid)
        behavior += "NONE";
      else if (isInf[i])
        behavior += "LATE";
      else
        behavior += "NOW";
    }
    MY_LOGD("clear clusters [%s]", behavior.c_str());
  }
}

////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////
RepeatingJudger::RepeatingJudger(const SkipMgr_Common& common)
    : mExtendRepeatingCount(0)
    , mInImgNums(0)
    , mOutImgNums(0)
    , mIsODTReadBack(false)
    , mOdtTotalFrames(0)
    , mOdtTotalRuns(0)
    , mOdtFrameCnt(0)
    , mIsCsmcsoValid(false)
    , mResetFrameCnt(0)
    , mIsRecord(false)
    , mCommon(common) {
  mForceNonRepeating =
    PPUtil::property_get_bool(KEY_P2SKIP_NO_REPEAT, 0);
}

NRHint RepeatingJudger::operator()(const IO& io) {
  if (mCommon.mMode == SKIP_MODE::STOP) {
    return NRHint::NR;
  }

  NRHint res = NRHint::R;
  std::string log;
  auto& setting = io.mFrameSetting;

  auto addLog = [&, first = true](const char* str) mutable -> void {
    if (mCommon.mDebugLevel && str) {
      if (first)
        first = false;
      else
        log += ", ";
      log += str;
    }
  };
  auto checkFS = [&](auto&& member, const char* str) -> void {
    if (!compare_and_assign(setting.*member, mSetting.*member)) {
      res = NRHint::NR;
      addLog(str);
    }
  };
  auto checkPassData = [&](auto&& member, const char* str) -> void {
    auto& passData = setting.mPassData;
    if (passData &&
        !compare_and_assign((*passData).*member, mPassData.*member)) {
      res = NRHint::NR;
      addLog(str);
    }
  };
  auto checkIOImgNums = [&](const size_t ioSize,
                              size_t& storedSize,
                              const char* str) -> void {
    if (ioSize != storedSize) {
      storedSize = ioSize;
      res = NRHint::NR;
      addLog(str);
    }
  };

  // force non-repeating
  if (mForceNonRepeating) {
    res = NRHint::NR;
    addLog("force");
  }

  // is recording
  bool isRecord = setting.mRecordNo > 0;
  if (!compare_and_assign(isRecord, mIsRecord)) {
    res = NRHint::NR;
    addLog("recording");
  }

  // group sync
  GroupSyncState newGroupSyncState = GroupSyncState(setting.mGroupSync);
  if (!compare_and_assign(newGroupSyncState, mGroupSyncState)) {
    res = NRHint::NR;
    addLog("GroupSync");
  }

  // Group sync eis flush
  bool isEisFlush_Wait = setting.mGroupSync.mWait ?
                         setting.mGroupSync.mWait->isEisFlush() : false;
  bool isEisFlush_Notify = setting.mGroupSync.mNotify ?
                           setting.mGroupSync.mNotify->isEisFlush() : false;
  if (isEisFlush_Wait || isEisFlush_Notify) {
    res = NRHint::NR;
    addLog("GroupSync::EisFlush");
  }

  // check odt readback
  const auto& frameId = setting.mPassData->mLog.getLogMWFrameID();
  auto& odt = setting.mPassData->mStaticPassValue->mOdtUtil;
  bool isODTReadBack = odt->is_enable(frameId);
  if (!compare_and_assign(isODTReadBack, mIsODTReadBack)) {
    res = NRHint::NR;
    addLog("isODT");
    if (isODTReadBack == true) {
      mOdtTotalFrames = odt->get_cfg_count();
      mOdtTotalRuns = odt->get_repeat_count();
      MY_LOGD("Start ODT on MWFrame %d, ODT Frames=%zu, ODT Runs=%zu",
              frameId, mOdtTotalFrames, mOdtTotalRuns);
    }
  }

  // handle variation during ODT
  // There could be N odt frames with M ODT runs in verification procedure.
  // We need to set NR on the frame that is
  //   1. ODT ON/OFF
  //   2. first 2 ODT frames since buffer configuration is different from
  //      the 3rd frame
  //   3. start of each ODT runs
  mOdtFrameCnt = isODTReadBack ? ++mOdtFrameCnt : 0;
  if (isODTReadBack) {
    if (mOdtFrameCnt <= VAL_MAX_LOOP_FRAMES + 1) {
      res = NRHint::NR;
      addLog("ODT first 3 frames");
    }
    if (mOdtFrameCnt == mOdtTotalFrames) {
      addLog("ODT Run end");
      --mOdtTotalRuns;
      mOdtFrameCnt = 0;
    }
  }

  // MCNR need some N-2 LoopData. Thus, the first 3 frame should be NR
  if (setting.mResetTNR) mResetFrameCnt = 0;
  if (++mResetFrameCnt <= VAL_MAX_LOOP_FRAMES + 1) {
    res = NRHint::NR;
    addLog("reset first 3 frames");
  }

  // check CSMCSO is valid or not
  if (io.mLoopIn->mCSMCSO) {
    bool isCsmcsoValid = io.mLoopIn->mCSMCSO->isBufValid();
    if (!compare_and_assign(isCsmcsoValid, mIsCsmcsoValid)) {
      res = NRHint::NR;
      addLog("CSMCSO");
    }
  }

  // check PIMG4OCROP - from loop cropUnion
  if (!compare_and_assign(io.mLoopIn->mCropUnion, mLoopCropUnion)) {
    res = NRHint::NR;
    addLog("LoopCropUnion");
  }

  // check number of in/out images that may exists dynamically.
  size_t inImgNums = !!io.mIn.mP1_F1 + !!io.mIn.mP1_ME;
  checkIOImgNums(inImgNums, mInImgNums, "DynInImg");

  IO_OutData_Status newOutDataStatus(io.mOut);
  if (!compare_and_assign(newOutDataStatus, mOutDataStatus)) {
    res = NRHint::NR;
    addLog("DynOutImg");
  }

  // check FrameSetting
  checkFS(&FrameSetting::mSensorID, "mSensorID");
  checkFS(&FrameSetting::mResetTNR, "mResetTNR");
  checkFS(&FrameSetting::mTNROff, "mTNROff");
  checkFS(&FrameSetting::mResetTNC, "mResetTNC");
  checkFS(&FrameSetting::mLowPowerSwitch, "mLowPowerSwitch");
  checkFS(&FrameSetting::mAllowZoomIMG3O, "mAllowZoomIMG3O");
  checkFS(&FrameSetting::mAIColorEnable, "mAIColorEnable");
  checkFS(&FrameSetting::mAISegMapValid, "mAISegMapValid");
  checkFS(&FrameSetting::mSensorCrop, "mSensorCrop");
  checkFS(&FrameSetting::mSkipTncso, "mSkipTncso");

  // check PassData
  checkPassData(&PassValue::mZoomROI, "mZoomROI");
  checkPassData(&PassValue::mSensorSize, "mSensorSize");
  checkPassData(&PassValue::mF1DipZoomROI, "mF1DipZoomROI");
  checkPassData(&PassValue::mF0DipZoomROI, "mF0DipZoomROI");

  // modify to non-repeating - synchronize cluster
  if (res != NRHint::R) {
    mExtendRepeatingCount = mCommon.mClusterNums - 1;
  } else {
    if (mExtendRepeatingCount) {
      mExtendRepeatingCount--;
      res = NRHint::ENR;
      addLog("extend repeating");
    }
  }

  auto frameID = setting.mPassData->mLog.getLogFrameID();
  MY_LOGD_IF(mCommon.mDebugLevel,
    "[FID=%u] NRHint = %s [%s]",
    frameID, toName(res), log.c_str());

  return res;
}

RepeatingJudger::GroupSyncState::GroupSyncState(const GroupSync& sync) {
  mWait = { sync.mWait ? true : false,
            sync.mWait ? sync.mWait->isBypass() : false,
            sync.mWait ? sync.mWait->isEisFlush() : false };
  mNotify = { sync.mNotify ? true : false,
              sync.mNotify ? sync.mNotify->isBypass() : false,
              sync.mNotify ? sync.mNotify->isEisFlush() : false };
}

RepeatingJudger::IO_OutData_Status::IO_OutData_Status(const IO_OutData& io_out)
    : mHas_Full(io_out.mFull)
    , mHas_IMG2O(io_out.mIMG2O)
    , mHas_IMG3O(io_out.mIMG3O)
    , mHas_MMAPO(io_out.mMMAPO)
    , mHas_CONFO(io_out.mCONFO)
    , mSize_Out(io_out.mOut.size())
    , mIMG2OCrop(io_out.mIMG2O ? io_out.mIMG2O->getCrop() : MRectF())
    , mIMG3OCrop(io_out.mIMG3O ? io_out.mIMG3O->getCrop() : MRectF())
    , mTrans_Full(mHas_Full ? io_out.mFull->getTransform() : 0)
    , mTrans_IMG2O(mHas_IMG2O ? io_out.mIMG2O->getTransform() : 0)
    , mTrans_IMG3O(mHas_IMG3O ? io_out.mIMG3O->getTransform() : 0)
    , mTrans_MMAPO(mHas_MMAPO ? io_out.mMMAPO->getTransform() : 0)
    , mTrans_CONFO(mHas_CONFO ? io_out.mCONFO->getTransform() : 0) {
      for (auto& img : io_out.mOut) {
        mOutCrop.emplace_back(img ? img->getCrop() : MRectF());
        mTrans_Out.emplace_back(img ? img->getTransform() : 0);
      }
    }
}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
