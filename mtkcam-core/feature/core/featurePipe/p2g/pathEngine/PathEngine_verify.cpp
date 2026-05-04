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

// BEGIN VERIFIED HEADER
#include <p2g/pathEngine/PathEngine.h>
#include <p2g/pathEngine/PathEngine_enumerate.h>
#include <algorithm>
#include <list>
#include <set>
#include <string>
#include <vector>
// END VERIFIED HEADER

// !! DO NOT ADD OTHER HEADERS

#ifdef _LOCAL_HOST_UT_
// #include "test/UT_LogUtil.h"
#else  // _LOCAL_HOST_UT_
#include "../DebugControl.h"
#define PIPE_CLASS_TAG "P2G_PathEngine"
#define PIPE_TRACE TRACE_P2G_PATH_ENGINE_VERIFY
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);
#endif  // _LOCAL_HOST_UT_

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

using Hide::toKey;
using Usage = PathEngine::Usage;
using Board = PathEngine::Board;
using Config = PathEngine::Config;
using Hide::getGroupFenceWait;
using Hide::getGroupFenceNotify;

struct DataKey {
  size_t mKeys;
  PortParams mPortParam;
  DataKey(size_t key, PortParams portParam):
    mKeys(key), mPortParam(portParam) {}

  bool operator==(const DataKey &rhs) const {
    return (mKeys == rhs.mKeys);
  }

  bool operator<(const DataKey &rhs) const {
    return (mKeys < rhs.mKeys);
  }
};

struct DataKeys {
  std::set<DataKey> mImgKeys;
  std::set<DataKey> mMetaKeys;

  std::set<DataKey>::iterator findImgKeys(const DataKey &inKey) const {
    return mImgKeys.find(inKey);
  }
  std::set<DataKey>::iterator findMetaKeys(const DataKey &inKey) const {
    return mMetaKeys.find(inKey);
  }

  bool isImgKeysFind(const DataKey &inKey) const {
    return (findImgKeys(inKey) != mImgKeys.end());
  }

  bool isMetaKeysFind(const DataKey &inKey) const {
    return (findMetaKeys(inKey) != mMetaKeys.end());
  }
};

class AddKeys {
 public:
  inline void operator()(const LazyImg& img, const PortParams& params);
  inline void operator()(const IMetadataPtr& meta, const PortParams& params);
  inline DataKeys getKeys();

 private:
  DataKeys mKeys;
};

inline void AddKeys::operator()(const LazyImg& img, const PortParams& params) {
  if (img) {
    size_t key = toKey(img);
    mKeys.mImgKeys.insert(DataKey(key, params));
  }
}

inline void AddKeys::operator()(const IMetadataPtr& meta,
                                const PortParams& params) {
  if (meta) {
    size_t key = toKey(meta);
    mKeys.mMetaKeys.insert(DataKey(key, params));
  }
}

inline DataKeys AddKeys::getKeys() {
  return mKeys;
}

class CheckDepend {
 public:
  explicit CheckDepend(const DataKeys& keys) : mKeys(keys) {}
  void operator()(const LazyImg& img, const PortParams& params);
  void operator()(const IMetadataPtr& meta, const PortParams& params);
  void updateKeys(const DataKeys& keys);
  bool getResult();

 private:
  DataKeys mKeys;
  bool mResult = true;
};

void CheckDepend::operator()(const LazyImg& img, const PortParams& params) {
  if (img) {
    size_t key = toKey(img);
    if (key && !mKeys.isImgKeysFind(DataKey(key, params) )) {
      MY_LOGW("missing dependency for [%s][%s]", toName(params.mStage),
              toName(params.mPort));
      mResult = false;
    }
  }
}

void CheckDepend::operator()(const IMetadataPtr& meta,
                             const PortParams& params) {
  if (meta) {
    size_t key = toKey(meta);
    if (key && !mKeys.isMetaKeysFind(DataKey(key, params))) {
      MY_LOGW("missing dependency for [%s][%s]", toName(params.mStage),
              toName(params.mPort));
      mResult = false;
    }
  }
}

void CheckDepend::updateKeys(const DataKeys& keys) {
  mKeys = keys;
}

bool CheckDepend::getResult() {
  return mResult;
}

class CheckDiff {
 public:
  explicit CheckDiff(const DataKeys& keys) : mKeys(keys) {}
  void operator()(const LazyImg& img, const PortParams& params);
  void operator()(const IMetadataPtr& meta, const PortParams& params);
  bool getResult();

 private:
  DataKeys mKeys;
  bool mResult = true;
};

void CheckDiff::operator()(const LazyImg& img, const PortParams& params) {
  if (img) {
    size_t key = toKey(img);
    bool isInplace = (params.mAttr & ATTR_INPLACE);
    if (key && !isInplace) {
      auto findIt = mKeys.findImgKeys(DataKey(key, params));
      if (findIt != mKeys.mImgKeys.end()) {
        MY_LOGW("peu has same data [@%p] for [%s][%s] and [%s][%s]", img.get(),
                toName(params.mStage), toName(params.mPort),
                toName(findIt->mPortParam.mStage),
                toName(findIt->mPortParam.mPort));
        mResult = false;
      }
    }
  }
}

void CheckDiff::operator()(const IMetadataPtr& meta, const PortParams& params) {
  if (meta) {
    size_t key = toKey(meta);
    if (key) {
      auto findIt = mKeys.findMetaKeys(DataKey(key, params));
      if (findIt != mKeys.mMetaKeys.end()) {
        MY_LOGW("peu has same meta [@%p] for [%s][%s] and [%s][%s]", meta,
                toName(params.mStage), toName(params.mPort),
                toName(findIt->mPortParam.mStage),
                toName(findIt->mPortParam.mPort));
        mResult = false;
      }
    }
  }
}

bool CheckDiff::getResult() {
  return mResult;
}

class CheckSize {
 public:
  void operator()(const LazyImg& img, const PortParams& params);
  void operator()(const IMetadataPtr& meta, const PortParams& params);
  bool needCheckSize(PEU_DATA_TYPE imgName);
  bool getResult();

 private:
  bool mResult = true;
};

void CheckSize::operator()(const LazyImg& img, const PortParams& params) {
  if (img.get() && needCheckSize(params.mType)) {
    if (!Hide::getImgSize(img)) {
      MY_LOGW("peu Img [%s][%s] size is 0", toName(params.mStage),
              toName(params.mPort));
      mResult = false;
    }
  }
}

void CheckSize::operator()(const IMetadataPtr& meta, const PortParams& params) {
  (void)meta;
  (void)params;
  // No need check meta size
}

bool CheckSize::needCheckSize(PEU_DATA_TYPE type) {
  switch (type) {
    case PEU_DATA_TYPE::IMG_IMG:
      return true;
    case PEU_DATA_TYPE::UNKNOWN:
    case PEU_DATA_TYPE::META:
    case PEU_DATA_TYPE::IMG_STT:
    case PEU_DATA_TYPE::IMG_TUN:
    case PEU_DATA_TYPE::IMG_SYS:
    default:
      return false;
  }
}

bool CheckSize::getResult() {
  return mResult;
}

template <typename T>
bool check_count(const T& array, int expect, const char* name) {
  bool ret = true;
  int valid = 0;
  for (const auto& data : array) {
    if (data)
      ++valid;
  }
  if (valid != expect) {
    MY_LOGW("%s: validCount(%d) != expectCount(%d)", name, valid, expect);
    ret = false;
  }
  return ret;
}

bool check_board_valid_data(
  const IO& io,
  const Board& bb,
  const Usage& usage,
  const Config& config
  ) {
  bool ret = true;
  int useIDI = usage.mTNRLayer != usage.mLayer && !bb.mTNROff &&
               usage.mIDILayer > 0;
  int layer = usage.mLayer;
  // CurDS need additional yuvo for IDI removeal case
  int numDipImgi = usage.mLayer + (useIDI ? 0 : 1);
  int numCleanTrawOut = 3;
  int numTrawRun = ((layer - 2) + numCleanTrawOut - 1) / numCleanTrawOut;
  int numLTrawRun = 0;
  for (int i = 0; i < layer - useIDI; ++i) {
    if (usage.mMEConfSize > usage.mFnSizes[i])
      ++numLTrawRun;
  }
  int numImg3o = io.mOut.mIMG3O ? layer-useIDI : layer-useIDI-1;

  struct Table {
    const MCNR::MCNR_ARRAY<BPSrcImg>& array;
    int expect;
    const char* name;
  } table[] = {
    { bb.mLOOP_TNR_WO_FN,       layer-useIDI,           "loop_tnr_wo_fn" },
    { bb.mDIP_IMGI_FN,          numDipImgi,             "dip_imgi_fn" },
    { bb.mDIP_VIPI_FN,          layer,                  "dip_vipi_fn" },
    { bb.mDIP_VBI_FN,           layer-useIDI-1,         "dip_vbi_fn" },
    { bb.mTNR_CI_FN,            layer-useIDI,           "tnr_ci_fn" },
    { bb.mTNR_WI_FN,            layer-useIDI,           "tnr_wi_fn" },
    { bb.mTNR_WO_FN,            layer-useIDI,           "tnr_wo_fn" },
    { bb.mTNR_MO_FN,            layer-useIDI-1,         "tnr_mo_fn" },
    { bb.mTNR_SO_FN,            (useIDI) ? layer : 0,   "tnr_so_fn" },
    { bb.mDIP_IMG3O_FN,         numImg3o,               "dip_img3o_fn" },
    { bb.mTR_DS_CURR_TUN_FN,    numTrawRun,             "tr_ds_curr_tun_fn" },
    { bb.mLTR_DS_PREV_TUN_FN,   numTrawRun,             "ltr_ds_prev_tun_fn" },
    { bb.mLTR_CONF_TUN_FN,      0,                      "ltr_conf_tun_fn" },
    { bb.mDIP_TUN_FN,           layer,                  "dip_tun_fn" },
  };
  for (const Table& t : table) {
    ret = check_count(t.array, t.expect, t.name) && ret;
  }

  const int numMMaps =
    (usage.mIsEarlyEnque && !config.mMCNRPlat.mHasHWMVP) ? 1 : 4;
  ret = check_count(bb.mME_MMAPs, numMMaps, "me_mmaps") && ret;

  return ret;
}

bool check_dependency(const IO& io, const Path& path) {
  TRACE_FUNC_ENTER();
#pragma push_macro("ADD_HACK_KEY")
#define ADD_HACK_KEY(port)          \
      addKeys(port, PortParams())

  auto& staticPass = path.mFrameSetting.mPassData->mStaticPassValue;
  AddKeys addKeys;
  enumerateIOIn(addKeys, io.mIn);
  enumerateLoopIn(addKeys, io.mLoopIn);
  ADD_HACK_KEY(staticPass->mMmapDs1Zero);
  CheckDepend checkDepend(addKeys.getKeys());
  for (const PEU& peu : path.mPEUs) {
    enumerateSWIn(checkDepend, peu.mSWIn, peu.mStage, peu.mType, peu.mHwInfo);
    enumerateHWIn(checkDepend, peu.mHWIn, peu.mStage, peu.mType, peu.mHwInfo,
                  peu.mBatchIdx, staticPass->mMmapDs1Zero);
    enumerateWMPIn(checkDepend, peu.mWMPIn, peu.mStage, peu.mType, peu.mHwInfo);

    enumerateSWOut(addKeys, peu.mSWOut, peu.mStage, peu.mType, peu.mHwInfo);
    enumerateHWOut(addKeys, peu.mHWOut, peu.mStage, peu.mType, peu.mHwInfo,
                            peu.mBatchIdx);
    enumerateWMPOut(addKeys, peu.mWMPOut, peu.mStage, peu.mType, peu.mHwInfo);
    enumerateSYSOut(addKeys, peu.mSYSOut, peu.mStage, peu.mType);
    checkDepend.updateKeys(addKeys.getKeys());
  }
  enumerateLoopOut(checkDepend, io.mLoopOut);
  enumerateIOOut(checkDepend, io.mOut);

#pragma pop_macro("ADD_HACK_KEY")

  TRACE_FUNC_EXIT();
  return checkDepend.getResult();
}

bool check_different(const IO& io, const Path& path) {
  TRACE_FUNC_ENTER();
  (void)io;
  auto& staticPass = path.mFrameSetting.mPassData->mStaticPassValue;
  int ret = true;
  for (const PEU& peu : path.mPEUs) {
    AddKeys addKeys;
    enumerateSWOut(addKeys, peu.mSWOut, peu.mStage, peu.mType, peu.mHwInfo);
    enumerateHWOut(addKeys, peu.mHWOut, peu.mStage, peu.mType, peu.mHwInfo,
                            peu.mBatchIdx);
    enumerateWMPOut(addKeys, peu.mWMPOut, peu.mStage, peu.mType, peu.mHwInfo);
    enumerateSYSOut(addKeys, peu.mSYSOut, peu.mStage, peu.mType);
    CheckDiff checkDiff(addKeys.getKeys());
    enumerateSWIn(checkDiff, peu.mSWIn, peu.mStage, peu.mType, peu.mHwInfo);
    enumerateHWIn(checkDiff, peu.mHWIn, peu.mStage, peu.mType, peu.mHwInfo,
                  peu.mBatchIdx, staticPass->mMmapDs1Zero);
    enumerateWMPIn(checkDiff, peu.mWMPIn, peu.mStage, peu.mType, peu.mHwInfo);
    ret = checkDiff.getResult() && ret;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool check_image_size(const IO& io, const Path& path) {
  TRACE_FUNC_ENTER();
  (void)io;
  auto& staticPass = path.mFrameSetting.mPassData->mStaticPassValue;
  CheckSize checkSize;
  for (const PEU& peu : path.mPEUs) {
    enumerateSWIn(checkSize, peu.mSWIn, peu.mStage, peu.mType, peu.mHwInfo);
    enumerateSWOut(checkSize, peu.mSWOut, peu.mStage, peu.mType, peu.mHwInfo);
    enumerateHWIn(checkSize, peu.mHWIn, peu.mStage, peu.mType, peu.mHwInfo,
                  peu.mBatchIdx, staticPass->mMmapDs1Zero);
    enumerateHWOut(checkSize, peu.mHWOut, peu.mStage, peu.mType, peu.mHwInfo,
                              peu.mBatchIdx);
    enumerateWMPIn(checkSize, peu.mWMPIn, peu.mStage, peu.mType, peu.mHwInfo);
    enumerateWMPOut(checkSize, peu.mWMPOut, peu.mStage, peu.mType, peu.mHwInfo);
    enumerateSYSOut(checkSize, peu.mSYSOut, peu.mStage, peu.mType);
  }
  TRACE_FUNC_EXIT();
  return checkSize.getResult();
}

bool checkTrBasicPort(const PEU& peu) {
  bool ret = ((peu.mHWIn.mIMGI ||
               peu.mHWIn.mWPEI) &&
              (peu.mHWOut.mTR_YUV1O ||
               peu.mHWOut.mTR_YUV2O ||
               peu.mHWOut.mTR_YUV3O ||
               peu.mHWOut.mTR_YUV4O ||
               peu.mHWOut.mTR_YUV5O ||
               peu.mHWOut.mTR_MEO));
  MY_LOGW_IF(!ret, "[%s][%s] basic port check fail!",
                   toName(peu.mStage), toName(peu.mType));
  return ret;
}

bool checkLtrBasicPort(const PEU& peu) {
  bool ret = ((peu.mHWIn.mIMGI ||
               peu.mHWIn.mWPEI) &&
              (peu.mHWOut.mTR_YUV2O ||
               peu.mHWOut.mTR_YUV3O ||
               peu.mHWOut.mTR_YUV4O ||
               peu.mHWOut.mTR_YUV5O ||
               peu.mHWOut.mTR_MEO));
  MY_LOGW_IF(!ret, "[%s][%s] basic port check fail!",
                   toName(peu.mStage), toName(peu.mType));
  return ret;
}

bool checkXtrBasicPort(const PEU& peu) {
  bool ret = ((peu.mHWIn.mIMGI ||
               peu.mHWIn.mWPEI) &&
              (peu.mHWOut.mTR_YUV1O ||
               peu.mHWOut.mTR_YUV2O ||
               peu.mHWOut.mTR_MEO));
  MY_LOGW_IF(!ret, "[%s][%s] basic port check fail!",
                   toName(peu.mStage), toName(peu.mType));
  return ret;
}

bool checkDsBasicPort(const PEU& peu) {
  switch (peu.mHwInfo.mTRInfo.mType) {
    case MCNR::TRType::TR:   return checkTrBasicPort(peu);
    case MCNR::TRType::LTR:  return checkLtrBasicPort(peu);
    case MCNR::TRType::XTR:  return checkXtrBasicPort(peu);
    default: return false;
  }
}

bool checkDipBasicPort(const PEU& peu) {
  bool ret = ((peu.mHWIn.mIMGI ||
               peu.mHWIn.mWPEI) &&
               peu.mHWIn.mTuning &&
              (peu.mHWOut.mIMG2O ||
               peu.mHWOut.mIMG3O ||
               peu.mHWOut.mIMG4O ||
               peu.mHWOut.mWDMAO ||
               peu.mHWOut.mWROTO));
  MY_LOGW_IF(!ret, "[%s][%s] basic port check fail!",
                   toName(peu.mStage), toName(peu.mType));
  return ret;
}

bool checkWpeBasicPort(const PEU& peu) {
  bool ret = ((peu.mHWIn.mWPEI ||
               peu.mHWIn.mVECI) &&
               peu.mHWOut.mWPEO);
  MY_LOGW_IF(!ret, "[%s][%s] basic port check fail!",
                   toName(peu.mStage), toName(peu.mType));
  return ret;
}

bool checkBasicPort(const PEU& peu) {
#define CASE_TYPE(type, ret) case PEU_Type::type:  return ret
  switch (peu.mType) {
    CASE_TYPE(HW_DS,       checkDsBasicPort(peu));
    CASE_TYPE(HW_DIP,      checkDipBasicPort(peu));
    CASE_TYPE(HW_WPE,      checkWpeBasicPort(peu));
    CASE_TYPE(HW_ME,       true);
    CASE_TYPE(HW_MM,       true);
    CASE_TYPE(SW_DS,       true);
    CASE_TYPE(SW_DIP,      true);
    CASE_TYPE(SW_ME,       true);
    CASE_TYPE(SW_ME_GYRO,  true);
    CASE_TYPE(SW_ME_FWMVP, true);
    CASE_TYPE(SW_WMR,      true);
    default:  return       true;
  }
#undef CASE_TYPE
}

bool check_basic_port(const IO& io, const Path& path) {
  TRACE_FUNC_ENTER();
  (void)io;
  int ret = true;
  for (const PEU& peu : path.mPEUs) {
    ret = checkBasicPort(peu) && ret;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

void print(const std::vector<LazyHwFence>& fenceTable) {
  std::string log = "FenceTable:";
  for (const auto& fence : fenceTable) {
    log = log + " " + fence->getLog() + ",";
  }
  MY_LOGD("%s", log.c_str());
}

bool findRemove(std::vector<LazyHwFence>& fenceTable, LazyHwFence fence) {
  auto it = std::find(fenceTable.begin(), fenceTable.end(), fence);
  if (it == fenceTable.end()) {
    MY_LOGD("WaitFence%s hasn't appeared in PEU NotifyFences",
            fence->getLog().c_str());
    print(fenceTable);
    return false;
  } else {
    fenceTable.erase(it);
    print(fenceTable);
    return true;
  }
}

bool isGroupFence(LazyHwFence fence, const LazyGFence& gpFence) {
  if (gpFence &&
     (fence == gpFence->mDIP_F1_A_TO_DIP_FIRST_B ||
      fence == gpFence->mDIP_F1_B_TO_DIP_F0_A ||
      fence == gpFence->mDIP_F0_A_TO_DIP_F0_B ||
      fence == gpFence->mDIP_F0_B_TO_NEXT_DIP_FIRST_A)) {
    MY_LOGD("fence%s is group fence", fence->getLog().c_str());
    return true;
  } else {
    return false;
  }
}

bool isGroupFence(LazyHwFence fence, const GroupSync& gpSync) {
  LazyGFence gpFenceW = getGroupFenceWait(gpSync);
  LazyGFence gpFenceN = getGroupFenceNotify(gpSync);
  return isGroupFence(fence, gpFenceW) || isGroupFence(fence, gpFenceN);
}

bool check_hw_fence(const IO& io, const Path& path) {
  TRACE_FUNC_ENTER();
  bool ret = true;

  std::vector<LazyHwFence> fenceTable;

  if (io.mLoopIn) {
    LazyHwFence loopME = io.mLoopIn->mFence.mME_M1_TO_NEXT_ME_M0;
    LazyHwFence loopDipF1_PrvDS = io.mLoopIn->mFence.mDIP_F1_TO_NEXT_PRV_DS_F1;
    LazyHwFence loopDipF1_1stWT = io.mLoopIn->mFence.mDIP_F1_TO_NEXT_WT_FIRST;
    LazyHwFence loopDipF1_pft = io.mLoopIn->mFence.mDIP_F1_TO_NEXT_PFT_ME_IN;
    LazyHwFence loopDipF0 = io.mLoopIn->mFence.mDIP_F0_TO_NEXT_WT_F0;
    if (loopME) fenceTable.push_back(loopME);
    if (loopDipF1_PrvDS) fenceTable.push_back(loopDipF1_PrvDS);
    if (loopDipF1_1stWT) fenceTable.push_back(loopDipF1_1stWT);
    if (loopDipF1_pft) fenceTable.push_back(loopDipF1_pft);
    if (loopDipF0) fenceTable.push_back(loopDipF0);
  }

  for (const PEU& peu : path.mPEUs) {
    for (size_t i = 0 ; i < peu.mNotifyFences.size() ; i++) {
      const LazyHwFence& notify = peu.mNotifyFences[i].get();
      fenceTable.push_back(notify);
    }
  }
  for (const PEU& peu : path.mPEUs) {
    for (size_t i = 0 ; i < peu.mWaitFences.size() ; i++) {
      const LazyHwFence& wait = peu.mWaitFences[i].get();
      if (!findRemove(fenceTable, wait) &&
          !isGroupFence(wait, io.mFrameSetting.mGroupSync)) {
        MY_LOGE("WaitFence%s hasn't appeared in FencesTable",
                wait->getLog().c_str());
        ret = false;
        print(fenceTable);
      }
    }
  }

  if (io.mLoopOut) {
    LazyHwFence loopME = io.mLoopOut->mFence.mME_M1_TO_NEXT_ME_M0;
    LazyHwFence loopDipF1_PrvDS = io.mLoopOut->mFence.mDIP_F1_TO_NEXT_PRV_DS_F1;
    LazyHwFence loopDipF1_1stWT = io.mLoopOut->mFence.mDIP_F1_TO_NEXT_WT_FIRST;
    LazyHwFence loopDipF1_pft = io.mLoopOut->mFence.mDIP_F1_TO_NEXT_PFT_ME_IN;
    LazyHwFence loopDipF0 = io.mLoopOut->mFence.mDIP_F0_TO_NEXT_WT_F0;
    if ((loopDipF1_PrvDS && !findRemove(fenceTable, loopDipF1_PrvDS)) ||
        (loopDipF1_1stWT && !findRemove(fenceTable, loopDipF1_1stWT)) ||
        (loopDipF1_pft && !findRemove(fenceTable, loopDipF1_pft)) ||
        (loopDipF0 && !findRemove(fenceTable, loopDipF0)) ||
        (loopME && !findRemove(fenceTable, loopME))) {
      MY_LOGE_IF(loopDipF1_PrvDS,
                 "LoopOut Fence %s hasn't appeared in PEU FencesTable",
                 loopDipF1_PrvDS->getLog().c_str());
      MY_LOGE_IF(loopDipF1_1stWT,
                 "LoopOut Fence %s hasn't appeared in PEU FencesTable",
                 loopDipF1_1stWT->getLog().c_str());
      MY_LOGE_IF(loopDipF0,
                 "LoopOut Fence %s hasn't appeared in PEU FencesTable",
                 loopDipF0->getLog().c_str());
      ret = false;
      print(fenceTable);
    }
  }

  if (!fenceTable.empty()) {
    for (const auto& fence : fenceTable) {
      if (!isGroupFence(fence, io.mFrameSetting.mGroupSync)) {
        ret = false;
        MY_LOGE("fenceTable not empty:");
        print(fenceTable);
      }
    }
  }

  TRACE_FUNC_EXIT();
  return ret;
}

bool check(bool& ret, bool condition, const char* item) {
  TRACE_FUNC_ENTER();
  MY_LOGW_IF(!condition, "%s check failed", item);
  ret = ret && condition;
  TRACE_FUNC_EXIT();
  return ret;
}

bool PathEngine::verify(const IO& io, const Board& bb) const {
  TRACE_FUNC_ENTER();
  (void)io;
  bool ret = true;
  check(ret, check_board_valid_data(io, bb, mUsage, mConfig), "valid data");
  TRACE_FUNC_EXIT();
  return ret;
}

bool PathEngine::verify(const IO& io, const Path& path) const {
  TRACE_FUNC_ENTER();
  bool ret = true;
  check(ret, check_dependency(io, path), "dependency");
  check(ret, check_different(io, path), "different");
  check(ret, check_image_size(io, path), "image size");
  check(ret, check_basic_port(io, path), "basic port data");
  check(ret, check_hw_fence(io, path), "hw fence");
  TRACE_FUNC_EXIT();
  return ret;
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
