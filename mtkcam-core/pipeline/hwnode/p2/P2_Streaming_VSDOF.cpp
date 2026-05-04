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
 * MediaTek Inc. (C) 2017. All rights reserved.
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

#include "P2_StreamingProcessor.h"

#include <memory>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/feature/stereo/StereoCamEnum.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"

#include "P2_DebugControl.h"
#define P2_CLASS_TAG Streaming_VSDOF
#define P2_TRACE TRACE_STREAMING_VSDOF
#include "P2_LogHeader.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_STR_PROC);

#define IF_NULL_RETURN_VALUE(input, ret) \
  if (input == NULL) {                   \
    MY_LOGE("NULL value!");              \
    return ret;                          \
  }

namespace P2 {

DepthMgr::DepthMgr() {
  TRACE_FUNC_ENTER();
  MY_LOGI("+");
  MY_LOGI("-");
  TRACE_FUNC_EXIT();
}

DepthMgr::SensorInCache::SensorInCache() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

void DepthMgr::SensorInCache::insert(const uint32_t sensorID,
                                     const Cache& imgs) {
  TRACE_FUNC_ENTER();
  auto search = mCacheMap.find(sensorID);
  if (search == mCacheMap.end()) {
    mCacheMap.emplace(std::make_pair(sensorID, imgs));
  }
  TRACE_FUNC_EXIT();
}

void DepthMgr::SensorInCache::erase(const uint32_t sensorID) {
  TRACE_FUNC_ENTER();
  auto search = mCacheMap.find(sensorID);
  if (search != mCacheMap.end()) {
    mCacheMap.erase(sensorID);
  }
  TRACE_FUNC_EXIT();
}

void DepthMgr::SensorInCache::print() const {
  TRACE_FUNC_ENTER();
  for (const auto& it : mCacheMap) {
    const uint32_t sensorID = it.first;
    const auto& cache = it.second;
    if (cache.mCurDepth.mBuf) {
      MY_LOGD("LifeCycle of main(%u) Cur Depth: %ld", sensorID,
              cache.mCurDepth.mBuf.use_count());
    }
    if (cache.mPreDepth.mBuf) {
      MY_LOGD("LifeCycle of main(%u) Pre Depth: %ld", sensorID,
              cache.mPreDepth.mBuf.use_count());
    }
    if (cache.mFE.mBuf) {
      MY_LOGD("LifeCycle of main(%u) FE: %ld",
               sensorID, cache.mFE.mBuf.use_count());
    }
    if (cache.mAIStream.mBuf) {
      MY_LOGD("LifeCycle of main(%u) AIStream: %ld", sensorID,
              cache.mAIStream.mBuf.use_count());
    }
  }
  TRACE_FUNC_EXIT();
}

void DepthMgr::SensorInCache::get(DepthMgr::Cache*& cache,
                                  const uint32_t sensorID) {
  TRACE_FUNC_ENTER();
  auto search = mCacheMap.find(sensorID);
  if (search != mCacheMap.end()) {
    cache = &search->second;
  } else {
    MY_LOGE("Cache of sensorID: %u not found", sensorID);
  }
  TRACE_FUNC_EXIT();
}

bool DepthMgr::SensorInCache::isValid() const {
  return !mCacheMap.empty();
}

DepthMgr::SensorInCache::~SensorInCache() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

DepthMgr::InputChecker::InputChecker(bool useFEInput) {
  TRACE_FUNC_ENTER();
  isUseFEInput = useFEInput;
  TRACE_FUNC_EXIT();
}

MBOOL DepthMgr::InputChecker::checkRequestImage(
  const std::shared_ptr<P2Request>& request,
  const uint32_t& sensorID) {
  bool valid = true;
  MBOOL bDepth = MTRUE;
  MBOOL bFE = MTRUE;
  MBOOL bAIStream = MTRUE;

  const char* sensorType = (sensorID == request->getSensorID()) ? "Master" :
                          (sensorID == request->getSlaveSensorID()) ? "Slave" :
                          nullptr;
  if (!sensorType) {
    MY_S_LOGE(request->mLog,
              "SensorID(%d) image buffers invalid",
              sensorID);
    return false;
  }
  bDepth = request->isValidImg(IN_DEPTH, sensorID);
  if (isUseFEInput) {
    bFE = request->isValidImg(IN_FE, sensorID) ? true :
          request->isValidImg(IN_RESIZED_R2, sensorID);
    bAIStream = request->isValidImg(IN_AI_STREAM, sensorID);
  } else {
    bFE = request->isValidImg(IN_RESIZED_R2, sensorID);
  }
  // need to add AITRack both pass case
  if (isUseFEInput) {
    if (!(bFE & bDepth & bAIStream)) {
      valid = false;
      MY_S_LOGE(request->mLog,
                "VSDOF NOT ALLOW Request UseFEInput[%d] %s sensorID(%d) "
                "ImgBuffer: FE(%d) Depth(%d) AIStream(%d)",
                isUseFEInput, sensorType, sensorID,
                bFE, bDepth, bAIStream);
    }
  } else {
    if (!(bFE & bDepth)) {
      valid = false;
      MY_S_LOGE(request->mLog,
                "VSDOF Request NOT fullPack UseFEInput[%d] %s sensorID(%d) "
                "ImgBuffer: FE(%d) Depth(%d)",
                isUseFEInput, sensorType, sensorID,
                bFE, bDepth);
    }
  }
  return valid;
}

MBOOL DepthMgr::InputChecker::checkRequestMeta(
  const std::shared_ptr<P2Request>& request,
  const uint32_t& sensorID) {
  bool valid = true;
  MBOOL bApp = MTRUE;
  MBOOL bP1App = MTRUE;
  MBOOL bHal1 = MTRUE;
  MBOOL bHal2 = MTRUE;

  if (sensorID == request->getSensorID()) {
    bApp = request->isValidMeta(IN_APP, sensorID);
    bP1App = request->isValidMeta(IN_P1_APP, sensorID);
    bHal1 = request->isValidMeta(IN_P1_HAL, sensorID);

    if (!(bApp & bP1App & bHal1)) {
      valid = false;
      MY_S_LOGE(request->mLog,
                "VSDOF NOT ALLOW Request. Master sensorID(%d) "
                "Metadata: App(%d) bP1App(%d) Hal1(%d)",
                sensorID,
                bApp, bP1App, bHal1);
    }
  } else if (sensorID == request->getSlaveSensorID()) {
    bHal2 = request->isValidMeta(IN_P1_HAL, sensorID);

    if (!bHal2) {
      valid = false;
      MY_S_LOGE(request->mLog,
                "VSDOF NOT ALLOW Request. Slave sensorID(%d) "
                "Metadata: Hal2(%d)",
                sensorID,
                bHal2);
    }
  } else {
    valid = false;
    MY_S_LOGE(request->mLog,
              "SensorID(%d) meta buffers invalid",
              sensorID);
  }
  return valid;
}

DepthMgr::InputChecker::~InputChecker() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

bool DepthMgr::isReleased(const int32_t MWFrameNo) {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> _l(mLock);
  bool ret = false;
  auto sensorInCacheIt = mSensorInCacheMap.find(MWFrameNo);
  if (sensorInCacheIt == mSensorInCacheMap.end()) {
    ret = true;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

void DepthMgr::push(const int32_t MWFrameNo, const SensorInCache& cache) {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> _l(mLock);
  mSensorInCacheMap.emplace(std::make_pair(MWFrameNo, cache));
  TRACE_FUNC_EXIT();
}

void DepthMgr::pop(const int32_t MWFrameNo) {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> _l(mLock);
  auto search = mSensorInCacheMap.find(MWFrameNo);
  if (search != mSensorInCacheMap.end()) {
    search = mSensorInCacheMap.erase(search);
  } else {
    MY_LOGE("Error, key(%d) doesn't exist!! CHECK SW FLOW!!", MWFrameNo);
  }
  TRACE_FUNC_EXIT();
}

void DepthMgr::release(const int32_t MWFrameNo, const uint32_t sensorID,
                       const BufferType& bufferType) {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> _l(mLock);
  auto sensorInCacheIt = mSensorInCacheMap.find(MWFrameNo);
  if (sensorInCacheIt != mSensorInCacheMap.end()) {
    auto& sensorInCache = sensorInCacheIt->second;
    Cache* cache = nullptr;
    sensorInCache.get(cache, sensorID);
    if (cache != nullptr) {
      if (bufferType == DepthMgr::DEPTH) {
        cache->mCurDepth.clear();
        cache->mPreDepth.clear();
      } else if (bufferType == DepthMgr::FE) {
        cache->mFE.clear();
      } else if (bufferType == DepthMgr::AI_STREAM) {
        cache->mAIStream.clear();
      }
      // inValid means empty buffers
      if (!cache->isValid()) {
        sensorInCache.erase(sensorID);
        if (!sensorInCache.isValid()) {
          mSensorInCacheMap.erase(MWFrameNo);
        }
      }
    }
  } else {
    MY_LOGE("Error, key(%d) doesn't exist!! CHECK SW FLOW!!", MWFrameNo);
  }
  TRACE_FUNC_EXIT();
}

void DepthMgr::clear() {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> _l(mLock);
  mSensorInCacheMap.clear();
  mPreDepth.clear();
  TRACE_FUNC_EXIT();
}

void DepthMgr::lifeCycleCheck() {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> _l(mLock);
  if (!mSensorInCacheMap.empty()) {
    MY_LOGD("SensorInCacheMap size:%zu", mSensorInCacheMap.size());
    auto it = mSensorInCacheMap.begin();
    for (; it != mSensorInCacheMap.end(); it++) {
      MY_LOGD("Key:%d", it->first);
      it->second.print();
    }
  }
  TRACE_FUNC_EXIT();
}

DepthMgr::~DepthMgr() {
  TRACE_FUNC_ENTER();
  MY_LOGI("+");
  MY_LOGI("-");
  TRACE_FUNC_EXIT();
}

bool StreamingProcessor::prepareDepth(const std::shared_ptr<Payload>& payload) {
  TRACE_FUNC_ENTER();
  bool ret = true;
  if (isMtkDepth() || isMtkVSDoF()) {
    // make depth manager own hal buffers
    DepthMgr::SensorInCache sensorInCache;
    auto& reqPack = payload->mRequestPack;
    for (auto& it : reqPack->mSensorIns) {
      P2Util::SensorIn& in = it.second;
      DepthMgr::Cache cache;
      if (in.mDepth.valid()) {
        cache.mCurDepth = in.mDepth;
        if (it.first == reqPack->mMasterID) {
          cache.mPreDepth = mDepthMgr->mPreDepth;
          in.mPreDepth = cache.mPreDepth;
          mDepthMgr->mPreDepth = cache.mCurDepth;
        }
      }
      if (in.mFE.valid()) {
        cache.mFE = in.mFE;
      }
      if (cache.isValid()) {
        sensorInCache.insert(it.first, cache);
      }
    }
    if (sensorInCache.isValid()) {
      const auto key = payload->mRequestPack->mP2Pack.getFrameData().mMWFrameNo;
      mDepthMgr->push(key, sensorInCache);
      // make payload own depth manager
      FeaturePipeParam* const sFPP = payload->getMainFeaturePipeParam();
      if (sFPP != nullptr) {
        sFPP->setVar<std::shared_ptr<DepthMgr> >(SFP_VAR::DEPTH_MANAGER,
                                                 mDepthMgr);
      } else {
        ret = false;
        MY_LOGE("Error, getMainFeaturePipeParam return null !!");
      }
    }
  }
  TRACE_FUNC_EXIT();
  return ret;
}

StreamingProcessor::ReqAction StreamingProcessor::isRequestValid_VSDOF(
    const std::shared_ptr<P2Request>& request) const {
  MBOOL valid = MTRUE;
  MBOOL bMasterImageValid = MTRUE;
  MBOOL bMasterMetaValid = MTRUE;
  MBOOL bSlaveImageValid = MTRUE;
  MBOOL bSlaveMetaValid = MTRUE;
  const size_t kSensorNumVSDoF = 2;
  const ILog& log = request->mLog;
  TRACE_S_FUNC_ENTER(log);
  // TODO(MTK): query from STEREOPlatform
  const bool VSDoFNeedFEAITrack = false;
  if (!request->isPhysic() && (isMtkDepth() || isMtkVSDoF())) {
    const std::vector<MUINT32>& vIDs = mP2Info.getConfigInfo().mAllSensorID;
    if (vIDs.size() < kSensorNumVSDoF) {
      MY_S_LOGE(log, "VSDOF NOT ALLOW sensor number < %zu!!", kSensorNumVSDoF);
      valid = MFALSE;
    } else {
      enum CameraIdentity { MAINCAM = 0, SUBCAM = 1 };
      DepthMgr::InputChecker checker(VSDoFNeedFEAITrack);
      bMasterImageValid = checker.checkRequestImage(request, vIDs.at(MAINCAM));
      bMasterMetaValid = checker.checkRequestMeta(request, vIDs.at(MAINCAM));
      bSlaveImageValid = checker.checkRequestImage(request, vIDs.at(SUBCAM));
      bSlaveMetaValid = checker.checkRequestMeta(request, vIDs.at(SUBCAM));
      valid = bMasterImageValid & bMasterMetaValid &
              bSlaveImageValid & bSlaveMetaValid;
    }
  }
  TRACE_S_FUNC_EXIT(log);
  return (!valid && VSDoFNeedFEAITrack) ? ReqAction::REQ_ACT_DROP_ALL :
          ReqAction::REQ_ACT_KEEP;
}

MBOOL StreamingProcessor::prepareStereoMessage(
    const std::shared_ptr<P2RequestPack>& reqPack,
    const ILog& log) {
  TRACE_FUNC_ENTER();
  bool ret = true;
  if (isMtkVSDoF() || isPure3rdVSDoF()) {
    TRACE_S_FUNC_ENTER(log);
    const int startShowWarningCount = 30;
    if (log.getLogFrameID() < startShowWarningCount) {
      return true;
    }
    enum CameraIdentity { MAINCAM = 0, SUBCAM = 1 };
    const std::vector<MUINT32>& vIDs = mP2Info.getConfigInfo().mAllSensorID;
    MINT32 mainSensorIdx = vIDs.at(MAINCAM);
    MINT32 subSensorIdx = vIDs.at(SUBCAM);
    std::shared_ptr<mtk::hal3a::IHal3AAssist> mainHal3A =
        mHal3AMap.at(mainSensorIdx);
    std::shared_ptr<mtk::hal3a::IHal3AAssist> subHal3A =
        mHal3AMap.at(subSensorIdx);
    IF_NULL_RETURN_VALUE(mainHal3A.get(), MFALSE);
    IF_NULL_RETURN_VALUE(subHal3A.get(), MFALSE);
    mtk::hal3a::mtk_hal3a_info main3ALastest, sub3ALastest;
    if (mainHal3A->get3AInfo(&main3ALastest)) {
      MY_LOGE("getMain3AInfo failed!");
      return MFALSE;
    }
    if (subHal3A->get3AInfo(&sub3ALastest)) {
      MY_LOGE("getMain3AInfo failed!");
      return MFALSE;
    }
    mtk::hal3a::mtk_hal3a_ae_info& mainAEInfo = main3ALastest.ae_info;
    mtk::hal3a::mtk_hal3a_ae_info& subAEInfo = sub3ALastest.ae_info;
    mtk::hal3a::mtk_hal3a_af_info& mainAFInfo = main3ALastest.af_info;

    MINT32 lvMaster, lvSlave;
    MINT32 fdMasterNow, fdMasterMax, fdMasterMin;
    lvMaster = mainAEInfo.real_light_value_x10;
    lvSlave = subAEInfo.real_light_value_x10;
    fdMasterNow = mainAFInfo.ref_cur_dac;
    fdMasterMax = mainAFInfo.ref_dac_max;
    fdMasterMin = mainAFInfo.ref_dac_min;

    MINT32 iWarningMsg = 0;
    // iWarningMsg |= CUST_LENS_COVER_COUNT(lvMaster, lvSlave);
    iWarningMsg |= ((fmax(lvMaster, lvSlave) < 10) ? 0x2 : 0);
    if (fdMasterNow > (fdMasterMax - (fdMasterMax - fdMasterMin) / 5)) {
      iWarningMsg |= 0x4;
    }
    std::shared_ptr<P2Meta> appOut = reqPack->mOutMetas[OUT_APP];
    if (isValid(appOut)) {
      appOut->trySet<MINT32>(MTK_STEREO_FEATURE_WARNING, iWarningMsg);
    }
  }
  TRACE_FUNC_EXIT();
  return ret;
}
}  // namespace P2
