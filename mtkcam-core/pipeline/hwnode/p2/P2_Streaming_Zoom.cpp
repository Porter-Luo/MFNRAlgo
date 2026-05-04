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
#include <unordered_map>

#include "mtkcam-interfaces/feature/stereo/StereoCamEnum.h"
#include "mtkcam-core/thirdparty/core/PreviewQualityChecker.h"

#include "P2_DebugControl.h"
#define P2_CLASS_TAG Streaming_Zoom
#define P2_TRACE TRACE_STREAMING_ZOOM
#include "P2_LogHeader.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_STR_PROC);

namespace P2 {

SatMgr::SatMgr() {
  TRACE_FUNC_ENTER();
  MY_LOGI("+");
  MY_LOGI("-");
  TRACE_FUNC_EXIT();
}

SatMgr::~SatMgr() {
  TRACE_FUNC_ENTER();
  MY_LOGI("+");
  MY_LOGI("-");
  TRACE_FUNC_EXIT();
}

void SatMgr::SensorInCache::insert(const uint32_t sensorID,
                                   const Cache& imgs) {
  TRACE_FUNC_ENTER();
  auto search = mCacheMap.find(sensorID);
  if (search == mCacheMap.end()) {
    mCacheMap.emplace(std::make_pair(sensorID, imgs));
  }
  TRACE_FUNC_EXIT();
}

void SatMgr::SensorInCache::print() const {
  TRACE_FUNC_ENTER();
  for (const auto& it : mCacheMap) {
    const uint32_t sensorID = it.first;
    const auto& cache = it.second;
    if (cache.mFE.mBuf) {
      MY_LOGD("LifeCycle of main(%u) FE: %ld", sensorID,
               cache.mFE.mBuf.use_count());
    }
  }
  TRACE_FUNC_EXIT();
}

bool SatMgr::SensorInCache::isValid() const {
  return !mCacheMap.empty();
}

void SatMgr::push(const int32_t MWFrameNo, const SensorInCache& cache) {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> _l(mLock);
  mSensorInCacheMap.emplace(std::make_pair(MWFrameNo, cache));
  TRACE_FUNC_EXIT();
}

void SatMgr::pop(const int32_t MWFrameNo) {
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

void SatMgr::clear() {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> _l(mLock);
  mSensorInCacheMap.clear();
  TRACE_FUNC_EXIT();
}

void SatMgr::lifeCycleCheck() {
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

bool StreamingProcessor::prepareSat(const std::shared_ptr<Payload>& payload) {
  TRACE_FUNC_ENTER();
  bool ret = true;
  if (isMtkSat()) {
    // make sat manager own hal buffers
    SatMgr::SensorInCache sensorInCache;
    auto& reqPack = payload->mRequestPack;
    for (auto& it : reqPack->mSensorIns) {
      P2Util::SensorIn& in = it.second;
      SatMgr::Cache cache;
      if (in.mFE.valid()) {
        cache.mFE = in.mFE;
      }
      if (cache.isValid()) {
        sensorInCache.insert(it.first, cache);
      }
    }
    if (sensorInCache.isValid()) {
      const auto key = payload->mRequestPack->mP2Pack.getFrameData().mMWFrameNo;
      mSatMgr->push(key, sensorInCache);
      // make payload own sat manager
      FeaturePipeParam* const sFPP = payload->getMainFeaturePipeParam();
      if (sFPP != nullptr) {
        sFPP->setVar<std::shared_ptr<SatMgr> >(SFP_VAR::SAT_MANAGER, mSatMgr);
      } else {
        ret = false;
        MY_LOGE("Error, getMainFeaturePipeParam return null !!");
      }
    }
  }
  TRACE_FUNC_EXIT();
  return ret;
}

StreamingProcessor::ReqAction StreamingProcessor::isRequestValid_Zoom(
    const std::shared_ptr<P2Request>& request) const {
  MBOOL valid = MTRUE;
  const ILog& log = request->mLog;
  TRACE_S_FUNC_ENTER(log);
  const std::vector<MUINT32>& vIDs = mP2Info.getConfigInfo().mAllSensorID;
  if (vIDs.size() < 1) {
      MY_S_LOGE(log, "Zoom NOT ALLOW sensor number(%zu) < 1!!", vIDs.size());
      valid = MFALSE;
  }
  std::unordered_map<MUINT32, IMetadata*> p1HalMetaMap;
  MUINT32 masterID = request->getSensorID();
  for (auto& vid : vIDs) {
    // TODO(MTK): streaming will use early hal meta in theory
    // maybe these code can be remover later?
    if (request->isValidMeta(IN_P1_EARLY_HAL, vid)) {
      auto meta = request->getMetaPtr(IN_P1_EARLY_HAL, vid);
      p1HalMetaMap.emplace(vid, meta);
    }
  }

  uint32_t requestNo = log.getLogMWRequestID();
  NSCam::thirdparty::PreviewQualityChecker::InputParam inputParam {
    .requestNo = requestNo,
    .masterId = masterID,
    .pvHalMeta = &p1HalMetaMap,
  };
  // (0708) for performance issue, temp mark this call.
  // valid = NSCam::thirdparty::evaluateFrameProcessing(inputParam);

  MY_S_LOGD_IF(
    mLog.getLogLevel() || !valid,
    log, "Master(%d), p1MetaMap size(%zu) => requestValid(%d)",
    masterID, p1HalMetaMap.size(), valid);

  TRACE_S_FUNC_EXIT(log);
  return valid ? ReqAction::REQ_ACT_KEEP : ReqAction::REQ_ACT_DROP_ONE;
}

}  // namespace P2
