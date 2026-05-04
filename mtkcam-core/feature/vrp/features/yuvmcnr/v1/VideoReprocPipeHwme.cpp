/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */
#include <algorithm>
#include <chrono>  // std::chrono::*
#include <cstdio>
#include <memory>
#include <utility>

#include "mtkcam-core/feature/vrp/VideoReprocPipe.h"
#include "mtkcam-core/feature/vrp/defs/ErrorCode.h"
#include "mtkcam-core/feature/vrp/features/yuvmcnr/v1/FeatureYuvMcnr.h"

#include "features/yuvmcnr/v1/VideoReprocPipeHwme.h"

/* ULOG usage */
#define LOG_TAG "VRP-YUVMCNR-HWME"
#include "../../../inc/utils/VrpLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_VRP_YUVMCNR_LT);


namespace NSCam {
namespace Vrp {

constexpr const char* module_name = "Vrp-YUVMCNR-HWME";

VideoReprocPipeHwme::VideoReprocPipeHwme()
  : VideoReprocPipeYuvMcnr() {
}

VideoReprocPipeHwme::~VideoReprocPipeHwme() {
}

int VideoReprocPipeHwme::config(std::shared_ptr<Config>&& cfg) {
  // this mutex would be locked twice
  std::lock_guard<std::recursive_mutex> l(mFuncLock);

  // leverage operations from base class
  auto err = VideoReprocPipeBase::validState_locked(CONFIG);
  if (cc_unlikely(err != E_OK))
      return err;
  if (cfg == nullptr || cfg->fid != FID_HWME)
    return E_INVALID_FID;

  if (ConfigCheckRuleHwme check; !check(cfg.get())) {
    // assert and restart the process
    LOGA("config setting is wrong!");
    return E_WRONG_CONFIG;
  }

  mConfig = std::move(cfg);

  ConfigYuvMcnr* config = static_cast<ConfigYuvMcnr*>(mConfig.get());
  if (config->mInStreamMap[config->masterId].inputStat0 &&
      !config->mInStreamMap[config->masterId].inputTStat0) {
    mIsKeepME = true;
  }
  if (config->mInStreamMap[config->masterId].warpTable &&
      !config->mInStreamMap[config->masterId].tWarpTable) {
    mIsKeepWarpMap = true;
  }

  VideoReprocPipeBase::transitState_locked(CONFIG);
  return E_OK;
}

int VideoReprocPipeHwme::start() {
  std::lock_guard<std::recursive_mutex> l(VideoReprocPipeBase::mFuncLock);
  auto err = VideoReprocPipeBase::validState_locked(START);
  if (cc_unlikely(err != E_OK))
      return err;

  // start vrpP2ANode's thread first
  err = mP2ANode->startPhaseThreads();
  if (cc_unlikely(err != E_OK)) {
    LOGE("start vrpP2ANode failed with code %#x", err);
    return err;
  }

  // start callback thread
  LOGD("start callback thread [+]");
  startCallbackThread();
  LOGD("start callback thread [-]");

  VideoReprocPipeBase::transitState_locked(START);
  return E_OK;
}

void VideoReprocPipeHwme::processRequest(
  std::shared_ptr<Request>&& request) {
  // start to process
  {
    std::lock_guard<std::mutex> lk(mInProcessLock);
    mInProcessdRequest = std::move(request);
  }

  // check Perframe setting
  {
    PerframeHwme* pf =
      static_cast<PerframeHwme*>(mInProcessdRequest->perframe.get());
    ConfigYuvMcnr* config = static_cast<ConfigYuvMcnr*>(mConfig.get());
    if (PerframeCheckRuleHwme check; !check(pf, config)) {
      // return and callback error
      LOGE("request %d setting is wrong, callback error result",
          mInProcessdRequest->requestId);

      finishRequest(mInProcessdRequest, Response::FAILED);

      flushBufferCache();
      mInProcessdRequest = nullptr;
      mPrevRequest = nullptr;

      return;
    }
    // get previous frame buffer from cache
    getHistoryBuffer(pf);

    if (isKeepPrevFrame()) {
      mInProcessdRequest->prevRequest = mPrevRequest;
      mPrevRequest = mInProcessdRequest;
    }
    pf->initResStatus();
  }
  // int err = process(mInProcessdRequest.get());  // execute
  int err = mP2ANode->runP2(mInProcessdRequest);
}

bool VideoReprocPipeHwme::ConfigCheckRuleHwme::
operator()(const Config* cfg) {
  bool ret = true;
  const ConfigHwme* config = static_cast<const ConfigHwme*>(cfg);
  // ret = checkInputSize(config) && ret;
  // ret = checkinputWarpMap(config) && ret;
  ret = checkSensorIds(config) && ret;
  ret = checkMasterId(config) && ret;
  const auto str = os.str();
  if (!ret) LOGE("%s", str.c_str());
  return ret;
}

bool
VideoReprocPipeHwme::PerframeCheckRuleHwme::
operator()(const PerframeYuvMcnr* frame, const ConfigYuvMcnr* config) {
  bool ret = true;
  ret = checkInput(frame, config) && ret;
  ret = checkMeta(frame) && ret;
  const auto str = os.str();
  if (!ret) LOGE("%s", str.c_str());
  return ret;
}

bool
VideoReprocPipeHwme::PerframeCheckRuleHwme::
checkInput(const PerframeYuvMcnr* frame,
              const ConfigYuvMcnr* config) {
  bool ret = true;
  auto VALIDATE_STREAM =
    [this](mcam::IImageBuffer* reqstream,
      IImageStreamInfo* cfgstream, const char* str, bool must) -> bool {
    if (must && reqstream == nullptr) {
      os << str << "should be given | ";
      return false;
    }
    if (cfgstream != nullptr && reqstream != nullptr &&
      reqstream->getImgSize() != cfgstream->getImgSize()) {
      os << str << "request size must be the same as config |";
      return false;
    }
    if (cfgstream != nullptr && reqstream != nullptr &&
      reqstream->getImgFormat() != cfgstream->getImgFormat()) {
      os << str << "request format must be the same as config |";
      return false;
    }
    return true;
  };
  auto& inStreams = config->mInStreamMap.at(config->masterId);
  // auto& cfgInputScaled0 = inStreams.inputScaled0;
  auto& cfgInputStat0 = inStreams.inputStat0;

  // ret =
  //   VALIDATE_STREAM(frame->inputScaled0.get(),
  //                   cfgInputScaled0.get(),
  //                   "inputScaled0",
  //                   cfgInputScaled0.get() != nullptr) && ret;
  ret =
    VALIDATE_STREAM(frame->inputStat0.get(),
                    cfgInputStat0.get(),
                    "inputStat0",
                    cfgInputStat0.get() != nullptr) && ret;
  return ret;
}

bool
VideoReprocPipeHwme::PerframeCheckRuleHwme::
checkMeta(const PerframeYuvMcnr* frame) {
  bool ret = true;
  auto checkMT = [this](const IMetadata* meta, const char* str) -> bool{
    if (meta == nullptr) {
      os << str << "must given | ";
      return false;
    }
    return true;
  };
  ret = checkMT(frame->inputAppMeta.get(), "inputAppMeta") && ret;
  return ret;
}

};  // namespace Vrp
};  // namespace NSCam
