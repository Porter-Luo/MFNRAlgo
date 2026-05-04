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

#include "features/yuvmcnr/v1/VideoReprocPipeYuvMcnrLowLatency.h"

/* ULOG usage */
#define LOG_TAG "VRP-YUVMCNR-LOWLATENCY"
#include "../../../inc/utils/VrpLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_VRP_YUVMCNR_LT);

namespace NSCam {
namespace Vrp {

constexpr const char* module_name = "Vrp-YUVMCNR-LOWLATENCY";

VideoReprocPipeYuvMcnrLowLatency::VideoReprocPipeYuvMcnrLowLatency()
  : VideoReprocPipeYuvMcnr() {
}

VideoReprocPipeYuvMcnrLowLatency::~VideoReprocPipeYuvMcnrLowLatency() {
}

int VideoReprocPipeYuvMcnrLowLatency::config(std::shared_ptr<Config>&& cfg) {
  // this mutex would be locked twice
  std::lock_guard<std::recursive_mutex> l(mFuncLock);

  // leverage operations from base class
  auto err = VideoReprocPipeBase::validState_locked(CONFIG);
  if (cc_unlikely(err != E_OK))
      return err;
  if (cfg == nullptr || cfg->fid != FID_YUV_MCNR_LOW_LATENCY)
    return E_INVALID_FID;

  if (ConfigCheckRuleLT check; !check(cfg.get())) {
    // assert and restart the process
    LOGA("config setting is wrong!");
    return E_WRONG_CONFIG;
  }

  mConfig = std::move(cfg);
  VideoReprocPipeBase::transitState_locked(CONFIG);
  return E_OK;
}

int VideoReprocPipeYuvMcnrLowLatency::start() {
  std::lock_guard<std::recursive_mutex> l(mFuncLock);
  auto err = VideoReprocPipeBase::validState_locked(START);
  if (cc_unlikely(err != E_OK))
      return err;

  // start callback thread
  LOGD("start callback thread [+]");
  startCallbackThread();
  LOGD("start callback thread [-]");

  VideoReprocPipeBase::transitState_locked(START);
  return E_OK;
}

int
VideoReprocPipeYuvMcnrLowLatency::
enque(std::shared_ptr<Request>&& req) {
  std::lock_guard<std::recursive_mutex> l(mFuncLock);
  auto err = VideoReprocPipeBase::validState_locked(ENQUE);
  if (cc_unlikely(err != E_OK))
      return err;

  // check Perframe setting
  {
    PerframeYuvMcnrLT* pf =
      static_cast<PerframeYuvMcnrLT*>(req->perframe.get());
    ConfigYuvMcnrLT* config = static_cast<ConfigYuvMcnrLT*>(mConfig.get());
    if (PerframeCheckRuleLT check; !check(pf, config)) {
      // assert and restart the process
      LOGA("request setting is wrong");
      return E_BAD_ARG;
    }
  }
  err = mP2ANode->runP2(req);
  if (cc_unlikely(err != E_OK))
    return err;
  VideoReprocPipeBase::transitState_locked(ENQUE);
  return E_OK;
}

int VideoReprocPipeYuvMcnrLowLatency::flush() {
  std::lock_guard<std::recursive_mutex> l(mFuncLock);
  auto err = VideoReprocPipeBase::validState_locked(FLUSH);
  if (cc_unlikely(err != E_OK))
      return err;

  LOGD("[+]");
  VideoReprocPipeBase::transitState_locked(FLUSH);
  LOGD("[-]");
  return E_OK;
}

int VideoReprocPipeYuvMcnrLowLatency::stop(bool flushPending /* = false */) {
  std::lock_guard<std::recursive_mutex> l(mFuncLock);
  auto err = VideoReprocPipeBase::validState_locked(STOP);
  if (cc_unlikely(err != E_OK))
      return err;

  LOGD("[+]");

  // wait all Callback done and stop callback thread
  LOGD("stop callback thread [+]");
  stopCallbackThread();
  LOGD("stop callback thread [-]");


  VideoReprocPipeBase::transitState_locked(STOP);
  LOGD("[-]");
  return E_OK;
}

bool
VideoReprocPipeYuvMcnrLowLatency::ConfigCheckRuleLT::
checkInputStatWithDsMode(const ConfigYuvMcnr* cfg) {
  const auto& inputStat0 = cfg->mInStreamMap.at(cfg->masterId).inputStat0;
  if (inputStat0 == nullptr) return true;
  const auto& size = inputStat0->getImgSize();
  if (size.w != MTK_ME_WIDTH_LT) {
    os << "InputStat0 width must be 288 |";
    return false;
  }
  return true;
}

bool
VideoReprocPipeYuvMcnrLowLatency::ConfigCheckRuleLT::
checkDsModeWithFeature(const ConfigYuvMcnr* cfg) {
  const auto& inputMain = cfg->mInStreamMap.at(cfg->masterId).inputStat0;
  if (cfg->fid == FID_YUV_MCNR_LOW_LATENCY) {
    if (is4K(inputMain->getImgSize())
        && cfg->dsLevel != ConfigYuvMcnr::DS_4) {
      os << "4K size must set DS_4 | ";
      return false;
    }
    if (isFHD(inputMain->getImgSize())
        && cfg->dsLevel != ConfigYuvMcnr::DS_42) {
      os << "FHD size must set DS_42 | ";
      return false;
    }
  }
  return true;
}

bool VideoReprocPipeYuvMcnrLowLatency::ConfigCheckRuleLT::
operator()(const Config* cfg) {
  bool ret = true;
  const ConfigYuvMcnrLT* config = static_cast<const ConfigYuvMcnrLT*>(cfg);
  ret = checkInputSize(config) && ret;
  ret = checkOutputSize(config) && ret;
  ret = checkInputMainWithDsMode(config) && ret;
  ret = checkInputScaledWithDsMode(config) && ret;
  ret = checkInputStatWithDsMode(config) && ret;
  ret = checkDsModeWithFeature(config) && ret;
  ret = checkinputWarpMap(config) && ret;
  ret = checkSensorIds(config) && ret;
  ret = checkMasterId(config) && ret;
  const auto str = os.str();
  if (!ret) LOGE("%s", str.c_str());
  return ret;
}

bool
VideoReprocPipeYuvMcnrLowLatency::PerframeCheckRuleLT::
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
