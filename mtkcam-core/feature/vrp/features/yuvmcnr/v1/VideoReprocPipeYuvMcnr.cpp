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
#include <sstream>
#include <string>
#include <vector>

#include "mtkcam-core/feature/vrp/VideoReprocPipe.h"
#include "mtkcam-core/feature/vrp/defs/ErrorCode.h"
#include "mtkcam-core/feature/vrp/features/yuvmcnr/v1/FeatureYuvMcnr.h"
#include "mtkcam-interfaces/def/ImageFormat.h"

#include "features/yuvmcnr/v1/VideoReprocPipeYuvMcnr.h"

/* ULOG usage */
#define LOG_TAG "VRP-YUVMCNR"
#include "../../../inc/utils/VrpLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_VRP_YUVMCNR);

using NSCam::Utils::Format::queryPlaneBitsPerPixel;

namespace NSCam {
namespace Vrp {

#define MAKE_RES_TABLE(FUNC)                      \
  FUNC(IN_MAIN, inputMain)                        \
  FUNC(IN_SCALED0, inputScaled0)                  \
  FUNC(IN_STAT0, inputStat0)                      \
  FUNC(IN_TSTAT0, inputTStat0)                    \
  FUNC(IN_STAT1, inputStat1)                      \
  FUNC(IN_TSTAT1, inputTStat1)                    \
  FUNC(IN_WARPMAP, inputWarpMap)                  \
  FUNC(IN_TWARPMAP, inputTWarpMap)                \
  FUNC(IN_BLURMAP_MAIN, inputBlurMapMain)         \
  FUNC(IN_BLURMAP_SCALED0, inputBlurMapScaled0)   \
  FUNC(OUT_MAIN, outputMain)                      \
  FUNC(OUT_MAIN2, outputMain2)                    \
  FUNC(OUT_TINY, outputTiny)                      \
  FUNC(OUT_MMAP, outputMmap)                      \
  FUNC(OUT_CONF, outputConf)                      \
  FUNC(IN_META_APP, inputAppMeta)                 \
  FUNC(IN_META_HAL, inputHalMeta)                 \
  FUNC(OUT_META_APP, outputAppMeta)               \
  FUNC(OUT_META_HAL, outputHalMeta)

#define RELEASE_RESOURCE(type, res) \
  case type:                        \
    res = nullptr;                  \
    break;

#define INIT_RES_STATUS(type, res)  \
  if (res) {                        \
    markResStatus(type, USING);     \
  }

#define RES_TO_NAME(type, res)  \
  case type:                    \
    return #type;               \

void PerframeYuvMcnr::releaseUnusedResource() {
  for (auto& [resId, status] : mResourceStatus) {
    if (status == FINISHED) {
      switch (resId) {
        MAKE_RES_TABLE(RELEASE_RESOURCE)
        default:
          break;
      }
      status = RELEASED;
    }
  }
  printResStatus();
}

void PerframeYuvMcnr::printResStatus() {
  if (isUserLevel())
    return;

  std::stringstream ss;
  for (auto& [resId, status] : mResourceStatus) {
    ss << resIdToName(resId) << "(" << status << "), ";
  }
  LOGI("%s", ss.str().c_str());
}

void PerframeYuvMcnr::initResStatus() {
  MAKE_RES_TABLE(INIT_RES_STATUS)
}

inline const char* PerframeYuvMcnr::resIdToName(int32_t resId) {
  switch (resId) {
    MAKE_RES_TABLE(RES_TO_NAME)
    default:
      return "";
  }
}

constexpr const char* module_name = "Vrp-YUVMCNR";

VideoReprocPipeYuvMcnr::VideoReprocPipeYuvMcnr()
  : VideoReprocPipeBase() {
  // create vrpP2ANode with a given result callback
  vrpP2ANode::ResultCb_T cb = [this](std::shared_ptr<Request>&& req) {
    this->finishRequest(std::move(req));
  };

  mP2ANode = std::make_shared<vrpP2ANode>(std::move(cb));
}

VideoReprocPipeYuvMcnr::~VideoReprocPipeYuvMcnr() {
}

int VideoReprocPipeYuvMcnr::config(const std::shared_ptr<Config>& cfg) {
  std::shared_ptr<Config> c = cfg;
  return config(std::move(c));
}

int VideoReprocPipeYuvMcnr::config(std::shared_ptr<Config>&& cfg) {
  // this mutex would be locked twice
  std::lock_guard<std::recursive_mutex> l(VideoReprocPipeBase::mFuncLock);

  // leverage operations from base class
  auto err = VideoReprocPipeBase::validState_locked(CONFIG);
  if (cc_unlikely(err != E_OK))
      return err;
  if (cfg == nullptr || cfg->fid != FID_YUV_MCNR)
    return E_INVALID_FID;

  ConfigCheckRule check = makeConfigCheckRule();
  if (!check(cfg.get())) {
    LOGA("config setting is wrong");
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

  mUseCallbackThread = mConfig->useCallbackThread;

  VideoReprocPipeBase::transitState_locked(CONFIG);
  return E_OK;
}

int VideoReprocPipeYuvMcnr::init() {
  std::lock_guard<std::recursive_mutex> l(VideoReprocPipeBase::mFuncLock);
  auto err = VideoReprocPipeBase::validState_locked(INIT);
  if (cc_unlikely(err != E_OK))
      return err;

  mProcessQueue = CTM::CentralTaskMgr::createQueue(
                    CTM::CentralTaskMgr::QueueParam(
                      std::string("vrp-mcnr"), CTM::kGlobalSerial));

  err = mP2ANode->init(mConfig);
  if (cc_unlikely(err != 0)) {
    LOGE("init P2ANode's P2G failed with code(%d)", err);
    return err;
  }
  VideoReprocPipeBase::transitState_locked(INIT);
  return E_OK;
}

int VideoReprocPipeYuvMcnr::start() {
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

int VideoReprocPipeYuvMcnr::flush() {
  std::lock_guard<std::recursive_mutex> l(VideoReprocPipeBase::mFuncLock);
  auto err = VideoReprocPipeBase::validState_locked(FLUSH);
  if (cc_unlikely(err != E_OK))
      return err;

  LOGD("[+]");
  // wait for mProcessQueue drained
  VideoReprocPipeBase::flushQueue();

  mP2ANode->flush();

  if (mInProcessdRequest && mPrevRequest &&
      (mInProcessdRequest == mPrevRequest)) {
    LOGI("flush last request");
    finishRequest(mInProcessdRequest, Response::OK, true);
  }

  flushBufferCache();

  mInProcessdRequest = nullptr;
  mPrevRequest = nullptr;

  VideoReprocPipeBase::transitState_locked(FLUSH);

  LOGD("[-]");
  return E_OK;
}

void VideoReprocPipeYuvMcnr::flushBufferCache() {
  mMECache.flushCache();
  mWarpMapCache.flushCache();
}

void VideoReprocPipeYuvMcnr::getHistoryBuffer(PerframeYuvMcnr* pf) {
  // reset if sensor change
  if (mPrevRequest) {
    PerframeYuvMcnr* prev =
        static_cast<PerframeYuvMcnr*>(mPrevRequest->perframe.get());
    if (prev && prev->sensorId != pf->sensorId) {
      flushBufferCache();
      LOGI("sensor change %d -> %d, flush buffer cache",
            prev->sensorId, pf->sensorId);
    }
  }
  if (mIsKeepME) {
    auto tME = mMECache.getPrev(pf->sensorId);
    pf->inputTStat0 = (tME == nullptr) ? pf->inputStat0 : tME;

    mMECache.update(pf->sensorId, pf->inputStat0);
    LOGD("have ME but no tME, use ME chache, tme:%p, update meCache: %p",
          tME.get(), pf->inputStat0.get());
  }
  if (mIsKeepWarpMap) {
    auto tWarpMap = mWarpMapCache.getPrev(pf->sensorId);
    pf->inputTWarpMap = (tWarpMap == nullptr) ? pf->inputWarpMap : tWarpMap;

    mWarpMapCache.update(pf->sensorId, pf->inputWarpMap);
    LOGD("have warpmap but no previous warpmap, use warpmap chache, "
          "tWarp:%p, update meCache: %p",
          tWarpMap.get(), pf->inputWarpMap.get());
  }
}

int VideoReprocPipeYuvMcnr::stop(bool flushPending /* = false */) {
  std::lock_guard<std::recursive_mutex> l(VideoReprocPipeBase::mFuncLock);
  auto err = VideoReprocPipeBase::validState_locked(STOP);
  if (cc_unlikely(err != E_OK))
      return err;

  LOGD("[+]");

  // stop vrpP2ANode, make sure all inflight request finished
  mP2ANode->stopPhaseThreads();

  // wait all Callback done and stop callback thread
  LOGD("stop callback thread [+]");
  stopCallbackThread();
  LOGD("stop callback thread [-]");


  VideoReprocPipeBase::transitState_locked(STOP);
  LOGD("[-]");
  return E_OK;
}

int VideoReprocPipeYuvMcnr::uninit() {
  std::lock_guard<std::recursive_mutex> l(VideoReprocPipeBase::mFuncLock);
  auto err = VideoReprocPipeBase::validState_locked(UNINIT);
  if (cc_unlikely(err != E_OK))
      return err;

  mP2ANode->uninit();

  VideoReprocPipeBase::transitState_locked(UNINIT);
  return 0;
}

void VideoReprocPipeYuvMcnr::processRequest(
  std::shared_ptr<Request>&& request) {
  // start to process
  {
    std::lock_guard<std::mutex> lk(mInProcessLock);
    mInProcessdRequest = std::move(request);
  }

  // check Perframe setting
  {
    PerframeYuvMcnr* pf =
      static_cast<PerframeYuvMcnr*>(mInProcessdRequest->perframe.get());
    ConfigYuvMcnr* config = static_cast<ConfigYuvMcnr*>(mConfig.get());
    if (PerframeCheckRule check; !check(pf, config)) {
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

void VideoReprocPipeYuvMcnr::finishRequest(std::shared_ptr<Request> request,
                                           Response::Status status,
                                           bool isLastRequest /* = false */) {
  PerframeYuvMcnr* pf =
        static_cast<PerframeYuvMcnr*>(request->perframe.get());

  std::vector<std::shared_ptr<mcam::IImageBufferHeap>> completedBufs;
  if (pf->inputMain) {
    completedBufs.push_back(pf->inputMain->getImageBufferHeap());
    pf->markResStatus(PerframeYuvMcnr::IN_MAIN, PerframeYuvMcnr::FINISHED);
  }
  if (pf->inputScaled0) {
    completedBufs.push_back(pf->inputScaled0->getImageBufferHeap());
    pf->markResStatus(PerframeYuvMcnr::IN_SCALED0, PerframeYuvMcnr::FINISHED);
  }
  if (pf->inputTStat0) {
    if (!mIsKeepME)   // no need to return tME if kept by vrp
      completedBufs.push_back(pf->inputTStat0->getImageBufferHeap());
    pf->markResStatus(PerframeYuvMcnr::IN_TSTAT0, PerframeYuvMcnr::FINISHED);
  }
  if (!mIsKeepWarpMap || isLastRequest) {
    if (pf->inputWarpMap) {
      completedBufs.push_back(pf->inputWarpMap->getImageBufferHeap());
      pf->markResStatus(PerframeYuvMcnr::IN_WARPMAP, PerframeYuvMcnr::FINISHED);
    }
  }
  // previous warpmap is kept by vrp, no need to callback.
  if (pf->inputTWarpMap) {
    pf->markResStatus(PerframeYuvMcnr::IN_TWARPMAP, PerframeYuvMcnr::FINISHED);
  }

  if (pf->inputBlurMapMain) {
    completedBufs.push_back(pf->inputBlurMapMain->getImageBufferHeap());
    pf->markResStatus(
      PerframeYuvMcnr::IN_BLURMAP_MAIN, PerframeYuvMcnr::FINISHED);
  }

  if (pf->inputBlurMapScaled0) {
    completedBufs.push_back(pf->inputBlurMapScaled0->getImageBufferHeap());
    pf->markResStatus(
      PerframeYuvMcnr::IN_BLURMAP_SCALED0, PerframeYuvMcnr::FINISHED);
  }

  if (pf->outputMain) {
    completedBufs.push_back(pf->outputMain->getImageBufferHeap());
    pf->markResStatus(PerframeYuvMcnr::OUT_MAIN, PerframeYuvMcnr::FINISHED);
  }
  if (pf->outputMain2) {
    completedBufs.push_back(pf->outputMain2->getImageBufferHeap());
    pf->markResStatus(PerframeYuvMcnr::OUT_MAIN2, PerframeYuvMcnr::FINISHED);
  }
  if (pf->outputTiny) {
    completedBufs.push_back(pf->outputTiny->getImageBufferHeap());
    pf->markResStatus(PerframeYuvMcnr::OUT_TINY, PerframeYuvMcnr::FINISHED);
  }
  if (pf->outputMmap) {
    completedBufs.push_back(pf->outputMmap->getImageBufferHeap());
    pf->markResStatus(PerframeYuvMcnr::OUT_MMAP, PerframeYuvMcnr::FINISHED);
  }
  if (pf->outputConf) {
    completedBufs.push_back(pf->outputConf->getImageBufferHeap());
    pf->markResStatus(PerframeYuvMcnr::OUT_CONF, PerframeYuvMcnr::FINISHED);
  }

  if (!mIsKeepME || isLastRequest) {
    if (pf->inputStat0) {
      completedBufs.push_back(pf->inputStat0->getImageBufferHeap());
      pf->markResStatus(PerframeYuvMcnr::IN_STAT0, PerframeYuvMcnr::FINISHED);
    }
  }

  // callback prev request && return ME buffer
  if (request->prevRequest) {
    PerframeYuvMcnr* pf_prev =
        static_cast<PerframeYuvMcnr*>(request->prevRequest->perframe.get());
    auto resp    = std::make_shared<Response>();
    resp->req    = std::move(request->prevRequest);
    resp->status = Response::OK;
    resp->bCompleted = true;
    if (pf_prev->inputStat0) {
      resp->completedBufs.push_back(
        pf_prev->inputStat0->getImageBufferHeap());
      pf_prev->markResStatus(
        PerframeYuvMcnr::IN_STAT0, PerframeYuvMcnr::FINISHED);
    }
    if (pf_prev->inputWarpMap) {
      resp->completedBufs.push_back(
        pf_prev->inputWarpMap->getImageBufferHeap());
      pf_prev->markResStatus(
        PerframeYuvMcnr::IN_WARPMAP, PerframeYuvMcnr::FINISHED);
    }
    pf_prev->releaseUnusedResource();
    onRequestProcessed(std::move(resp));
  }

  // compose Response
  auto resp    = std::make_shared<Response>();
  resp->status = status;
  resp->pMetaRet = pf->outputAppMeta;
  resp->pMetaHal = pf->outputHalMeta;
  resp->bCompleted =
    (isLastRequest || !isKeepPrevFrame() || status != Response::OK) ?
      true : false;
  resp->bLastMeta = true;
  resp->completedBufs = completedBufs;
  resp->req = std::move(request);

  pf->markResStatus(PerframeYuvMcnr::IN_META_APP, PerframeYuvMcnr::FINISHED);
  pf->markResStatus(PerframeYuvMcnr::IN_META_HAL, PerframeYuvMcnr::FINISHED);
  pf->markResStatus(PerframeYuvMcnr::OUT_META_APP, PerframeYuvMcnr::FINISHED);
  pf->markResStatus(PerframeYuvMcnr::OUT_META_HAL, PerframeYuvMcnr::FINISHED);

  pf->releaseUnusedResource();
  onRequestProcessed(std::move(resp));
}

bool VideoReprocPipeYuvMcnr::ConfigCheckRule::
operator()(const Config* cfg) {
  bool ret = true;
  const ConfigYuvMcnr* config = static_cast<const ConfigYuvMcnr*>(cfg);
  ret = checkInputSize(config) && ret;
  ret = checkinputWarpMap(config) && ret;
  ret = checkSensorIds(config) && ret;
  ret = checkMasterId(config) && ret;
  const auto str = os.str();
  if (!ret) LOGE("%s", str.c_str());
  return ret;
}

// check F0/F1/ME input size
bool
VideoReprocPipeYuvMcnr::ConfigCheckRule::
checkInputSize(const ConfigYuvMcnr* cfg) {
  using multiplyfn = bool (*)(const int);
  MBOOL ret = true;
  auto VALIDATE_STREAM =
    [this](IImageStreamInfo* stream,
          const char* str, bool must, multiplyfn fn) -> bool {
    if (must && stream == nullptr) {
      os << str << "stream is must needed | ";
      return false;
    }
    if (stream != nullptr &&
        !isYuv(static_cast<const EImageFormat>(stream->getImgFormat()))) {
      os << str;
      os << "stream is must yuvformat, not " << stream->getImgFormat();
      return false;
    }
    if (stream != nullptr) {
      if (auto size = stream->getImgSize(); !(fn(size.w) && fn(size.h))) {
        os << str << "stream's size must match multiple rule, not ";
        os << size.w << "x" << size.h;
        return false;
      }
    }
    return true;
  };

  auto& inStreams = cfg->mInStreamMap.at(cfg->masterId);
  auto& cfgInputMain = inStreams.inputMain;
  auto& cfgInputScaled0 = inStreams.inputScaled0;
  auto& cfgInputStat0 = inStreams.inputStat0;

  ret =
    VALIDATE_STREAM(cfgInputMain.get(),
                    "inputMain", true, isMultiple2) && ret;
  ret =
    VALIDATE_STREAM(cfgInputScaled0.get(),
                    "inputScaled0", false, isMultiple2) && ret;
  ret =
    VALIDATE_STREAM(cfgInputStat0.get(),
                    "inputStat0", false, cfg->enableInlineWarp ?
                                          isMultiple2 : isMultiple16) && ret;
  return ret;
}

bool
VideoReprocPipeYuvMcnr::ConfigCheckRule::
checkInputMainWithDsMode(const ConfigYuvMcnr* cfg) {
  auto& cfgInputMain = cfg->mInStreamMap.at(cfg->masterId).inputMain;
  if (cfgInputMain == nullptr) {
    os << "inputMain is must needed | ";
    return false;
  }

  // This is based on hw constraint
  const MSize& size = cfgInputMain->getImgSize();
  MCNR::DSMode dsMode = (cfg->dsLevel == ConfigYuvMcnr::DS_2)
                     ? MCNR::DSMode::D2
                     : (cfg->dsLevel == ConfigYuvMcnr::DS_42)
                           ? MCNR::DSMode::D42
                           : MCNR::DSMode::D4;
  auto layer = MCNR_Layer_TBL.at(dsMode);
  auto user_layer =
    NSCam::Utils::Properties::
    property_get_int32("vendor.debug.vrp.mcnr.layer", layer);
  if (user_layer != layer) {
    LOGD("user set layer to %d", user_layer);
    return true;
  }
  if (validateLayer(size, dsMode)) return true;

  os << "wrong ds mode:" << std::to_string(cfg->dsLevel);
  os << "with Main size:(" << size.w << "x" << size.h << ")|";
  return false;
}

bool
VideoReprocPipeYuvMcnr::ConfigCheckRule::
checkInputScaledWithDsMode(const ConfigYuvMcnr* cfg) {
  // inputScaled0 is not given which is accepted.
  auto& inStreams = cfg->mInStreamMap.at(cfg->masterId);
  if (inStreams.inputScaled0 == nullptr) return true;

  const MSize& main_size = inStreams.inputMain->getImgSize();
  const MSize& scaled_size = inStreams.inputScaled0->getImgSize();
  switch (cfg->dsLevel) {
    case ConfigYuvMcnr::DS_2:
      if (isRational4(main_size, scaled_size)) return true;
      os << "DS_2 should size rational 4 |";
      break;
    case ConfigYuvMcnr::DS_4:
      if (isRational16(main_size, scaled_size)) return true;
      os << "DS_4 should size rational 16 |";
      break;
    case ConfigYuvMcnr::DS_42:
      if (isRational16(main_size, scaled_size)) return true;
      os << "DS_42 should size rational 16 |";
      break;
    default:
      break;
  }
  os << "wrong ds mode:" << std::to_string(cfg->dsLevel);
  os << "with main size:(" << main_size.w << "x" << main_size.h << ")";
  os << "scaled size:(" << scaled_size.w << "x" << scaled_size.h << ")|";
  return false;
}

bool
VideoReprocPipeYuvMcnr::ConfigCheckRule::
checkInputStatWithDsMode(const ConfigYuvMcnr* cfg) {
  auto& inputStat0 = cfg->mInStreamMap.at(cfg->masterId).inputStat0;
  if (inputStat0 != nullptr &&
      inputStat0->getImgFormat() != eImgFmt_Y8) {
    os << "inputStat0 need Y8 format |";
    return false;
  }
  // [FIXME] dsLevel need to be checked
  return true;
}

bool
VideoReprocPipeYuvMcnr::ConfigCheckRule::
checkDsModeWithFeature(const ConfigYuvMcnr* cfg) {
  return true;
}

// check wrapMap
bool
VideoReprocPipeYuvMcnr::ConfigCheckRule::
checkinputWarpMap(const ConfigYuvMcnr* cfg) {
  auto& warpTable = cfg->mInStreamMap.at(cfg->masterId).warpTable;
  if (cfg->enableInlineWarp ^ (warpTable != nullptr)) {
    os << "wrapMap must given only when enable(";
    os << cfg->enableInlineWarp <<" | ";
    return false;
  }
  return true;
}

// check Main/Main2 output size
bool
VideoReprocPipeYuvMcnr::ConfigCheckRule::
checkOutputSize(const ConfigYuvMcnr* cfg) {
  if (cfg->outputMain == nullptr) {
    os << "outputMain must be given | ";
    return false;
  }
  return true;
}

bool
VideoReprocPipeYuvMcnr::ConfigCheckRule::
checkSensorIds(const ConfigYuvMcnr* cfg) {
  if (cfg->sensorIds.empty()) {
    os << "sensor id cannot be empty";
    return false;
  }
  return true;
}

bool
VideoReprocPipeYuvMcnr::ConfigCheckRule::
checkMasterId(const ConfigYuvMcnr* cfg) {
  if (cfg->masterId == -1) {
    os << "masterId is must given |";
    return false;
  }
  return true;
}

bool
VideoReprocPipeYuvMcnr::PerframeCheckRule::
operator()(const PerframeYuvMcnr* frame, const ConfigYuvMcnr* config) {
  bool ret = true;
  os << "sensor " << frame->sensorId << ": ";
  ret = checkROI(frame, config) && ret;
  ret = checkOrientOutMain(frame, config) && ret;
  ret = checkInput(frame, config) && ret;
  ret = checkInputPrevStat0(frame) && ret;
  ret = checkMeta(frame) && ret;
  const auto str = os.str();
  if (!ret) LOGE("%s", str.c_str());
  return ret;
}

bool
VideoReprocPipeYuvMcnr::PerframeCheckRule::
checkROI(const PerframeYuvMcnr* frame, const ConfigYuvMcnr* config) {
  const auto& roi = frame->descriptor.outputROI;
  auto emptyROI = MRectF{0};
  auto& inputMain = config->mInStreamMap.at(frame->sensorId).inputMain;
  // If roi is not given, we use fullROI
  if (roi == emptyROI) {
    return true;
  }
  if (!isInside(roi, inputMain->getImgSize())) {
    os << "outputROI(" << roi.p.x << "," << roi.p.y << "," << roi.s.w << "x"
       << roi.s.h << ") should be inside the inputMain("
       << inputMain->getImgSize().w << "x" << inputMain->getImgSize().h
       << ") |";
    return false;
  }
  return true;
}
// Default is 0 which is no need to check
bool
VideoReprocPipeYuvMcnr::PerframeCheckRule::
checkOrientOutMain(const PerframeYuvMcnr* frame,
                      const ConfigYuvMcnr* config) {return true;}
//
bool
VideoReprocPipeYuvMcnr::PerframeCheckRule::
checkInput(const PerframeYuvMcnr* frame,
              const ConfigYuvMcnr* config) {
  bool ret = true;
  auto VALIDATE_STREAM =
    [this](mcam::IImageBuffer* reqstream,
      IImageStreamInfo* cfgstream, const char* str, bool must) -> bool {
    if (must && reqstream == nullptr) {
      os << str << " should be given | ";
      return false;
    }
    if (cfgstream != nullptr && reqstream != nullptr &&
      reqstream->getImgSize() != cfgstream->getImgSize()) {
      os << str << " request size(" << reqstream->getImgSize().w << "x"
         << reqstream->getImgSize().h << ") must be the same as config("
         << cfgstream->getImgSize().w << "x" << cfgstream->getImgSize().h
         << ") |";
      return false;
    }
    if (cfgstream != nullptr && reqstream != nullptr) {
      auto reqBpp = queryPlaneBitsPerPixel(reqstream->getImgFormat(), 0);
      auto cfgBpp = queryPlaneBitsPerPixel(cfgstream->getImgFormat(), 0);

      if (reqBpp != cfgBpp) {
        LOGW("request input format(%d) should have the same bpp as config(%d)",
              reqstream->getImgFormat(), cfgstream->getImgFormat());
      }
    }
    return true;
  };
  auto& inStreams = config->mInStreamMap.at(frame->sensorId);
  auto& cfgInputMain = inStreams.inputMain;
  auto& cfgInputScaled0 = inStreams.inputScaled0;
  auto& cfgInputStat0 = inStreams.inputStat0;
  ret =
    VALIDATE_STREAM(frame->inputMain.get(),
                    cfgInputMain.get(), "inputMain", true) && ret;
  ret =
    VALIDATE_STREAM(frame->inputScaled0.get(),
                    cfgInputScaled0.get(),
                    "inputScaled0",
                    cfgInputScaled0.get() != nullptr &&
                    config->dynamicInput !=
                      ConfigYuvMcnr::DynamicInput::F1_ME) && ret;
  ret =
    VALIDATE_STREAM(frame->inputStat0.get(),
                    cfgInputStat0.get(),
                    "inputStat0",
                    cfgInputStat0.get() != nullptr &&
                    config->dynamicInput != ConfigYuvMcnr::DynamicInput::ME &&
                    config->dynamicInput !=
                      ConfigYuvMcnr::DynamicInput::F1_ME) && ret;
  return ret;
}
//
bool
VideoReprocPipeYuvMcnr::PerframeCheckRule::
checkInputPrevStat0(const PerframeYuvMcnr* frame) {
  // When inputStat0 is null, the previous inputStat0 could skip the checking.
  if (frame->inputStat0 == nullptr) return true;

  if (frame->inputTStat0 != nullptr &&
        (frame->inputTStat0->getImgSize() != frame->inputStat0->getImgSize())) {
    os << "PrevStat0's size should be the same as inputStat0 |";
    return false;
  }
  return true;
}
//
bool
VideoReprocPipeYuvMcnr::PerframeCheckRule::
checkOutputMain(const PerframeYuvMcnr* frame) {
  if (frame->outputMain == nullptr) {
    os << "outputMain must exist! |";
    return false;
  }
  return true;
}
//
bool
VideoReprocPipeYuvMcnr::PerframeCheckRule::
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
  ret = checkMT(frame->inputHalMeta.get(), "inputHalMeta") && ret;
  return ret;
}

};  // namespace Vrp
};  // namespace NSCam
