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
 * MediaTek Inc. (C) 2022. All rights reserved.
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
#include <vector>

#include "mtkcam-core/feature/vrp/VideoReprocPipe.h"
#include "mtkcam-core/feature/vrp/defs/ErrorCode.h"
#include "mtkcam-core/feature/vrp/features/yuvmcnr/v1/FeatureYuvMcnr.h"
#include "mtkcam-core/pipeline/utils/streaminfo/ImageStreamInfo.h"

#include "features/yuvmcnr/v1/VideoReprocPipeYuvMcnr2Pass.h"

/* ULOG usage */
#define LOG_TAG "VRP-YUVMCNR-2PASS"
#include "../../../inc/utils/VrpLog.h"
#include "../../../inc/utils/VrpTrace.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_VRP_YUVMCNR);

using NSCam::v3::IImageStreamInfo;
using NSCam::v3::Utils::ImageStreamInfoBuilder;
using NSCam::Utils::Format::queryPlaneBitsPerPixel;
using NSCam::Feature::ImageBufferPool;

#define F0_FORMAT_PASS2 NSCam::eImgFmt_NV21
#define F1_FORMAT_PASS2 NSCam::eImgFmt_MTK_YUV_P012

#define CUSTOM_HINT_PASS1 0x1002
#define CUSTOM_HINT_PASS2 0x1003

#define WORKINGBUF_NUM 3

namespace NSCam {
namespace Vrp {

constexpr const char* module_name = "Vrp-YUVMCNR-2PASS";

VideoReprocPipeYuvMcnr2Pass::VideoReprocPipeYuvMcnr2Pass()
  : VideoReprocPipeBase() {
  mVrp_pass1 = NSCam::Vrp::VideoReprocPipe::create(FID_YUV_MCNR);
  mVrp_pass2 = NSCam::Vrp::VideoReprocPipe::create(FID_YUV_MCNR);
}

VideoReprocPipeYuvMcnr2Pass::~VideoReprocPipeYuvMcnr2Pass() {
}

int VideoReprocPipeYuvMcnr2Pass::config(const std::shared_ptr<Config>& cfg) {
  std::shared_ptr<Config> c = cfg;
  return config(std::move(c));
}

int VideoReprocPipeYuvMcnr2Pass::config(std::shared_ptr<Config>&& cfg) {
  // this mutex would be locked twice
  std::lock_guard<std::recursive_mutex> l(VideoReprocPipeBase::mFuncLock);

  // leverage operations from base class
  auto err = VideoReprocPipeBase::validState_locked(CONFIG);
  if (cc_unlikely(err != E_OK))
      return err;
  if (cfg == nullptr || cfg->fid != FID_YUV_MCNR_2PASS)
    return E_INVALID_FID;

  mConfig = std::move(cfg);
  make2PassConfigs(mConfig);
  mVrp_pass1->config(mConfig_pass1);
  mVrp_pass2->config(mConfig_pass2);

  mVrp2PassCallback = std::make_shared<Vrp2PassCallback>(shared_from_this());

  mVrp_pass1->registerResultCallback(mVrp2PassCallback);
  mVrp_pass2->registerResultCallback(mVrp2PassCallback);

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

int VideoReprocPipeYuvMcnr2Pass::init() {
  std::lock_guard<std::recursive_mutex> l(VideoReprocPipeBase::mFuncLock);
  auto err = VideoReprocPipeBase::validState_locked(INIT);
  if (cc_unlikely(err != E_OK))
      return err;

  initBufferPool(mConfig);

  mVrp_pass1->init();
  mVrp_pass2->init();

  VideoReprocPipeBase::transitState_locked(INIT);
  return E_OK;
}

int VideoReprocPipeYuvMcnr2Pass::start() {
  std::lock_guard<std::recursive_mutex> l(VideoReprocPipeBase::mFuncLock);
  auto err = VideoReprocPipeBase::validState_locked(START);
  if (cc_unlikely(err != E_OK))
      return err;

  startCallbackThread();

  mVrp_pass1->start();
  mVrp_pass2->start();

  VideoReprocPipeBase::transitState_locked(START);
  return E_OK;
}

int VideoReprocPipeYuvMcnr2Pass::flush() {
  std::lock_guard<std::recursive_mutex> l(VideoReprocPipeBase::mFuncLock);
  auto err = VideoReprocPipeBase::validState_locked(FLUSH);
  if (cc_unlikely(err != E_OK))
      return err;

  LOGD("[+]");

  {
    mVrp_pass1->flush();
    mVrp_pass2->flush();
  }
  if (mInProcessdRequest && mPrevRequest &&
      (mInProcessdRequest == mPrevRequest)) {
    LOGI("flush last request");
    finishRequest(mInProcessdRequest, true);
  }

  flushBufferCache();

  mInProcessdRequest = nullptr;
  mPrevRequest = nullptr;

  VideoReprocPipeBase::transitState_locked(FLUSH);

  LOGD("[-]");
  return E_OK;
}

void VideoReprocPipeYuvMcnr2Pass::flushBufferCache() {
  mMECache.flushCache();
  mWarpMapCache.flushCache();
}

int VideoReprocPipeYuvMcnr2Pass::stop(bool flushPending /* = false */) {
  std::lock_guard<std::recursive_mutex> l(VideoReprocPipeBase::mFuncLock);
  auto err = VideoReprocPipeBase::validState_locked(STOP);
  if (cc_unlikely(err != E_OK))
      return err;

  LOGD("[+]");

  if (mWorkingBufferThread.joinable()) {
    mWorkingBufferThread.join();
  }

  mVrp_pass1->stop();
  mVrp_pass2->stop();

  // wait all Callback done and stop callback thread
  LOGD("stop callback thread [+]");
  stopCallbackThread();
  LOGD("stop callback thread [-]");

  VideoReprocPipeBase::transitState_locked(STOP);
  LOGD("[-]");
  return E_OK;
}

int VideoReprocPipeYuvMcnr2Pass::uninit() {
  std::lock_guard<std::recursive_mutex> l(VideoReprocPipeBase::mFuncLock);
  auto err = VideoReprocPipeBase::validState_locked(UNINIT);
  if (cc_unlikely(err != E_OK))
      return err;

  mVrp_pass1->uninit();
  mVrp_pass2->uninit();

  VideoReprocPipeBase::transitState_locked(UNINIT);
  return 0;
}

int VideoReprocPipeYuvMcnr2Pass::enque(std::shared_ptr<Request>&& req) {
  std::lock_guard<std::recursive_mutex> l(mFuncLock);
  auto err = VideoReprocPipeBase::validState_locked(ENQUE);
  if (cc_unlikely(err != E_OK))
      return err;
  // start to process
  {
    std::lock_guard<std::mutex> lk(mInProcessLock);
    mInProcessdRequest = std::move(req);
  }

  // check Perframe setting
  {
    PerframeYuvMcnr* pf =
      static_cast<PerframeYuvMcnr*>(mInProcessdRequest->perframe.get());

    // get previous frame buffer from cache
    getHistoryBuffer(pf);

    if (isKeepPrevFrame()) {
      mInProcessdRequest->prevRequest = mPrevRequest;
      mPrevRequest = mInProcessdRequest;
    }
  }
  // int err = process(mInProcessdRequest.get());  // execute
  run(mInProcessdRequest);

  std::atomic_thread_fence(std::memory_order_acq_rel);

  VideoReprocPipeBase::transitState_locked(ENQUE);
  return E_OK;
}

void VideoReprocPipeYuvMcnr2Pass::run(std::shared_ptr<Request>& req) {
  PerframeYuvMcnr2Pass* pf =
    static_cast<PerframeYuvMcnr2Pass*>(req->perframe.get());

  auto requestNo = req->requestId;
  LOGI("requestNo %d is2Pass(%d)", requestNo, pf->is2PassMode);

  char tagName[80] = {0};
  SPRINT(tagName, sizeof(tagName), "VRP2PASS-Request|%d|request:%d",
                                    requestNo, requestNo);
  FUNCTION_TRACE_ASYNC_BEGIN(tagName, requestNo);

  auto req_2pass = make2PassRequests(req);
  if (pf->is2PassMode) {
    int err = mVrp_pass1->enque(req_2pass);
  } else {
    PerframeYuvMcnr2Pass* pf_prev =
      req->prevRequest?
        static_cast<PerframeYuvMcnr2Pass*>(req->prevRequest->perframe.get()) :
        nullptr;

    if (pf_prev && pf_prev->is2PassMode) {
      std::unique_lock<std::mutex> lock(pf_prev->mNextEnqueLock);

      if (!pf_prev->mNextEnqueReady) {
        LOGI("req %d wait for previous enque done", req->requestId);
        pf_prev->mNextEnqueCond.wait(lock);
      }

      int err = mVrp_pass2->enque(req_2pass);
    } else {
      // use 2nd pass MCNR in 1Pass mode
      int err = mVrp_pass2->enque(req_2pass);
    }
  }
}

void VideoReprocPipeYuvMcnr2Pass::make2PassConfigs(
  std::shared_ptr<Config>& config) {
  ConfigYuvMcnr2Pass* cfg =
        static_cast<ConfigYuvMcnr2Pass*>(config.get());
  auto buildStreamInfo =
    [](std::shared_ptr<IImageStreamInfo>& streamInfo,
       EImageFormat format,
       MSize size) {
      auto builder = ImageStreamInfoBuilder();
      builder.setImgFormat(format);
      builder.setImgSize(size);
      streamInfo = builder.build();
    };

  auto setCommonConfig =
    [](ConfigYuvMcnr* dst,
       ConfigYuvMcnr* src) {
      dst->useCallbackThread = false;
      dst->sensorIds = src->sensorIds;
      dst->masterId = src->masterId;
      dst->dsLevel = src->dsLevel;
      dst->enableInlineWarp = false;
      dst->fps = src->fps;
      dst->layer = src->layer;
      dst->zoomReserveMargin = src->zoomReserveMargin;
      dst->useHWMM = src->useHWMM;
      dst->useAIColor = src->useAIColor;
      dst->previousTNC = src->previousTNC;
      dst->useAISeg = src->useAISeg;
    };

  // 1st pass config
  {
    mConfig_pass1 = std::make_shared<ConfigYuvMcnr>();
    // input streams
    // set tME stream config
    for (auto sensorId : cfg->sensorIds) {
      auto& inStreamMap = cfg->mInStreamMap[sensorId];
      auto& inStreamMap_pass1 = mConfig_pass1->mInStreamMap[sensorId];

      inStreamMap_pass1.inputMain = inStreamMap.inputMain;
      inStreamMap_pass1.inputScaled0 = inStreamMap.inputScaled0;
      inStreamMap_pass1.inputStat0 = inStreamMap.inputStat0;
      inStreamMap_pass1.inputTStat0 = inStreamMap.inputStat0;
    }
    // ouput streams
    auto& f0Stream = cfg->mInStreamMap[cfg->masterId].inputMain;
    auto& f1Stream = cfg->mInStreamMap[cfg->masterId].inputScaled0;

    auto f0Size = f0Stream->getImgSize();
    auto f1Size = f1Stream ? f1Stream->getImgSize() :
                             f0Size / getF0DsFactor(cfg->dsLevel);
    auto f0Format = decidePass2InputFormat(
                      static_cast<EImageFormat>(f0Stream->getImgFormat()));
    auto f1Format = decidePass2InputFormat(
                      static_cast<EImageFormat>(f1Stream->getImgFormat()));

    buildStreamInfo(mConfig_pass1->outputMain, f0Format, f0Size);
    buildStreamInfo(mConfig_pass1->outputTiny, f1Format, f1Size);

    // settings
    setCommonConfig(mConfig_pass1.get(), cfg);
    mConfig_pass1->enablePQ = false;
    mConfig_pass1->customHint = CUSTOM_HINT_PASS1;
    mConfig_pass1->dynamicInput = cfg->dynamicInput;
  }
  // 2nd pass config
  {
    mConfig_pass2 = std::make_shared<ConfigYuvMcnr>();
    // input streams
    for (auto& sid : cfg->sensorIds) {
      mConfig_pass2->mInStreamMap[sid].inputMain = mConfig_pass1->outputMain;
      mConfig_pass2->mInStreamMap[sid].inputScaled0 = mConfig_pass1->outputTiny;
      mConfig_pass2->mInStreamMap[sid].inputStat0 =
        cfg->mInStreamMap[cfg->masterId].inputStat0;
      mConfig_pass2->mInStreamMap[sid].inputTStat0 =
        cfg->mInStreamMap[cfg->masterId].inputStat0;
      mConfig_pass2->mInStreamMap[sid].warpTable =
        cfg->mInStreamMap[cfg->masterId].warpTable;
      mConfig_pass2->mInStreamMap[sid].tWarpTable =
        cfg->mInStreamMap[cfg->masterId].warpTable;
    }
    // ouput streams
    mConfig_pass2->outputMain = cfg->outputMain;
    mConfig_pass2->outputMain2 = cfg->outputMain2;
    mConfig_pass2->outputTiny = cfg->outputTiny;
    // settings
    setCommonConfig(mConfig_pass2.get(), cfg);
    mConfig_pass2->enablePQ = cfg->enablePQ;
    // set inline on 2nd pass for seamless switch
    mConfig_pass2->enableInlineWarp = cfg->enableInlineWarp;
    mConfig_pass2->warpMapRatio = cfg->warpMapRatio;
    mConfig_pass2->dynamicInput =
      (cfg->dynamicInput != ConfigYuvMcnr::DynamicInput::NONE) ?
        cfg->dynamicInput : ConfigYuvMcnr::DynamicInput::ME;
    mConfig_pass2->usePFT = cfg->usePFT;
    mConfig_pass2->customHint = CUSTOM_HINT_PASS2;
  }
}

EImageFormat VideoReprocPipeYuvMcnr2Pass::decidePass2InputFormat(
  EImageFormat pass1InFormat) {
  EImageFormat pass2Format = eImgFmt_UNKNOWN;
  if (isYuvb10Format(pass1InFormat)) {
    pass2Format = eImgFmt_YUV_P010;
  } else if (isYuvb12Format(pass1InFormat)) {
    pass2Format = eImgFmt_YUV_P012;
  } else {
    auto bppIn = queryPlaneBitsPerPixel(pass1InFormat, 0);
    switch (bppIn) {
      case 8:
        pass2Format = eImgFmt_NV21;
        break;
      case 10:
        pass2Format = eImgFmt_MTK_YUV_P010;
        break;
      case 12:
        pass2Format = eImgFmt_MTK_YUV_P012;
        break;
      default:
        pass2Format = F0_FORMAT_PASS2;
    }
  }
  LOGI("pass1 in: %d, decided pass2 in: %d", pass1InFormat, pass2Format);

  return pass2Format;
}

std::shared_ptr<Request> VideoReprocPipeYuvMcnr2Pass::make2PassRequests(
  std::shared_ptr<Request>& req) {
  FUNCTION_TRACE_F_BEGIN("make2PassRequests:%d", req->requestId);
  if (mWorkingBufferThread.joinable()) {
    FUNCTION_TRACE_NAME("wait bufferpool allocation");
    LOGI("wait for working buffer allocation done +");
    mWorkingBufferThread.join();
    LOGI("wait for working buffer allocation done -");
  }

  PerframeYuvMcnr2Pass* pf =
        static_cast<PerframeYuvMcnr2Pass*>(req->perframe.get());

  std::shared_ptr<Request> req_pass2;
  req_pass2 = std::make_shared<Request>();
  req_pass2->requestId = req->requestId;
  req_pass2->perframe = std::make_shared<PerframeYuvMcnr2Pass>();

  if (pf->is2PassMode) {
    std::shared_ptr<Request> req_pass1 = std::make_shared<Request>();
    req_pass1->requestId = req->requestId;
    req_pass1->perframe = std::make_shared<PerframeYuvMcnr2Pass>();

    // fill I/O for 1st pass
    PerframeYuvMcnr2Pass* pf_pass1 =
      static_cast<PerframeYuvMcnr2Pass*>(req_pass1->perframe.get());
    {
      pf_pass1->parent = req;
      pf_pass1->nextRequest = req_pass2;
      // set input
      pf_pass1->sensorId = pf->sensorId;
      pf_pass1->inputMain = pf->inputMain;
      pf_pass1->inputScaled0 = pf->inputScaled0;
      pf_pass1->inputStat0 = pf->inputStat0;
      pf_pass1->inputTStat0 = pf->inputTStat0;
      pf_pass1->inputAppMeta = pf->inputAppMeta;
      pf_pass1->inputHalMeta = pf->inputHalMeta;
      pf_pass1->outputAppMeta = pf->outputAppMeta;
      pf_pass1->outputHalMeta = pf->outputHalMeta;

      // set output working buffer
      pf_pass1->outputMain = mPool_f0->acquireBuffer();
      pf_pass1->outputTiny = mPool_f1->acquireBuffer();
      pf->mWorkingBuf_f0 = pf_pass1->outputMain;
      pf->mWorkingBuf_f1 = pf_pass1->outputTiny;

      pf_pass1->customHint = CUSTOM_HINT_PASS1;
      pf_pass1->enablePQ = false;
    }

    // fill I/O for 2nd pass
    PerframeYuvMcnr2Pass* pf_pass2 =
      static_cast<PerframeYuvMcnr2Pass*>(req_pass2->perframe.get());
    pf_pass2->descriptor = pf->descriptor;
    {
      // reference the original request
      pf_pass2->parent = req;
      // set input F0/F1
      pf_pass2->sensorId = pf->sensorId;
      pf_pass2->inputMain = pf_pass1->outputMain;
      pf_pass2->inputScaled0 = pf_pass1->outputTiny;
      pf_pass2->inputWarpMap = pf->inputWarpMap;
      pf_pass2->inputTWarpMap = pf->inputTWarpMap;
      pf_pass2->inputAppMeta = pf->inputAppMeta;
      pf_pass2->inputHalMeta = pf->inputHalMeta;
      pf_pass2->outputAppMeta = pf->outputAppMeta;
      pf_pass2->outputHalMeta = pf->outputHalMeta;

      // set output working buffer
      pf_pass2->outputMain = pf->outputMain;
      pf_pass2->outputMain2 = pf->outputMain2;
      pf_pass2->outputTiny = pf->outputTiny;

      pf_pass2->customHint = CUSTOM_HINT_PASS2;
      pf_pass2->enablePQ = pf->enablePQ;
    }

    return req_pass1;
  } else {
    PerframeYuvMcnr2Pass* pf_pass2 =
      static_cast<PerframeYuvMcnr2Pass*>(req_pass2->perframe.get());
    pf_pass2->descriptor = pf->descriptor;
    pf_pass2->parent = req;
    // set input F0/F1
    pf_pass2->sensorId = pf->sensorId;
    pf_pass2->inputMain = pf->inputMain;
    pf_pass2->inputScaled0 = pf->inputScaled0;
    pf_pass2->inputStat0 = pf->inputStat0;
    pf_pass2->inputTStat0 = pf->inputTStat0;
    pf_pass2->inputWarpMap = pf->inputWarpMap;
    pf_pass2->inputTWarpMap = pf->inputTWarpMap;
    pf_pass2->inputAppMeta = pf->inputAppMeta;
    pf_pass2->inputHalMeta = pf->inputHalMeta;
    pf_pass2->outputAppMeta = pf->outputAppMeta;
    pf_pass2->outputHalMeta = pf->outputHalMeta;

    // set output working buffer
    pf_pass2->outputMain = pf->outputMain;
    pf_pass2->outputMain2 = pf->outputMain2;
    pf_pass2->outputTiny = pf->outputTiny;

    pf_pass2->enablePQ = pf->enablePQ;

    return req_pass2;
  }
  FUNCTION_TRACE_F_END();
}


void VideoReprocPipeYuvMcnr2Pass::finishRequest(
  std::shared_ptr<Request> request,
  bool isLastRequest /* = false */) {
  PerframeYuvMcnr2Pass* pf =
        static_cast<PerframeYuvMcnr2Pass*>(request->perframe.get());

  auto requestNo = request->requestId;

  std::vector<std::shared_ptr<mcam::IImageBufferHeap>> completedBufs;
  if (pf->inputMain) {
    completedBufs.push_back(pf->inputMain->getImageBufferHeap());
  }
  if (pf->inputScaled0) {
    completedBufs.push_back(pf->inputScaled0->getImageBufferHeap());
  }
  if (pf->inputTStat0) {
    if (!mIsKeepME)   // no need to return tME if kept by vrp
      completedBufs.push_back(pf->inputTStat0->getImageBufferHeap());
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

  if (pf->outputMain) {
    completedBufs.push_back(pf->outputMain->getImageBufferHeap());
  }
  if (pf->outputMain2) {
    completedBufs.push_back(pf->outputMain2->getImageBufferHeap());
  }
  if (pf->outputTiny) {
    completedBufs.push_back(pf->outputTiny->getImageBufferHeap());
  }

  if (!mIsKeepME || isLastRequest) {
    if (pf->inputStat0) {
      completedBufs.push_back(pf->inputStat0->getImageBufferHeap());
    }
  }

  releaseWorkingBuffer(pf);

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
    }
    if (pf_prev->inputWarpMap) {
      resp->completedBufs.push_back(
        pf_prev->inputWarpMap->getImageBufferHeap());
    }

    onRequestProcessed(std::move(resp));
  }

  // compose Final Response
  auto resp    = std::make_shared<Response>();
  resp->status = Response::OK;
  resp->pMetaRet = pf->outputAppMeta;
  resp->pMetaHal = pf->outputHalMeta;
  resp->bCompleted = (isLastRequest || !isKeepPrevFrame()) ? true : false;
  resp->bLastMeta = true;
  resp->completedBufs = completedBufs;
  resp->req = std::move(request);

  onRequestProcessed(std::move(resp));

  char tagName[80] = {0};
  SPRINT(tagName, sizeof(tagName), "VRP2PASS-Request|%d|request:%d",
                                    requestNo, requestNo);
  FUNCTION_TRACE_ASYNC_END(tagName, requestNo);
}

void VideoReprocPipeYuvMcnr2Pass::initBufferPool(
  const std::shared_ptr<Vrp::Config>& config) {
  ConfigYuvMcnr2Pass* cfg =
    static_cast<ConfigYuvMcnr2Pass*>(config.get());
  int forceBufNum = NSCam::Utils::Properties::property_get_int32(
                      "vendor.debug.camera.vrp2pass.workingBufNum", 0);

  int bufNum = (forceBufNum)? forceBufNum : WORKINGBUF_NUM;

  auto& f0Stream = mConfig_pass2->mInStreamMap[cfg->masterId].inputMain;
  auto& f1Stream = mConfig_pass2->mInStreamMap[cfg->masterId].inputScaled0;

  MSize f0Size = f0Stream->getImgSize();
  MSize f1Size = f1Stream->getImgSize();
  EImageFormat f0Format = static_cast<EImageFormat>(f0Stream->getImgFormat());
  EImageFormat f1Format = static_cast<EImageFormat>(f1Stream->getImgFormat());

  auto ceateBufferPool =
    [](std::shared_ptr<ImageBufferPool>& pool,
       const char* name,
       EImageFormat format,
       MSize size,
       size_t strideAlignInByte = 0) {
      ImageBufferPool::ImgBufInfo bufInfo;
      bufInfo.format = format;
      bufInfo.size = size;
      bufInfo.strideAlignInByte = strideAlignInByte;
      pool = ImageBufferPool::create("VRP", name, bufInfo);
    };

  ceateBufferPool(mPool_f0, "2pass-f0", f0Format, f0Size,
                  64 * queryPlaneBitsPerPixel(f0Format, 0) / 8);
  ceateBufferPool(mPool_f1, "2pass-f1", f1Format, f1Size,
                  64 * queryPlaneBitsPerPixel(f1Format, 0) / 8);

  // allocate working buffer async to reduce init time
  mWorkingBufferThread = std::thread([this, bufNum] {
    mPool_f0->alloc(bufNum);
    mPool_f1->alloc(bufNum);
  });
}

void VideoReprocPipeYuvMcnr2Pass::getHistoryBuffer(PerframeYuvMcnr* pf) {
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
    LOGI("have ME but no tME, use ME chache, tme:%p, update meCache: %p",
          tME.get(), pf->inputStat0.get());
  }
  if (mIsKeepWarpMap) {
    auto tWarpMap = mWarpMapCache.getPrev(pf->sensorId);
    pf->inputTWarpMap = (tWarpMap == nullptr) ? pf->inputWarpMap : tWarpMap;

    mWarpMapCache.update(pf->sensorId, pf->inputWarpMap);
    LOGI("have warpmap but no previous warpmap, use warpmap chache, "
          "tWarp:%p, update meCache: %p",
          tWarpMap.get(), pf->inputWarpMap.get());
  }
}

void VideoReprocPipeYuvMcnr2Pass::releaseWorkingBuffer(
  PerframeYuvMcnr2Pass* pf) {
  if (pf->mWorkingBuf_f0) {
    mPool_f0->returnBuffer(std::move(pf->mWorkingBuf_f0));
  }
  if (pf->mWorkingBuf_f1) {
    mPool_f1->returnBuffer(std::move(pf->mWorkingBuf_f1));
  }
}

Vrp2PassCallback::Vrp2PassCallback(
    std::shared_ptr<VideoReprocPipeYuvMcnr2Pass> vrp2Pass) {
  mVrp2Pass = vrp2Pass;
}

void Vrp2PassCallback::onProcessed(
  std::shared_ptr<Response>&& resp) {
  std::lock_guard<std::mutex> lk(mLock);
  // enque to pass2
  auto vrp2Pass = mVrp2Pass.lock();
  if (vrp2Pass == nullptr) {
    LOGE("vrp2Pass is NULL");
  }

  PerframeYuvMcnr2Pass* pf =
    static_cast<PerframeYuvMcnr2Pass*>(resp->req->perframe.get());

  if (pf->nextRequest) {
    PerframeYuvMcnr2Pass* pf_pass2 =
      static_cast<PerframeYuvMcnr2Pass*>(pf->nextRequest->perframe.get());

    for (auto& bufferHeap : resp->completedBufs) {
      if (bufferHeap.get() == pf_pass2->inputMain->getImageBufferHeap().get()) {
        PerframeYuvMcnr2Pass* pf_parent =
          static_cast<PerframeYuvMcnr2Pass*>(pf->parent->perframe.get());

        // yield ownership of nextNequest
        vrp2Pass->mVrp_pass2->enque(std::move(pf->nextRequest));

        {
          std::unique_lock<std::mutex> lock(pf_parent->mNextEnqueLock);
          pf_parent->mNextEnqueReady = true;
        }
        pf_parent->mNextEnqueCond.notify_all();

        break;
      }
    }
  } else {
    auto& request = pf->parent;
    vrp2Pass->finishRequest(request);
  }
}

};  // namespace Vrp
};  // namespace NSCam
