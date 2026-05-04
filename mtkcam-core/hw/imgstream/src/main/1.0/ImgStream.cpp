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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#define LOG_TAG "ImgStream"

#include "hw/imgstream/src/main/1.0/ImgStream.h"

#include <list>
#include <map>
#include <memory>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "hw/CtrlMeta.h"

#include "imgstream-internal/custom/imgstream-custom.h"
#include "ImgstreamRequestTrack.h"
#include "ImgS-Aee.h"
#include "ImgS-Compiler.h"
#include "ImgS-Dumpstate.h"
#include "ImgS-LogTool.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Properties.h"
#include "ImgS-Timespec.h"
#include "ImgS-Trace.h"

DECLARE_LOG_VARIABLES(ImgStream);

namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
static const size_t kCtrlMetaSizeInBytes =
    NSCam::NSImgStream::getCtrlMetaSizeInBytes();
static IFrameSyncTokenMgr& gFrameSyncTokenMgr = IFrameSyncTokenMgr::get();

/******************************************************************************
 *
 ******************************************************************************/
void ImgStream::dumpState(NSCam::IPrinter* printer) {
  auto toString_InitState = [](InitState o) -> const char* {
    switch (o) {
      case InitState::kUninit:            return "[kUninit]";
      case InitState::kUninitInProgress:  return "[kUninitInProgress]";
      case InitState::kInit:              return "";
      default:                            return "";
    }
  };
  printer->printFormatLine(
      "%s%s tid:%-5d %014" PRIx64 "(%s) %p .mMemMode=%d .mUserParam=%s",
      toString_InitState(mInitState.load(std::memory_order_relaxed)),
      convertToFormattedLogTime(mCreationTS).c_str(),
      mCreationTid,
      mUserId.u64(), mUserId.c_str(), this, mMemMode,
      toString(mUserParam).c_str());


  std::unique_lock<std::mutex> _lInitOpsLock(mInitOpsLock, std::defer_lock);
  if (!_lInitOpsLock.try_lock()) {
    printer->printLine("Cannot lock mInitOpsLock...");
    return;
  }

  if (auto m = mEventMonitor) {
    m->dumpState(printer);
  }
  if (auto p = mTimeGuard) {
    p->dumpState(printer);
  }

  {
    mReqInfoListLock.lock();
    auto reqInfoList = mReqInfoList;
    mReqInfoListLock.unlock();
    for (auto const& requestInfo : reqInfoList) {
      if (!requestInfo)
        continue;
      printer->printFormatLine("%s", ::toString(*requestInfo).c_str());
    }
  }
  if (auto p = mRequestInfoMgr) {
    p->dumpState(printer);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
ImgStream::ImgStream(const EIGHTCC& UserId) :
    mUserId(UserId),
    mCreationTid(static_cast<int>(gettid())),
    mpImgStreamMgr(ImgStreamMgr::getInstance()),
    mThisValue((uint64_t)this),
    mV4L2Mode(mpImgStreamMgr->getV4L2Mode()) {
  getCurrentLogTime(mCreationTS);
  {
    mDumpDmaPortEn = imgs_property_get_int32(
        "vendor.camera.dumpdmaport.en", 0);
    mDumpSpecificPortIdx = imgs_property_get_int32(
        "vendor.camera.dumpspecificportidx.en", 0);
    mDumpImgPortBufsEnabled = (mDumpDmaPortEn > 0 || mDumpSpecificPortIdx > 0);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void ImgStream::onLastStrongRef() {
  if (cc_unlikely(mInitState == InitState::kInit)) {
    MY_LOGE("%s doesn't call uninit(). this:%p", mUserId.c_str(), this);
    uninit();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
MBOOL ImgStream::init(const ImgInitParam& rUserParam) {
  IMGS_TRACE_FMT_NAME(I_INIT, "ImgStream::init %s", mUserId.c_str());
  std::lock_guard<std::mutex> _l(mInitOpsLock);

  SCOPED_CALLBACK([&, this](char where) {
    IMGS_LOGI(
        "[ImgStream::init] %c "
        "mMemMode=%d "
        "userid=%" PRIx64 "(%s) this:%p %s mThisValue(0x%" PRIx64 ")",
        where, mMemMode, mUserId.u64(), mUserId.c_str(), this,
        toString(rUserParam).c_str(), mThisValue);
  });

  if (rUserParam.mMaxNumOfInflightRequests != 0) {
    mMaxRequestInfoNum = rUserParam.mMaxNumOfInflightRequests;
  } else {
    mMaxRequestInfoNum = imgs_property_get_int32(
        "persist.vendor.camera.imgstream.defaultMaxRequestInfoNum",
        mMaxRequestInfoNum);
    MY_LOGW("%s doesn't specify mMaxNumOfInflightRequests. Use #%u by default",
            mUserId.c_str(), mMaxRequestInfoNum);
  }
  {
    mUserParam = rUserParam;
    bool ret = mpImgStreamMgr->init(
                  mUserId, shared_from_this(), mUserParam,
                  mMemMode /*out*/);
    if (cc_unlikely(!ret)) {
      MY_LOGE("ImgStreamMgr::init failed!! %s", mUserId.c_str());
      return false;
    }
  }
  {
    mEventMonitor = IEpollMonitor::make(mUserId.c_str());
    MY_LOGF_IF(!mEventMonitor, "IEpollMonitor::make");
    mThreadHandler = ThreadLoopHandler::make();
    MY_LOGF_IF(!mThreadHandler, "ThreadLoopHandler::make");
    mThreadHandler->setThreadName(mEventMonitor->getName());
    mThreadHandler->run(mEventMonitor);
  }
  {
    mHeaderDescBufOps = makeHeaderDescBufOps(mMemMode);
    MY_LOGF_IF(!mHeaderDescBufOps, "Bad makeHeaderDescBufOps");
  }
  if (mV4L2Mode == V4L2_MODE_SINGLE_DEVICE) {
    mSinglenodeDescBufOps = makeSinglenodeDescBufOps(mMemMode);
    MY_LOGF_IF(!mSinglenodeDescBufOps, "Bad makeSinglenodeDescBufOps");
  }
  {
    mMaxFrameNumPerRequest = getSWConfigs().FRAME_NUM_PER_REQUEST[mMemMode];
  }
  {
    mEnqueParams0.userId = mUserId;
    mEnqueParams0.instance = mThisValue;
    mEnqueParams0.pInitParam = &mUserParam;
    mEnqueParams0.pHeaderDescBufOps = mHeaderDescBufOps.get();
    mEnqueParams0.pSNDescBufOps = mSinglenodeDescBufOps.get();
  }
  {
    mTimeGuard = IRequestTimeGuard::make(
        mUserId.c_str(),
        weak_from_this(),
        std::bind(&ImgStream::onTimeout, this),
        mReqInfoListLock, mReqInfoList);
    MY_LOGF_IF(!mTimeGuard, "Bad mTimeGuard");
    if (auto m = mpImgStreamMgr->getTimeguardEventMonitor()) {
      m->attach(mTimeGuard->getTimer().get(),
                mTimeGuard->getTimer()->getEventType());
    }
  }
  {
    bool ret = initResource();
    MY_LOGF_IF(!ret, "initResource");
  }

  // Since a user may call enque() from different threads (due to thread pool)
  // every time, we try to add some specific users' symbols to easily analyze
  // a per-user mips via a parser in PC.
  // Take "S_DIP-A" as an example, its symbol is like this:
  // NSCam::NSImgStream::ImgStream::enqueRequest<18345696336043859ul,
  {
    #define SET_ENQUE_FROM_USER(_username_)                                   \
          case EIGHTCC(_username_).u64(): {                                   \
            constexpr uint64_t id = EIGHTCC(_username_).u64();                \
            mEnqueRequest = std::bind(&ImgStream::enqueRequest<id>,           \
                                      this, std::placeholders::_1);           \
            break;                                                            \
          }
    switch (mUserId.u64()) {
      SET_ENQUE_FROM_USER("S_DIP-A")
      SET_ENQUE_FROM_USER("S_DS-A")
      SET_ENQUE_FROM_USER("S_ME-A")
      SET_ENQUE_FROM_USER("warp_p")
      SET_ENQUE_FROM_USER("warp_r")
      default:
        mEnqueRequest = std::bind(&ImgStream::enqueRequest<0>,
                                  this, std::placeholders::_1);
        break;
    }
  }

  mInitState = InitState::kInit;
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
MBOOL ImgStream::uninit() {
  IMGS_TRACE_FMT_NAME(I_INIT, "ImgStream::uninit %s", mUserId.c_str());

  std::lock_guard<std::mutex> _l(mInitOpsLock);

  SCOPED_CALLBACK([&, this](char where) {
    IMGS_LOGI(
        "[ImgStream::uninit] %c "
        "userid=%" PRIx64 "(%s) this:%p",
        where, mUserId.u64(), mUserId.c_str(), this);
  });

  if (cc_unlikely(mInitState != InitState::kInit)) {
    MY_LOGE(
        "You didn't call ImgStream::init(), or init() failed before uninit()."
        " Please check it!!. this:%p", this);
    return false;
  }

  mInitState = InitState::kUninitInProgress;

  {
    while (cc_unlikely(!mReqInfoList.empty())) {
      MY_LOGW("%s: There're still %zu RequestInfo",
              mUserId.c_str(), mReqInfoList.size());
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    while (mInsideRequestCallback.load(std::memory_order_acquire) != -1) {
      MY_LOGW("%s: Request callback is not finished. %s "
              "mInsideRequestCallback=%d tid=%d",
              mUserId.c_str(),
              (mInsideRequestCallback.load() == ::gettid()
                ? "Deadlock (call uninit on callback thread)" : ""),
              mInsideRequestCallback.load(), ::gettid());
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }

  if (mTimeGuard) {
    if (auto m = mpImgStreamMgr->getTimeguardEventMonitor()) {
      m->detach(mTimeGuard->getTimer().get());
    }
    mTimeGuard = nullptr;
  }

  {
    bool ret = mpImgStreamMgr->uninit(mUserId, this,
               mMemMode,
               mUserParam, mThisValue);
    if (cc_unlikely(!ret)) {
      MY_LOGE("ImgStreamMgr::uninit failed!! %s", mUserId.c_str());
      return false;
    }
  }
  {
    if (mThreadHandler) {
      mThreadHandler->requestExitAndWait();
      mThreadHandler = nullptr;
    }
    mEventMonitor = nullptr;
  }
  {
    deinitResource();
  }

  mInitState = InitState::kUninit;
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void
ImgStream::initRequestInfo(RequestInfo& reqInfo) {
  {
    reqInfo.userId = mUserId;
    reqInfo.memMode = mMemMode;
    reqInfo.handleRequestDone = std::bind(
        &ImgStream::handleRequestDone, this,
        std::placeholders::_1, std::placeholders::_2);
  }
  {
    auto request = mpImgStreamMgr->createRequest();
    MY_LOGF_IF(!request, "ImgStreamMgr::createRequest");
    reqInfo.request = request;
    request->setCookie(&reqInfo);
    request->setMonitor(mEventMonitor);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ImgStream::initResource() {
  {
    auto mgr = IRequestInfoMgr::make(mUserId, mMaxRequestInfoNum);
    MY_LOGF_IF(!mgr, "IRequestInfoMgr::make");
    mRequestInfoMgr = mgr;
    mRequestInfoMgr->init(
        std::bind(&ImgStream::initRequestInfo, this,
                  std::placeholders::_1));
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void
ImgStream::deinitResource() {
  if (mRequestInfoMgr) {
    mRequestInfoMgr->uninit();
    mRequestInfoMgr = nullptr;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void ImgStream::handleIRequestDone(IRequest* request) {
  if (cc_unlikely(!request))
    return;
  auto requestInfo = reinterpret_cast<RequestInfo*>(request->getCookie());
  if (cc_unlikely(!requestInfo))
    return;
  reqtrack::doneToSubmodule(requestInfo->pTrack, kReqTrack_Subflow_ImgStream);
  if (cc_likely(requestInfo->handleRequestDone)) {
    requestInfo->handleRequestDone(requestInfo, request->getStatus());
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void ImgStream::handleRequestDone(RequestInfo* requestInfo, int status) {
  if (cc_likely(status == IRequest::OK)) {
    handleRequestSuccess(requestInfo);
    return;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void ImgStream::handleRequestSuccess(RequestInfo* requestInfo) {
  auto requestFd = requestInfo->request->getRequestFD();
  auto memMode = requestInfo->memMode;
  auto pParams = requestInfo->pParams;

  mInsideRequestCallback.store(::gettid(), std::memory_order_release);

  // Dump
  {
    MY_LOGK("request done %s", ::toString(*requestInfo).c_str());
    if (cc_unlikely(mDumpImgPortBufsEnabled)) {
      dumpImgStreamImgPortBufs(requestInfo);
    }
  }

  // Recycle resources: pParams dependent
  {
    for (auto const& frameParam : pParams->mvFrameParams) {
      gFrameSyncTokenMgr.releaseNotifySyncTokens(
          const_cast<std::list<uint32_t>&>(frameParam.mSyncTokenNotifyList),
          requestFd, mThisValue, mUserId);
      gFrameSyncTokenMgr.releaseWaitSyncTokens(
          const_cast<std::list<uint32_t>&>(frameParam.mSyncTokenWaitList),
          requestFd, mThisValue, mUserId);
    }
  }

  // Reset pParams
  requestInfo->pParams = nullptr;

  // Trigger a callback.
  {
    IMGS_TRACE_FMT_NAME(I_CB,
        "PCB|Imgsys MWFrame:%d MWReq:%d requestFd:%d user:%s",
        pParams->mFrameNo, pParams->mRequestNo, requestFd, mUserId.c_str());

    auto& tsStart = requestInfo->request->getDebugInfo()->
        ts[RequestDebugInfo::TS_REQUEST_DONE_CALLBACK_TO_USER_START];
    getCurrentLogTime(tsStart);
    reqtrack::doneToUser(requestInfo->pTrack);
    {
      auto pfnCB = (pParams->_pfnCB ? pParams->_pfnCB : pParams->mpfnCB);
      pfnCB(std::move(pParams));  // pParams is invalid after this.
    }
    reqtrack::doneFromUserCallback(requestInfo->pTrack);
    auto& tsEnd = requestInfo->request->getDebugInfo()->
        ts[RequestDebugInfo::TS_REQUEST_DONE_CALLBACK_TO_USER_END];
    getCurrentLogTime(tsEnd);
    int64_t durationNS = difftimeInNs(tsEnd, tsStart);
    if (cc_unlikely(durationNS >= CALLBACK_REQUEST_TO_USER_OVERTIME_NS_LOGD)) {
      if (durationNS >= CALLBACK_REQUEST_TO_USER_OVERTIME_NS_LOGW) {
        MY_LOGW("Request done callback to %s takes %g ms (>=%g ms) %s",
                mUserId.c_str(),
                (durationNS / 1000000.0f),
                (CALLBACK_REQUEST_TO_USER_OVERTIME_NS_LOGW / 1000000.0f),
                ::toString(*requestInfo).c_str());
      } else {
        MY_LOGD("Request done callback to %s takes %g ms %s",
                mUserId.c_str(),
                (durationNS / 1000000.0f),
                ::toString(*requestInfo).c_str());
      }
    }
  }
#if 1
  std::list<RequestInfo*> list;
  {
    std::lock_guard<std::mutex> _l(mReqInfoListLock);
    for (auto it = mReqInfoList.begin(); it != mReqInfoList.end(); it++) {
      if ((*it) == requestInfo &&
          (*it)->request->getRequestFD() == requestFd) {
        requestInfo->done = true;
        bool isFront = (mReqInfoList.begin() == it);
        list.splice(list.end(), mReqInfoList, it);
        mTimeGuard->deregisterRequestGuard(
            (!isFront || mReqInfoList.empty() ? nullptr
                      : &mReqInfoList.front()->enqueTs_Mono));
        break;
      }
    }
  }
#endif

  // Recycle resources: pParams independent
  {
    {
      mpImgStreamMgr->releaseVNDescBuf(memMode, requestInfo->listVNDescBuf);
    }
    {
      requestInfo->pCMBuf = nullptr;
      mpImgStreamMgr->releaseCtrlMetaBuf(memMode, requestInfo->listCtrlMetaBuf);
    }
    mRequestInfoMgr->release(list);
  }

lbExit:
  mInsideRequestCallback.store(-1, std::memory_order_release);
}

/******************************************************************************
 *
 ******************************************************************************/
void ImgStream::onTimeout() {
#if 0  // Imgsys daemon will dump DMA buffers for HW hang cases.
  {  // Dump image buffers of 1st request. Risk: not the right request.
    std::lock_guard<std::mutex> _l(mReqInfoListLock);
    if (!mReqInfoList.empty()) {
      dumpImgPortBufsOnTimeout(mReqInfoList.front());
    }
  }
#endif
  mpImgStreamMgr->notifyTimeout();
}

/******************************************************************************
 *
 ******************************************************************************/
void ImgStream::dumpImgStreamImgPortBufs(const RequestInfo* requestInfo) {
  if (mDumpDmaPortEn > 0 || mDumpSpecificPortIdx > 0) {
    char szTmp[DUMP_PATH_SIZE];
    const auto& pParams = requestInfo->pParams;
    int requestFd = requestInfo->request->getRequestFD();
    size_t frameIdx = 0;
    for (const auto& frame : requestInfo->pParams->mvFrameParams) {
      for (const auto& io : frame.mvOut) {
        if (mDumpDmaPortEn == 1 ||
            mDumpSpecificPortIdx == io.mPortIdx) {
          auto imgbuf = io.mBuffer.get();
          bool ret = getPortDumpPath(GetPortDumpPathParams{
              szTmp, sizeof(szTmp), "Out", io.mPortIdx, imgbuf,
              pParams->mRequestNo, pParams->mFrameNo, requestFd, frameIdx});
          if (ret)
            imgbuf->saveToFile(szTmp);
        }
      }
      for (const auto& io : frame.mvIn) {
        if (mDumpDmaPortEn == 1 ||
            mDumpSpecificPortIdx == io.mPortIdx) {
          auto imgbuf = io.mBuffer.get();
          bool ret = getPortDumpPath(GetPortDumpPathParams{
              szTmp, sizeof(szTmp), "In", io.mPortIdx, imgbuf,
              pParams->mRequestNo, pParams->mFrameNo, requestFd, frameIdx});
          if (ret)
            imgbuf->saveToFile(szTmp);
        }
      }
      frameIdx++;
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void ImgStream::dumpImgPortBufsOnTimeout(const RequestInfo* requestInfo) {
  if (!requestInfo)
    return;

  const auto& pParams = requestInfo->pParams;
  int requestFd = requestInfo->request->getRequestFD();
  size_t frameIdx = 0;
  for (const auto& frame : pParams->mvFrameParams) {
    bool isWpeUFO = false;
    for (const auto& io : frame.mvIn) {
      auto portIdx = io.mPortIdx;
      auto fmt = io.mBuffer->getImgFormat();
      if ((portIdx == NSCam::NSImgStream::IMG_PORT_WPE_TNR_WPEI ||
            portIdx == NSCam::NSImgStream::IMG_PORT_WPE_WPEI) &&
          (fmt == eImgFmt_UFBC_YUV_P010 ||
           fmt == eImgFmt_UFBC_NV12 ||
           fmt == eImgFmt_UFBC_YUV_P012)) {
        isWpeUFO = true;
        break;
      }
    }
    if (isWpeUFO) {
      char szTmp[DUMP_PATH_SIZE];
      for (const auto& io : frame.mvIn) {
        auto imgbuf = io.mBuffer.get();
        bool ret = getPortDumpPath(GetPortDumpPathParams{
            szTmp, sizeof(szTmp), "In", io.mPortIdx, imgbuf,
            pParams->mRequestNo, pParams->mFrameNo, requestFd, frameIdx});
        if (ret)
          imgbuf->saveToFile(szTmp);
      }
    }
    frameIdx++;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ImgStream::
validateUserImgParams(
    const std::shared_ptr<const ImgParams>& params) {
  if (cc_unlikely(!params->mpfnCB)) {
    MY_LOGE("Package callback function can't be NULL!!");
    return false;
  }

  const size_t frameNum = params->mvFrameParams.size();
  if (cc_unlikely(frameNum == 0)) {
    MY_LOGE("frame size == 0");
    return false;
  }

  if (cc_unlikely(frameNum > mMaxFrameNumPerRequest)) {
    MY_LOGE("Bad frame size:%zu>%zu",
            frameNum, mMaxFrameNumPerRequest);
    return false;
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void
ImgStream::
prepareRequestInfo_CtrlMetaBuf(
    RequestInfo* reqInfo,
    size_t frameNum) const {
  // RequestInfo::listCtrlMetaBuf
  // RequestInfo::pCMBuf
  // (1) validate
  MY_LOGF_IF(!reqInfo->listCtrlMetaBuf.empty(), "#listCtrlMetaBuf:%zu!=0",
      reqInfo->listCtrlMetaBuf.size());
  MY_LOGF_IF(reqInfo->pCMBuf, "pCtrlMetaBuf:%p!=0", reqInfo->pCMBuf);

  // (2) acquire and assign
  auto buf = mpImgStreamMgr->acquireCtrlMetaBuf(
                  mMemMode,
                  reqInfo->listCtrlMetaBuf);
  reqInfo->pCMBuf = buf;

  // (3) reset struct ctrl_meta_t
  auto va = reinterpret_cast<void*>(buf->bufva);
  memset(va, 0, frameNum * kCtrlMetaSizeInBytes);
}

/******************************************************************************
 *
 ******************************************************************************/
void
ImgStream::
prepareRequestInfo_VNDescBuf_SingleDev(
    RequestInfo* reqInfo,
    size_t frameNum,
    IRequest* request) const {
  // RequestInfo::listVNDescBuf
  if (cc_likely(mSinglenodeDescBufOps)) {
    // (1) validate
    MY_LOGF_IF(!reqInfo->listVNDescBuf.empty(), "#listVNDescBuf:%zu!=0",
        reqInfo->listVNDescBuf.size());

    // (2) acquire and assign
    auto buf = mpImgStreamMgr->acquireVNDescBuf(
                    mMemMode,
                    reqInfo->listVNDescBuf);
    auto descbufVa = buf->bufva;

    // (3) reset singlenode_desc_norm/singlenode_desc
    mSinglenodeDescBufOps->resetBuf(descbufVa, frameNum);
    reqInfo->pTrack = mSinglenodeDescBufOps->getTrackBuf(descbufVa);

    // (4) track this request and pass its track buffer to Request for tracking.
    reqtrack::enqueFromUser(reqInfo->pTrack);
    request->setTrackBuffer(reqInfo->pTrack);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
template <uint64_t _>
bool
ImgStream::enqueRequest(const std::shared_ptr<const ImgParams>& pParams) {
  MY_LOGF_IF(!pParams, "pParams == nullptr");
  IMGS_TRACE_FMT_NAME(V_ENQ, "%s ImgStream::enque #FrameParams:%zu",
      mUserId.c_str(), pParams->mvFrameParams.size());

  if (cc_unlikely(!validateUserImgParams(pParams))) {
    return false;
  }

  struct timeval curr;
  if (cc_unlikely(0 != gettimeofday(&curr, NULL))) {
    memset(&curr, 0, sizeof(curr));
  }
  struct timespec enqueTs_Log;
  getCurrentLogTime(enqueTs_Log);
  struct timespec enqueTs_Mono;
  if (cc_unlikely(0 != clock_gettime(CLOCK_MONOTONIC, &enqueTs_Mono))) {
    memset(&enqueTs_Mono, 0, sizeof(enqueTs_Mono));
  }

  std::lock_guard<std::mutex> _l(mEnqueOpsLock);

  const size_t frameNum = pParams->mvFrameParams.size();
  auto listReqInfo = mRequestInfoMgr->acquire();
  auto pReqInfo = listReqInfo.front();
  auto request = pReqInfo->request.get();
  MY_LOGF_IF(!request, "Bad request");
  if (auto d = request->getDebugInfo()) {
    d->ts[RequestDebugInfo::TS_ENQUE_REQUEST_FROM_USER] = enqueTs_Log;
  }
  const int requestFd = request->getRequestFD();

  IMGS_TRACE_FMT_NAME(I_ENQ,
      "enque|Imgsys MWFrame:%d MWReq:%d requestFd:%d user:%s #FrameParams:%zu",
      pParams->mFrameNo, pParams->mRequestNo, requestFd, mUserId.c_str(),
      frameNum);
  IMGS_TRACE_FMT_ASYNC_BEGIN(I, requestFd, "%s-V4L2", mUserId.c_str());
  {
    prepareRequestInfo_CtrlMetaBuf(pReqInfo, frameNum);
    prepareRequestInfo_VNDescBuf_SingleDev(pReqInfo, frameNum, request);
    pReqInfo->tid = static_cast<int>(gettid());
    pReqInfo->tidPoll = mThreadHandler->getTid();
    pReqInfo->enqueTs_Mono = enqueTs_Mono;
    pReqInfo->enque_time = curr;
    pReqInfo->done = false;
    pReqInfo->pParams = pParams;
  }
  {
    {
      std::lock_guard<std::mutex> _l(mReqInfoListLock);
      mReqInfoList.splice(mReqInfoList.end(), listReqInfo);
      mTimeGuard->registerRequestGuard(&enqueTs_Mono);
    }
    bool ret = mpImgStreamMgr->enque(mEnqueParams0, pReqInfo);
    if (cc_unlikely(!ret)) {
      MY_LOGE("ImgStreamMgr::enque() failed");
      imgs_dumpstate(imgs_dumpstate_params{
        .title = __FUNCTION__,
        .timeoutMS = 1000,
        .where = -1,
      });
      return false;
    }
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ImgStream::enqueRequestWithoutInit(const std::shared_ptr<const ImgParams>&) {
  MY_LOGE("You didn't do ImgStream::init() or init() failed before enque");
  return false;
}

/******************************************************************************
 *
 ******************************************************************************/
MBOOL ImgStream::enque(const std::shared_ptr<const ImgParams>& params) {
  return mEnqueRequest(params);
}


};  // namespace NSImgStream
};  // namespace NSCam
