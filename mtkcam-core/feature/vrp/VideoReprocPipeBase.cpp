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
#include <memory>
#include <utility>
#include <vector>

/* ULOG usage */
#define LOG_TAG "VRP-BASE"
#include "mtkcam-interfaces/utils/std/ULog.h"

#include "mtkcam-core/feature/vrp/VideoReprocPipe.h"
#include "mtkcam-core/feature/vrp/defs/ErrorCode.h"
#include "./inc/VideoReprocPipeBase.h"
#include "./inc/utils/VrpTrace.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_COMMON);
#define LOGD(fmt, ...) CAM_ULOGMD("%s: " fmt "\n", __FUNCTION__, ##__VA_ARGS__);
#define LOGE(fmt, ...) CAM_ULOGME("%s: " fmt "\n", __FUNCTION__, ##__VA_ARGS__);

namespace NSCam {
namespace Vrp {

VideoReprocPipeBase::~VideoReprocPipeBase() {
  LOGD("stop callback thread [+]");
  mCallbackThread.jq = nullptr;
  LOGD("stop callback thread [-]");
}


bool VideoReprocPipeBase::waitForRequest() {
  std::unique_lock<std::mutex> lk(mRequestQ.lock);

  if (mRequestQ.isInvalidated)
    return false;

  mRequestQ.cond.wait(lk, [this]{
      return mRequestQ.isInvalidated || !mRequestQ.queue.empty();
      });

  return !mRequestQ.isInvalidated;
}

std::shared_ptr<Request> VideoReprocPipeBase::deque() {
  if (cc_unlikely(mStateMachine.isValid(DEQUE) == false))
    return nullptr;

  auto req = deque_locked();
  if (cc_unlikely(req == nullptr))
    return nullptr;
  mStateMachine.transit(DEQUE);
  return req;
}

int VideoReprocPipeBase::enque(const std::shared_ptr<Request>& req) {
  std::lock_guard<std::recursive_mutex> l(mFuncLock);
  std::shared_ptr<Request> r = req;
  return enque(std::move(r));
}

int VideoReprocPipeBase::enque(std::shared_ptr<Request>&& req) {
  // this mutex would be locked twice
  std::lock_guard<std::recursive_mutex> l(mFuncLock);
  if (cc_unlikely(mStateMachine.isValid(ENQUE) == false))
    return -E_INVALID_STATE;

  // leverage operations from base class
  auto err = enque_locked(std::move(req));
  if (cc_unlikely(err != E_OK))
      return err;
  mStateMachine.transit(ENQUE);
  return E_OK;
}

std::shared_ptr<VideoReprocPipe::ResultCallback>
VideoReprocPipeBase::registerResultCallback(
    const std::shared_ptr<ResultCallback>& callback) {
  std::shared_ptr<ResultCallback> cb = callback;
  return registerResultCallback(std::move(cb));
}

std::shared_ptr<VideoReprocPipe::ResultCallback>
VideoReprocPipeBase::registerResultCallback(
  std::shared_ptr<ResultCallback>&& callback) {
  auto cb = std::move(callback);  // take callback to local first.

  {
    std::lock_guard<std::mutex> lk(VideoReprocPipeBase::mCallbackMx);
    cb.swap(VideoReprocPipeBase::mCallback);  // swap to the hold one
  }

  return cb;
}

void VideoReprocPipeBase::flushQueue() {
  // wait for last request in mProcessQueue finished
  while (mRequestCount.load(std::memory_order_relaxed) > 0) {}
}


int VideoReprocPipeBase::onRequestProcessed(std::shared_ptr<Response>&& resp) {
  if (mUseCallbackThread) {
    std::lock_guard<std::mutex> l(mCallbackThread.mx);
    if (cc_unlikely(mCallbackThread.jq == nullptr)) {
      return -E_INVALID_STATE;
    }

    // create a job to callback job queue
    auto job = [rp = std::move(resp), this]() mutable {
      std::lock_guard<std::mutex> lk(mCallbackMx);
      if (cc_unlikely(mCallback == nullptr))
        return;
      FUNCTION_TRACE_F_BEGIN("VRP-Callback-reqNo-%d", rp->req->requestId);
      mCallback->onProcessed(std::move(rp));
      FUNCTION_TRACE_F_END()
    };

    CTM::CentralTaskMgr::asyncPost(mCallbackThread.jq, std::move(job));
  } else {
    std::lock_guard<std::mutex> lk(mCallbackMx);
    if (cc_unlikely(mCallback == nullptr))
      return -E_INVALID_STATE;

    FUNCTION_TRACE_F_BEGIN("VRP-Callback-reqNo-%d", resp->req->requestId);
    mCallback->onProcessed(std::move(resp));
    FUNCTION_TRACE_F_END()
  }
  return E_OK;
}

int VideoReprocPipeBase::uninit() {
  return E_OK;
}

};  // namespace Vrp
};  // namespace NSCam

