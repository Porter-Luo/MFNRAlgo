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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#include <mtkcam-core/feature/pputil/LogString.h>

#include <utility>
#include <memory>
#include "featurePipe/streaming/NextIO_Request.h"

#include "DebugControl.h"
#define PIPE_CLASS_TAG "NextIO"
#define PIPE_TRACE TRACE_NEXTIO
#include "fpipe/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_STREAMING);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

// ==================== BEGIN IOReq ====================
NextIO_Request::Data::Data(const Node_T* node,
                           const StreamSet_T& outStreams,
                           const NextIOList& out, const NextIOList& next,
                           const NextIDList& nextID)
  : mNode(node)
  , mOutStreams(outStreams)
  , mOutList(out)
  , mNextList(next)
  , mNextIDList(nextID) {
}

NextIO_Request::Data::~Data() {
  checkAllDone(true);
}

bool NextIO_Request::Data::checkAllDone(bool log) const {
  bool ret = mOutList.empty() && mNextList.empty();
  if (!ret && log) {
    for (const auto& out : mOutList) {
      MY_LOGW("(%s) OutIO not processed: (stream = %s)",
              toName(mNode), out.mStream.c_str());
    }
    for (const auto& next : mNextList) {
      MY_LOGW("(%s) NextIO not processed: (user = %s)",
              toName(mNode), toName(next.mUser));
    }
  }
  return ret;
}

NextIO_Request::NextIO_Request() {
}

NextIO_Request::NextIO_Request(const Node_T* node,
                               const StreamSet_T& outStreams,
                               const NextIOList& out, const NextIOList& next,
                               const NextIDList& nextID)
  : mData(std::make_shared<Data>(node, outStreams, out, next, nextID)) {
}

bool NextIO_Request::hasApp(const Stream_T& stream) const {
  return mData && mData->mOutStreams.count(stream);
}

NextIOList NextIO_Request::popDisplay() {
  static StreamSet_T target(Stream_T::PREVIEW, Stream_T::PREVIEW_2);
  NextIOList ret;
  if (mData) ret = pop(mData->mOutList, target);
  return ret;
}

NextIOList NextIO_Request::popRecord() {
  static StreamSet_T target(Stream_T::RECORD, Stream_T::RECORD_2);
  NextIOList ret;
  if (mData) ret = pop(mData->mOutList, target);
  return ret;
}

NextIOList NextIO_Request::popExtra() {
  static StreamSet_T target(Stream_T::PREVIEW_EXT, Stream_T::PREVIEW_2_EXT,
                            Stream_T::RECORD_EXT, Stream_T::RECORD_2_EXT);
  NextIOList ret;
  if (mData) ret = pop(mData->mOutList, target);
  return ret;
}

NextIOList NextIO_Request::popPhysical() {
  static StreamSet_T target(Stream_T::PHYSICAL, Stream_T::PHYSICAL_2);
  NextIOList ret;
  if (mData) ret = pop(mData->mOutList, target);
  return ret;
}

NextIOList NextIO_Request::popFD() {
  static StreamSet_T target(Stream_T::FD, Stream_T::FD_2);
  NextIOList ret;
  if (mData) ret = pop(mData->mOutList, target);
  return ret;
}

NextIOList NextIO_Request::popImg3o() {
  static StreamSet_T target(Stream_T::IMG3O, Stream_T::IMG3O_2);
  NextIOList ret;
  if (mData) ret = pop(mData->mOutList, target);
  return ret;
}

NextIOList NextIO_Request::popAppDepth() {
  NextIOList ret;
  if (mData) ret = pop(mData->mOutList, Stream_T::APP_DEPTH);
  return ret;
}

NextIO NextIO_Request::popOneNext() {
  NextIO next;
  if (mData && !mData->mNextList.empty()) {
    next = mData->mNextList.front();
    if (next.mNextBufHolder) {
      next.mBuffer = next.mNextBufHolder->acquire(next.mPoolID);
    }
    mData->mNextList.pop_front();
  }
  return next;
}

NextIOList NextIO_Request::popNext() {
  NextIOList ret;
  if (mData) ret = NextIOList(std::move(mData->mNextList));
  for (auto& nextIO : ret) {
    if (nextIO.mNextBufHolder) {
      nextIO.mBuffer = nextIO.mNextBufHolder->acquire(nextIO.mPoolID);
    }
  }
  return ret;
}

NextIOList NextIO_Request::popAll() {
  NextIOList ret;
  if (mData) {
    ret.splice(ret.end(), mData->mOutList);
    ret.splice(ret.end(), mData->mNextList);
  }
  return ret;
}

NextIDList NextIO_Request::popNextID() {
  NextIDList ret;
  if (mData) ret = NextIDList(std::move(mData->mNextIDList));
  return ret;
}

bool NextIO_Request::checkAllDone() const {
  return !mData || mData->checkAllDone();
}

NextIOList NextIO_Request::pop(NextIOList& list, const Stream_T& target) {
  NextIOList found;
  auto it = list.begin(), end = list.end();
  while (it != end) {
    auto curr = it++;
    if (curr->mStream == target) {
      found.splice(found.end(), list, curr);
    }
  }
  return found;
}

NextIOList NextIO_Request::pop(NextIOList& list, const StreamSet_T& target) {
  NextIOList found;
  auto it = list.begin(), end = list.end();
  while (it != end) {
    auto curr = it++;
    if (target.has(curr->mStream)) {
      TRACE_FUNC("curr->mStream(%s), mAppCBHolder(%p), mBuffer(%p)",
              curr->mStream.c_str(), curr->mAppCBHolder.get(),
              curr->mBuffer.get());
      if (curr->mAppCBHolder) {
        curr->acquireBuffer();
      }
      if (curr->mBuffer) {
        found.splice(found.end(), list, curr);
      } else {
        list.erase(curr);
      }
    }
  }
  return found;
}

// ==================== END IOReq ====================

// ==================== BEGIN IOReqMap ====================
NextIO_RequestMap::Entry::Entry() {
}

NextIO_RequestMap::Entry::Entry(const Node_T* node,
                                const StreamSet_T& outStreams,
                                const NextIOList& out, const NextIOList& next,
                                const NextIDList& nextID)
  : mReq(node, outStreams, out, next, nextID) {
}

void NextIO_RequestMap::add(const Node_T* node, const StreamSet_T& outStreams,
                            const NextIOList& out, const NextIOList& next,
                            const NextIDList& nextID) {
  mNodeEntryMap[node] = Entry(node, outStreams, out, next, nextID);
}

void NextIO_RequestMap::fillAsyncImg(const Node_T* node,
                                     const NextIOList& async,
                                     bool mIsValid) {
  mAsyncImg.mSrcNode = node;
  mAsyncImg.mAsync = async;
  mAsyncImg.mIsValid = mIsValid;
}

NextIO_Request NextIO_RequestMap::pop(const Node_T* node) {
  NextIO_Request req;
  auto it = mNodeEntryMap.find(node);
  if (it == mNodeEntryMap.end()) {
    MY_LOGE("invalid node(%s/%p)", toName(node), node);
  } else if (it->second.mUsed) {
    MY_LOGE("invalid op: node(%s) IOReq already used", toName(node));
  } else {
    it->second.mUsed = true;
    req = it->second.mReq;
  }
  return req;
}

NextIOList NextIO_RequestMap::popAsyncImg(const Node_T* node) {
  NextIOList ret;
  if (!mAsyncImg.mUsed && mAsyncImg.mIsValid) {
    ret = NextIOList(std::move(mAsyncImg.mAsync));
    mAsyncImg.mUser = node;
    mAsyncImg.mUsed = true;
  }
  return ret;
}

bool NextIO_RequestMap::checkAllDone() const {
  bool ret = true;
  for (const auto& pair : mNodeEntryMap) {
    const Node_T* node = pair.first;
    const auto& entry = pair.second;
    if (!entry.mUsed) {
      MY_LOGW("Node(%s) IOReq not used", toName(node));
    }
  }
  if (!mAsyncImg.mUsed && mAsyncImg.mIsValid) {
    MY_LOGW("Node(%s) asyncImg not used", toName(mAsyncImg.mSrcNode));
  }
  return ret;
}

void NextIO_RequestMap::print() const {
  PPUtil::LogString log;
  print(log);
  MY_LOGD("%s", log.c_str());
}
// ==================== END IOReqMap ====================

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
