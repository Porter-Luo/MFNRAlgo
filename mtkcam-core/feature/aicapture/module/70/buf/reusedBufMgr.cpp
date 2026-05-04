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
#define LOG_TAG "aicapture_reusedBuf"

#include <memory>
#include <vector>

#include "./log.h"

#include "include/reusedBufMgr.h"

namespace NSCam {
namespace aicapture {

using Param = struct IReusedBufMgr::Param;
using Cookie = IReusedBuf::ICookie;
using ImgParam = mcam::IImageBufferAllocator::ImgParam;
using mcam::IImageBufferHeapFactory;
using mcam::IImageBufferHeap;
using mcam::IImageBuffer;

#define USAGE (mcam::eBUFFER_USAGE_HW_CAMERA_MASK | \
               mcam::eBUFFER_USAGE_SW_MASK)

ReusedBufCookie::ReusedBufCookie()
  : status_(kInited) {
}

ReusedBufCookie::~ReusedBufCookie() {
}

void ReusedBufCookie::notify() {
  {
    std::lock_guard<std::mutex> lk(lock_);
    if (status_ == kAvailable) {
      return;
    }
    status_ = kAvailable;
  }
  cv_.notify_all();
}

void ReusedBufCookie::wait() {
  std::unique_lock<std::mutex> lk(lock_);
  if (status_ == kInited) {
    ainrLogD("wait buffer available+");
    cv_.wait(lk);
    ainrLogD("wait buffer available-");
  }
}

ReusedBufHeap::ReusedBufHeap(IImageBuffer* reuse)
  : cookie_(nullptr)
  , heap_(nullptr)
  , size_in_byte_(0) {
  if (reuse == nullptr) {
    ainrLogE("null IImageBuffer");
    return;
  }

  // check if continous IImagebuffer
  {
    auto fd = reuse->getPlaneFD(0);
    for (auto i = 1; i < reuse->getPlaneCount(); i++) {
      if (fd != reuse->getPlaneFD(i)) {
        ainrLogE("do not support non-continous imgbuf so far...");
        return;
      }
      fd = reuse->getPlaneFD(i);
    }
  }

  for (auto i = 0; i < reuse->getPlaneCount(); i++) {
    size_in_byte_ += reuse->getBufSizeInBytes(i);
  }

  ImgParam param(NSCam::eImgFmt_BLOB, MSize(size_in_byte_, 1), USAGE);
  heap_ = IImageBufferHeapFactory::createDummyFromBufferFD(
          "aicapture", "reuse", reuse->getPlaneFD(0), 0, param);

  if (heap_ == nullptr) {
    ainrLogE("fail to create heap");
    return;
  }

  auto ret = heap_->lockBuf("ReusedBufMgr", USAGE);
  if (ret == MFALSE) {
    ainrLogE("fail to lock heap");
    heap_ = nullptr;
    return;
  }
  cookie_ = std::make_shared<ReusedBufCookie>();
}

ReusedBufHeap::~ReusedBufHeap() {
  if (heap_) {
    heap_->unlockBuf("ReusedBufMgr");
  }
}

ReusedBuf::ReusedBuf(std::shared_ptr<ReusedBufHeap> heap,
        size_t offset, Param p)
  : heap_(heap)
  , buf_(nullptr)
  , size_in_byte_(0) {
  if (heap_ == nullptr) {
    ainrLogE("heap is nullptr");
    return;
  }

  ImgParam param(p.fmt, MSize(p.w, p.h), USAGE);
  if (p.pixel_align) {
    param.strideAlignInPixel = p.pixel_align;
  } else if (p.byte_align) {
    param.strideAlignInByte = p.byte_align;
  }
  auto dummy_heap = IImageBufferHeapFactory::createDummyFromBlobHeap(
            "ReusedBufMgr", p.name.c_str(), heap_->heap(),
            offset, param);
  if (dummy_heap == nullptr) {
    ainrLogE("fail to create dummy blob heap");
    return;
  }

  buf_ = dummy_heap->createImageBuffer();
  if (buf_ == nullptr) {
    ainrLogE("fail to create buf");
    return;
  }

  size_in_byte_ = 0;
  for (auto i = 0; i < buf_->getPlaneCount(); i++) {
    size_in_byte_ += buf_->getBufSizeInBytes(i);
  }

  if (size_in_byte_ + offset > heap->size_in_byte()) {
    ainrLogE("heap size:%zu < buf size:%zu + offset:%zu",
            heap->size_in_byte(), size_in_byte_, offset);
    buf_ = nullptr;
    return;
  }

  auto ret = buf_->lockBuf("ReusedBufMgr", USAGE);
  if (ret == MFALSE) {
    ainrLogE("fail to create buf");
    buf_ = nullptr;
    return;
  }
}

ReusedBuf::~ReusedBuf() {
  if (buf_) {
    buf_->unlockBuf("ReusedBufMgr");
  }
}

MBOOL ReusedBuf::waitAvailable() {
  heap_->cookie()->wait();
  return MTRUE;
}

std::shared_ptr<IImageBuffer> ReusedBuf::getBuf() {
  if (heap_->cookie()->isAvailable()) {
    return buf_;
  } else {
    ainrLogE("buf is not available so far... please wait before use");
    return nullptr;
  }
}

std::shared_ptr<Cookie> ReusedBufMgr::recycleBuf(IImageBuffer* buf) {
  auto heap = std::make_shared<ReusedBufHeap>(buf);

  if (heap == nullptr || heap->heap() == nullptr) {
    ainrLogE("fail to recyle buf");
    return nullptr;
  }

  {
    std::lock_guard<std::mutex> lk(lock_);
    ainrLogD("add buffer into recyle pool");
    heaps_.push_back(heap);
  }

  return heap->cookie();
}

MBOOL ReusedBufMgr::getBuf(std::vector<const Param> &params,
                           std::vector<std::shared_ptr<IReusedBuf>> &bufs) {
  std::shared_ptr<ReusedBufHeap> heap = nullptr;

  {
    std::lock_guard<std::mutex> lk(lock_);
    if (heaps_.empty()) {
      ainrLogD("pool is empty");
      return MFALSE;
    }
    heap = heaps_.back();
    heaps_.pop_back();
  }

  MBOOL ret = MTRUE;
  size_t offset = 0;
  for (const auto & param : params) {
    auto buf = std::make_shared<ReusedBuf>(heap, offset, param);
    if (buf->buf() == nullptr) {
      ainrLogE("fail to create a buf from recycle pool");
      ret = MFALSE;
      bufs.clear();
      heaps_.push_back(heap);
      break;
    }
    offset += buf->size_in_byte();
    bufs.push_back(buf);
    ainrLogD("create a buf from recycle pool");
  }

  return ret;
}

ReusedBufMgr::~ReusedBufMgr() {
}

std::shared_ptr<IReusedBufMgr> IReusedBufMgr::create() {
  return std::make_shared<ReusedBufMgr>();
}

};  // namespace aicapture
};  // namespace NSCam
