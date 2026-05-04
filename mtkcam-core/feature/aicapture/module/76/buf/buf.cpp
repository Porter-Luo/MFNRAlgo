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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#define LOG_TAG "aicapture_buf"

#include <memory>

#include "./log.h"

#include "include/buf.h"

#define BUF_CLIENT "aicap"

using mcam::IImageBuffer;

namespace NSCam {
namespace aicapture {

Buf::Buf(IBuf::Param &param)
  : param_(param)
  , buf_(nullptr)
  , status_(kUninit) {
}

MBOOL Buf::free() {
  std::lock_guard<std::mutex> lk(lock_);
  status_ = kAbandon;

  MBOOL ret = MTRUE;
  if (buf_) {
    ainrLogD("free %s", param_.name.c_str());
    ret = buf_->unlockBuf(BUF_CLIENT);
    buf_ = nullptr;
  }

  return ret;
}

Buf::~Buf() {
  free();
}

std::shared_ptr<IImageBuffer> Buf::get() {
  std::unique_lock<std::mutex> lk(lock_);

  if (status_ == kUninit) {
    cv_.wait(lk);
  } else if (status_ == kAbandon) {
    ainrLogF("the buffer is abandoned, %s", param_.name.c_str());
  }

  return buf_;
}

MBOOL Buf::alloc() {
  CAM_ULOGM_DTAG_BEGIN(
      CAM_TRACE_ENABLED(), "alloc %s", param_.name.c_str());

  MUINT32 usage = mcam::eBUFFER_USAGE_HW_CAMERA_MASK;
  if (param_.need_va == MTRUE) {
    usage |= mcam::eBUFFER_USAGE_SW_MASK;
  }

  struct mcam::IImageBufferAllocator::ImgParam img_param(
    param_.fmt, MSize(param_.w, param_.h), usage);

  if (param_.pixel_align) {
    img_param.strideAlignInPixel = param_.pixel_align;
  } else if (param_.byte_align) {
    img_param.strideAlignInByte = param_.byte_align;
  }

  if (param_.need_early_map) {
    img_param.dmaAddrEarlyMap = mcam::eImgsysEarlyMap;
  }

  std::shared_ptr<IImageBuffer> buf =
      mcam::IImageBufferAllocator::alloc(BUF_CLIENT,
              param_.name.c_str(), img_param);

  if (buf == nullptr) {
    ainrLogE("fail to create buffer %s", param_.name.c_str());
    return MFALSE;
  }

  if (buf->lockBuf(BUF_CLIENT, usage) == MFALSE) {
    ainrLogE("fail to lock buffer %s", param_.name.c_str());
    return MFALSE;
  }

  // change the buffer status
  {
    std::lock_guard<std::mutex> lk(lock_);
    buf_ = buf;
    status_ = kInit;
  }

  cv_.notify_all();

  CAM_ULOGM_DTAG_END();

  return MTRUE;
}

MBOOL Buf::realloc(const mcam::IImageBuffer* buf_in) {
  CAM_ULOGM_DTAG_BEGIN(
      CAM_TRACE_ENABLED(), "realloc %s", param_.name.c_str());

  MUINT32 usage = mcam::eBUFFER_USAGE_HW_CAMERA_MASK;
  if (param_.need_va == MTRUE) {
    usage |= mcam::eBUFFER_USAGE_SW_MASK;
  }

  mcam::IImageBufferAllocator::ImgParam img_param(
      param_.fmt, MSize(param_.w, param_.h), usage);

  if (param_.pixel_align) {
    img_param.strideAlignInPixel = param_.pixel_align;
  } else if (param_.byte_align) {
    img_param.strideAlignInByte = param_.byte_align;
  }

  if (param_.need_early_map) {
    img_param.dmaAddrEarlyMap = mcam::eImgsysEarlyMap;
  }

  std::shared_ptr<mcam::IImageBufferHeap> buf_heap =
      mcam::IImageBufferHeapFactory::createDummyFromBlobHeap(
          BUF_CLIENT, param_.name.c_str(),
          buf_in->getImageBufferHeap(), 0, img_param);
  if (buf_heap == nullptr) {
    ainrLogE("fail to create buffer heap");
    return MFALSE;
  }

  std::shared_ptr<mcam::IImageBuffer> buf =
      buf_heap->createImageBuffer();
  if (buf == nullptr) {
    ainrLogE("fail to create buffer");
    return MFALSE;
  }

  if (buf->lockBuf(BUF_CLIENT, usage) == MFALSE) {
    ainrLogE("fail to lock buffer");
    return MFALSE;
  }

  ainrLogI("realloc buf size:%dx%d stride:%zu",
      buf->getImgSize().w, buf->getImgSize().h,
      buf->getBufStridesInBytes(0));

  {
    // change the buffer status
    std::lock_guard<std::mutex> lk(lock_);
    buf_ = buf;
    status_ = kInit;
  }

  cv_.notify_all();

  CAM_ULOGM_DTAG_END();

  return MTRUE;
}

std::shared_ptr<IBuf> IBuf::create(IBuf::Param &param) {
  return std::make_shared<Buf>(param);
}

std::shared_ptr<IBuf>
IBuf::alloc(IBuf::Param &param) {
  std::shared_ptr<IBuf> buf = IBuf::create(param);

  if (buf) {
    if (buf->alloc() == MTRUE) {
      return buf;
    } else {
      return nullptr;
    }
  }

  return nullptr;
}

};  // namespace aicapture
};  // namespace NSCam
