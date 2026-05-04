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

#ifndef FEATURE_AICAPTURE_MODULE_75_BUF_INCLUDE_REUSEDBUFMGR_H_
#define FEATURE_AICAPTURE_MODULE_75_BUF_INCLUDE_REUSEDBUFMGR_H_

#include <condition_variable>
#include <memory>
#include <mutex>
#include <vector>

#include "IReusedBufMgr.h"

namespace NSCam {
namespace aicapture {

class ReusedBufCookie : public IReusedBuf::ICookie {
 public:
  void notify();
  void wait();
  inline MBOOL isAvailable() {return status_;}

  ReusedBufCookie();
  ~ReusedBufCookie();

 private:
  enum Status {
    kInited,
    kAvailable,
  };

 private:
  std::condition_variable cv_;
  std::mutex lock_;
  volatile Status status_;
};  // ReusedBufCookie

class ReusedBufHeap {
 public:
  inline std::shared_ptr<mcam::IImageBufferHeap> heap() {return heap_;}
  inline std::shared_ptr<ReusedBufCookie> cookie() {return cookie_;}
  inline size_t size_in_byte() {return size_in_byte_;}

 public:
  explicit ReusedBufHeap(mcam::IImageBuffer* reuse);
  ~ReusedBufHeap();

 private:
  std::shared_ptr<ReusedBufCookie> cookie_;
  std::shared_ptr<mcam::IImageBufferHeap> heap_;
  size_t size_in_byte_;
};  // ReusedBufHeap

class ReusedBuf : public IReusedBuf {
 public:
  using Param = struct IReusedBufMgr::Param;

 public:
  inline size_t size_in_byte() {return size_in_byte_;}
  inline std::shared_ptr<ReusedBufCookie> cookie() {return heap_->cookie();}
  MBOOL waitAvailable();
  inline std::shared_ptr<mcam::IImageBuffer> getBuf();
  inline std::shared_ptr<mcam::IImageBuffer> buf() {return buf_;}

 public:
  ReusedBuf(std::shared_ptr<ReusedBufHeap> heap, size_t offset, Param param);
  ~ReusedBuf();

 private:
  std::shared_ptr<ReusedBufHeap> heap_;
  std::shared_ptr<mcam::IImageBuffer> buf_;
  size_t size_in_byte_;
};  // ReusedBuf

class ReusedBufMgr : public IReusedBufMgr {
 public:
  std::shared_ptr<Cookie> recycleBuf(mcam::IImageBuffer* buf);
  MBOOL getBuf(std::vector<const Param> &params,
               std::vector<std::shared_ptr<IReusedBuf>> &bufs);
  ~ReusedBufMgr();

 private:
  std::mutex lock_;
  std::vector<std::shared_ptr<ReusedBufHeap>> heaps_;
};  // ReusedBufMgr

};  // namespace aicapture
};  // namespace NSCam

#endif  // FEATURE_AICAPTURE_MODULE_75_BUF_INCLUDE_REUSEDBUFMGR_H_
