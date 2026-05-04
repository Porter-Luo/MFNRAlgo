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

#include <inttypes.h>

#include <memory>
#include <vector>

#include "../include/reusedBufMgr.h"
#include "gtest/gtest.h"

#define USAGE (mcam::eBUFFER_USAGE_HW_CAMERA_MASK | \
               mcam::eBUFFER_USAGE_SW_MASK)

using NSCam::eImgFmt_BAYER10;
using ImgParam = mcam::IImageBufferAllocator::ImgParam;
using mcam::IImageBufferAllocator;
using mcam::IImageBufferHeapFactory;
using mcam::IImageBuffer;
using NSCam::aicapture::IReusedBufMgr;
using NSCam::aicapture::IReusedBuf;
using NSCam::aicapture::ReusedBufHeap;
using NSCam::aicapture::ReusedBuf;

TEST(ReusedBufMgrTest, RecycleBufTest) {
  MINT32 w = 4000, h = 3000;
  auto fmt = eImgFmt_BAYER10;

  ImgParam param(fmt, NSCam::MSize(w, h), USAGE);
  param.strideAlignInPixel = 64;
  auto buf = IImageBufferAllocator::alloc("test", "wpei", param, MTRUE);
  buf->lockBuf("test", USAGE);

  auto fd = buf->getPlaneFD(0);
  auto va = buf->getBufVA(0);
  printf("fd:%d va:0x%" PRIxPTR "\n", fd, va);

  // WPEO
  MUINT32 wpeo_w = w, wpeo_h = h / 2;
  auto wpeo_fmt = eImgFmt_BAYER10;

  IReusedBufMgr::Param wpeo_param = {
    .name = "wpeo",
    .w = wpeo_w,
    .h = wpeo_h,
    .fmt = fmt,
    .byte_align = 16
  };
  auto reused_heap = std::make_shared<ReusedBufHeap>(buf.get());
  EXPECT_NE(reused_heap->heap(), nullptr);
  auto reused_fd = reused_heap->heap()->getHeapID(0);
  auto reused_size = reused_heap->size_in_byte();
  auto reused_va = reused_heap->heap()->getBufVA(0);
  printf("reused heap fd:%d size:%u va:0x%" PRIxPTR "\n",
          reused_fd, reused_size, reused_va);

  ReusedBuf rg(reused_heap, 0, wpeo_param);
  rg.cookie()->notify();
  auto rg_buf = rg.getBuf();
  EXPECT_NE(rg_buf, nullptr);
  auto rg_fd = rg_buf->getPlaneFD(0);
  auto rg_va = rg_buf->getBufVA(0);
  auto rg_offset = rg_buf->getPlaneOffsetInBytes(0);
  auto size = rg.size_in_byte();
  printf("rg fd:%d size:%u va:0x%" PRIxPTR " offset:%u\n",
          rg_fd, size, rg_va, rg_offset);

  ReusedBuf gb(reused_heap, size, wpeo_param);
  gb.cookie()->notify();
  auto gb_buf = gb.getBuf();

  auto gb_fd = gb_buf->getPlaneFD(0);
  auto gb_va = gb_buf->getBufVA(0);
  auto gb_offset = gb_buf->getPlaneOffsetInBytes(0);
  printf("gb fd:%d size:%u va:0x%" PRIxPTR " offset:%u\n",
          gb_fd, size, gb_va, gb_offset);

  // release resource
  buf->unlockBuf("test");
}

TEST(ReusedBufMgrTest, RecycleBufMgrTest) {
  MINT32 w = 4000, h = 3000;
  auto fmt = eImgFmt_BAYER10;

  ImgParam param(fmt, NSCam::MSize(w, h), USAGE);
  param.strideAlignInPixel = 64;
  auto buf = IImageBufferAllocator::alloc("test", "wpei", param, MTRUE);
  buf->lockBuf("test", USAGE);

  auto fd = buf->getPlaneFD(0);
  auto va = buf->getBufVA(0);
  printf("fd:%d va:0x%" PRIxPTR "\n", fd, va);


  auto mgr = IReusedBufMgr::create();
  auto cookie = mgr->recycleBuf(buf.get());

  EXPECT_NE(cookie, nullptr);

  MUINT32 wpeo_w = w, wpeo_h = h / 2;
  auto wpeo_fmt = eImgFmt_BAYER10;
  IReusedBufMgr::Param wpeo_param = {
    .name = "wpeo",
    .w = wpeo_w,
    .h = wpeo_h,
    .fmt = fmt,
    .byte_align = 16
  };
  std::vector<const IReusedBufMgr::Param> params;
  std::vector<std::shared_ptr<IReusedBuf>> bufs;
  params.push_back(wpeo_param);
  params.push_back(wpeo_param);

  auto ret = mgr->getBuf(params, bufs);
  EXPECT_EQ(ret, MTRUE);
  EXPECT_EQ(bufs.size(), params.size());

  // nullptr before notify
  auto img = bufs[0]->getBuf();
  EXPECT_EQ(img, nullptr);

  cookie->notify();
  for (auto buf : bufs) {
    auto img = buf->getBuf();
    EXPECT_NE(img, nullptr);
    auto fd = img->getPlaneFD(0);
    auto va = img->getBufVA(0);
    auto offset = img->getPlaneOffsetInBytes(0);
    auto size = buf->size_in_byte();
    printf("fd:%d size:%u va:0x%" PRIxPTR " offset:%u\n",
            fd, size, va, offset);
  }

  // release resource
  buf->unlockBuf("test");
}
