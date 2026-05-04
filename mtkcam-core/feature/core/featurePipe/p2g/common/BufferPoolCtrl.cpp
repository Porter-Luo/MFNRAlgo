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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#include <mtkcam-core/feature/pputil/ImgUtil.h>
#include <mtkcam-core/feature/pputil/TimerUtil.h>
#include <p2g/common/BufferPoolCtrl.h>

#include <memory>

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "BufferPoolCtrl"
#define PIPE_TRACE TRACE_BUFFER_POOL_CTRL
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_COMMON);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

BufferPoolCtrl::BufferPoolCtrl() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

BufferPoolCtrl::BufferPoolCtrl(const std::shared_ptr<IBufferPool>& pool,
                               bool needErase)
  : mPool(pool)
  , mNeedErase(needErase) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

unsigned BufferPoolCtrl::allocate(unsigned count) {
  TRACE_FUNC_ENTER();
  if ((count == 0) && (mNeed > mCount)) {
    count = mNeed - mCount;
  }
  if (mPool && count) {
    unsigned elapsed = 0;
    PPUtil::Timer timer;
    EImageFormat fmt = mPool->getImageFormat();
    MSize size = mPool->getImageSize();
    timer.start();
    mPool->allocate(mNeed);
    elapsed = timer.getRunningMS();
    MY_LOGI("%s allocate %d+%d/%d buf (0x%x/%s)(%dx%d) in %d ms",
            mPool->getName(), mCount, count, mNeed,
            fmt, PPUtil::toName(fmt), size.w, size.h, elapsed);
    mCount += count;
  }
  TRACE_FUNC_EXIT();
  return count;
}

unsigned BufferPoolCtrl::autoAllocate() {
  TRACE_FUNC_ENTER();
  unsigned count = 0;
  if (mPool && (mNeed > mCount)) {
    count = (mCount + mAutoAllocateCount) > mNeed ? mNeed - mCount
                                                  : mAutoAllocateCount;
    unsigned elapsed = 0;
    PPUtil::Timer timer;
    EImageFormat fmt = mPool->getImageFormat();
    MSize size = mPool->getImageSize();
    count = mNeed - mCount;
    timer.start();
    mPool->allocate(count);
    elapsed = timer.getRunningMS();
    MY_LOGI("%s allocate %d+%d/%d buf (0x%x/%s)(%dx%d)(fdCnt:%zu) in %d ms",
            mPool->getName(), mCount, count, mNeed,
            fmt, PPUtil::toName(fmt), size.w, size.h,
            mPool->getHeapCount(), elapsed);
    mCount += count;
  }
  TRACE_FUNC_EXIT();
  return count;
}

ImgBuffer BufferPoolCtrl::request() {
  return mPool ? mPool->requestIIBuffer() : NULL;
}

void BufferPoolCtrl::destroy() {
  TRACE_FUNC_ENTER();
  IBufferPool::destroy(mPool);
  mPool = NULL;
  TRACE_FUNC_EXIT();
}

std::shared_ptr<IBufferPool> BufferPoolCtrl::getPool() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mPool;
}

bool BufferPoolCtrl::isNeedErase() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mNeedErase;
}

void BufferPoolCtrl::setNeed(unsigned need) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  mNeed = need;
}

void BufferPoolCtrl::setAutoAllocateCount(unsigned count) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  mAutoAllocateCount = count;
}

void BufferPoolCtrl::addNeed(unsigned need) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  mNeed += need;
}

unsigned BufferPoolCtrl::getNeed() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mNeed;
}

BufferPoolCtrl::operator bool() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return isValid();
}

bool BufferPoolCtrl::isValid() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return !!mPool;
}

const char* BufferPoolCtrl::getName() const {
  return mPool ? mPool->getName() : "unknown";
}

const char* toName(BufferPoolCtrl::PoolType poolType) {
#pragma push_macro("CASE")
#define CASE(type) case BufferPoolCtrl::type: return #type
  TRACE_FUNC_ENTER();
  switch (poolType) {
  CASE(IMG);
  CASE(TUN);
  CASE(GB);
  default: return "unknown";
  }
  TRACE_FUNC_EXIT();
#pragma pop_macro("CASE")
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

