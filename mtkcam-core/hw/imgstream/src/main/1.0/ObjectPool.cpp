/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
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

#define LOG_TAG "imgstream-ObjectPool"

#include "hw/imgstream/src/main/1.0/ObjectPool.h"

#include <semaphore.h>

#include <atomic>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/utils/debug/IPrinter.h"

#include "ImgS-Aee.h"
#include "ImgS-Compiler.h"
#include "ImgS-Logs.h"
#include "ImgS-LogTool.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Properties.h"
#include "ImgS-Trace.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {
namespace Lockfree {


/******************************************************************************
 *
 ******************************************************************************/
ObjectPool::ObjectPool(uint32_t initPoolSize) :
    mInitPoolSize(initPoolSize),
    mFreeCount(initPoolSize) {
  IMGS_TRACE_CALL(D_INIT);

  // Validate it's a power of 2.
  MY_LOGF_IF((mInitPoolSize & (mInitPoolSize - 1)) != 0,
            "mInitPoolSize:%u != a power of 2", mInitPoolSize);
  {
    mNextTryIndex.store(0, std::memory_order_relaxed);
    {
      mArray.reset(new ObjectData[mInitPoolSize]);  // free old and alloc new
      MY_LOGF_IF(!mArray, "pool allocation, size=%u", mInitPoolSize);
      for (size_t i = 0; i < mInitPoolSize; i++) {
        auto& obj = mArray[i];
        obj.index = i;
        obj.useCount.store(0, std::memory_order_relaxed);
        obj.data = nullptr;
      }
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
ObjectData*
ObjectPool::
acquireObject(int32_t newUseCount) {
  mFreeCount.acquire();

  uint32_t poolIndex;
  do {
    uint32_t oldIndex = mNextTryIndex.fetch_add(1, std::memory_order_relaxed);
    poolIndex = mapToPoolIndex(oldIndex);
    int32_t expected = 0;
    bool success = mArray[poolIndex].useCount.compare_exchange_strong(
                      expected,
                      newUseCount,
                      std::memory_order_relaxed,
                      std::memory_order_relaxed);
    if (cc_likely(success))
      break;
  } while (1);

  return &mArray[poolIndex];
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t
ObjectPool::
decrementUse(
    ObjectData* obj,
    OnLastUseT onLastUse) {
  int32_t oldUseCount = obj->useCount.fetch_sub(1,
                                std::memory_order_relaxed);

  // Release this object to pool if it's the last user.
  if (oldUseCount == 1) {
    if (onLastUse)
      onLastUse();

    mFreeCount.release();
  }
  MY_LOGF_IF(oldUseCount == 0,
            "Why old use count == 0? index:%u", obj->index);
  return oldUseCount;
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t
ObjectPool::
releaseObject(
    ObjectData* obj,
    OnLastUseT onLastUse) {
  int32_t oldUseCount = obj->useCount.exchange(0);
  if (oldUseCount > 0) {
    if (onLastUse)
      onLastUse();

    mFreeCount.release();
  }
  return oldUseCount;
}


};  // namespace Lockfree
};  // namespace NSImgStream
};  // namespace NSCam
