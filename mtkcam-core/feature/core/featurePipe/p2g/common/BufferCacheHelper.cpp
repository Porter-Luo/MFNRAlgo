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

#include <mtkcam-core/feature/pputil/PropUtil.h>
#include <p2g/common/GImg.h>
#include <p2g/common/BufferCacheHelper.h>

#include <memory>
#include <vector>
#include <atomic>
#include <string>

#include "GImgImp.h"

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "BufferCacheHelper"
#define PIPE_TRACE TRACE_BUFFER_CACHE
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_COMMON);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

static const uint32_t MAX_FRAME_DIFF = VAL_MAX_LOOP_FRAMES;
static const uint32_t MAX_CACHE_NUMS = VAL_CLUSTER_SIZE;

static bool getBufCacheDebug() {
  static bool sDebug = !!PPUtil::property_get_int32(KEY_TRACE_BUF_CACHE,
                                                    PIPE_TRACE);
  return sDebug;
}

CacheHelper::CacheHelper(void *pUser, const char *name)
    : mUseCount(0)
    , mpGImg(pUser)
    , mName(name)
    , mCacheId(0) {
}

void CacheHelper::updateCacheInfo(size_t cacheId, bool isRepeating,
                                  bool extend, bool increase) {
  if (mCacheId == 0)
    mCacheId = cacheId;
  bool isValid = cacheId >= mCacheId ?
      (cacheId - mCacheId) <= MAX_FRAME_DIFF :
      (cacheId + MAX_CACHE_NUMS - mCacheId) <= MAX_FRAME_DIFF;
  if (!isValid) {
    MY_LOGD_IF(getBufCacheDebug(),
      "LazyImg(%p) [pool:%s] not allow update, mAllocCID:%zu, CID:%zu",
      mpGImg, mName, mCacheId, cacheId);
    return;
  }
  MY_LOGD_IF(getBufCacheDebug(),
      "LazyImg(%p) mAllocCID:%zu, CID:%zu"
      "[pool:%s/acq_times:%d/%s] isRepeating:%d, %s",
      mpGImg, mCacheId, cacheId, mName,
      mUseCount.load(std::memory_order_relaxed),
      mCountInfo.toString().c_str(), isRepeating,
      extend ? (increase ? "extend++" : "extend--") : "total_count++");
  if (extend) {
    mCountInfo.updateExtend(isRepeating, increase);
  } else {
    mCountInfo.updateTotalCount(isRepeating);
  }
}

bool CacheHelper::isAllUserDone(bool isUser) {
  if (isUser) {
    mUseCount++;
  }
  bool doRelease = mUseCount.load(std::memory_order_relaxed) ==
                   mCountInfo.getTotalCount() &&
                   mCountInfo.isExtendStop();
  if (doRelease) {
    mUseCount = 0;
  }
  MY_LOGD_IF(getBufCacheDebug(),
      "LazyImg(%p) [pool:%s/acq_times:%d/%s] isUser:%d doRelease:%d",
      mpGImg, mName,
      mUseCount.load(std::memory_order_relaxed),
      mCountInfo.toString().c_str(), isUser, doRelease);
  return doRelease;
}

///////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////
bool CacheHelper::CountInfo::canUpdateExtend(bool isRepeating) {
  return (!isRepeating || mExtend > 0) && mFirstExtend;
}

bool CacheHelper::CountInfo::canUpdateTotalCount(bool isRepeating) {
  return !isRepeating || mExtend > 0;
}

void CacheHelper::CountInfo::updateExtend(bool isRepeating, bool increase) {
  if (canUpdateExtend(isRepeating)) {
    mExtend += increase ? 1 : -1;
    if (mExtend == 0) {
      mFirstExtend = false;
    }
  }
  MY_LOGF_IF(mExtend < 0,
      "mExtend(%d) never smaller than 0. (first:%d)", mExtend, mFirstExtend);
}

void CacheHelper::CountInfo::updateTotalCount(bool isRepeating) {
  if (canUpdateTotalCount(isRepeating)) {
    mTotalCount++;
  }
}

size_t CacheHelper::CountInfo::getTotalCount() const {
  return mTotalCount;
}

bool CacheHelper::CountInfo::isExtendStop() const {
  return mExtend <= 0;
}

std::string CacheHelper::CountInfo::toString() const {
  return std::string("total_count:") + std::to_string(mTotalCount) +
         std::string(", extend:") + std::to_string(mExtend);
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
