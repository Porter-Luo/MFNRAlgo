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
#define LOG_TAG "UTILS-BUFPOOL"

#include "mtkcam-core/feature/utils/BufferPool.h"

#include <memory>
#include <string>

#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/std/Trace.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-core/feature/pputil/TimerUtil.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_UTILITY);

#define MY_LOGD(fmt, ...)                       \
  CAM_ULOGMD(LOG_TAG "[%s] " fmt "\n",          \
             __FUNCTION__, ##__VA_ARGS__)
#define MY_LOGI(fmt, ...)                       \
  CAM_ULOGMI(LOG_TAG "[%s] " fmt "\n",          \
             __FUNCTION__, ##__VA_ARGS__)
#define MY_LOGW(fmt, ...)                       \
  CAM_ULOGMW(LOG_TAG "[%s] " fmt "\n",          \
             __FUNCTION__, ##__VA_ARGS__)
#define MY_LOGE(fmt, ...)                       \
  CAM_ULOGME(LOG_TAG "[%s] " fmt "\n",          \
             __FUNCTION__, ##__VA_ARGS__)
#define MY_LOGF(fmt, ...)                       \
  CAM_ULOGM_FATAL(LOG_TAG "[%s] " fmt "\n",     \
                  __FUNCTION__, ##__VA_ARGS__)

#define MY_LOGD_IF(cond, fmt, ...) \
  do {                             \
    if ((cond)) {                  \
      MY_LOGD(fmt, ##__VA_ARGS__); \
    }                              \
  } while (0)

#define MY_LOGI_IF(cond, fmt, ...) \
  do {                             \
    if ((cond)) {                  \
      MY_LOGI(fmt, ##__VA_ARGS__); \
    }                              \
  } while (0)

#define MY_LOGW_IF(cond, fmt, ...) \
  do {                             \
    if ((cond)) {                  \
      MY_LOGW(fmt, ##__VA_ARGS__); \
    }                              \
  } while (0)

#define MY_LOGE_IF(cond, fmt, ...) \
  do {                             \
    if ((cond)) {                  \
      MY_LOGE(fmt, ##__VA_ARGS__); \
    }                              \
  } while (0)

#define MY_LOGF_IF(cond, fmt, ...) \
  do {                             \
    if ((cond)) {                  \
      MY_LOGF(fmt, ##__VA_ARGS__); \
    }                              \
  } while (0)

namespace NSCam {
namespace Feature {

template <typename T>
WorkingBufferPool<T>::~WorkingBufferPool() {
  std::unique_lock<std::mutex> _l(mLock);
  mPool.clear();
}

template <typename T>
int WorkingBufferPool<T>::alloc(size_t count) {
  CAM_ULOGM_TAGLIFE("bufpool-allocate");
  std::unique_lock<std::mutex> _l(mLock);
  PPUtil::Timer timer;
  timer.start();
  for (int i = 0; i < count; i++) {
    mPool.push_back(doAlloc());
  }
  mTotalSize += count;
  auto elapsed = timer.getRunningMS();
  MY_LOGI("allocate buffer(%s-%s) count(%zu) done in %u ms",
          mClientName.c_str(), mBufName.c_str(), count, elapsed);
  return 0;
}

ImageBufferPool::ImageBufferPool(
  char const* clientName,
  char const* bufName,
  ImgBufInfo imgBufInfo) {
  mClientName = std::string(clientName);
  mBufName = std::string(bufName);
  mImgBufInfo = imgBufInfo;
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.feature.bufferpool.loglevel", 0);
}

ImageBufferPool::~ImageBufferPool() {
  if (mImgBufInfo.bufLockUsage != 0) {
    std::unique_lock<std::mutex> _l(mLock);
    while (mPool.size() < mTotalSize) {
      MY_LOGD("wait buffer(%s-%s) return to pool, "
              "current pool size : %zu, total size : %zu",
              mClientName.c_str(), mBufName.c_str(), mPool.size(), mTotalSize);
      mCond.wait(_l);
    }
    for (auto& buf : mPool) {
      buf->unlockBuf(mClientName.c_str());
    }
  }
}

std::shared_ptr<ImageBufferPool> ImageBufferPool::create(
  char const* clientName,
  char const* bufName,
  ImgBufInfo imgBufInfo) {
  return std::make_shared<ImageBufferPool>(clientName, bufName, imgBufInfo);
}

std::shared_ptr<mcam::IImageBuffer> ImageBufferPool::doAlloc() {
  mcam::IImageBufferAllocator::ImgParam imgParam(
      mImgBufInfo.format, mImgBufInfo.size,
      (mcam::eBUFFER_USAGE_HW_CAMERA_READ | mcam::eBUFFER_USAGE_SW_MASK));

  imgParam.strideAlignInByte = mImgBufInfo.strideAlignInByte;
  imgParam.dmaAddrEarlyMap = mcam::eImgsysEarlyMap;

  auto imgBuf = mcam::IImageBufferAllocator::alloc(
    mClientName.c_str(), mBufName.c_str(), imgParam);

  if (mImgBufInfo.bufLockUsage != 0) {
    if (!imgBuf->lockBuf(mClientName.c_str(), mImgBufInfo.bufLockUsage)) {
      MY_LOGE("buffer(%s-%s) lock Buffer failed",
              mClientName.c_str(), mBufName.c_str());
    }
  }

  return imgBuf;
}

std::shared_ptr<mcam::IImageBuffer> ImageBufferPool::acquireBuffer(
  uint32_t timeoutMs) {
  CAM_ULOGM_TAGLIFE("bufpool-acquireBuffer");
  std::unique_lock<std::mutex> _l(mLock);

  PPUtil::Timer timer;
  if (mLogLevel > 0) {
    timer.start();
  }

  std::shared_ptr<mcam::IImageBuffer> buf = nullptr;

  if (mPool.size() > 0) {
    buf = mPool.back();
    mPool.pop_back();
  } else if (timeoutMs == 0) {
    // no buffer available and timeout set to zero, return nullptr
    return nullptr;
  } else {
    do {
      mCond.wait_for(_l, std::chrono::milliseconds(timeoutMs),
                    [&] { return (mPool.size() > 0); });

      if (mPool.size() > 0) {
        buf = mPool.back();
        mPool.pop_back();
      } else {
        MY_LOGW("acquire buffer(%s-%s) timeout %d ms, retry",
                mClientName.c_str(), mBufName.c_str(), timeoutMs);
      }
    } while (buf == nullptr);
  }
  if (mLogLevel > 0) {
    auto elapsed = timer.getRunningMS();
    MY_LOGD("acquire buffer(%s-%s) %p in %u ms, avail buf: (%zu/%zu)",
            mClientName.c_str(), mBufName.c_str(), buf.get(), elapsed,
            mPool.size(), mTotalSize);
  }
  return buf;
}

int ImageBufferPool::returnBuffer(
  std::shared_ptr<mcam::IImageBuffer>&& buf) {
  std::unique_lock<std::mutex> _l(mLock);
  mPool.push_back(buf);
  mCond.notify_all();
  return 0;
}


};  // namespace Feature
};  // namespace NSCam
