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

#ifdef _LOCAL_HOST_UT_
#error "should not include for HOST UT"
#endif  // _LOCAL_HOST_UT_

#include <p2g/pathEngine/mtkcam_dep/depend_type.h>
#include <p2g/common/GImg.h>
#include <p2g/common/GSync.h>

#include <memory>

#include "../../DebugControl.h"
#define PIPE_CLASS_TAG "PathEngine"
#define PIPE_TRACE TRACE_P2G_PATH_ENGINE
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

bool operator>(const MSize& lhs, const MSize& rhs) {
  return lhs.w > rhs.w && lhs.h > rhs.h;
}

bool operator>=(const MSize& lhs, const MSize& rhs) {
  return lhs.w >= rhs.w && lhs.h >= rhs.h;
}

bool operator<(const MSize& lhs, const MSize& rhs) {
  return lhs.w < rhs.w && lhs.h < rhs.h;
}

bool operator<=(const MSize& lhs, const MSize& rhs) {
  return lhs.w <= rhs.w && lhs.h <= rhs.h;
}

// internal API for PathEngine
namespace Hide {

LazyImg makeLazyImg(const LazyImgPool& pool, const GImg::ERASE_T& erase) {
  return makeLazyImg(pool, MSize(), MRect(), erase);
}

LazyImg makeLazyImg(const LazyImgPool& pool,
                    const MSize& size,
                    const GImg::ERASE_T& erase) {
  return makeLazyImg(pool, size, MRect(MPoint(), size), erase);
}

LazyImg makeLazyImg(const LazyImgPool& pool,
                    const MSize& size,
                    const MRect& crop,
                    const GImg::ERASE_T& erase) {
  return makeLazyImg(pool, size, crop, {0, 0}, erase);
}

LazyImg makeLazyImg(const LazyImgPool& pool,
                    const MSize& size,
                    const MRect& crop,
                    const MSize& remakeSize,
                    const GImg::ERASE_T& erase) {
  return GImg::make(pool.getPool(),
                    pool.isNeedErase() ? GImg::ERASE : erase,
                    PPUtil::OutAttr(crop, size),
                    remakeSize);
}

LazyImg makeCopyLazyImg(const LazyImg& img, const GImg::ERASE_T& erase) {
  auto pool = img->getRefPool();
  if (pool) {
    auto crop = img->getCrop();
    auto size = img->getImgSize();
    auto remakeSize = img->getRemakeSize();
    bool isOdtBuffer = true;
    return GImg::make(pool, erase, PPUtil::OutAttr(crop, size),
                      remakeSize, isOdtBuffer);
  }
  return nullptr;
}

LazyImg makeLazyBindPool(const LazyImg& img, const LazyImgPool& pool) {
  auto crop = img->getCrop();
  auto size = img->getImgSize();
  bool isOdtBuffer = true;
  return GImg::make(img, pool.getPool(), PPUtil::OutAttr(crop, size),
                    isOdtBuffer);
}

LazyImg makeAISegMapImg(std::shared_ptr<IAisegContainer> aisegContainer,
                        const aiseg_map_index_t& aiSegMapIdx,
                        const PPUtil::SENSOR_ID sID,
                        const PPUtil::ClipInfo& p1f0Clip,
                        const unsigned reqNo) {
  return GImg::make(aisegContainer, aiSegMapIdx, sID, p1f0Clip, reqNo);
}

LazyImgV makeBatchImg(const LazyImgPool& pool, size_t count,
                      const GImg::ERASE_T& erase) {
  return makeBatchImg(pool, count, MSize(), MRect(), erase);
}

LazyImgV makeBatchImg(const LazyImgPool& pool,
                      size_t count,
                      const MSize& size,
                      const GImg::ERASE_T& erase) {
  return makeBatchImg(pool, count, size, MRect(MPoint(), size), erase);
}

LazyImgV makeBatchImg(const LazyImgPool& pool,
                      size_t count,
                      const MSize& size,
                      const MRect& crop,
                      const GImg::ERASE_T& erase) {
  return GImg::makeBatch(pool.getPool(),
                         count,
                         pool.isNeedErase() ? GImg::ERASE : erase,
                         PPUtil::OutAttr(crop, size));
}

LazyImg makeZeroImg(const LazyImgPool& pool,
                    const MSize& size,
                    const MRect& crop) {
  return GImg::make(pool.getPool(), GImg::ERASE, PPUtil::OutAttr(crop, size));
}

LazySync makeSync(const PPUtil::UserID& name, unsigned id,
                  bool needRealNotify) {
  return GSync::make(name, id, needRealNotify);
}

LazySync makeSyncIf(bool cond, const PPUtil::UserID& name, unsigned id,
                    bool needRealNotify) {
  return cond ? GSync::make(name, id, needRealNotify) : nullptr;
}

LazySync makeWaitSync(const GroupSync& sync, const PPUtil::UserID& name,
                      unsigned id) {
  return (sync.mWait && !sync.mWait->isBypass()) ?
          sync.mWait->makeSync(name, id) : nullptr;
}

LazySync makeNotifySync(const GroupSync& sync, const PPUtil::UserID& name,
                        unsigned id) {
  return (sync.mNotify && !sync.mNotify->isBypass()) ?
          sync.mNotify->makeSync(name, id) : nullptr;
}

LazyGFence makeGroupASyncPrev(const GroupSync& sync,
                              const PPUtil::UserID& name, unsigned id) {
  if (sync.mWait && sync.mWait->isBypass()) {
    MY_LOGD("GpA sync.mWait->mBypass");
  }
  return (sync.mWait && !sync.mWait->isBypass()) ?
          sync.mWait->makeGroupFencePrev(name, id) : nullptr;
}

LazyGFence makeGroupASyncCurr(const GroupSync& sync,
                              const PPUtil::UserID& name, unsigned id) {
  if (sync.mNotify && sync.mNotify->isBypass()) {
    MY_LOGD("GpA sync.mNotify->mBypass");
  }
  return (sync.mNotify && !sync.mNotify->isBypass()) ?
          sync.mNotify->makeGroupFenceCurr(name, id) : nullptr;
}

LazyGFence makeGroupBSyncCurr(const GroupSync& sync,
                              const PPUtil::UserID& name, unsigned id) {
  if (sync.mWait && sync.mWait->isBypass()) MY_LOGD("GpB sync.mWait->mBypass");
  return (sync.mWait && !sync.mWait->isBypass()) ?
          sync.mWait->makeGroupFenceCurr(name, id) : nullptr;
}

LazyGFence makeGroupBSyncNext(const GroupSync& sync,
                              const PPUtil::UserID& name, unsigned id) {
  if (sync.mNotify && (sync.mNotify->isBypass() ||
      sync.mNotify->isEisFlush())) {
    MY_LOGD("GpB sync.mNotify->mBypass(%d), mEisFlush(%d)",
             sync.mNotify->isBypass(), sync.mNotify->isEisFlush());
  }
  return (sync.mNotify && !sync.mNotify->isBypass() &&
          !sync.mNotify->isEisFlush()) ?
          sync.mNotify->makeGroupFenceNext(name, id) : nullptr;
}

LazyGFence getGroupFenceWait(const GroupSync& sync) {
  return sync.mWait ? sync.mWait->getGroupFence() : nullptr;
}

LazyGFence getGroupFenceNotify(const GroupSync& sync) {
  return sync.mNotify ? sync.mNotify->getGroupFence() : nullptr;
}

bool isValid(const LazyImgPool& pool) {
  return pool.isValid();
}

bool isRotate(const LazyImg& img) {
  return img && img->isRotate();
}

size_t toKey(const LazyImg& img) {
  return reinterpret_cast<std::size_t>(img.get());
}

size_t toKey(const IMetadataPtr& meta) {
  return reinterpret_cast<std::size_t>(meta);
}

MSize getImgSize(const LazyImg& img) {
  return img ? img->getImgSize() : MSize();
}

PPUtil::OutAttr toOutAttr(const LazyImg& img) {
  return img ? img->toPPIO().mOutAttr: PPUtil::OutAttr();
}

mcam::IImageBuffer* peek(const LazyImg& img) {
  return img ? img->getBufferPtr() : NULL;
}

LazyHwFence makeFence(const PPUtil::UserID& name, unsigned id) {
  return HwFence::make(name, id);
}

LazyHwFence makeFenceIf(bool cond, const PPUtil::UserID& name, unsigned id) {
  return cond ? HwFence::make(name, id) : nullptr;
}

void updateFence(BPSrcFence& fence, unsigned id) {
  fence.update(id);
}

void updateFenceIf(bool cond, BPSrcFence& fence, unsigned id) {
  if (cond) {
    fence.update(id);
  }
}

}  // namespace Hide

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

